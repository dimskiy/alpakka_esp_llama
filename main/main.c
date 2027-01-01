// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2024, Input Labs Oy.

#include <stdlib.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <time.h>
#include <math.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/timers.h>
#include <driver/uart.h>
#include <driver/gpio.h>
#include <esp_adc/adc_oneshot.h>
#include <nvs_flash.h>
#include <nvs.h>
#include <esp_random.h>
#include <esp_netif.h>
#include <esp_wifi.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_now.h>
#include <esp_timer.h>
#include "hid_queue.h"
#include "rf_switch.h"

#define RF_CHANNEL_DEFAULT 6
#define RF_SCAN_MAX_APS 32
#define RF_SCAN_PASSIVE_MS 120
#define RF_SCAN_CH_1_TO_11_BITMAP 0x0FFE
#define RF_HB_MIN_GAP_US 100000
#define RF_SWEEP_START_US 1000000  // 4 missed heartbeats.
#define RF_SWEEP_DWELL_US 450000
// Channel offer: tries before moving without the confirmation of the controller.
#define RF_OFFER_TRIES 3
#define RF_OFFER_TIMEOUT_US 50000
#define RF_FOLLOW_GUARD_US 1000000
#define RF_NVS_NS "rf"
#define RF_NVS_KEY_CH "ch"

#define ESPNOW_PMK "pmk1234567890123"
#define ESPNOW_LMK "lmk1234567890123"

#define TASK_STACK 3072

#define UART_PRIMARY_PIN_TX 20
#define UART_PRIMARY_PIN_RX 19
#define UART_SECONDARY_PIN_TX 7
#define UART_SECONDARY_PIN_RX 6
#define UART_RATE 115200 * 8
#define UART_BUFFER_SIZE 1024
#define UART_CONTROL_0 30
#define UART_CONTROL_1 29
#define UART_CONTROL_2 28
#define UART_CONTROL_BYTES  UART_CONTROL_0, UART_CONTROL_1, UART_CONTROL_2
#define UART_HEADER_LEN 4
#define UART_PAYLOAD_MAX_LEN 68

#define AT_HID_LEN 32
// Set by the controller ESP: 0 or percentage of merged reports (channel is slow).
#define AT_HID_SLOW_IDX 29
#define AT_HID_SEQ_MAGIC 0xA5
#define AT_HID_SEQ_MAGIC_IDX 30
#define AT_HID_SEQ_IDX 31
#define AT_WEBUSB_LEN 64
#define AT_BATTERY_LEN 4
#define AT_USB_PROTOCOL_LEN 1
#define AT_HEARTBEAT_LEN 1

// Internal ESP-NOW-only message (not forwarded over UART to RP2040).
#define ESP_MSG_CH_SWITCH 0xF1

// TX power in 0.25 dBm units (52 = 13.00 dBm, +30% over 10 dBm setting).
#define TX_13_DB 52

// Give up waiting for the send callback after this time.
#define HID_TX_TIMEOUT_US 50000
// Report HID radio delay in the logs from this value.
#define HID_TX_SLOW_US 10000

#define BATTERY_INIT_SAMPLES 10
#define BATTERY_AVERAGE_SAMPLES 10

typedef enum _UART_AT {
    AT_HID = 1,
    AT_WEBUSB,
    AT_BATTERY,
    AT_HEARTBEAT,
    AT_USB_PROTOCOL,
} UART_AT;

// Static.
static bool debug = false;
static uint8_t MAC_BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static adc_oneshot_unit_handle_t adc_unit;
static float battery_level = 0;

// Dynamic channel selection state.
typedef enum {
    ROLE_UNKNOWN = 0,
    ROLE_DONGLE,
    ROLE_CONTROLLER,
} RfRole;

static const uint8_t RF_CHANNELS[RF_CHANNEL_COUNT] = {1, 6, 11};
static volatile RfRole rf_role = ROLE_UNKNOWN;
static uint8_t rf_current_ch = RF_CHANNEL_DEFAULT;
static uint8_t rf_ch_order[RF_CHANNEL_COUNT] = {6, 1, 11};
static int64_t rf_ch_bad_us[RF_CHANNEL_COUNT] = {0,};  // Same index as rf_ch_order.
static bool rf_dongle_scanned = false;
static volatile bool rf_locked = false;
static volatile int64_t rf_last_beacon_us = 0;
static volatile uint8_t rf_pending_ch = 0;
static volatile bool rf_pending_ch_is_switch = false;
static volatile int64_t rf_follow_us = 0;
static int64_t rf_last_hb_tx_us = 0;
static int64_t rf_last_sweep_step_us = 0;
static uint8_t rf_sweep_idx = 0;
static int64_t rf_last_switch_us = 0;
static bool rf_all_bad = false;

// Dongle: channel being offered to the controller (0 = none).
typedef enum {
    OFFER_WAITING = 0,
    OFFER_CONFIRMED,
    OFFER_FAILED,
} RfOfferResult;
static uint8_t rf_offer_ch = 0;
static uint8_t rf_offer_tries = 0;
static int64_t rf_offer_sent_us = 0;
static volatile RfOfferResult rf_offer_result = OFFER_WAITING;

// Dongle: address of the controller, and its latest request to change channel.
static uint8_t rf_controller_mac[6] = {0,};
static volatile bool rf_has_controller_mac = false;
static volatile uint8_t rf_request_pct = 0;

// Controller: request to change channel, included in every HID packet.
static uint8_t rf_slow_windows = 0;
static uint8_t rf_slow_pct = 0;

// Dongle-side sequence loss counters for loss-triggered channel switching.
static bool rf_has_hid_seq = false;
static uint8_t rf_last_hid_seq = 0;
static int64_t rf_last_hid_us = 0;
static volatile uint32_t rf_win_rx_ok = 0;
static volatile uint32_t rf_win_rx_lost = 0;

// HID reports waiting for the radio (only accessed by uart_read_task).
static HidQueue hid_queue = {0,};
static uint8_t hid_tx_seq = 0;
// Radio messages not yet confirmed by the send callback.
static volatile int32_t tx_in_flight = 0;
static volatile uint32_t hid_tx_queued_us = 0;  // 0 = no HID in the air.
static int64_t tx_last_sent_us = 0;

// Diagnostics counters.
static volatile uint32_t diag_hid_delay_max_us = 0;
static uint32_t diag_hid_reports = 0;
static uint32_t diag_hid_merged = 0;
static uint32_t diag_hid_dropped = 0;
static uint32_t diag_hid_timeout = 0;
#define DIAG_INTERVAL_US 2000000
static volatile uint32_t diag_tx_err = 0;
static volatile uint32_t diag_tx_nomem = 0;
static volatile int32_t diag_tx_last_err = 0;
static volatile uint32_t diag_tx_cb_fail = 0;
static volatile uint32_t diag_rx_oversize = 0;
static volatile uint32_t diag_rx_uart_err = 0;
static volatile int32_t diag_rx_rssi_min = 0;
static volatile uint32_t diag_uart_read_err = 0;
static volatile uint32_t diag_uart_sync_fail = 0;
static volatile uint32_t diag_uart_unknown_at = 0;
static volatile uint32_t diag_uart_frame_max_us = 0;

static void diag_record_tx_err(esp_err_t err) {
    if (!err) return;
    __atomic_fetch_add(&diag_tx_err, 1, __ATOMIC_RELAXED);
    if (err == ESP_ERR_ESPNOW_NO_MEM) {
        __atomic_fetch_add(&diag_tx_nomem, 1, __ATOMIC_RELAXED);
    }
    diag_tx_last_err = (int32_t)err;
}

// All radio messages go through here, to know when the radio is free.
static esp_err_t espnow_send_to(const uint8_t *mac, const uint8_t *message, size_t len) {
    tx_last_sent_us = esp_timer_get_time();
    __atomic_fetch_add(&tx_in_flight, 1, __ATOMIC_RELAXED);
    esp_err_t err = esp_now_send(mac, message, len);
    if (err) __atomic_fetch_sub(&tx_in_flight, 1, __ATOMIC_RELAXED);
    diag_record_tx_err(err);
    return err;
}

static esp_err_t espnow_send(const uint8_t *message, size_t len) {
    return espnow_send_to(MAC_BROADCAST, message, len);
}

static char diag_buf[64];

static void diag_logf(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(diag_buf, sizeof(diag_buf), fmt, args);
    va_end(args);
    if (len > 0) {
        if (len >= (int)sizeof(diag_buf)) len = sizeof(diag_buf) - 1;
        uart_write_bytes(UART_NUM_0, diag_buf, len);
    }
}

static void diag_log_config(void) {
    int8_t tx_pwr = 0;
    wifi_ps_type_t ps_type = WIFI_PS_NONE;
    esp_wifi_get_max_tx_power(&tx_pwr);
    esp_wifi_get_ps(&ps_type);
    int abs_pwr = tx_pwr < 0 ? -tx_pwr : tx_pwr;
    diag_logf("ESP-CFG: ch=%u tx=%d.%02ddBm ps=%d\n",
        (unsigned)rf_current_ch, tx_pwr / 4, (abs_pwr % 4) * 25, (int)ps_type);
}

static bool rf_is_valid_channel(uint8_t ch) {
    for (uint8_t i = 0; i < RF_CHANNEL_COUNT; i++) {
        if (RF_CHANNELS[i] == ch) return true;
    }
    return false;
}

static uint8_t rf_load_channel_nvs(void) {
    nvs_handle_t nvs;
    uint8_t ch = RF_CHANNEL_DEFAULT;
    if (nvs_open(RF_NVS_NS, NVS_READONLY, &nvs) == ESP_OK) {
        if (nvs_get_u8(nvs, RF_NVS_KEY_CH, &ch) != ESP_OK || !rf_is_valid_channel(ch)) {
            ch = RF_CHANNEL_DEFAULT;
        }
        nvs_close(nvs);
    }
    return ch;
}

static void rf_save_channel_nvs(uint8_t ch) {
    static uint8_t last_saved = 0;
    if (ch == last_saved || !rf_is_valid_channel(ch)) return;
    nvs_handle_t nvs;
    if (nvs_open(RF_NVS_NS, NVS_READWRITE, &nvs) == ESP_OK) {
        if (nvs_set_u8(nvs, RF_NVS_KEY_CH, ch) == ESP_OK && nvs_commit(nvs) == ESP_OK) {
            last_saved = ch;
        }
        nvs_close(nvs);
    }
}

static void rf_set_channel(uint8_t ch, bool persist) {
    if (!rf_is_valid_channel(ch)) return;
    if (esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE) == ESP_OK) {
        rf_current_ch = ch;
        if (persist) rf_save_channel_nvs(ch);
    }
}

static void espnow_send_heartbeat(void) {
    uint8_t message[1+AT_HEARTBEAT_LEN] = {AT_HEARTBEAT, rf_current_ch};
    esp_err_t err_send = espnow_send(message, 1+AT_HEARTBEAT_LEN);
    rf_last_hb_tx_us = esp_timer_get_time();
    if (err_send) printf("ESP: espnow_send_heartbeat error=%i\n", err_send);
}

static void rf_dongle_scan_best_channel(void) {
    static wifi_ap_record_t aps[RF_SCAN_MAX_APS];
    uint32_t scores[RF_CHANNEL_COUNT] = {0, 0, 0};
    wifi_scan_config_t scan_cfg = {
        .show_hidden = true,
        .scan_type = WIFI_SCAN_TYPE_PASSIVE,
        .scan_time.passive = RF_SCAN_PASSIVE_MS,
        .channel_bitmap.ghz_2_channels = RF_SCAN_CH_1_TO_11_BITMAP,
    };

    uint16_t ap_num = RF_SCAN_MAX_APS;
    if (esp_wifi_scan_start(&scan_cfg, true) == ESP_OK &&
        esp_wifi_scan_get_ap_records(&ap_num, aps) == ESP_OK) {
        for (uint16_t a = 0; a < ap_num; a++) {
            int sig = aps[a].rssi + 100;
            if (sig < 1) sig = 1;
            for (uint8_t c = 0; c < RF_CHANNEL_COUNT; c++) {
                int dist = abs((int)aps[a].primary - (int)RF_CHANNELS[c]);
                if (dist < 5) scores[c] += (uint32_t)(sig * (5 - dist));
            }
        }
    }

    // Sort candidate channels from quietest (lowest score) to busiest.
    uint8_t order[RF_CHANNEL_COUNT] = {0, 1, 2};
    for (uint8_t i = 0; i < RF_CHANNEL_COUNT; i++) {
        for (uint8_t j = i + 1; j < RF_CHANNEL_COUNT; j++) {
            if (scores[order[j]] < scores[order[i]]) {
                uint8_t tmp = order[i];
                order[i] = order[j];
                order[j] = tmp;
            }
        }
        rf_ch_order[i] = RF_CHANNELS[order[i]];
    }
    rf_set_channel(rf_ch_order[0], true);
    rf_last_switch_us = esp_timer_get_time();
    diag_logf("ESP-CH: 1=%lu 6=%lu 11=%lu -> ch=%u\n",
        (unsigned long)scores[0], (unsigned long)scores[1],
        (unsigned long)scores[2], (unsigned)rf_current_ch);
}

// Offer a channel to the controller. It is addressed directly to it (not
// broadcasted), so its radio confirms the reception by itself.
static bool rf_send_offer(void) {
    rf_offer_tries++;
    if (!esp_now_is_peer_exist(rf_controller_mac)) {
        esp_now_peer_info_t peer = {};
        memcpy(peer.peer_addr, rf_controller_mac, 6);
        if (esp_now_add_peer(&peer) != ESP_OK) return false;
    }
    uint8_t message[2] = {ESP_MSG_CH_SWITCH, rf_offer_ch};
    rf_offer_result = OFFER_WAITING;
    rf_offer_sent_us = esp_timer_get_time();
    return espnow_send_to(rf_controller_mac, message, sizeof(message)) == ESP_OK;
}

static void rf_dongle_finish_switch(bool confirmed) {
    uint8_t old_ch = rf_current_ch;
    rf_set_channel(rf_offer_ch, false);
    espnow_send_heartbeat();  // As soon as possible, so the controller stays.
    rf_offer_ch = 0;
    rf_last_switch_us = esp_timer_get_time();
    rf_request_pct = 0;
    rf_win_rx_ok = 0;
    rf_win_rx_lost = 0;
    rf_has_hid_seq = false;
    diag_logf("ESP-CH: sw %u->%u %s try=%u\n", (unsigned)old_ch,
        (unsigned)rf_current_ch, confirmed ? "ok" : "blind", (unsigned)rf_offer_tries);
    rf_save_channel_nvs(rf_current_ch);
}

// Start changing the channel, unless it was changed recently.
static void rf_dongle_leave_channel(const char *reason, uint32_t pct) {
    int64_t now = esp_timer_get_time();
    int64_t cooldown = rf_all_bad ? RF_SWITCH_COOLDOWN_LONG_US : RF_SWITCH_COOLDOWN_US;
    if (rf_offer_ch || !rf_has_controller_mac || (now - rf_last_switch_us) < cooldown) return;
    for (uint8_t i = 0; i < RF_CHANNEL_COUNT; i++) {
        if (rf_ch_order[i] == rf_current_ch) rf_ch_bad_us[i] = now;
    }
    rf_offer_ch = rf_pick_next(rf_ch_order, rf_ch_bad_us, rf_current_ch, now, &rf_all_bad);
    rf_offer_tries = 0;
    if (!rf_send_offer()) rf_offer_result = OFFER_FAILED;
    diag_logf("ESP-CH: trig %u->%u %s=%lu%%\n", (unsigned)rf_current_ch,
        (unsigned)rf_offer_ch, reason, (unsigned long)pct);
}

static void rf_dongle_manage_channel(void) {
    if (rf_offer_ch) {
        if (rf_offer_result == OFFER_CONFIRMED) {
            rf_dongle_finish_switch(true);
        } else if (
            rf_offer_result == OFFER_FAILED ||
            (esp_timer_get_time() - rf_offer_sent_us) >= RF_OFFER_TIMEOUT_US
        ) {
            // The controller may have moved even if the confirmation was lost, and
            // otherwise it will search. So in the end the dongle always moves.
            if (rf_offer_tries >= RF_OFFER_TRIES) rf_dongle_finish_switch(false);
            else if (!rf_send_offer()) rf_offer_result = OFFER_FAILED;
        }
        return;
    }
    if (rf_request_pct) {
        rf_dongle_leave_channel("slow", rf_request_pct);
    }
}

static void rf_manage_channel(void) {
    int64_t now = esp_timer_get_time();

    if (rf_role == ROLE_DONGLE) {
        rf_dongle_manage_channel();
        return;
    }

    // Controller or unknown role: apply any deferred switch/lock from RX callback.
    uint8_t pending_ch = __atomic_exchange_n(&rf_pending_ch, 0, __ATOMIC_RELAXED);
    if (pending_ch) {
        bool is_sw = rf_pending_ch_is_switch;
        rf_pending_ch_is_switch = false;
        bool was_locked = rf_locked;
        uint8_t old_ch = rf_current_ch;
        rf_locked = true;
        rf_set_channel(pending_ch, false);
        rf_slow_windows = 0;
        rf_slow_pct = 0;
        if (!was_locked || pending_ch != old_ch) {
            diag_logf("ESP-CH: %s ch=%u\n", is_sw ? "follow" : "lock", (unsigned)rf_current_ch);
        }
        rf_save_channel_nvs(rf_current_ch);
        return;
    }

    // Sweep candidate channels when heartbeat has not been heard recently.
    if ((now - rf_last_beacon_us) >= RF_SWEEP_START_US) {
        rf_locked = false;
        if ((now - rf_last_sweep_step_us) >= RF_SWEEP_DWELL_US) {
            rf_last_sweep_step_us = now;
            // Next after the current channel, which was already listened to.
            for (uint8_t i = 0; i < RF_CHANNEL_COUNT; i++) {
                if (RF_CHANNELS[i] == rf_current_ch) rf_sweep_idx = i;
            }
            rf_sweep_idx = (rf_sweep_idx + 1) % RF_CHANNEL_COUNT;
            rf_set_channel(RF_CHANNELS[rf_sweep_idx], false);
        }
    }
}

static void diag_maybe_report(void) {
    static int64_t last_report_us = 0;
    static bool cfg_logged = false;
    int64_t now = esp_timer_get_time();

    if (!cfg_logged && now >= 500000) {
        cfg_logged = true;
        diag_log_config();
    }

    if ((now - last_report_us) < DIAG_INTERVAL_US) return;
    last_report_us = now;

    uint32_t tx_err = __atomic_exchange_n(&diag_tx_err, 0, __ATOMIC_RELAXED);
    uint32_t tx_nomem = __atomic_exchange_n(&diag_tx_nomem, 0, __ATOMIC_RELAXED);
    int32_t tx_last = __atomic_exchange_n(&diag_tx_last_err, 0, __ATOMIC_RELAXED);
    uint32_t tx_cb_fail = __atomic_exchange_n(&diag_tx_cb_fail, 0, __ATOMIC_RELAXED);
    uint32_t rx_over = __atomic_exchange_n(&diag_rx_oversize, 0, __ATOMIC_RELAXED);
    uint32_t rx_uerr = __atomic_exchange_n(&diag_rx_uart_err, 0, __ATOMIC_RELAXED);
    int32_t rssi_min = __atomic_exchange_n(&diag_rx_rssi_min, 0, __ATOMIC_RELAXED);
    uint32_t u_err = __atomic_exchange_n(&diag_uart_read_err, 0, __ATOMIC_RELAXED);
    uint32_t u_syn = __atomic_exchange_n(&diag_uart_sync_fail, 0, __ATOMIC_RELAXED);
    uint32_t u_at = __atomic_exchange_n(&diag_uart_unknown_at, 0, __ATOMIC_RELAXED);
    uint32_t frm_max_ms = __atomic_exchange_n(&diag_uart_frame_max_us, 0, __ATOMIC_RELAXED) / 1000;

    bool has_tx_or_rx = (tx_err || tx_cb_fail || rx_over || u_err);
    bool has_uart_or_rssi = (u_at || u_syn || rx_uerr || frm_max_ms >= 3 || rssi_min <= -80);

    if (has_tx_or_rx) {
        diag_logf("ESP-D: tE=%lu(nm=%lu,e=%lx) cb=%lu rO=%lu uE=%lu\n",
            (unsigned long)tx_err, (unsigned long)tx_nomem,
            (unsigned long)tx_last, (unsigned long)tx_cb_fail,
            (unsigned long)rx_over, (unsigned long)u_err);
    }
    if (has_uart_or_rssi) {
        diag_logf("ESP-U: unk=%lu syn=%lu frm=%lums rU=%lu rssi=%ld\n",
            (unsigned long)u_at, (unsigned long)u_syn,
            (unsigned long)frm_max_ms, (unsigned long)rx_uerr, (long)rssi_min);
    }

    uint32_t hid_delay = __atomic_exchange_n(&diag_hid_delay_max_us, 0, __ATOMIC_RELAXED);
    if (hid_delay >= HID_TX_SLOW_US || diag_hid_dropped || diag_hid_timeout) {
        diag_logf("ESP-Q: max=%lums mrg=%lu drop=%lu to=%lu\n",
            (unsigned long)(hid_delay / 1000), (unsigned long)diag_hid_merged,
            (unsigned long)diag_hid_dropped, (unsigned long)diag_hid_timeout);
    }
    // On the controller, request another channel if reports are piling up.
    if (rf_role == ROLE_CONTROLLER) {
        rf_slow_pct = rf_slow_evaluate(&rf_slow_windows, diag_hid_reports, diag_hid_merged);
    }
    diag_hid_reports = diag_hid_merged = diag_hid_dropped = diag_hid_timeout = 0;

    // On the dongle, leave the channel if packets are being lost.
    if (rf_role == ROLE_DONGLE && !rf_offer_ch) {
        uint32_t ok = __atomic_exchange_n(&rf_win_rx_ok, 0, __ATOMIC_RELAXED);
        uint32_t lost = __atomic_exchange_n(&rf_win_rx_lost, 0, __ATOMIC_RELAXED);
        if (rf_is_lossy(ok, lost)) {
            rf_dongle_leave_channel("loss", lost * 100 / (ok + lost));
        }
    }
}

static void espnow_send_callback(
    const esp_now_send_info_t *tx_info,
    esp_now_send_status_t status
) {
    if (tx_info && memcmp(tx_info->des_addr, MAC_BROADCAST, 6) != 0) {
        // Only channel offers are not broadcasted.
        rf_offer_result = status == ESP_NOW_SEND_SUCCESS ? OFFER_CONFIRMED : OFFER_FAILED;
    }
    int32_t in_flight = __atomic_load_n(&tx_in_flight, __ATOMIC_RELAXED);
    if (in_flight > 0) __atomic_fetch_sub(&tx_in_flight, 1, __ATOMIC_RELAXED);
    uint32_t queued_us = hid_tx_queued_us;
    if (queued_us && in_flight <= 1) {
        uint32_t delay = (uint32_t)esp_timer_get_time() - queued_us;
        if (delay > diag_hid_delay_max_us) diag_hid_delay_max_us = delay;
        hid_tx_queued_us = 0;
    }
    if (status != ESP_NOW_SEND_SUCCESS) {
        __atomic_fetch_add(&diag_tx_cb_fail, 1, __ATOMIC_RELAXED);
    }
}

void print_array(uint8_t *array, uint8_t len, bool hex, bool newline) {
    printf("[");
    for(uint8_t i=0; i<len; i++) {
        if (hex) printf("0x%02x ", array[i]);
        else printf("%i ", array[i]);
    }
    printf("]");
    if (newline) printf("\n");
}

static void wlan_init(void) {
    printf("ESP: wlan_init\n");
    rf_current_ch = rf_load_channel_nvs();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(rf_current_ch, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(TX_13_DB));
}

static void espnow_queue_hid(uint8_t *payload) {
    diag_hid_reports++;
    HidPushResult result = hid_queue_push(&hid_queue, payload, esp_timer_get_time());
    if (result == HID_PUSH_MERGED) diag_hid_merged++;
    if (result == HID_PUSH_DROPPED) diag_hid_dropped++;
}

// Send the next HID report, only if the radio is done with the previous message.
static void espnow_send_hid_pending(void) {
    if (hid_queue.count == 0) return;
    int64_t now = esp_timer_get_time();
    if (__atomic_load_n(&tx_in_flight, __ATOMIC_RELAXED) > 0) {
        if ((now - tx_last_sent_us) < HID_TX_TIMEOUT_US) return;
        // Send callback never arrived, do not block forever.
        __atomic_store_n(&tx_in_flight, 0, __ATOMIC_RELAXED);
        diag_hid_timeout++;
    }
    HidEntry *entry = &hid_queue.entries[0];
    uint8_t message[1+AT_HID_LEN] = {AT_HID, 0,};
    memcpy(&message[1], entry->payload, AT_HID_LEN);
    // Number the packets actually sent, so merged reports do not count as lost.
    if (message[1+AT_HID_SEQ_MAGIC_IDX] == AT_HID_SEQ_MAGIC) {
        message[1+AT_HID_SEQ_IDX] = hid_tx_seq;
        message[1+AT_HID_SLOW_IDX] = rf_slow_pct;
    }
    hid_tx_queued_us = (uint32_t)entry->queued_us | 1;
    if (espnow_send(message, 1+AT_HID_LEN) == ESP_OK) {
        hid_tx_seq++;
        hid_queue_pop(&hid_queue);
    } else {
        hid_tx_queued_us = 0;  // Keep the report, it is retried later.
        vTaskDelay(1);
    }
}

static void espnow_send_webusb(uint8_t *payload) {
    uint8_t message[1+AT_WEBUSB_LEN] = {AT_WEBUSB, 0,};
    memcpy(&message[1], payload, AT_WEBUSB_LEN);
    esp_err_t err_send = espnow_send(message, 1+AT_WEBUSB_LEN);
    if (err_send && debug) printf("ESP: espnow_send_webusb error=%i\n", err_send);
}

static void espnow_send_usb_protocol(uint8_t *payload) {
    uint8_t message[1+AT_USB_PROTOCOL_LEN] = {AT_USB_PROTOCOL, 0,};
    memcpy(&message[1], payload, AT_USB_PROTOCOL_LEN);
    esp_err_t err_send = espnow_send(message, 1+AT_USB_PROTOCOL_LEN);
    if (err_send) printf("ESP: espnow_send_usb_protocol error=%i\n", err_send);
}

// Redirect incomming ESPNOW messages to UART.
static void espnow_callback(
    const esp_now_recv_info_t *recv_info,
    const uint8_t *data,
    int len
) {
    if (len < 1) return;

    // Channel offered by the dongle (never forwarded to UART). At this point the
    // radio already confirmed the reception, so switch right away.
    if (data[0] == ESP_MSG_CH_SWITCH) {
        if (len >= 2 && rf_role != ROLE_DONGLE) {
            rf_role = ROLE_CONTROLLER;
            rf_last_beacon_us = esp_timer_get_time();
            rf_follow_us = rf_last_beacon_us;
            rf_pending_ch_is_switch = true;
            rf_pending_ch = data[1];
        }
        return;
    }

    if (len > UART_PAYLOAD_MAX_LEN - 3) {
        __atomic_fetch_add(&diag_rx_oversize, 1, __ATOMIC_RELAXED);
        return;
    }
    if (data[0] == AT_HEARTBEAT && rf_role != ROLE_DONGLE) {
        rf_role = ROLE_CONTROLLER;
        int64_t now = esp_timer_get_time();
        // Right after a switch, ignore late heartbeats from the previous channel.
        bool guard = rf_follow_us && (now - rf_follow_us) < RF_FOLLOW_GUARD_US;
        if (guard && len >= 2 && (rf_pending_ch || data[1] != rf_current_ch)) return;
        rf_last_beacon_us = now;
        if (len >= 2) {
            uint8_t ch = data[1];
            if (rf_is_valid_channel(ch) && (!rf_locked || ch != rf_current_ch)) {
                rf_pending_ch_is_switch = false;
                rf_pending_ch = ch;
            }
        }
    }
    if (data[0] == AT_HID && len == (1 + AT_HID_LEN) && data[1 + AT_HID_SEQ_MAGIC_IDX] == AT_HID_SEQ_MAGIC) {
        uint8_t seq = data[1 + AT_HID_SEQ_IDX];
        uint8_t delta = (uint8_t)(seq - rf_last_hid_seq);
        int64_t now = esp_timer_get_time();
        // After a long silence the controller may have been restarted.
        if ((now - rf_last_hid_us) > 500000) rf_has_hid_seq = false;
        rf_last_hid_us = now;
        if (recv_info && recv_info->src_addr && !rf_offer_ch) {
            memcpy(rf_controller_mac, recv_info->src_addr, 6);
            rf_has_controller_mac = true;
        }
        rf_request_pct = data[1 + AT_HID_SLOW_IDX];
        __atomic_fetch_add(&rf_win_rx_ok, 1, __ATOMIC_RELAXED);
        if (rf_has_hid_seq && delta > 1 && delta <= 128) {
            __atomic_fetch_add(&rf_win_rx_lost, (uint32_t)(delta - 1), __ATOMIC_RELAXED);
        }
        if (!rf_has_hid_seq || (delta >= 1 && delta <= 128)) {
            rf_has_hid_seq = true;
            rf_last_hid_seq = seq;
        }
    }
    if (recv_info && recv_info->rx_ctrl) {
        int32_t rssi = recv_info->rx_ctrl->rssi;
        if (rssi < diag_rx_rssi_min) diag_rx_rssi_min = rssi;
    }
    char message[UART_PAYLOAD_MAX_LEN] = {UART_CONTROL_0, UART_CONTROL_1, UART_CONTROL_2, 0,};
    memcpy(&message[3], data, len);
    uint8_t message_len = 3 + len;
    int sent = uart_write_bytes(UART_NUM_0, message, message_len);
    if (sent != message_len) {
        __atomic_fetch_add(&diag_rx_uart_err, 1, __ATOMIC_RELAXED);
    }
}

static void uart_init() {
    printf("ESP: uart_init\n");
    // Reinitialization needed to enable RX.
    uart_config_t uart_config = {
        .baud_rate  = UART_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, UART_BUFFER_SIZE, UART_BUFFER_SIZE, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &uart_config));
}

// Redirect incomming UART messages to ESPNOW.
static void uart_read_task(void *pvParameters) {
    static uint8_t i = 0;
    static uint8_t command = 0;
    static uint8_t payload[UART_PAYLOAD_MAX_LEN] = {0,};
    int64_t frame_start_us = 0;
    while(true) {
        espnow_send_hid_pending();
        rf_manage_channel();
        diag_maybe_report();
        size_t pending = 0;
        esp_err_t err_read = uart_get_buffered_data_len(UART_NUM_0, &pending);
        if (err_read) {
            __atomic_fetch_add(&diag_uart_read_err, 1, __ATOMIC_RELAXED);
        }
        if (pending == 0) {
            vTaskDelay(1);
            continue;
        }
        char buffer[1] = {0};
        uart_read_bytes(UART_NUM_0, &buffer, 1, 0);
        char c = buffer[0];
        // Check control bytes.
        if (i < 3) {
            if (
                (i==0 && c==UART_CONTROL_0) ||
                (i==1 && c==UART_CONTROL_1) ||
                (i==2 && c==UART_CONTROL_2)
            ) {
                if (i == 0) frame_start_us = esp_timer_get_time();
                i += 1;
            } else {
                if (i > 0) __atomic_fetch_add(&diag_uart_sync_fail, 1, __ATOMIC_RELAXED);
                i = 0;
            }
        }
        // Get AT command.
        else if (i == 3) {
            if (c >= AT_HID && c <= AT_USB_PROTOCOL) {
                command = c;
                i += 1;
            } else {
                i = 0;
                __atomic_fetch_add(&diag_uart_unknown_at, 1, __ATOMIC_RELAXED);
            }
        }
        // Get payload.
        else {
            payload[i-UART_HEADER_LEN] = c;
            i += 1;
            // Payload complete.
            bool complete = (
                (command==AT_HID && i==UART_HEADER_LEN+AT_HID_LEN) ||
                (command==AT_WEBUSB && i==UART_HEADER_LEN+AT_WEBUSB_LEN) ||
                (command==AT_HEARTBEAT && i==UART_HEADER_LEN+AT_HEARTBEAT_LEN) ||
                (command==AT_USB_PROTOCOL && i==UART_HEADER_LEN+AT_USB_PROTOCOL_LEN)
            );
            if (complete) {
                uint32_t elapsed = (uint32_t)(esp_timer_get_time() - frame_start_us);
                if (elapsed > diag_uart_frame_max_us) diag_uart_frame_max_us = elapsed;
                if (command == AT_HID) {
                    if (rf_role == ROLE_UNKNOWN) rf_role = ROLE_CONTROLLER;
                    espnow_queue_hid(payload);
                } else if (command == AT_WEBUSB) {
                    espnow_send_webusb(payload);
                } else if (command == AT_HEARTBEAT) {
                    rf_role = ROLE_DONGLE;
                    if (!rf_dongle_scanned) {
                        rf_dongle_scanned = true;
                        rf_dongle_scan_best_channel();
                    }
                    // Coalesce back-to-back heartbeats queued during boot scan.
                    if ((esp_timer_get_time() - rf_last_hb_tx_us) >= RF_HB_MIN_GAP_US) {
                        espnow_send_heartbeat();
                    }
                } else if (command == AT_USB_PROTOCOL) {
                    espnow_send_usb_protocol(payload);
                }
                i = 0;
                continue;
            }
        }
    }
}

float battery_level_read() {
    // Pull down ground reference.
    gpio_pulldown_en(GPIO_NUM_18);
    // Give time to settle.
    vTaskDelay(1);
    // Measure in GPIO 0.
    uint32_t value;
    adc_oneshot_read(adc_unit, ADC_CHANNEL_0, (int*)&value);
    // Stop pulling ground reference (do not drain energy).
    gpio_pulldown_dis(GPIO_NUM_18);
    // Return.
    return (float)value;
}

void battery_level_update() {
    float value = battery_level_read();
    if (battery_level == 0) {
        // Very first read.
        battery_level = value;
    } else {
        // Rolling average with previous samples.
        battery_level = (battery_level * (BATTERY_AVERAGE_SAMPLES-1)) + value;
        battery_level /= BATTERY_AVERAGE_SAMPLES;
    }
}

void battery_level_send_uart() {
    // Prepare message body.
    uint8_t message[UART_HEADER_LEN+AT_BATTERY_LEN] = {UART_CONTROL_BYTES, AT_BATTERY, 0,};
    // Copy payload.
    uint32_t level = (uint32_t)battery_level;  // Float to int.
    memcpy(&message[4], &level, 4);  // 32-bit int size (4x8).
    // Send UART.
    uint8_t sent = uart_write_bytes(UART_NUM_0, message, UART_HEADER_LEN+AT_BATTERY_LEN);
    if (sent != UART_HEADER_LEN+AT_BATTERY_LEN) printf("ESP: battery_level_send_uart error\n");
}

void battery_adc_init() {
    printf("ESP: battery_adc_init\n");
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
    };
    adc_oneshot_chan_cfg_t channel_config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };
    adc_oneshot_new_unit(&unit_config, &adc_unit);
    adc_oneshot_config_channel(adc_unit, ADC_CHANNEL_0, &channel_config);
    // Init switchable ground reference GPIO.
    gpio_set_direction(GPIO_NUM_18, GPIO_MODE_INPUT);
    // First measurements (to get stable values ASAP).
    for(uint8_t i=0; i<BATTERY_INIT_SAMPLES; i++) {
        battery_level_update();
    }
}

void battery_level_task(void *pvParameters) {
    while(true) {
        battery_level_update();
        battery_level_send_uart();
        vTaskDelay(10000);
    }
}

void get_mac(uint8_t* mac) {
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
}

bool compare_mac(uint8_t* mac1, uint8_t* mac2) {
    for (uint8_t i=0; i<6; i++) {
        if (mac1[i] != mac2[i]) return false;
    }
    return true;
}

void add_peer(uint8_t* mac) {
    printf("add_peer ");
    print_array(mac, 6, true, true);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0;  // Follow current Wi-Fi channel for dynamic channel selection.
    if (compare_mac(mac, MAC_BROADCAST)) peer.encrypt = false;
    else peer.encrypt = true;
    esp_err_t ret = esp_now_add_peer(&peer);
    ESP_ERROR_CHECK(ret);
}

void app_main(void) {
    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK( nvs_flash_erase() );
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    // Init comms.
    uart_init();
    wlan_init();
    esp_now_init();
    add_peer(MAC_BROADCAST);
    // Init ADC.
    battery_adc_init();
    // Init tasks.
    printf("ESP: Init RTOS tasks\n");
    esp_now_register_send_cb(espnow_send_callback);
    esp_now_register_recv_cb(espnow_callback);
    xTaskCreate(uart_read_task, "uart_read", TASK_STACK, NULL, 10, NULL);
    xTaskCreate(battery_level_task, "battery_level", TASK_STACK, NULL, 11, NULL);
}
