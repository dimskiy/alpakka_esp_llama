// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2024, Input Labs Oy.

// Short queue of HID reports waiting for the radio. While a report is in the
// air, newer reports of the same type are merged into the waiting one, so the
// latency is bounded to about one packet instead of growing with the queue.
// Reports with different buttons are never merged, so no press is skipped.

#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define HID_QUEUE_LEN 8
#define HID_PAYLOAD_LEN 32

// Payload layout, must match alpakka_firmware (hid.h, xinput.h, mouse_sync.h).
#define HID_TYPE_MOUSE 2
#define HID_TYPE_GAMEPAD 3
#define HID_TYPE_XINPUT 4
#define HID_MOUSE_BUTTONS 1
#define HID_MOUSE_X 2
#define HID_MOUSE_Y 4
#define HID_MOUSE_SCROLL 6
#define HID_MOUSE_PAN 7
#define HID_GAMEPAD_BUTTONS 13
#define HID_XINPUT_BUTTONS 3

typedef struct {
    uint8_t payload[HID_PAYLOAD_LEN];
    int64_t queued_us;  // Time of the oldest report merged into this entry.
} HidEntry;

typedef struct {
    HidEntry entries[HID_QUEUE_LEN];
    uint8_t count;
} HidQueue;

typedef enum {
    HID_PUSH_ADDED,
    HID_PUSH_MERGED,
    HID_PUSH_DROPPED,  // Added, but the oldest report had to be discarded.
} HidPushResult;

static inline int16_t hid_get_i16(const uint8_t *p) {
    int16_t value;
    memcpy(&value, p, 2);
    return value;
}

static inline bool hid_merge_mouse(uint8_t *waiting, const uint8_t *incoming) {
    if (waiting[HID_MOUSE_BUTTONS] != incoming[HID_MOUSE_BUTTONS]) return false;
    int16_t x = hid_get_i16(&waiting[HID_MOUSE_X]) + hid_get_i16(&incoming[HID_MOUSE_X]);
    int16_t y = hid_get_i16(&waiting[HID_MOUSE_Y]) + hid_get_i16(&incoming[HID_MOUSE_Y]);
    uint8_t scroll = waiting[HID_MOUSE_SCROLL] + incoming[HID_MOUSE_SCROLL];
    uint8_t pan = waiting[HID_MOUSE_PAN] + incoming[HID_MOUSE_PAN];
    // Newest payload (including its running totals), with the movement added up.
    memcpy(waiting, incoming, HID_PAYLOAD_LEN);
    memcpy(&waiting[HID_MOUSE_X], &x, 2);
    memcpy(&waiting[HID_MOUSE_Y], &y, 2);
    waiting[HID_MOUSE_SCROLL] = scroll;
    waiting[HID_MOUSE_PAN] = pan;
    return true;
}

static inline bool hid_merge(uint8_t *waiting, const uint8_t *incoming) {
    if (incoming[0] == HID_TYPE_MOUSE) return hid_merge_mouse(waiting, incoming);
    // Axes are absolute, so the incoming report replaces the waiting one.
    if (
        (incoming[0] == HID_TYPE_GAMEPAD && !memcmp(&waiting[HID_GAMEPAD_BUTTONS], &incoming[HID_GAMEPAD_BUTTONS], 4)) ||
        (incoming[0] == HID_TYPE_XINPUT && !memcmp(&waiting[HID_XINPUT_BUTTONS], &incoming[HID_XINPUT_BUTTONS], 2))
    ) {
        memcpy(waiting, incoming, HID_PAYLOAD_LEN);
        return true;
    }
    return false;  // Keyboard reports are always sent.
}

static inline void hid_queue_pop(HidQueue *queue) {
    if (queue->count == 0) return;
    queue->count--;
    memmove(&queue->entries[0], &queue->entries[1], queue->count * sizeof(HidEntry));
}

static inline HidPushResult hid_queue_push(HidQueue *queue, const uint8_t *payload, int64_t now) {
    // Only the latest waiting report of the same type is a merge candidate.
    for (int i = queue->count - 1; i >= 0; i--) {
        if (queue->entries[i].payload[0] != payload[0]) continue;
        if (hid_merge(queue->entries[i].payload, payload)) return HID_PUSH_MERGED;
        break;
    }
    HidPushResult result = HID_PUSH_ADDED;
    if (queue->count == HID_QUEUE_LEN) {
        hid_queue_pop(queue);
        result = HID_PUSH_DROPPED;
    }
    HidEntry *entry = &queue->entries[queue->count++];
    memcpy(entry->payload, payload, HID_PAYLOAD_LEN);
    entry->queued_us = now;
    return result;
}
