// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2024, Input Labs Oy.

// Rules to decide when a radio channel is bad and which one to use next.
// The controller detects slow channels (reports pile up and are merged), the
// dongle detects lossy channels (packets are missing).

#pragma once
#include <stdbool.h>
#include <stdint.h>

#define RF_CHANNEL_COUNT 3

// Channel is slow if this share of reports is merged, in consecutive windows.
#define RF_SLOW_PCT 20
#define RF_SLOW_MIN_REPORTS 100
#define RF_SLOW_WINDOWS 2

// Channel is lossy if this many packets are missing in one window.
#define RF_LOSS_PCT 10
#define RF_LOSS_MIN_LOST 10
#define RF_LOSS_MIN_PKTS 50

// Avoid coming back to a bad channel during this time.
#define RF_BAD_MEMORY_US 300000000LL
#define RF_SWITCH_COOLDOWN_US 15000000LL
// If all the channels were bad recently there is not much to gain, go slower.
#define RF_SWITCH_COOLDOWN_LONG_US 60000000LL

// Controller: Evaluate a window. Returns merged percentage if the channel should
// be changed, otherwise 0.
static inline uint8_t rf_slow_evaluate(uint8_t *windows, uint32_t reports, uint32_t merged) {
    bool slow = reports >= RF_SLOW_MIN_REPORTS && merged * 100 >= reports * RF_SLOW_PCT;
    if (!slow) {
        *windows = 0;
        return 0;
    }
    if (*windows < RF_SLOW_WINDOWS) (*windows)++;
    return *windows >= RF_SLOW_WINDOWS ? (uint8_t)(merged * 100 / reports) : 0;
}

// Dongle: Evaluate a window.
static inline bool rf_is_lossy(uint32_t ok, uint32_t lost) {
    uint32_t total = ok + lost;
    return (
        lost >= RF_LOSS_MIN_LOST &&
        total >= RF_LOSS_MIN_PKTS &&
        lost * 100 >= total * RF_LOSS_PCT
    );
}

static inline bool rf_was_bad(int64_t bad_us, int64_t now) {
    return bad_us != 0 && (now - bad_us) < RF_BAD_MEMORY_US;
}

// Dongle: Quietest channel that was not bad recently, otherwise the one that was
// bad the longest ago. Channels in "order" are sorted from quietest to busiest,
// "bad_us" has the time each of them was last left because it was bad.
static inline uint8_t rf_pick_next(
    const uint8_t order[RF_CHANNEL_COUNT],
    const int64_t bad_us[RF_CHANNEL_COUNT],
    uint8_t current,
    int64_t now,
    bool *all_bad
) {
    int best = -1;
    *all_bad = true;
    for (int i = 0; i < RF_CHANNEL_COUNT; i++) {
        if (order[i] == current) continue;
        if (!rf_was_bad(bad_us[i], now)) {
            *all_bad = false;
            return order[i];
        }
        if (best < 0 || bad_us[i] < bad_us[best]) best = i;
    }
    return order[best];
}
