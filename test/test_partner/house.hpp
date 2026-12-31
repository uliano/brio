// What stands around the partner on a PC (partner/partner.hpp's House): a
// time that is the model's and more when a test says so, a supply, a link and
// a reset line that are variables.

#pragma once

#include <stdint.h>

#include "bench.hpp"

struct SimHouse {
    static inline uint64_t later = 0;         ///< microseconds past the model's own
    static inline uint32_t mv = 3'300;
    static inline bool link = true;
    static inline bool reset_low = false;
    static inline bool road = false;

    static void reset() {
        later = 0;
        mv = 3'300;
        link = true;
        reset_low = road = false;
    }
    static void pass(uint64_t us) { later += us; }

    static uint64_t now_us() { return later + brio::SimPio::edges() / (Board::sys_hz / 1'000'000u); }
    static uint32_t supply_mv() { return mv; }
    static bool linked() { return link; }
    static void hold_reset(bool on) { reset_low = on; }
    static void board_road(bool on) { road = on; }
    static uint8_t revision() { return 8; }
};
