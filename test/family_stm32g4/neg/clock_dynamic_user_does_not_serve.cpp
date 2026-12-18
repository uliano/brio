// Every listed user serves every rate of the pack: a user whose serves()
// refuses one of them - here a driver that cannot run above 100 MHz, in a
// pack that holds 170 - is REFUSED where the pack is written, not at the
// switch.
// mcu: stm32g474xx
// expect: cannot serve one of the pack's rates
#include <stdint.h>

#include "stm32g4/clock.hpp"

struct Slow {
    static constexpr bool serves(uint32_t hz) { return hz <= 100'000'000u; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using Top = brio::Clock<brio::ClockSource::pll_hse, 170'000'000, brio::PowerRegime::range1_boost, 8'000'000>;
using Hsi = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
using Sys = brio::DynamicClock<brio::Rates<Top, Hsi>, Slow>;
bool f() { return Sys::init(); }
