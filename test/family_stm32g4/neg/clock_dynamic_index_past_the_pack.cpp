// ... and a position past the pack's end is not a rate either: the rate
// table read past its end is no constant.
// mcu: stm32g474xx stm32g431xx
// expect: outside the bounds of array
#include "stm32g4/clock.hpp"
struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using Boot = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
using Sys = brio::DynamicClock<brio::Rates<Boot>, User>;
static_assert(Sys::rate_hz(3) != 0u);
