// A rate named by its type must be one of the pack's.
// mcu: stm32g474xx stm32g431xx
// expect: this rate is not in the Rates pack
#include "stm32g4/clock.hpp"
struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using Boot = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
using Sys = brio::DynamicClock<brio::Rates<Boot>, User>;
uint8_t f() { return Sys::index_of<brio::Clock<brio::ClockSource::hsi, 16'000'000, brio::PowerRegime::range2>>(); }
