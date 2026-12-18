// A DynamicClock switches only between the rates its pack names.
// mcu: stm32g474xx stm32g431xx
// expect: this frequency names no rate of the Rates pack
#include "stm32g4/clock.hpp"
struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using Boot = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
using Sys = brio::DynamicClock<brio::Rates<Boot>, User>;
void f() { (void)Sys::init<48'000'000>(); }
