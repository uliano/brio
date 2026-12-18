// mcu: stm32g474xx stm32g431xx
// expect: is private within this context
// A dynamic clock has no public switch: program code that calls set()
// does not compile (the clock's one switch during run() is the power
// manager's round, util/power.hpp's RateRequested).
#include <stdint.h>

#include "stm32g4/clock.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using SysClock = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::hsi, 16'000'000>>, User>;
void f() { (void)SysClock::set(16'000'000); }
