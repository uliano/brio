// mcu: stm32g0b1xx stm32g071xx stm32g031xx
// The keyed switch of a dynamic clock is the power manager's alone: a
// RateKey made by program code - here directly - is REFUSED (its default
// constructor is private, util/power.hpp's RateKeyIssuer its one friend).
#include <stdint.h>

#include "stm32g0/clock.hpp"
#include "util/power.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using SysClock = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::internal, 16'000'000>>, User>;
void f() { (void)SysClock::set(brio::RateKey{}, SysClock::rate_hz(0)); }
