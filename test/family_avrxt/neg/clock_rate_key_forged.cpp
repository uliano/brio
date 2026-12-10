// mcu: avr128db48 avr128da48 avr64ea48
// The keyed switch of a dynamic clock is the power manager's alone: a
// RateKey made by program code - here directly - is REFUSED (its default
// constructor is private, util/power.hpp's RateKeyIssuer its one friend).
#include <stdint.h>

#include "avrxt/clock.hpp"
#include "util/power.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using SysClock = brio::DynamicClock<brio::Clock<brio::ClockSource::internal, brio::has_oschf_frqsel ? 24'000'000 : 20'000'000>, User>;
void f() { (void)SysClock::set(brio::RateKey{}, SysClock::rate_hz(0)); }
