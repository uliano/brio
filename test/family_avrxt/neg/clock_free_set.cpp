// mcu: avr128db48 avr128da48 avr64ea48
// A dynamic clock has no public switch: program code that calls set()
// does not compile (the clock's one switch during run() is the power
// manager's round, util/power.hpp's RateRequested).
#include <stdint.h>

#include "avrxt/clock.hpp"
#include "kernel/fsm.hpp"
#include "kernel/event_queue.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using SysClock = brio::DynamicClock<brio::Clock<brio::ClockSource::internal, brio::has_oschf_frqsel ? 24'000'000 : 20'000'000>, User>;
void f() { (void)SysClock::set(SysClock::rate_hz(1)); }
