// mcu: ch32v006k8 ch32v003f4
// A dynamic clock has no public switch: program code that calls set()
// does not compile (the clock's one switch during run() is the power
// manager's round, util/power.hpp's RateRequested).
#include <stdint.h>

#include "ch32v00x/clock.hpp"
#include "kernel/fsm.hpp"
#include "kernel/event_queue.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using SysClock = brio::DynamicClock<brio::Clock<brio::ClockSource::internal, 24'000'000>, User>;
void f() { (void)SysClock::set(12'000'000); }
