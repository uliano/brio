// The commitment on this family (util/power.hpp's Managed): a program
// whose managed platform names its dynamic clock lists the power manager that
// runs the clock round, the one switch during run(), and its bus objects
// vote under the commitment (util/bus_master.hpp's hold) - both rounds and
// the hold instantiated for every part, over the HSI16's rate every header
// has.
#include <stdint.h>

#include "stm32g4/clock.hpp"
#include "stm32g4/platform.hpp"
#include "kernel/tenuto.hpp"
#include "util/bus_master.hpp"
#include "util/power.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
struct Engine {
    struct Request {
        uint8_t id;
        brio::ReplyTo<brio::BusDone> reply;
    };
    static bool start(const Request&) { return false; }
    static uint8_t status() { return brio::bus_ok; }
};
using SysClock = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::hsi, 16'000'000>>, User>;
using P = brio::Managed<brio::Stm32g4Platform<>, SysClock>;
using Bus = brio::BusMaster<Engine, P>;
using Pm = brio::RateManager<P, Bus>;
using K = brio::Tenuto<P, Bus, Pm>;
static_assert(brio::votes_commit<P>() && Pm::rate_manager);

void power_round_kernel() {
    K::init_all();
    (void)K::step();
    (void)brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(0), brio::ReplyTo<brio::RateOutcome>{}});
    (void)brio::post<Pm>(brio::SleepRequested{brio::SleepDepth::deep, brio::ReplyTo<brio::SleepVote>{}});
}
