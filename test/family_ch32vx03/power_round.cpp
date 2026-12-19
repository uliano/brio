// The commitment on this family (util/power.hpp's Managed): a program
// whose managed platform names its dynamic clock lists the power manager that
// runs the clock round, the one switch during run(), and its bus objects
// vote under the commitment (util/bus_master.hpp's hold) - both rounds and
// the hold instantiated for every part.
#include <stdint.h>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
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
using SysClock = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::internal, 8'000'000>>, User>;
using P = brio::Managed<brio::Ch32vx03Platform<>, SysClock>;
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

/// A pack of rates on the HSI alone waits for nothing that can fail, so its
/// switches compile with no landing rate named: two divided rates, the bare
/// 8 MHz in neither.
using HsiPack = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::internal, 4'000'000>,
                                               brio::Clock<brio::ClockSource::internal, 2'000'000>>, User>;
using HsiP = brio::Managed<brio::Ch32vx03Platform<>, HsiPack>;
using HsiPm = brio::RateManager<HsiP>;
using HsiK = brio::Tenuto<HsiP, HsiPm>;
void power_round_hsi_pack() {
    HsiK::init_all();
    (void)HsiK::step();
    (void)brio::post<HsiPm>(brio::RateRequested{HsiPack::rate_hz(1), brio::ReplyTo<brio::RateOutcome>{}});
}

/// One rate on the PLL and one on the HSI divided: a failed switch lands on
/// that one, so the pack compiles with the bare 8 MHz unnamed.
using DividedPack = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::pll, 144'000'000>,
                                                   brio::Clock<brio::ClockSource::internal, 4'000'000>>, User>;
using DividedP = brio::Managed<brio::Ch32vx03Platform<>, DividedPack>;
using DividedPm = brio::RateManager<DividedP>;
using DividedK = brio::Tenuto<DividedP, DividedPm>;
void power_round_divided_landing() {
    DividedK::init_all();
    (void)DividedK::step();
    (void)brio::post<DividedPm>(brio::RateRequested{DividedPack::rate_hz(1), brio::ReplyTo<brio::RateOutcome>{}});
}
