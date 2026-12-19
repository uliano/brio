// mcu: ch32v203c8 ch32v303vc
// A switch between PLL rates can fail both ways - neither the PLL of the
// rate asked nor the PLL of the rate left locks - and what is left then is
// the HSI. The record must name the rate the silicon is left at: a
// Rates pack that names no rate on the HSI is REFUSED wherever its switch - the
// power manager's round, here - is compiled.
// expect: whose way back both fail lands on
#include <stdint.h>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
#include "kernel/tenuto.hpp"
#include "util/power.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using Top = brio::Clock<brio::ClockSource::pll, 144'000'000>;
using Low = brio::Clock<brio::ClockSource::pll, 48'000'000>;
using SysClock = brio::DynamicClock<brio::Rates<Top, Low>, User>;
using P = brio::Managed<brio::Ch32vx03Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
using K = brio::Tenuto<P, Pm>;

void f() {
    K::init_all();
    (void)brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::ReplyTo<brio::RateOutcome>{}});
    (void)K::step();
}
