// mcu: stm32h562xx@64 stm32h523xx
// A switch whose rate and whose way back both fail lands on the HSI, and
// the record must name the rate the silicon is left at: a Rates pack that
// does not name it is REFUSED wherever its switch - the power manager's
// round, here - is compiled.
// expect: whose way back both fail lands on
#include <stdint.h>

#include "stm32h5/clock.hpp"
#include "stm32h5/platform.hpp"
#include "kernel/tenuto.hpp"
#include "util/power.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using Top = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Low = brio::Clock<brio::ClockSource::pll_hse, 100'000'000, 8'000'000>;
using SysClock = brio::DynamicClock<brio::Rates<Top, Low>, User>;
using P = brio::Managed<brio::Stm32h5Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
using K = brio::Tenuto<P, Pm>;

void f() {
    K::init_all();
    (void)brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::ReplyTo<brio::RateOutcome>{}});
    (void)K::step();
}
