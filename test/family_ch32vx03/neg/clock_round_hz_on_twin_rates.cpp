// mcu: ch32v203c8 ch32v303vc
// A clock round asked by hertz on a pack that holds two rates at that
// figure is REFUSED: the manager takes RateIndexRequested there, the rate
// named exactly (SysClock::index_of<Rate>()), so a crystal's rung cannot
// land on the internal oscillator's twin.
#include <stdint.h>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
#include "kernel/post.hpp"
#include "util/power.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using A = brio::Clock<brio::ClockSource::pll, 48'000'000>;
using B = brio::Clock<brio::ClockSource::pll, 48'000'000, 8'000'000>;
using SysClock = brio::DynamicClock<brio::Rates<A, B>, User>;
using P = brio::Managed<brio::Ch32vx03Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
void f() { (void)brio::post<Pm>(brio::RateRequested{48'000'000, brio::ReplyTo<brio::RateOutcome>{}}); }
