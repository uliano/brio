// mcu: stm32g0b1xx stm32g071xx stm32g031xx
// A clock round asked by hertz on a pack that holds two rates at that
// figure is REFUSED: the manager takes RateIndexRequested there, the rate
// named exactly (SysClock::index_of<Rate>()), so a crystal's rung cannot
// land on the internal oscillator's twin.
#include <stdint.h>

#include "stm32g0/clock.hpp"
#include "stm32g0/platform.hpp"
#include "kernel/post.hpp"
#include "util/power.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using A = brio::Clock<brio::ClockSource::internal, 16'000'000>;
using B = brio::Clock<brio::ClockSource::internal, 16'000'000, brio::PowerRegime::range2>;
using SysClock = brio::DynamicClock<brio::Rates<A, B>, User>;
using P = brio::Managed<brio::Stm32g0Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
void f() { (void)brio::post<Pm>(brio::RateRequested{16'000'000, brio::ReplyTo<brio::RateOutcome>{}}); }
