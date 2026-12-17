// mcu: stm32h562xx@64 stm32h523xx
// expect: RateRequested{hz, reply} names no single rate of this clock
// A clock round asked by hertz on a pack that holds two rates at that
// figure fed alike - here two on the HSI, bare and through PLL1 - is
// REFUSED, with util/power.hpp's message: no frequency chooses between
// them, so the manager takes RateIndexRequested alone, the rate named
// exactly (SysClock::index_of<Rate>()).
#include <stdint.h>

#include "stm32h5/clock.hpp"
#include "stm32h5/platform.hpp"
#include "kernel/post.hpp"
#include "util/power.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using A = brio::Clock<brio::ClockSource::hsi, 32'000'000>;
using B = brio::Clock<brio::ClockSource::pll_hsi, 32'000'000>;
using SysClock = brio::DynamicClock<brio::Rates<A, B>, User>;
using P = brio::Managed<brio::Stm32h5Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
void f() { (void)brio::post<Pm>(brio::RateRequested{32'000'000, brio::ReplyTo<brio::RateOutcome>{}}); }
