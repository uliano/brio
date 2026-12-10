// mcu: stm32g0b1xx stm32g071xx stm32g031xx
// expect: RateRequested{hz, reply} names no single rate of this clock
// A clock round asked by hertz on a pack that holds two rates at that
// figure fed alike - here two on HSI16, in Range 1 and in Range 2 - is
// REFUSED, with util/power.hpp's message: no frequency chooses between
// them, so the manager takes RateIndexRequested alone, the rate named
// exactly (SysClock::index_of<Rate>()).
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
