// mcu: ch32v203c8 ch32v303vc
// expect: RateRequested{hz, reply} names no single rate of this clock
// A clock round asked by hertz on a pack that holds two rates at that
// figure fed alike - here two on the HSI, bare and through the PLL - is
// REFUSED, with util/power.hpp's message: no frequency chooses between
// them, so the manager takes RateIndexRequested alone, the rate named
// exactly (SysClock::index_of<Rate>()). A crystal's rate beside its HSI
// twin resolves by itself (family_ch32vx03/clock_round_hz_crystal_twin.cpp).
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
using A = brio::Clock<brio::ClockSource::internal, 8'000'000>;
using B = brio::Clock<brio::ClockSource::pll, 8'000'000>;
using SysClock = brio::DynamicClock<brio::Rates<A, B>, User>;
using P = brio::Managed<brio::Ch32vx03Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
void f() { (void)brio::post<Pm>(brio::RateRequested{8'000'000, brio::ReplyTo<brio::RateOutcome>{}}); }
