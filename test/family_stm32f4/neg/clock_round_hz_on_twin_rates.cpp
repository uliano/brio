// mcu: stm32f411xe stm32f429xx stm32f446xx
// expect: RateRequested{hz, reply} names no single rate of this clock
// A clock round asked by hertz on a pack that holds two rates at that
// figure fed alike - here two on the HSI, bare and through the PLL - is
// REFUSED, with util/power.hpp's message: no frequency chooses between
// them, so the manager takes RateIndexRequested alone, the rate named
// exactly (SysClock::index_of<Rate>()). A crystal's rate beside its HSI
// twin resolves by itself (family_stm32f4/clock_round_hz_crystal_twin.cpp).
#include <stdint.h>

#include "stm32f4/clock.hpp"
#include "stm32f4/platform.hpp"
#include "kernel/post.hpp"
#include "util/power.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using A = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
using B = brio::Clock<brio::ClockSource::pll_hsi, 16'000'000>;
using SysClock = brio::DynamicClock<brio::Rates<A, B>, User>;
using P = brio::Managed<brio::Stm32f4Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
void f() { (void)brio::post<Pm>(brio::RateRequested{16'000'000, brio::ReplyTo<brio::RateOutcome>{}}); }
