// A clock round asked by hertz on a pack that holds a rate on the HSE and
// its twin on the HSI compiles and names the HSE's (the crystal is the
// default, docs/design/clock.md "A rate named by its frequency"); the HSI
// twin is asked for by index - the manager takes both forms. Every part.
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
// At 16 MHz and below every part runs without its ladder (stm32f4/clock.hpp's
// needs_ladder), so the pack compiles on every header.
using Hsi16 = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
using HsePll16 = brio::Clock<brio::ClockSource::pll_hse, 16'000'000, 8'000'000>;
using Hse8 = brio::Clock<brio::ClockSource::hse, 8'000'000, 8'000'000>;
using SysClock = brio::DynamicClock<brio::Rates<Hsi16, HsePll16, Hse8>, User>;
static_assert(SysClock::index_of(16'000'000) == SysClock::index_of<HsePll16>());
static_assert(SysClock::index_of(8'000'000) == SysClock::index_of<Hse8>());
static_assert(SysClock::rates_named_by_hz() && SysClock::rate_from_crystal(1) && !SysClock::rate_from_crystal(0));
using P = brio::Managed<brio::Stm32f4Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
static_assert(Pm::rate_by_hz && Pm::rate_by_index);
void f() {
    (void)brio::post<Pm>(brio::RateRequested{16'000'000, brio::ReplyTo<brio::RateOutcome>{}});
    (void)brio::post<Pm>(brio::RateIndexRequested{SysClock::index_of<Hsi16>(), brio::ReplyTo<brio::RateOutcome>{}});
}
