// A clock round asked by hertz on a pack that holds a rate on the crystal
// and its twin on the HSI compiles and names the crystal's (the crystal is
// the default, docs/design/clock.md "A rate named by its frequency"); the
// HSI twin is asked for by index - the manager takes both forms. Every
// part whose package brings out the crystal's pads.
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
using HsiPll48 = brio::Clock<brio::ClockSource::pll, 48'000'000>;
using HsiBare = brio::Clock<brio::ClockSource::internal, 8'000'000>;

// Compiled where the package brings out the crystal's pads (an HSE rate is
// refused by name elsewhere), with a crystal of the part's range: 8 MHz,
// or the CH32V203RB's one 32 MHz; the rates depend on the template's
// argument, so the branch a part discards is never instantiated.
template <bool pads>
bool twin_round() {
    if constexpr (pads) {
        constexpr uint32_t xtal = !pads ? 0u : brio::device::hse_min_hz <= 8'000'000UL ? 8'000'000UL : brio::device::hse_max_hz;
        using XtalPll48 = brio::Clock<brio::ClockSource::pll, 48'000'000, xtal>;
        using SysClock = brio::DynamicClock<brio::Rates<HsiPll48, XtalPll48, HsiBare>, User>;
        static_assert(SysClock::index_of(48'000'000) == SysClock::template index_of<XtalPll48>());
        static_assert(SysClock::index_of(8'000'000) == SysClock::template index_of<HsiBare>());
        static_assert(SysClock::rates_named_by_hz() && SysClock::rate_from_crystal(1));
        using P = brio::Managed<brio::Ch32vx03Platform<>, SysClock>;
        using Pm = brio::RateManager<P>;
        static_assert(Pm::rate_by_hz && Pm::rate_by_index);
        return brio::post<Pm>(brio::RateRequested{48'000'000, brio::ReplyTo<brio::RateOutcome>{}}) &&
               brio::post<Pm>(brio::RateIndexRequested{SysClock::template index_of<HsiPll48>(),
                                                       brio::ReplyTo<brio::RateOutcome>{}});
    } else {
        return false;
    }
}
bool f() { return twin_round<brio::device::has_hse_pins>(); }
