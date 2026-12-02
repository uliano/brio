// RNG family smoke TU: stm32h5/rng.hpp over every header of the pack.
// Including the header compiles everywhere; USING the generator compiles
// only where the reserve says it is chapter 36's (the H523/533, H562/563,
// H573) - the use below sits in a template whose instantiation is
// discarded elsewhere, and neg/rng_chapter_not_read.cpp proves the refusal.
#include <stdint.h>

#include <span>

#include "stm32h5/clock.hpp"
#include "stm32h5/rng.hpp"

using namespace brio;

static_assert(rng_clock_ratio_ok(48'000'000u, 250'000'000u));
static_assert(!rng_clock_ratio_ok(32'768u, 250'000'000u));
// 36.5 at 250 MHz and 48 MHz: noise-limited, 256 RNG cycles = 1333 AHB cycles.
static_assert(rng_cycles_per_four(RngConfig::ais31, 250'000'000u, 48'000'000u) == 1333u);
static_assert(rng_cycles_per_four(RngConfig::fast, 250'000'000u, 48'000'000u) == 203u);
static_assert(rng_registers(RngConfig::ais31).cr == 0x00F00D00u);
static_assert(rng_registers(RngConfig::reset).htcr == 0x000072ACu);

template <uint8_t chapter>
void exercise_rng(std::span<uint32_t> out) {
    if constexpr (chapter == 36u) {
        using R = RngOn<chapter>;
        using C = Clock<ClockSource::hsi, 32'000'000>;
        (void)R::init(C{});
        using Pll = Clock<ClockSource::pll_hse, (chapter == 36u ? 250'000'000u : 0u), 8'000'000, HseMode::crystal,
                          PllOutputs{.pll1_q = 25'000'000}>;
        (void)R::template init<RngClock::pll1_q>(Pll{});
        (void)R::configure(RngConfig::fast, true, false, 1);
        (void)R::kernel_clock(RngClock::lsi);
        (void)R::kernel_clock();
        volatile size_t n = R::fill(out) + R::fill_blocking(out);
        (void)n;
        if (const auto v = R::read()) {
            out[0] = *v;
        }
        (void)R::last_error();
        (void)R::recover();
        const RngEvent e = R::isr();
        (void)e;
        R::clear_seed_error();
        R::clear_clock_error();
        (void)(R::ready() || R::seed_error() || R::clock_error() || R::seed_error_flag() ||
               R::clock_error_flag() || R::enabled() || R::locked() || R::bus_clock());
        R::interrupt(false);
        R::enable(true);
        R::lock();
        (void)R::status();
        (void)R::configuration();
        R::release();
    }
}

template void exercise_rng<rng_chapter>(std::span<uint32_t>);
