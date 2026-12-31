// Random number generator family smoke TU: the STM32G4's table for version 1
// of ST's design (stm32g4/rng.hpp) on every header the pack ships, and every
// verb of the driver instantiated over it, under a static clock and under a
// dynamic one.
#include "stm32g4/rng.hpp"

using namespace brio;

static_assert(rng_clock_ratio_ok(hsi48_hz, 170'000'000u), "the HSI48 at the family's top rate");
static_assert(rng_clock_ratio_ok(5'312'500u, 170'000'000u), "exactly HCLK/32 is admitted");
static_assert(!rng_clock_ratio_ok(5'312'499u, 170'000'000u), "just under it is not");
static_assert(Rng::Chip::conditions);
static_assert(Rng::irq() == RNG_IRQn);

using SysClock = Clock<ClockSource::hsi, 16'000'000>;
using Dyn = DynamicClock<Rates<SysClock>>;

void rng_verbs() {
    (void)Rng::init(SysClock{});
    (void)Rng::init(Dyn{});
    Rng::clock(true);
    (void)Rng::clock();
    (void)Rng::regs().CR;
    Rng::enable(true);
    (void)Rng::enabled();
    Rng::interrupt(true);
    (void)Rng::interrupt();
    (void)Rng::ready();
    (void)Rng::seed_error();
    (void)Rng::clock_error();
    (void)Rng::seed_error_flag();
    (void)Rng::clock_error_flag();
    Rng::clear_seed_error();
    Rng::clear_clock_error();
    (void)Rng::value();
    (void)Rng::read();
    (void)Rng::last_error();
    (void)Rng::read_blocking(4u);
    (void)Rng::discard_first(4u);
    (void)Rng::recover();
    const auto e = Rng::isr();
    (void)e.ready;
    (void)e.seed_error;
    (void)e.clock_error;
    Rng::reset_block();
    Rng::release();
}
