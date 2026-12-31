// Random number generator family smoke TU: the STM32G0's table for version 1
// of ST's design (stm32g0/rng.hpp), on the four parts with cryptography, and
// every verb of the driver instantiated over it. On the other headers the
// name does not exist, and the TU compiles with the header included.
#include "stm32g0/rng.hpp"

using namespace brio;

static_assert(rng_clock_ratio_ok(32'000'000u, 64'000'000u), "SYSCLK over two at the family's top rate");
static_assert(rng_clock_ratio_ok(2'000'000u, 64'000'000u), "exactly HCLK/32 is admitted");
static_assert(!rng_clock_ratio_ok(1'999'999u, 64'000'000u), "just under it is not");

#if defined(RNG_BASE)

static_assert(Rng::Chip::conditions);
static_assert(Rng::irq() == AES_RNG_IRQn);

using SysClock = Clock<ClockSource::internal, 16'000'000>;

void rng_verbs() {
    (void)Rng::init(SysClock{});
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

#endif
