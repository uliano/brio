// mcu: ch32v303rc ch32v303vc
// Random number generator family smoke TU: the family's table under ST's
// version 1 of the block, on the two parts that carry it (the CH32V303 data
// sheet's table 2-1-1: the RC and the VC), and every verb of `Rng`. The
// negative refuses the type everywhere else. Every clock is accepted: SYSCLK
// runs the block (rng.hpp).
#include "ch32vx03/clock.hpp"
#include "ch32vx03/rng.hpp"

using namespace brio;

using Fast = Clock<ClockSource::pll, 144'000'000>;
using Bare = Clock<ClockSource::internal, 8'000'000>;

static_assert(rng_base == 0x40023C00u);
static_assert(!Rng::Chip::conditions && !Rng::has_reset_line && Rng::first_words == 2);

// ---- the part fact and the vector -------------------------------------------
static_assert(device::has_rng);
static_assert(Rng::irq() == Irq::rng);
static_assert(static_cast<uint8_t>(Rng::irq()) == 63u);
static_assert(irq_exists(Rng::irq()));
static_assert(rcc_hb_rng == (1UL << 9));

// ---- every verb ------------------------------------------------------------
void rng_verbs() {
    // the gate and the control register
    Rng::clock(true);
    (void)Rng::clock();
    Rng::enable(true);
    (void)Rng::enabled();
    Rng::interrupt(true);
    (void)Rng::interrupt();
    (void)Rng::regs();

    // the statuses and the latched flags
    (void)Rng::ready();
    (void)Rng::seed_error();
    (void)Rng::clock_error();
    (void)Rng::seed_error_flag();
    (void)Rng::clock_error_flag();
    Rng::clear_seed_error();
    Rng::clear_clock_error();

    // the words
    (void)Rng::value();
    (void)Rng::read();
    (void)Rng::read_blocking();
    (void)Rng::read_blocking(16u);
    (void)Rng::last_error();

    // bring-up and recovery, which ask nothing of the clock tree
    (void)Rng::init(Fast{});
    (void)Rng::init(Bare{});
    (void)Rng::recover();
    (void)Rng::discard_first();
    (void)Rng::discard_first(8u);

    // the ISR body and the teardown
    const auto e = Rng::isr();
    (void)e.ready;
    (void)e.seed_error;
    (void)e.clock_error;
    Rng::release();
}

// The reasons a word is not handed out are four, and distinct.
static_assert(RngError::not_ready != RngError::seed_error);
static_assert(RngError::clock_error != RngError::repeated);
static_assert(RngError::repeated != RngError::not_ready);
