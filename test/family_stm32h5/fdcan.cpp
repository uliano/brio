// FDCAN family smoke TU: the STM32H5's table for version 1 of ST's FDCAN,
// checked, and the driver's every verb (test/st/fdcan_v1_verbs.hpp)
// instantiated over it, on every header the pack ships: FDCAN1 on every
// part of RM0481, FDCAN2 where the header declares it, neither on a part
// whose manual was not read. The pads are DS14540 table 15's.
#include "stm32h5/fdcan.hpp"

#include "../st/fdcan_v1_verbs.hpp"

using namespace brio;

// ---- the table ----------------------------------------------------------------

static_assert(fdcan_known == rm0481_class && fdcan_present(1) == rm0481_class);
static_assert(!fdcan_present(0) && !fdcan_present(3));
#if defined(STM32H562xx)
static_assert(!fdcan_present(2));
#elif defined(FDCAN2_BASE)
static_assert(fdcan_present(2) == rm0481_class);
#endif

#if defined(STM32H562xx) || defined(STM32H563xx) || defined(STM32H573xx) || defined(STM32H523xx) || \
    defined(STM32H533xx) || defined(STM32H543xx) || defined(STM32H553xx)

using Plain = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>;
using WithQ = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000, HseMode::crystal, PllOutputs{.pll2_q = 80'000'000}>;
static_assert(fdcan_kernel_hz<Plain>(FdcanClock::hse) == 8'000'000 &&
              fdcan_kernel_hz<Plain>(FdcanClock::pll1_q) == 0 && fdcan_kernel_hz<Plain>(FdcanClock::pll2_q) == 0);
static_assert(fdcan_kernel_hz<WithQ>(FdcanClock::pll2_q) == 80'000'000);
// The quanta no faster than PCLK1 (60.3.3): 80 MHz beside a core of 48 needs CKDIV.
using SlowCore = Clock<ClockSource::pll_hse, 48'000'000, 8'000'000, HseMode::crystal, PllOutputs{.pll2_q = 80'000'000}>;
static_assert(fdcan_kernel_hz<SlowCore>(FdcanClock::pll2_q) == 0 &&
              fdcan_kernel_hz<SlowCore>(FdcanClock::pll2_q, FdcanClockDivider::div2) == 80'000'000 &&
              fdcan_kernel_hz<SlowCore>(FdcanClock::hse) == 8'000'000);
using TwoRates = DynamicClock<Rates<WithQ, SlowCore>>;
static_assert(fdcan_kernel_hz<TwoRates>(FdcanClock::pll2_q) == 0 &&
              fdcan_kernel_hz<TwoRates>(FdcanClock::pll2_q, FdcanClockDivider::div2) == 80'000'000);

static_assert(fdcan_base(1) == 0x4000A400u && FDCAN_CONFIG_BASE == fdcan_base(1) + FdcanV1Regs::Ckdiv::reg.offset);
static_assert(fdcan_ram_base(1) == 0x4000AC00u);
static_assert(fdcan_gate_mask == 1u << 9 && fdcan_clock_select_reg == 5 && fdcan_clock_select_pos == 8);
static_assert(Fdcan<1>::irq0() == 39 && Fdcan<1>::irq1() == 40);
#if defined(FDCAN2_BASE)
static_assert(fdcan_base(2) == 0x4000A800u && fdcan_ram_base(2) == 0x4000AF50u);
static_assert(Fdcan<2>::irq0() == 109 && Fdcan<2>::irq1() == 110);
#endif

// ---- the verbs ------------------------------------------------------------------

using Rx1 = FdcanPad<PinSel{'B', 8, PinFunction::af9}>;    // FDCAN1_RX
using Tx1 = FdcanPad<PinSel{'B', 7, PinFunction::af9}>;    // FDCAN1_TX

void exercise_all() {
    fdcan_v1_test::resource_verbs<Fdcan<1>>(FdcanClock::hse);
    (void)Fdcan<1>::kernel_clock(FdcanClock::pll1_q);
    (void)Fdcan<1>::kernel_clock(FdcanClock::pll2_q);
    fdcan_v1_test::pad_verbs<Rx1, Tx1>(PinPull::down, PinSpeed::low);
#if defined(FDCAN2_BASE)
    fdcan_v1_test::resource_verbs<Fdcan<2>>(FdcanClock::hse);
    using Rx2 = FdcanPad<PinSel{'B', 5, PinFunction::af9}>;    // FDCAN2_RX
    using Tx2 = FdcanPad<PinSel{'B', 6, PinFunction::af9}>;    // FDCAN2_TX
    fdcan_v1_test::pad_verbs<Rx2, Tx2>(PinPull::down, PinSpeed::low);
#endif
}

#endif
