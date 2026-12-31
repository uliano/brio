// FDCAN family smoke TU: the STM32G4's table for version 1 of ST's FDCAN,
// checked, and the driver's every verb (test/st/fdcan_v1_verbs.hpp)
// instantiated over it, on every header the pack ships: FDCAN1 is on all of
// them, FDCAN2 and FDCAN3 where the header declares them. The pads are
// DS12288 table 13's.
#include "stm32g4/fdcan.hpp"

#include "../st/fdcan_v1_verbs.hpp"

using namespace brio;

// ---- the table ----------------------------------------------------------------

static_assert(fdcan_present(1) && !fdcan_present(0) && !fdcan_present(4));
static_assert(fdcan_base(1) == 0x40006400u && FDCAN_CONFIG_BASE == fdcan_base(1) + FdcanV1Regs::Ckdiv::reg.offset);
static_assert(fdcan_ram_base(1) == 0x4000A400u && fdcan_ram_base(1) == SRAMCAN_BASE);
static_assert(fdcan_gate_mask == 1u << 25 && fdcan_clock_select_pos == 24);
static_assert(Fdcan<1>::irq0() == 21 && Fdcan<1>::irq1() == 22);
#if defined(FDCAN2_BASE)
static_assert(fdcan_base(2) == 0x40006800u && fdcan_ram_base(2) == 0x4000A750u);
static_assert(Fdcan<2>::irq0() == 86 && Fdcan<2>::irq1() == 87);
#else
static_assert(!fdcan_present(2));
#endif
#if defined(FDCAN3_BASE)
static_assert(fdcan_base(3) == 0x40006C00u && fdcan_ram_base(3) == 0x4000AAA0u);
static_assert(Fdcan<3>::irq0() == 88 && Fdcan<3>::irq1() == 89);
#else
static_assert(!fdcan_present(3));
#endif

// ---- the verbs ------------------------------------------------------------------

using Rx1 = FdcanPad<PinSel{'A', 11, PinFunction::af9}>;    // FDCAN1_RX
using Tx1 = FdcanPad<PinSel{'A', 12, PinFunction::af9}>;    // FDCAN1_TX

void exercise_all() {
    fdcan_v1_test::resource_verbs<Fdcan<1>>(FdcanClock::pclk);
    (void)Fdcan<1>::kernel_clock(FdcanClock::hse);
    (void)Fdcan<1>::kernel_clock(FdcanClock::pllq);
    fdcan_v1_test::pad_verbs<Rx1, Tx1>(PinPull::down, PinSpeed::low);
#if defined(FDCAN2_BASE)
    fdcan_v1_test::resource_verbs<Fdcan<2>>(FdcanClock::pclk);
    using Rx2 = FdcanPad<PinSel{'B', 12, PinFunction::af9}>;    // FDCAN2_RX
    using Tx2 = FdcanPad<PinSel{'B', 13, PinFunction::af9}>;    // FDCAN2_TX
    fdcan_v1_test::pad_verbs<Rx2, Tx2>(PinPull::down, PinSpeed::low);
#endif
#if defined(FDCAN3_BASE)
    fdcan_v1_test::resource_verbs<Fdcan<3>>(FdcanClock::pclk);
    using Rx3 = FdcanPad<PinSel{'B', 3, PinFunction::af11}>;    // FDCAN3_RX
    using Tx3 = FdcanPad<PinSel{'B', 4, PinFunction::af11}>;    // FDCAN3_TX
    fdcan_v1_test::pad_verbs<Rx3, Tx3>(PinPull::down, PinSpeed::low);
#endif
}
