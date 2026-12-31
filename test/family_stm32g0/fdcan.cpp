// FDCAN family smoke TU: the STM32G0's table for version 1 of ST's FDCAN,
// checked, and the driver's every verb (test/st/fdcan_v1_verbs.hpp)
// instantiated over it, on every header the pack ships. No main(), no
// hardware.
//
// The FDCAN is a chapter a part of this family can be MISSING ENTIRELY:
// RM0444's table 1 gives the two modules to the G0B1/G0C1 class alone, and
// the smaller headers declare no base, no struct and no interrupt
// enumerator. There Fdcan<n> refuses to compile (the negatives prove it),
// while every line of the protocol's arithmetic still has to compile,
// because a bit timing and a DLC are properties of CAN and not of a
// peripheral: the included header asserts them on every part.

#include <stdint.h>

#include "stm32g0/fdcan.hpp"

#include "../st/fdcan_v1_verbs.hpp"

using namespace brio;

// ---- presence, as the header states it -------------------------------------
#if defined(FDCAN1_BASE)
static_assert(fdcan_present(1) && fdcan_present(2),
              "table 1: the G0B1/G0C1 class carries both modules");
static_assert(fdcan_instances() == 2);
static_assert(fdcan_base(1) == 0x40006400u && fdcan_base(2) == 0x40006800u,
              "the memory map's own addresses");
static_assert(fdcan_config_base() == 0x40006500u,
              "the subsystem's CKDIV sits BETWEEN the two modules");
static_assert(fdcan_ram_base(1) == 0x4000B400u,
              "SRAMCAN, the message RAM");
static_assert(fdcan_ram_base(2) == fdcan_ram_base(1) + 0x350u,
              "36.3.6: FDCAN2 starts where FDCAN1 ends + 4");
static_assert(fdcan_clock_mask() == RCC_APBENR1_FDCANEN &&
                  fdcan_reset_mask() == RCC_APBRSTR1_FDCANRST,
              "ONE enable and ONE reset for the whole subsystem");
static_assert(fdcan_clock_select_pos() == RCC_CCIPR2_FDCANSEL_Pos,
              "5.4.22: the kernel clock is chosen in CCIPR2 and not in CCIPR");
static_assert(fdcan_irq(0) == TIM16_FDCAN_IT0_IRQn &&
                  fdcan_irq(1) == TIM17_FDCAN_IT1_IRQn,
              "table 61: one line for TIM16 and BOTH instances' intr0, one for "
              "TIM17 and both intr1");
static_assert(fdcan_irq(0) == tim_irq(16) && fdcan_irq(1) == tim_irq(17),
              "and that sharing is the timers' own vectors, said twice");
#else
static_assert(!fdcan_present(1) && !fdcan_present(2),
              "no smaller STM32G0 has an FDCAN at all");
static_assert(fdcan_instances() == 0);
static_assert(fdcan_base(1) == 0 && fdcan_ram_base(1) == 0 &&
                  fdcan_config_base() == 0);
static_assert(fdcan_clock_mask() == 0 && fdcan_reset_mask() == 0);
static_assert(fdcan_clock_select_pos() == 0xFF,
              "and no CCIPR2 to select a kernel clock in");
#endif
static_assert(!fdcan_present(0) && !fdcan_present(3),
              "there is no FDCAN3 anywhere in this family");

#if defined(FDCAN1_BASE)

static_assert(Fdcan<1>::irq0() == fdcan_irq(0) && Fdcan<2>::irq0() == fdcan_irq(0) &&
              Fdcan<1>::irq1() == fdcan_irq(1) && Fdcan<2>::irq1() == fdcan_irq(1));

// ---- the pads, one of each signal on each instance -------------------------
// Every FDCAN pad of this part is AF3 (DS13560 tables 14, 15, 17, 18).
using Rx1 = FdcanPad<PinSel{'B', 8, PinFunction::af3}>;    // FDCAN1_RX
using Tx1 = FdcanPad<PinSel{'B', 9, PinFunction::af3}>;    // FDCAN1_TX
// THE PACKAGED VARIANTS: the family sweep builds this TU for the packages
// the bench carries too, and a `Pin` on a pad the build's package does
// not bond is refused (stm32g0/device_tables.hpp, pad_bonded()). A pad
// below that a package does not bond is replaced there by another of the
// same signal's AF3 pads that it does bond: PD1 for FDCAN1_TX's PC5 and
// PB0 for FDCAN2_RX's PC2 (DS13560 tables 15 and 18).
constexpr PinSel bonded_or(PinSel s, PinSel other) {
    return pad_bonded(s.port, s.pin) ? s : other;
}
using Rx1b = FdcanPad<PinSel{'A', 11, PinFunction::af3}>;
using Tx1b = FdcanPad<bonded_or({'C', 5, PinFunction::af3}, {'D', 1, PinFunction::af3})>;
using Rx2 = FdcanPad<PinSel{'B', 5, PinFunction::af3}>;    // FDCAN2_RX
using Tx2 = FdcanPad<PinSel{'B', 6, PinFunction::af3}>;    // FDCAN2_TX
using Rx2b = FdcanPad<bonded_or({'C', 2, PinFunction::af3}, {'B', 0, PinFunction::af3})>;
using Tx2b = FdcanPad<PinSel{'B', 13, PinFunction::af3}>;

void exercise_all() {
    fdcan_v1_test::resource_verbs<Fdcan<1>>(FdcanClock::pclk);
    fdcan_v1_test::resource_verbs<Fdcan<2>>(FdcanClock::pclk);
    fdcan_v1_test::pad_verbs<Rx1, Tx1>(PinPull::down, PinSpeed::low);
    fdcan_v1_test::pad_verbs<Rx1b, Tx1b>(PinPull::up, PinSpeed::high);
    fdcan_v1_test::pad_verbs<Rx2, Tx2>(PinPull::down, PinSpeed::low);
    fdcan_v1_test::pad_verbs<Rx2b, Tx2b>(PinPull::up, PinSpeed::high);
}

#endif // FDCAN1_BASE
