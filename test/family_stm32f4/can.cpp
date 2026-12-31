// The STM32F4's table for ST's bxCAN (RM0090 ch. 32, RM0390 ch. 30),
// checked, and the driver's every verb (test/st/bxcan_verbs.hpp)
// instantiated over it, on every header the pack ships. Three things differ
// across the family and all three are asked of the header here: WHICH
// instances exist (a pair, a trio, or none), WHOSE filter banks each one
// filters through, and how many there are - the last being the one fact the
// table declines to state for CAN3. The vocabulary's arithmetic is checked
// on every part, those without a CAN included.
#include "stm32f4/can.hpp"

#include "../st/bxcan_verbs.hpp"

using namespace brio;

// ---- what the device header says exists ---------------------------------------------

// CAN1 and CAN2 come as a PAIR: no header of this pack declares one
// without the other, which is what makes `can_dual()` a question about the
// part and not about the instance.
static_assert(can_present(1) == can_present(2), "CAN1 and CAN2 come together");
static_assert(can_dual() == can_present(2));
static_assert(!can_present(0) && !can_present(4));
static_assert(can_present(3) ? can_present(1) : true, "CAN3 never comes alone");

// The filter master: CAN1's block serves the pair, CAN3 has its own.
static_assert(can_filter_master(1) == (can_present(1) ? 1u : 0u));
static_assert(can_filter_master(2) == (can_present(2) ? 1u : 0u));
static_assert(can_filter_master(3) == (can_present(3) ? 3u : 0u));

// The bank count: twenty-eight for the pair, and REFUSED for CAN3, whose
// manual this project has not read.
static_assert(can_filter_banks(1) == (can_present(1) ? 28u : 0u));
static_assert(can_filter_banks(2) == (can_present(2) ? 28u : 0u));
static_assert(can_filter_banks(3) == 0u, "RM0430 is not on the desk");

// The gates and the vectors come and go with the instance, and the four
// vectors of an instance are four distinct lines.
static_assert(can_present(1) == (can_clock_mask(1) != 0u));
static_assert(can_present(2) == (can_clock_mask(2) != 0u));
static_assert(can_present(3) == (can_clock_mask(3) != 0u));
static_assert(can_present(1) == (can_reset_mask(1) != 0u));

#if defined(CAN1_BASE)
static_assert(can_tx_irq(1) != can_rx_irq(1, 0) && can_rx_irq(1, 0) != can_rx_irq(1, 1) &&
              can_rx_irq(1, 1) != can_sce_irq(1));
#endif
static_assert(can_tx_irq(4) == NonMaskableInt_IRQn, "no such instance, no vector");

// The erratum is a fact of the part class: every class with the peripheral
// but the F412's, whose sheet was not read.
#if defined(STM32F412Cx) || defined(STM32F412Rx) || defined(STM32F412Vx) || defined(STM32F412Zx)
static_assert(!can_ttcm_erratum());
#else
static_assert(can_ttcm_erratum() == can_present(1));
#endif

// ---- the instances -----------------------------------------------------------------

#if defined(CAN1_BASE)

using Bus = Can<1>;
static_assert(Bus::instance == 1 && Bus::filter_master == 1 && Bus::filter_banks == 28);
static_assert(Bus::time_triggered_supported() == !can_ttcm_erratum());
static_assert(sizeof(CAN_TypeDef) == BxcanRegs::block.size, "the header's struct spans what the description does");

constexpr CanPins bus_pads{.rx = {'A', 11, PinFunction::af9}, .tx = {'A', 12, PinFunction::af9}};
static_assert(can_pins_valid(bus_pads));
static_assert(!can_pins_valid(CanPins{.rx = {'A', 11, PinFunction::af9}, .tx = {'A', 11, PinFunction::af9}}),
              "one pad cannot be both");

void can1_verbs() {
    bxcan_test::every_verb<Bus, bus_pads>();
}

#endif

#if defined(CAN2_BASE)

// The second of the pair: its filter registers are CAN1's, its banks start
// at CAN2SB, and its four vectors are its own.
using Second = Can<2>;
static_assert(Second::filter_master == 1, "CAN1 holds the banks CAN2 filters through");
static_assert(Second::filter_banks == 28);
static_assert(Second::tx_irq() != Can<1>::tx_irq());

// DS10693 table 11 (STM32F446).
constexpr CanPins second_pads{.rx = {'B', 5, PinFunction::af9}, .tx = {'B', 6, PinFunction::af9}};
void can2_verbs() {
    bxcan_test::every_verb<Second, second_pads>();
}

#endif

#if defined(CAN3_BASE)

// The third, where it exists, holds banks of its own, and how many is not
// known: every filter verb answers false and the bank range is empty.
using Third = Can<3>;
static_assert(Third::filter_master == 3);
static_assert(Third::filter_banks == 0u);

// Any two pads will do here: the F413's data sheet was not read.
void can3_verbs() {
    bxcan_test::every_verb<Third, bus_pads>();
}

#endif
