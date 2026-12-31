// Family smoke TU: stm32g4/lptim.hpp, the STM32G4's table for version 1b of
// ST's low-power timer, checked, and the driver's every verb
// (test/st/lptim_v1b_verbs.hpp) instantiated over it on every G4 header.
// What differs from part to part is the comparators the trigger's and the
// inputs' multiplexers name: three, four or seven.

#include <stdint.h>

#include "stm32g4/clock.hpp"
#include "stm32g4/lptim.hpp"

#include "../st/lptim_v1b_verbs.hpp"

using namespace brio;

// ---- the reserve ------------------------------------------------------------

static_assert(lptim_present(1) && !lptim_present(0) && !lptim_present(2));
static_assert(lptim_base(1) == 0x4000'7C00);
static_assert(RCC_APB1ENR1_LPTIM1EN == RCC_APB1RSTR1_LPTIM1RST, "one mask serves the enable and the reset");
static_assert(lptim_irq(1) == 49 && lptim_exti_line(1) == 37);
static_assert(lptim_clock_runs_in_stop(LptimClock::lse) && lptim_clock_runs_in_stop(LptimClock::lsi) &&
              !lptim_clock_runs_in_stop(LptimClock::pclk) && !lptim_clock_runs_in_stop(LptimClock::hsi16));

// ---- the triggers (table 327) and the inputs (tables 328 and 329) -----------

using Table = Stm32g4Lptim;
static_assert(Table::trigger_bits(LptimTrigger::comp2_out) == 7UL << 13);
static_assert(Table::trigger_bits(LptimTrigger::comp3_out) == 1UL << 29, "TRIGSEL[3] is apart from the other three");
static_assert(Table::trigger_bits(LptimTrigger::comp7_out) == ((1UL << 29) | (4UL << 13)));
static_assert(lptim_trigger_valid(1, LptimTrigger::tamp3) && !lptim_trigger_valid(2, LptimTrigger::tamp3));
static_assert(!lptim_trigger_valid(1, static_cast<LptimTrigger>(13)));

static_assert(Table::input_bits(LptimInput1::pad, LptimInput2::pad) == 0);
static_assert(Table::input_bits(LptimInput1::comp1_out, LptimInput2::pad) == 0x01);
static_assert(Table::input_bits(LptimInput1::comp7_out, LptimInput2::pad) == 0x0D);
static_assert(Table::input_bits(LptimInput1::pad, LptimInput2::comp2_out) == 0x02);
static_assert(Table::input_bits(LptimInput1::pad, LptimInput2::comp6_out) == 0x22);

static_assert(comp_present(1) && comp_present(2) && comp_present(3) && !comp_present(0) && !comp_present(8));
static_assert(lptim_input1_valid(1, LptimInput1::comp3_out) && lptim_input2_valid(1, LptimInput2::comp2_out));
#if defined(COMP4_BASE)
static_assert(lptim_trigger_valid(1, LptimTrigger::comp4_out) && lptim_input2_valid(1, LptimInput2::comp4_out));
#else
static_assert(!lptim_trigger_valid(1, LptimTrigger::comp4_out) && !lptim_input2_valid(1, LptimInput2::comp4_out));
#endif
#if defined(COMP7_BASE)
static_assert(lptim_trigger_valid(1, LptimTrigger::comp7_out) && lptim_input1_valid(1, LptimInput1::comp7_out) &&
              lptim_input2_valid(1, LptimInput2::comp6_out));
#else
static_assert(!lptim_trigger_valid(1, LptimTrigger::comp5_out) && !lptim_input1_valid(1, LptimInput1::comp5_out) &&
              !lptim_input1_valid(1, LptimInput1::comp7_out) && !lptim_input2_valid(1, LptimInput2::comp6_out));
#endif

static_assert(lptim_config_valid(1, LptimConfig{.encoder = true}), "table 326: LPTIM1 has the encoder");
static_assert(!lptim_config_valid(2, LptimConfig{}), "and there is no LPTIM2");

// ---- the verbs --------------------------------------------------------------

// DS12288 table 13: OUT PB2 AF1, IN1 PB5, ETR PB6, IN2 PB7 AF11.
constexpr PinSel out{'B', 2, PinFunction::af1};
constexpr PinSel in1{'B', 5, PinFunction::af11};
constexpr PinSel etr{'B', 6, PinFunction::af11};
constexpr PinSel in2{'B', 7, PinFunction::af11};

void instantiate_everything() {
    lptim_v1b_verbs::exercise_resource<1>();
    lptim_v1b_verbs::exercise_tasks<1>();
    lptim_v1b_verbs::exercise_encoder<1>();
    LptimPad<out>::claim();
    LptimPad<in1>::claim_input(PinPull::up);
    LptimPad<in2>::claim_input(PinPull::down);
    LptimPad<etr>::claim_input();
    LptimPad<out>::release();
}
