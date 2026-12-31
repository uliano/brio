// Family smoke TU: stm32g4/comp.hpp over brio/st/comp_v1.hpp (RM0440 ch. 24).
// Instantiation only: the tables of the seven comparators as facts, and every
// verb of the driver through this family's table.
//
// What differs by header: how many comparators there are (three on the
// G411, four on the smaller parts, seven on the G414 and the G47x/G48x class
// but the G471), which DACs stand behind them, and whether the part's manual
// is RM0440, without which every setting is refused.

#include <stdint.h>

#include "stm32g4/comp.hpp"

using namespace brio;

static_assert(comp_present(1) && comp_present(2) && comp_present(3) && !comp_present(0) && !comp_present(8));
static_assert(comp_present(5) == comp_present(7) && comp_present(6) == comp_present(7));
static_assert(comp_exti_line(1) == 21 && comp_exti_line(2) == 22 && comp_exti_line(3) == 29 &&
              comp_exti_line(8) == 0xFF);
static_assert(comp_irq(1) == COMP1_2_3_IRQn && comp_irq(3) == COMP1_2_3_IRQn);
#if defined(COMP7_BASE)
static_assert(comp_exti_line(4) == 30 && comp_exti_line(7) == 33);
static_assert(comp_irq(4) == COMP4_5_6_IRQn && comp_irq(6) == COMP4_5_6_IRQn && comp_irq(7) == COMP7_IRQn);
#elif defined(COMP4_BASE)
static_assert(comp_irq(4) == COMP4_IRQn);
#endif

constexpr bool is(CompPad p, char port, uint8_t pin) { return p.valid && p.port == port && p.pin == pin; }
constexpr bool is(CompDacInput d, uint8_t dac, uint8_t channel) { return d.dac == dac && d.channel == channel; }

// Tables 199 and 200, on the pads every package has.
static_assert(is(comp_positive_pin(1, CompPositive::input0), 'A', 1));
static_assert(is(comp_positive_pin(2, CompPositive::input0), 'A', 7));
static_assert(is(comp_positive_pin(4, CompPositive::input0), 'B', 0));
static_assert(is(comp_negative_pin(1, CompNegative::input6), 'A', 4));
static_assert(is(comp_negative_pin(2, CompNegative::input7), 'A', 2));
static_assert(!comp_negative_pin(1, CompNegative::vrefint).valid &&
              !comp_negative_pin(1, CompNegative::fast_dac).valid);
static_assert(is(comp_dac_input(1, CompNegative::fast_dac), 3, 0) &&
              is(comp_dac_input(2, CompNegative::fast_dac), 3, 1));
static_assert(is(comp_dac_input(5, CompNegative::fast_dac), 4, 0) &&
              is(comp_dac_input(6, CompNegative::slow_dac), 2, 0));
static_assert(is(comp_dac_input(4, CompNegative::slow_dac), 1, 0) &&
              is(comp_dac_input(5, CompNegative::slow_dac), 1, 1));
static_assert(comp_dac_input(1, CompNegative::slow_dac).valid &&
              comp_dac_input(7, CompNegative::slow_dac).valid == dac_present(2));
static_assert(!comp_dac_input(1, CompNegative::vrefint).valid);

// Table 201: one signal has another code on another comparator.
static_assert(Stm32g4Comp<1>::blanking_code(CompBlank::tim1_oc5) == 1 &&
              Stm32g4Comp<4>::blanking_code(CompBlank::tim1_oc5) == 4 &&
              Stm32g4Comp<7>::blanking_code(CompBlank::tim15_oc2) == 4 &&
              Stm32g4Comp<3>::blanking_code(CompBlank::tim2_oc4) == 3);
static_assert(Stm32g4Comp<4>::blanking_from(1) == CompBlank::tim3_oc4 &&
              Stm32g4Comp<4>::blanking_from(0) == CompBlank::none);

// What a setting may be: nothing on a part whose manual was not read.
static_assert(comp_config_valid(1, {}) == rm0440_part);
static_assert(comp_config_valid(1, {.negative = CompNegative::fast_dac}) == rm0440_part);
static_assert(!comp_config_valid(1, {.blanking = CompBlank::tim3_oc4}), "table 201: COMP4's alone");
static_assert(comp_config_valid(4, {.blanking = CompBlank::tim3_oc4}) == (rm0440_part && comp_present(4)));
static_assert(comp_config_valid(7, {}) == (rm0440_part && comp_present(7)));
static_assert(!comp_config_valid(8, {}) && !comp_config_valid(0, {}));

template <uint8_t n>
void verbs() {
    if constexpr (rm0440_part && comp_present(n)) {
        using C = Comp<n>;
        static_assert(C::index == n && C::window_partner == 0);
        C::init();
        (void)C::bus_clock();
        (void)C::claim_inputs({});
        (void)C::configure({.hysteresis = CompHysteresis::mv70, .inverted = true});
        (void)C::enable(true);
        (void)C::enabled();
        (void)C::value();
        (void)C::positive();
        (void)C::negative();
        (void)C::hysteresis();
        (void)C::inverted();
        (void)C::blanking();
        (void)C::locked();
        (void)C::irq();
        (void)C::release();
        C::lock();
    }
}

void use() {
    verbs<1>();
    verbs<2>();
    verbs<3>();
    verbs<4>();
    verbs<5>();
    verbs<6>();
    verbs<7>();
}
