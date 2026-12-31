// The listings of docs/st/comp_v1.md, as the page prints them, on the parts
// that have a comparator.
#include <stdint.h>

#include "stm32g0xx.h"

#if defined(COMP1_BASE)

#include "stm32g0/comp.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/nvic.hpp"

using Limit = brio::Comp<1>;
constexpr brio::CompConfig limit{
    .positive = brio::CompPositive::input0,          // which pad: Limit::positive_pin()
    .negative = brio::CompNegative::vrefint_half,
};

bool limit_setup() {
    Limit::init();
    return Limit::claim_inputs(limit) && Limit::configure(limit) && Limit::enable(true);
}

bool above() { return Limit::value(); }

bool limit_interrupt() {
    Limit::init();
    if (!Limit::claim_inputs(limit) || !Limit::configure(limit)) {
        return false;
    }
    brio::Exti::sense(Limit::exti_line, brio::ExtiSense::both);
    brio::Exti::interrupt(Limit::exti_line, true);
    brio::Nvic::enable(Limit::irq());
    return Limit::enable(true);
}

constexpr brio::CompConfig upper{.positive = brio::CompPositive::input2,
                                 .negative = brio::CompNegative::vrefint_three_quarters};
constexpr brio::CompConfig lower{.negative = brio::CompNegative::vrefint_quarter, .window_input = true};

bool window_setup() {
    brio::Comp<1>::init();
    return brio::Comp<1>::claim_inputs(upper) && brio::Comp<1>::configure(upper) &&
           brio::Comp<2>::configure(lower) && brio::Comp<1>::enable(true) && brio::Comp<2>::enable(true);
}

bool inside() { return brio::Comp<2>::value() && !brio::Comp<1>::value(); }

#endif
