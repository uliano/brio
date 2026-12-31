// The listing of docs/stm32g4/comp.md, as the page prints it, on the parts
// whose manual was read.
#include <stdint.h>

#include "stm32g4xx.h"

#if !defined(STM32G411xB) && !defined(STM32G411xC) && !defined(STM32G414xx) && !defined(STM32GBK1CB)

#include "stm32g4/comp.hpp"

using Trip = brio::Comp<1>;
constexpr brio::CompConfig trip{
    .positive = brio::CompPositive::input0,          // PA1
    .negative = brio::CompNegative::fast_dac,        // DAC3's first channel on COMP1
    .hysteresis = brio::CompHysteresis::mv20,
    .blanking = brio::CompBlank::tim1_oc5,
};

bool trip_setup() {
    Trip::init();
    return Trip::claim_inputs(trip) && Trip::configure(trip) && Trip::enable(true);
}

#endif
