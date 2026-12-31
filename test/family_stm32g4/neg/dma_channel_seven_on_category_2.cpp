// mcu: stm32g431xx stm32g441xx
// A category 2 part has six channels a controller (RM0440 table 87), so what
// is legal on the others is refused here.
#include "stm32g4/dma.hpp"
using Seven = brio::DmaChannel<2, 7>;
static_assert(Seven::index == 7);
