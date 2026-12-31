// mcu: stm32g474xx stm32g431xx
// Two controllers on every part: no third.
#include "stm32g4/dma.hpp"
using Third = brio::Dma<3>;
static_assert(Third::channels > 0);
