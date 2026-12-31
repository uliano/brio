// mcu: stm32g474xx stm32g431xx
// Eight channels a controller at most on this family, numbered from ONE.
// Channel 9 is nobody's.
#include "stm32g4/dma.hpp"
using TooFar = brio::DmaChannel<1, 9>;
static_assert(TooFar::index == 9);
