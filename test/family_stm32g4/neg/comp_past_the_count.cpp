// No part has an eighth comparator.
// mcu: stm32g474xx
// expect: the STM32G4 has comparators 1 to 7
#include "stm32g4/comp.hpp"
void go() { brio::Comp<8>::init(); }
