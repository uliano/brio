// DAC2 and DAC4 are on the STM32G473, G474, G483 and G484 alone (RM0440
// table 183).
// mcu: stm32g431xx stm32g491xx
// expect: brio Dac: this part has no such converter
#include "stm32g4/dac.hpp"
void f() { (void)brio::Dac<2>::write(0, 0); }
