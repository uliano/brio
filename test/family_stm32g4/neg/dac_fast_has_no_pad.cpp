// DAC3 feeds the comparators and the amplifiers and reaches no pad (RM0440
// table 183).
// mcu: stm32g474xx stm32g431xx
// expect: brio Dac: this converter reaches no pad
#include "stm32g4/dac.hpp"
void f() { (void)brio::Dac<3>::claim_pad(0); }
