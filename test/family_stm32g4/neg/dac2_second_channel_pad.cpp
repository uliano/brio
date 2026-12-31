// DAC2 has one channel, on PA6: PA5 is DAC1's.
// mcu: stm32g474xx
// expect: brio Dac: this pad carries no channel of this converter
#include "stm32g4/dac.hpp"
void f() { brio::Dac<2>::claim_pad<brio::Pin<'A', 5>>(); }
