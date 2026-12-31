// The converter reaches PA4 and PA5 (RM0090 14.3): any other pad is refused.
// mcu: stm32f446xx stm32f429xx
// expect: brio Dac: this pad carries no channel of this converter
#include "stm32f4/dac.hpp"
void f() { brio::Dac::claim_pad<brio::Pin<'A', 6>>(); }
