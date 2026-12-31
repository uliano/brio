// The converter reaches PA4 and PA5 (RM0444 16.3): any other pad is refused.
// mcu: stm32g0b1xx stm32g071xx
// expect: brio Dac: this pad carries no channel of this converter
#include "stm32g0/dac.hpp"
void f() { brio::Dac::claim_pad<brio::Pin<'A', 6>>(); }
