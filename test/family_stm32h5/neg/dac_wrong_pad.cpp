// The converter reaches PA4 and PA5: any other pad is refused.
// mcu: stm32h562xx@64
// expect: brio Dac: this pad carries no channel of this converter
#include "stm32h5/dac.hpp"
void f() { brio::Dac::claim_pad<brio::Pin<'A', 6>>(); }
