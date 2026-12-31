// ... so the type of its pad is no pin, and a program that names it to claim
// it does not compile.
// mcu: stm32g474xx
// expect: DacChannelHasNoPad
#include "stm32g4/dac.hpp"
void f() { brio::Dac<3>::Out1::analog(); }
