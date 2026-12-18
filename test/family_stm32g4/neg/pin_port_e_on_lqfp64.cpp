// The LQFP64 bonds no port E pad and of port D PD2 alone (DS12288 table 12).
// mcu: stm32g474xx@lqfp64
// expect: does not bond this pad
#include "stm32g4/pin.hpp"
void f() { brio::Pin<'E', 7>::output(); }
