// mcu: stm32g0b1xx@48
// The G0B1's LQFP48 bonds of port C only PC6, PC7 and PC13..PC15 (DS13560
// table 12, the LQFP48 GP column): PC0, which the LQFP64 bonds and the
// device header declares, is refused.
// expect: the build's package does not bond this pad
#include "stm32g0/pin.hpp"
void f() { brio::Pin<'C', 0>::output(); }
