// mcu: stm32g0b1xx@64 stm32g071xx@64
// The LQFP64 bonds PD0..PD6, PD8 and PD9 of port D and no PD7 (DS13560
// and DS12232, table 12 each).
// expect: the build's package does not bond this pad
#include "stm32g0/pin.hpp"
void f() { brio::Pin<'D', 7>::output(); }
