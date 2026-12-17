// mcu: stm32g031xx@32
// The G031's LQFP32 bonds PB0..PB9 and nothing above (DS12992 table 12):
// PB10 is refused.
// expect: the build's package does not bond this pad
#include "stm32g0/pin.hpp"
void f() { brio::Pin<'B', 10>::output(); }
