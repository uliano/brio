// mcu: stm32g0b1xx@48 stm32g0b1xx@64
// The G0B1's header declares port E, which only its LQFP80 and LQFP100
// bond (DS13560 table 12): neither the LQFP48 nor the LQFP64 has a pad of
// it.
// expect: the build's package does not bond this pad
#include "stm32g0/pin.hpp"
void f() { brio::Pin<'E', 0>::output(); }
