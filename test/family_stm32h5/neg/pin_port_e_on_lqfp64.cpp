// The LQFP64 bonds no pad of port E, which the STM32H562's header declares.
// mcu: stm32h562xx@64
#include "stm32h5/pin.hpp"
void f() { brio::Pin<'E', 3>::output(); }
