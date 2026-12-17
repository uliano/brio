// PB11 is bonded neither on the LQFP64 nor on the LQFP100 (DS14258
// figures 5 and 8), nor on the STM32H523's LQFP48 (DS14540 figure 5).
// mcu: stm32h562xx@64 stm32h562xx@100 stm32h523xx@48
#include "stm32h5/pin.hpp"
void f() { brio::Pin<'B', 11>::output(); }
