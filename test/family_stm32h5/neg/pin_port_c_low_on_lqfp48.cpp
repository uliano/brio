// The STM32H523's LQFP48 bonds PC13..PC15 alone of port C (DS14540
// figure 5): PC0, a pad of the class, is refused there.
// mcu: stm32h523xx@48
#include "stm32h5/pin.hpp"
void f() { brio::Pin<'C', 0>::output(); }
