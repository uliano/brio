// TIM13 has one channel: a PWM on its second is refused.
// mcu: stm32h562xx
#include "stm32h5/tim.hpp"
void f() { brio::TimPwm<brio::Tim<13>, 1, 99>::duty(5); }
