// PWM input mode needs two capture channels and a slave controller: TIM16
// has one channel and no slave controller.
// mcu: stm32h562xx
#include "stm32h5/tim.hpp"
bool f() { return brio::TimPeriodMeter<brio::Tim<16>>::setup(); }
