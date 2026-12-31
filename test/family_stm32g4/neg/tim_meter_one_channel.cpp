// The period meter captures one input on two channels: TIM16 has one.
// mcu: stm32g474xx
#include "stm32g4/tim.hpp"
bool f() { return brio::TimPeriodMeter<brio::Tim<16>>::setup(); }
