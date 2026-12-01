// TIM15's SMS codes 0001..0011 are reserved (47.7.3): no encoder.
// mcu: stm32h562xx
#include "stm32h5/tim.hpp"
bool f() { return brio::TimEncoder<brio::Tim<15>>::setup(); }
