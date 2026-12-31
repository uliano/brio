// TIM15 has two inputs and no encoder mode (RM0440 31.7.3 reserves its codes).
// mcu: stm32g474xx
#include "stm32g4/tim.hpp"
bool f() { return brio::TimEncoder<brio::Tim<15>>::setup(); }
