// TIM15 has channels 1 and 2 only.
// mcu: stm32g474xx
#include "stm32g4/tim.hpp"
bool f() { return brio::TimPwm<brio::Tim<15>, 2, 999>::setup(); }
