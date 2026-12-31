// TIM3 has no break/dead-time unit and no complementary output.
// mcu: stm32g474xx
#include "stm32g4/tim.hpp"
bool f() { return brio::TimPairPwm<brio::Tim<3>, 0, 999>::setup(); }
