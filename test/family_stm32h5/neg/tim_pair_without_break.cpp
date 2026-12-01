// TIM3 has no break/dead-time unit and no complementary output.
// mcu: stm32h562xx
#include "stm32h5/tim.hpp"
bool f() { return brio::TimPairPwm<brio::Tim<3>, 0, 999>::setup(); }
