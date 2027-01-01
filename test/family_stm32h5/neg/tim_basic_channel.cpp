// A basic timer has no capture/compare channel, so a verb of one does not
// compile on it, where another missing feature only answers false.
// mcu: stm32h562xx
#include "stm32h5/tim.hpp"
bool f() { return brio::Tim<6>::output_channel(0, {.mode = brio::TimOutputMode::pwm1}); }
