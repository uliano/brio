// mcu: avr128db48 avr128da48 avr64ea48
// expect: static assertion failed
// Fast-mode Plus is specified at 10 MHz of CLK_PER on the AVR DA/DB (and
// over 12 on the AVR EA): at 9.5 MHz the divider alone would still reach
// 1 MHz (MBAUD 0), and twi_baud_for() must refuse it all the same, so the
// host answers such a request i2c_rejected instead of running out of
// specification.
#include "avrxt/twi.hpp"
using namespace brio;
static_assert(twi_baud_for(9'500'000u, I2cSpeed::fast_plus_1m).has_value());
