// The STM32G431 has 16 backup registers, the STM32G474 32: an index past the
// chip's last is refused.
// mcu: stm32g431xx
// expect: this chip has no backup register n
#include "stm32g4/rtc.hpp"
void f() { brio::Tamp::backup<16>(1u); }
