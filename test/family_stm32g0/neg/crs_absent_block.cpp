// Only the G0B1 and the G0C1 have the clock recovery system: elsewhere the
// header names no Crs.
// mcu: stm32g071xx stm32g031xx stm32g0b0xx
#include "stm32g0/crs.hpp"
void f() { (void)brio::Crs::start({}); }
