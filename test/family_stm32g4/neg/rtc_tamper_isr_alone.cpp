// The tampers and the timestamp come through one latched EXTI line here
// (RM0440 table 101): a handler that served the tampers alone would clear the
// line under a timestamp, so the body that does so is not there.
// mcu: stm32g474xx
// expect: no matching function
#include "stm32g4/rtc.hpp"
void f() { (void)brio::Tamp::isr(); }
