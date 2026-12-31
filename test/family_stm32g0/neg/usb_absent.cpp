// The USB device on a part without the block, and on the G0B0, which has it
// and no HSI48 to run it from: refused by name.
// mcu: stm32g071xx stm32g031xx stm32g0b0xx
// expect: brio Usb: this part has no such block
#include "stm32g0/clock.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/usb.hpp"
void f() { (void)brio::Usb::init<brio::Stm32g0Platform<>>(brio::Clock<brio::ClockSource::pll, 64'000'000>{}); }
