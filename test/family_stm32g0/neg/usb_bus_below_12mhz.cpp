// The block wants a bus clock of 12 MHz at least (RM0444 37.5.2's note): a
// clock task at 8 MHz is refused.
// mcu: stm32g0b1xx
// expect: brio Usb: the block needs a bus clock of 12 MHz
#include "stm32g0/clock.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/usb.hpp"
void f() { (void)brio::Usb::init<brio::Stm32g0Platform<>>(brio::Clock<brio::ClockSource::internal, 8'000'000>{}); }
