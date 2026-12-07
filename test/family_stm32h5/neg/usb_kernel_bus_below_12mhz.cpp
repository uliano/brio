// The block wants an APB2 clock of 12 MHz at least (RM0481 61.5.2's note):
// a clock task at the CSI's 4 MHz is refused.
// mcu: stm32h562xx@64
#include "stm32h5/clock.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/usb.hpp"
void f() { (void)brio::Usb::init<brio::Stm32h5Platform<>>(brio::Clock<brio::ClockSource::csi, 4'000'000>{}); }
