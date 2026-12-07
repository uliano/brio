// The USB device on a part whose block is absent (the H5Ex/H5Fx carry an
// OTG core instead) or whose reference manual was not read (the H503's
// RM0492) is refused by name.
// mcu: stm32h503xx stm32h5e5xx
#include "stm32h5/clock.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/usb.hpp"
void f() { (void)brio::Usb::init<brio::Stm32h5Platform<>>(brio::Clock<brio::ClockSource::hsi, 32'000'000>{}); }
