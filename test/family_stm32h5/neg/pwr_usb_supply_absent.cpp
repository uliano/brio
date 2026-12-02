// The USB supply on a header with no PWR_USBSCR (the H503's supply is
// RM0492's): refused by name.
// mcu: stm32h503xx
#include "stm32h5/pwr.hpp"
void f() { (void)brio::Pwr::usb_supply(true); }
