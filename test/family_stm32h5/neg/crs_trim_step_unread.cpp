// The CRS where the HSI48's trimming step - a data-sheet figure its
// tolerance limit is derived from - was not read (every RM0481 class but
// the STM32H562, H563 and H523): refused by name, and the USB with it on
// its own message (neg/usb_crs_unread.cpp).
// mcu: stm32h573xx stm32h533xx
#include "stm32h5/crs.hpp"
void f() { (void)brio::Crs::start({.felim = 34}); }
