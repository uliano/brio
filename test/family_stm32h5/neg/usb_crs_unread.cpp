// The USB device on an RM0481 part other than the STM32H562/H563/H523:
// the block is there, but its 48 MHz is the HSI48 trimmed by the CRS,
// whose tolerance limit is the HSI48's trimming step, a data-sheet figure
// read for those three parts alone - so Usb::init<P>() is refused by name,
// on its own message (the H573 shares the H563's peripheral set, the H533
// the H523's, whose data sheet DS14540 is not).
// mcu: stm32h573xx stm32h533xx
#include "stm32h5/clock.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/usb.hpp"
void f() { (void)brio::Usb::init<brio::Stm32h5Platform<>>(brio::Clock<brio::ClockSource::hsi, 32'000'000>{}); }
