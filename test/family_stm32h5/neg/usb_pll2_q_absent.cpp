// USBSEL's code 10 is PLL3's Q on a part with a PLL3 (RM0481 11.8.43): the
// PLL2 spelling of the code, the H543/H553's, does not compile there.
// mcu: stm32h562xx stm32h573xx stm32h523xx
#include "stm32h5/usb.hpp"
brio::UsbKernel f() { return brio::usb_pll2_q<>; }
