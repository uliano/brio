// test_stm32h5_usb_pll3 - test_stm32h5_usb with the block's 48 MHz from
// PLL3's Q output on the 8 MHz crystal and the CRS left off (stm32h5/usb.hpp,
// "The clock"): every letter of that suite, the same menu and the same host
// end, built over the other kernel clock. The suite's header comment is the
// reference; this file only names the kernel.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#define USB_SUITE_KERNEL brio::UsbKernel::pll3_q
#include "test_stm32h5_usb.cpp"
