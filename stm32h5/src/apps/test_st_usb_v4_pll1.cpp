// test_st_usb_v4_pll1 (stm32h5) - the suite of ST's USB device block, version
// 4, on an STM32H5, the block's 48 MHz from PLL1's Q output on the crystal,
// SYSCLK 240 MHz, the CRS off.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/usb_v4_suite.hpp; the driver under test is brio/st/usb_v4.hpp
// through this family's table (brio/stm32h5/usb.hpp). The clock, the counter,
// the console and the load are test/st/usb_v4_desk_stm32h5.hpp.
//
// TWO CABLES, no jumper. The board's USB-C connector (PA11 D-, PA12 D+) goes
// to a computer, and so does its console, USART1 on PA9 (TX) and PA10 (RX),
// 115200 baud. Letters a to h need no more than the board. For i to s that
// computer runs the other half, which drives the console itself:
//
//     python3 test/st/usb_v4_host.py /dev/cu.usbmodem1234 z
//
// Without it they skip.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/usb_v4_desk_stm32h5.hpp"
#include "../../../test/st/usb_v4_suite.hpp"

namespace {
using Desk = brio::Stm32h5UsbDesk<brio::UsbKernel::pll1_q>;
using Suite = brio::UsbV4Suite<Desk>;
} // namespace

extern "C" void USB_DRD_FS_IRQHandler() { Suite::isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_usb_v4_pll1 - ST's USB device, version 4, on an STM32H5");
    Suite::begin();
    Suite::letters();
    Desk::serve();
}
