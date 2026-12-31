// test_st_otg_v1 (stm32f4) - the suite of ST's USB OTG core, version 1, as a
// full-speed device on an STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/otg_v1_suite.hpp; the driver under test is brio/st/otg_v1.hpp
// through this family's table (brio/stm32f4/usb.hpp). The core, the clock, the
// counter, the console and the load are test/st/otg_v1_desk_stm32f4.hpp: the
// OTG_FS of the first revision on the STM32F411CE, of the newer one on the
// STM32F469NI, and the OTG_HS with its full-speed transceiver on the
// STM32F429ZI.
//
// TWO CABLES, no jumper. The board's own USB connector goes to a computer,
// and so does its console, 115200 baud: USART1 on PA9 (TX) and PA10 (RX) on
// the F411CE and the F429ZI, USART3 on PB10 and PB11 on the F469NI, the last
// two behind the ST-LINK's port. Letters a to h need no more than the board.
// For i to u that computer runs the other half, which drives the console
// itself:
//
//     python3 test/st/usb_host.py /dev/cu.usbmodem1234 z
//
// Without it they skip.
//
// build: boards = f411ce,f469ni,f429zi
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/otg_v1_desk_stm32f4.hpp"
#include "../../../test/st/otg_v1_suite.hpp"

namespace {
using Desk = brio::Stm32f4OtgDesk;
using Suite = brio::OtgV1Suite<Desk>;
} // namespace

#if defined(STM32F429xx)
extern "C" void OTG_HS_IRQHandler() { Suite::isr(); }
#else
extern "C" void OTG_FS_IRQHandler() { Suite::isr(); }
#endif
#if defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_otg_v1 - ST's USB OTG core, version 1, as a device on an STM32F4");
    Suite::begin();
    Suite::letters();
    Desk::serve();
}
