// test_st_usart_v2 (stm32f4) - the suite of ST's USART, version 2, on an
// STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/usart_v2_suite.hpp; the driver under test is brio/st/usart_v2.hpp
// through this family's table (brio/stm32f4/usart.hpp). This file states each
// board's pads, DMA streams and vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32f4.hpp).
//
// THE WIRES. Two instances of the chip, one on each APB bus, crossed; the near
// one's flow control is joined to itself: three jumpers. The near one's CK is
// read back by the program, with nothing that drives it. On the NUCLEO-F446RE
// they are the nets `tx_rx`, `rx_tx` and `cts_rts` of the board's table
// (test/st/nets_stm32f4.hpp). The other two boards have taken pads the suite
// cannot do without, so there the three are put in for it alone: `near to
// far`, `far to near` and `flow control` in the table.
//
//   board     near TX - far RX   near RX - far TX   near CTS - near RTS   near CK
//   f446re    PA9     - PC11     PA10    - PC10     PA11     - PA12       PA8
//   f411ce    PA2     - PA12     PA3     - PA11     PA0      - PA1        PA4
//   f429zi    PD5     - PG9      PD6     - PG14     PD3      - PD4        PD7
//
//   f446re: USART1 and USART3 (DS10693 table 11).
//   f411ce: USART2 and USART6 (DS10314 table 9). PA11 and PA12 are the USB-C
//           connector's data lines too: the cable stays out. PA0 is the
//           board's button: nobody presses it. PA1 is on the net `mosi` and
//           PA4 on `nss`, both released.
//   f429zi: USART2 and USART6 (DocID024030 table 12). PG14 lights the red LED,
//           which holds that wire low where only a pull-up would raise it:
//           one verdict of p and one of u say so and are not judged. PD3 and
//           PD6 are inputs of the display too, which no letter wakes.
//
// Letters a, b and c need no wire, nor do the first and the last verdict of n;
// j, o and q need all three, the others the two of the link.
//
// build: boards = f446re,f411ce,f429zi
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/nets_stm32f4.hpp"
#include "../../../test/st/usart_v2_suite.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/usart.hpp"

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Usart;

#if defined(STM32F446xx)
    static constexpr uint8_t near = 1;
    static constexpr uint8_t far = 3;
    static constexpr UartPins near_pins{.tx = Nets::near(Net::tx_rx, PinFunction::af7),
                                        .rx = Nets::near(Net::rx_tx, PinFunction::af7)};
    static constexpr UartPins far_pins{.tx = Nets::far(Net::rx_tx, PinFunction::af7),
                                       .rx = Nets::far(Net::tx_rx, PinFunction::af7)};
    static constexpr PinSel near_cts = Nets::near(Net::cts_rts, PinFunction::af7);
    static constexpr PinSel near_rts = Nets::far(Net::cts_rts, PinFunction::af7);
    static constexpr PinSel near_ck = Nets::bare('A', 8, PinFunction::af7);
    using NearTx = DmaTxEngine<2, 7, 4>;
    using NearRx = DmaRxEngine<2, 5, 4>;
    using FarTx = DmaTxEngine<1, 3, 4>;
    using FarRx = DmaRxEngine<1, 1, 4>;
    using NearRxStream = DmaStream<2, 5>;
#else
    static constexpr uint8_t near = 2;
    static constexpr uint8_t far = 6;
    static constexpr UartPins near_pins{.tx = Nets::own("near to far", WireEnd::near, PinFunction::af7),
                                        .rx = Nets::own("far to near", WireEnd::near, PinFunction::af7)};
    static constexpr UartPins far_pins{.tx = Nets::own("far to near", WireEnd::far, PinFunction::af8),
                                       .rx = Nets::own("near to far", WireEnd::far, PinFunction::af8)};
    static constexpr PinSel near_cts = Nets::own("flow control", WireEnd::near, PinFunction::af7);
    static constexpr PinSel near_rts = Nets::own("flow control", WireEnd::far, PinFunction::af7);
#if defined(STM32F411xE)
    static constexpr PinSel near_ck = Nets::near(Net::nss, PinFunction::af7);
#else
    static constexpr PinSel near_ck = Nets::bare('D', 7, PinFunction::af7);
    static constexpr bool far_tx_loaded = true;
#endif
    using NearTx = DmaTxEngine<1, 6, 4>;
    using NearRx = DmaRxEngine<1, 5, 4>;
    using FarTx = DmaTxEngine<2, 6, 5>;
    using FarRx = DmaRxEngine<2, 1, 5>;
    using NearRxStream = DmaStream<1, 5>;
#endif
    static constexpr PinSpeed speed = PinSpeed::low;

    /// The running stream moved to an address no DMA master reaches: its next
    /// beat ends in a bus error. 0x10000000 is the core-coupled memory's, which
    /// is on the core's own bus alone (RM0090 2.3.1), and nothing's on a part
    /// without one. Stopping the stream raises its completion flag (RM0090
    /// 10.3.14), so the flags go down before its vector may look.
    static void near_rx_fails() {
        Nvic::disable(NearRxStream::irq());
        (void)NearRxStream::abort();
        (void)NearRxStream::set_memory(reinterpret_cast<volatile void*>(uintptr_t{0x1000'0000u}));
        NearRxStream::clear(DmaFlag::all);
        (void)NearRxStream::enable();
        Nvic::enable(NearRxStream::irq());
    }
    static uint32_t near_rx_at() { return NearRxStream::regs().M0AR; }
};

using Suite = UsartV2Suite<Desk>;

} // namespace

#if defined(STM32F446xx)
extern "C" void USART1_IRQHandler() { Suite::near_isr(); }
extern "C" void USART3_IRQHandler() { Suite::far_isr(); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void DMA2_Stream7_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA2_Stream5_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Stream3_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Stream1_IRQHandler() { Suite::dma_isr(); }
#else
extern "C" void USART2_IRQHandler() { Suite::near_isr(); }
extern "C" void USART6_IRQHandler() { Suite::far_isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void DMA1_Stream6_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Stream5_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA2_Stream6_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA2_Stream1_IRQHandler() { Suite::dma_isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_usart_v2 - ST's USART, version 2, on an STM32F4");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
