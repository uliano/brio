// test_st_usart_v4 (stm32h5) - the suites of ST's USART, version 4, and of
// its low-power sibling, on an STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/usart_v4_suite.hpp and, for the LPUART, test/st/lpuart_v4_suite.hpp;
// the drivers under test are brio/st/usart_v4.hpp and lpuart_v4.hpp through
// this family's tables (brio/stm32h5/usart.hpp). This file states the pads,
// the DMA channels and the vectors; the clock, the counter and the console
// are the family's desk (test/st/desk_stm32h5.hpp).
//
// THE WIRES. USART2 is the near end and USART6 the far one, crossed, and
// USART2's flow control is joined to itself: the nets `tx_rx`, `rx_tx` and
// `cts_rts` of the board's table (test/st/nets_stm32h5.hpp).
//
//   USART2 TX  PA2   -  PC7  USART6 RX
//   USART2 RX  PA3   -  PC6  USART6 TX
//   USART2 CTS PA0   -  PA1  USART2 RTS
//
// The pads of USART2 are on alternate function 7 (DS14258 table 15), as those
// of USART6 are. PA4 is USART2's CK, read back by the program, and bare. LPUART1
// needs PB6 (AF8) and nothing on it that drives: it is the near end of the net
// `scl`, whose other pad is released and whose pull-up does no harm. The console is
// the board's (boards/<type>/board.hpp).
//
// build: boards = h562rg,h562vg
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/lpuart_v4_suite.hpp"
#include "../../../test/st/nets_stm32h5.hpp"
#include "../../../test/st/usart_v4_suite.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/usart.hpp"

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Usart;

    static constexpr uint8_t near = 2;
    static constexpr uint8_t far = 6;
    static constexpr UartPins near_pins{.tx = Nets::near(Net::tx_rx, PinFunction::af7),
                                        .rx = Nets::near(Net::rx_tx, PinFunction::af7)};
    static constexpr UartPins far_pins{.tx = Nets::far(Net::rx_tx, PinFunction::af7),
                                       .rx = Nets::far(Net::tx_rx, PinFunction::af7)};
    static constexpr PinSel near_cts = Nets::near(Net::cts_rts, PinFunction::af7);
    static constexpr PinSel near_rts = Nets::far(Net::cts_rts, PinFunction::af7);
    static constexpr PinSel near_ck = Nets::bare('A', 4, PinFunction::af7);
    /// The quickest line of the suite is a pulse of an IrDA frame, 16 us long,
    /// and a frame at 512 cycles a bit, 488 kbaud: the slowest class carries both.
    static constexpr PinSpeed speed = PinSpeed::low;
    /// Started by main(): the clock task leaves it to who uses it.
    static constexpr UsartClock awake = UsartClock::hsi;

    using NearTx = DmaTxEngine<1, 0>;
    using NearRx = DmaRxEngine<1, 1>;
    using FarTx = DmaTxEngine<1, 2>;
    using FarRx = DmaRxEngine<1, 3>;

    using LowPower = Stm32h5Lpuart;
    static constexpr uint8_t low_power = 1;
    static constexpr PinSel low_power_wire = Nets::near(Net::scl, PinFunction::af8);
    using LowPowerTx = DmaTxEngine<1, 4>;
    using LowPowerRx = DmaRxEngine<1, 5>;
};

using Suite = UsartV4Suite<Desk>;
using LowPowerSuite = LpuartV4Suite<Desk>;

} // namespace

extern "C" void USART2_IRQHandler() { Suite::near_isr(); }
extern "C" void USART6_IRQHandler() { Suite::far_isr(); }
extern "C" void LPUART1_IRQHandler() { LowPowerSuite::isr(); }
extern "C" void GPDMA1_Channel0_IRQHandler() { Suite::dma_isr(); }
extern "C" void GPDMA1_Channel1_IRQHandler() { Suite::dma_isr(); }
extern "C" void GPDMA1_Channel2_IRQHandler() { Suite::dma_isr(); }
extern "C" void GPDMA1_Channel3_IRQHandler() { Suite::dma_isr(); }
extern "C" void GPDMA1_Channel4_IRQHandler() { LowPowerSuite::dma_isr(); }
extern "C" void GPDMA1_Channel5_IRQHandler() { LowPowerSuite::dma_isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_usart_v4 - ST's USART and LPUART, version 4, on an STM32H5");
    Nets::rest();
    Rcc::hsi_enable(true);
    (void)Rcc::hsi_wait_ready();
    Suite::letters();
    LowPowerSuite::letters();
    Desk::serve();
}
