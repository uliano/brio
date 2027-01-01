// test_st_usart_v4 (stm32g0) - the suites of ST's USART, version 4, and of
// its low-power sibling, on an STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/usart_v4_suite.hpp and, for the LPUART, test/st/lpuart_v4_suite.hpp;
// the drivers under test are brio/st/usart_v4.hpp and lpuart_v4.hpp through
// this family's tables (brio/stm32g0/usart.hpp, lpuart.hpp). This file states the pads,
// the DMA channels and the vectors; the clock, the counter and the console
// are the family's desk (test/st/desk_stm32g0.hpp).
//
// THE WIRES. USART3 is the near end and USART1 the far one, crossed, and
// USART3's flow control is joined to itself: the nets `tx_rx`, `rx_tx` and
// `cts_rts` of the board's table (test/st/nets_stm32g0.hpp).
//
//   USART3 TX  PB10  -  PB7   USART1 RX
//   USART3 RX  PB11  -  PB6   USART1 TX
//   USART3 CTS PA6   -  PD2   USART3 RTS
//
// The pads of USART3 are on alternate function 4, but for PD2, on 0 as those
// of USART1 are (DS13560 tables 13 to 24). PB1 is USART3's CK, read back by the
// program, and bare. LPUART1 uses PB11 (AF1), a pad of the wires above, in
// letters of its own. The console is USART2 on PA2 (TX) and PA3 (RX), 115200
// baud.
//
// Both USARTs are full ones on the STM32G0B1 (RM0444 table 183); on the
// STM32G071 USART3 is not, so the program is not built for it.
//
// build: boards = g0b1cb,g0b1re
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/lpuart_v4_suite.hpp"
#include "../../../test/st/nets_stm32g0.hpp"
#include "../../../test/st/usart_v4_suite.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/lpuart.hpp"
#include "stm32g0/usart.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Usart;

    static constexpr uint8_t near = 3;
    static constexpr uint8_t far = 1;
    static constexpr UartPins near_pins{.tx = Nets::near(Net::tx_rx, PinFunction::af4),
                                        .rx = Nets::near(Net::rx_tx, PinFunction::af4)};
    static constexpr UartPins far_pins{.tx = Nets::far(Net::rx_tx, PinFunction::af0),
                                       .rx = Nets::far(Net::tx_rx, PinFunction::af0)};
    static constexpr PinSel near_cts = Nets::near(Net::cts_rts, PinFunction::af4);
    static constexpr PinSel near_rts = Nets::far(Net::cts_rts, PinFunction::af0);
    static constexpr PinSel near_ck = Nets::bare('B', 1, PinFunction::af4);
    /// A frame at 512 cycles a bit, the quickest the wires carry, is 125 kbaud.
    static constexpr PinSpeed speed = PinSpeed::low;
    static constexpr UsartClock awake = UsartClock::hsi16;   // the PLL's own input, so it runs

    using NearTx = DmaTxEngine<1, 1>;
    using NearRx = DmaRxEngine<1, 2>;
    using FarTx = DmaTxEngine<1, 3>;
    using FarRx = DmaRxEngine<1, 4>;

    using LowPower = Stm32g0Lpuart;
    static constexpr uint8_t low_power = 1;
    static constexpr PinSel low_power_wire = Nets::near(Net::rx_tx, PinFunction::af1);
    using LowPowerTx = DmaTxEngine<1, 5>;
    using LowPowerRx = DmaRxEngine<1, 6>;
};

using Suite = UsartV4Suite<Desk>;
using LowPowerSuite = LpuartV4Suite<Desk>;

} // namespace

// USART3 and LPUART1 share a vector; whichever has no letter running answers
// having touched no register.
extern "C" void BRIO_STM32G0_USART3_HANDLER() {
    Suite::near_isr();
    LowPowerSuite::isr();
}
extern "C" void USART1_IRQHandler() { Suite::far_isr(); }
extern "C" void DMA1_Channel1_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Channel2_3_IRQHandler() { Suite::dma_isr(); }
extern "C" void BRIO_STM32G0_DMA1_CH4_UP_HANDLER() {
    Suite::dma_isr();
    LowPowerSuite::dma_isr();
}
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_usart_v4 - ST's USART and LPUART, version 4, on an STM32G0");
    Nets::rest();
    Suite::letters();
    LowPowerSuite::letters();
    Desk::serve();
}
