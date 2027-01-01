// test_st_usart_v4 (stm32g4) - the suites of ST's USART, version 4, and of
// its low-power sibling, on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/usart_v4_suite.hpp and, for the LPUART, test/st/lpuart_v4_suite.hpp;
// the drivers under test are brio/st/usart_v4.hpp and lpuart_v4.hpp through
// this family's tables (brio/stm32g4/usart.hpp). This file states the pads,
// the DMA channels and the vectors; the clock, the counter and the console
// are the family's desk (test/st/desk_stm32g4.hpp).
//
// THE WIRES. USART3 is the near end and USART1 the far one, crossed, and
// USART3's flow control is joined to itself: the nets `tx_rx`, `rx_tx` and
// `cts_rts` of the board's table (test/st/nets_stm32g4.hpp).
//
//   USART3 TX  PB10  -  PB7   USART1 RX
//   USART3 RX  PB11  -  PB6   USART1 TX
//   USART3 CTS PB13  -  PB14  USART3 RTS
//
// The pads of both are on alternate function 7 (DS12288 table 13). PB12 is
// USART3's CK, read back by the program: nothing else drives it, for the other
// pad of its net, `nss`, is released. LPUART1 uses PB11 (AF8), a pad of the
// wires above, in letters of its own. The console is the board's
// (boards/g474ce/board.hpp).
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/lpuart_v4_suite.hpp"
#include "../../../test/st/nets_stm32g4.hpp"
#include "../../../test/st/usart_v4_suite.hpp"
#include "stm32g4/dma.hpp"
#include "stm32g4/usart.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Usart;

    static constexpr uint8_t near = 3;
    static constexpr uint8_t far = 1;
    static constexpr UartPins near_pins{.tx = Nets::near(Net::tx_rx, PinFunction::af7),
                                        .rx = Nets::near(Net::rx_tx, PinFunction::af7)};
    static constexpr UartPins far_pins{.tx = Nets::far(Net::rx_tx, PinFunction::af7),
                                       .rx = Nets::far(Net::tx_rx, PinFunction::af7)};
    static constexpr PinSel near_cts = Nets::near(Net::cts_rts, PinFunction::af7);
    static constexpr PinSel near_rts = Nets::far(Net::cts_rts, PinFunction::af7);
    static constexpr PinSel near_ck = Nets::far(Net::nss, PinFunction::af7);
    /// A frame at 512 cycles a bit, the quickest the wires carry, is 332 kbaud.
    static constexpr PinSpeed speed = PinSpeed::low;
    /// Started by main(): under a PLL fed by the crystal nothing else needs it.
    static constexpr UsartClock awake = UsartClock::hsi16;

    /// At most a millisecond, where the oscillator needs some microseconds.
    static bool wait_for_hsi() {
        const uint32_t t0 = cycles();
        while (!Rcc::hsi_ready() && cycles() - t0 < Clock::hz / 1000u) {
        }
        return Rcc::hsi_ready();
    }

    using NearTx = DmaTxEngine<1, 1>;
    using NearRx = DmaRxEngine<1, 2>;
    using FarTx = DmaTxEngine<1, 3>;
    using FarRx = DmaRxEngine<1, 4>;

    using LowPower = Stm32g4Lpuart;
    static constexpr uint8_t low_power = 1;
    static constexpr PinSel low_power_wire = Nets::near(Net::rx_tx, PinFunction::af8);
    using LowPowerTx = DmaTxEngine<1, 5>;
    using LowPowerRx = DmaRxEngine<1, 6>;
};

using Suite = UsartV4Suite<Desk>;
using LowPowerSuite = LpuartV4Suite<Desk>;

} // namespace

extern "C" void USART3_IRQHandler() { Suite::near_isr(); }
extern "C" void USART1_IRQHandler() { Suite::far_isr(); }
extern "C" void LPUART1_IRQHandler() { LowPowerSuite::isr(); }
extern "C" void DMA1_Channel1_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Channel2_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Channel3_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Channel4_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Channel5_IRQHandler() { LowPowerSuite::dma_isr(); }
extern "C" void DMA1_Channel6_IRQHandler() { LowPowerSuite::dma_isr(); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_usart_v4 - ST's USART and LPUART, version 4, on an STM32G4");
    Nets::rest();
    Rcc::hsi_enable();
    (void)Desk::wait_for_hsi();
    Suite::letters();
    LowPowerSuite::letters();
    Desk::serve();
}
