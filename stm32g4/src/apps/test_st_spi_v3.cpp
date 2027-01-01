// test_st_spi_v3 (stm32g4) - the suite of ST's SPI / I2S block, version 3,
// on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/spi_v3_suite.hpp and, for the I2S, test/st/spi_v3_i2s_suite.hpp; the
// driver under test is brio/st/spi_v3.hpp through this family's table
// (brio/stm32g4/spi.hpp). This file states the pads, the four DMA channels and
// the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32g4.hpp).
//
// THE WIRES. SPI3 is the host and SPI2 the client, the two instances that are
// also an I2S (RM0440 table 390), on four nets of the board's table
// (test/st/nets_stm32g4.hpp):
//
//   signal   SPI3   SPI2   as an I2S
//   SCK      PC10   PB13   CK
//   MISO     PC11   PA10   -
//   MOSI     PB5    PB15   SD
//   NSS      PA4    PB12   WS
//
// PB0 is the host's D/C line, and bare. The console is the board's
// (boards/g474ce/board.hpp).
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/nets_stm32g4.hpp"
#include "../../../test/st/spi_v3_i2s_suite.hpp"
#include "../../../test/st/spi_v3_suite.hpp"
#include "stm32g4/dma.hpp"
#include "stm32g4/spi.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Spi;

    static constexpr uint8_t host = 3;
    static constexpr uint8_t client = 2;
    static constexpr SpiPins host_pins{.sck = Nets::near(Net::sck, PinFunction::af6),
                                       .miso = Nets::near(Net::miso, PinFunction::af6),
                                       .mosi = Nets::near(Net::mosi, PinFunction::af6),
                                       .nss = Nets::near(Net::nss, PinFunction::af6)};
    static constexpr SpiPins client_pins{.sck = Nets::far(Net::sck, PinFunction::af5),
                                         .miso = Nets::far(Net::miso, PinFunction::af5),
                                         .mosi = Nets::far(Net::mosi, PinFunction::af5),
                                         .nss = Nets::far(Net::nss, PinFunction::af5)};
    static constexpr PinSel dc = Nets::bare('B', 0);
    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;
    static constexpr PinSpeed speed = PinSpeed::very_high;
    /// 170 MHz / 8 = 21.25 MHz. A slave that transmits is given 41 MHz at
    /// most (DS12288 table 89), and PCLK / 4 is 42.5.
    static constexpr SpiClock fastest = SpiClock::div8;

    using HostTx = DmaTxEngine<1, 1, uint16_t>;
    using HostRx = DmaRxEngine<1, 2, uint16_t>;
    using ClientTx = DmaTxEngine<1, 3, uint16_t>;
    using ClientRx = DmaRxEngine<1, 4, uint16_t>;
    /// A frame of 8 bits lasts 64 cycles at PCLK / 8, for four beats.
    static constexpr SpiClock dma_fastest = fastest;
};
static_assert(Desk::Clock::hz == 170'000'000u, "the rates above are written for this clock");

using Suite = SpiV3Suite<Desk>;
using I2sSuite = SpiV3I2sSuite<Desk>;

} // namespace

// The I2S half first: it answers false, having touched no register, when none
// of its letters is waiting for an interrupt.
extern "C" void SPI3_IRQHandler() {
    if (!I2sSuite::host_isr()) {
        Suite::host_isr();
    }
}
extern "C" void SPI2_IRQHandler() {
    if (!I2sSuite::client_isr()) {
        Suite::client_isr();
    }
}
extern "C" void DMA1_Channel1_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Channel2_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Channel3_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Channel4_IRQHandler() { Suite::dma_isr(); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_spi_v3 - ST's SPI / I2S, version 3, on an STM32G4");
    Nets::rest();
    Suite::letters();
    I2sSuite::letters();
    Desk::serve();
}
