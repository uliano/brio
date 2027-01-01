// test_st_spi_v3 (stm32g0) - the suite of ST's SPI / I2S block, version 3,
// on an STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/spi_v3_suite.hpp and, for the I2S, test/st/spi_v3_i2s_suite.hpp; the
// driver under test is brio/st/spi_v3.hpp through this family's table
// (brio/stm32g0/spi.hpp). This file states the pads, the four DMA channels and
// the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32g0.hpp).
//
// THE WIRES. SPI1 is the host and SPI2 the client, on four nets of the
// board's table (test/st/nets_stm32g0.hpp) that carry 32 MHz, so short ones:
//
//   signal   SPI1   SPI2   as an I2S
//   SCK      PB3    PB13   CK
//   MISO     PB4    PB14   -
//   MOSI     PB5    PB15   SD
//   NSS      PA4    PB12   WS
//
// The I2S letters need SPI2 to be an I2S, as it is on the STM32G0B1; on the
// STM32G071 they are not there, and the console says so.
//
// PB0 is the host's D/C line, and bare. The console is USART2 on PA2 (TX) and
// PA3 (RX), 115200 baud. Every pad named here is bonded on the packages of 48
// pins and more (DS13560 table 12).
//
// build: boards = g0b1cb,g0b1re,g071rb
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/nets_stm32g0.hpp"
#include "../../../test/st/spi_v3_i2s_suite.hpp"
#include "../../../test/st/spi_v3_suite.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/spi.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Spi;

    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr SpiPins host_pins{.sck = Nets::near(Net::sck, PinFunction::af0),
                                       .miso = Nets::near(Net::miso, PinFunction::af0),
                                       .mosi = Nets::near(Net::mosi, PinFunction::af0),
                                       .nss = Nets::near(Net::nss, PinFunction::af0)};
    static constexpr SpiPins client_pins{.sck = Nets::far(Net::sck, PinFunction::af0),
                                         .miso = Nets::far(Net::miso, PinFunction::af0),
                                         .mosi = Nets::far(Net::mosi, PinFunction::af0),
                                         .nss = Nets::far(Net::nss, PinFunction::af0)};
    static constexpr PinSel dc = Nets::bare('B', 0);
    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;
    /// The class the block's timing table is characterized at (DS13560 table
    /// 76), which gives a master PCLK / 2 = 32 MHz in full duplex.
    static constexpr PinSpeed speed = PinSpeed::very_high;
    static constexpr SpiClock fastest = SpiClock::div2;

    using HostTx = DmaTxEngine<1, 1, uint16_t>;
    using HostRx = DmaRxEngine<1, 2, uint16_t>;
    using ClientTx = DmaTxEngine<1, 3, uint16_t>;
    using ClientRx = DmaRxEngine<1, 4, uint16_t>;
    /// At PCLK / 2 a frame of 8 bits lasts 16 cycles, and four channels on
    /// one bus matrix were measured to fall behind it; at PCLK / 4 they keep up.
    static constexpr SpiClock dma_fastest = SpiClock::div4;
};

using Suite = SpiV3Suite<Desk>;
using I2sSuite = SpiV3I2sSuite<Desk>;

} // namespace

// The I2S half first: it answers false, having touched no register, when none
// of its letters is waiting for an interrupt.
extern "C" void SPI1_IRQHandler() {
    if (!I2sSuite::host_isr()) {
        Suite::host_isr();
    }
}
extern "C" void BRIO_STM32G0_SPI2_HANDLER() {
    if (!I2sSuite::client_isr()) {
        Suite::client_isr();
    }
}
extern "C" void DMA1_Channel1_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Channel2_3_IRQHandler() { Suite::dma_isr(); }
extern "C" void BRIO_STM32G0_DMA1_CH4_UP_HANDLER() { Suite::dma_isr(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_spi_v3 - ST's SPI / I2S, version 3, on an STM32G0");
    Nets::rest();
    Suite::letters();
    I2sSuite::letters();
    Desk::serve();
}
