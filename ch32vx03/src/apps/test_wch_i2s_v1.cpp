// test_wch_i2s_v1 (ch32vx03) - the suite of the audio face of the SPI of a
// CH32V303 with 64 pins or more.
//
// The letters and what each judges are test/wch/i2s_v1_suite.hpp; the driver
// under test is brio/wch/spi_v1.hpp's WchI2sV1 through this family's table
// (brio/ch32vx03/spi.hpp). This file states the pads, the engines and the
// vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_ch32vx03.hpp).
//
// THREE WIRES, and nothing else on the six pads: I2S3 in its default column,
// the host, to I2S2, the client.
//
//     WS  PA15 to PB12
//     CK  PB3  to PB13
//     SD  PB5  to PB15
//
// They are three of the four jumpers that stand on the CH32V303 evaluation board
// (docs/boards/ch32v303-evt.md); the fourth, PB14 to PB4, may stay, and no wire
// to another board is on these pads.
//
// Neither master clock has a pad: MCKOE is set by some letters for its slower
// rates, and nothing shows it.
//
// The outputs are of the port's 10 MHz class, and CK is asked for 9 MHz at the
// most: over jumpers the edges of the fastest class couple from one into the
// next (docs/ch32vx03/spi.md).
//
// The console is USART1 on PA9 (TX) and PA10 (RX), 115200 baud.
//
// build: boards = v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32vx03.hpp"
#include "../../../test/wch/i2s_v1_suite.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/spi.hpp"

namespace {

using namespace brio;

struct Desk : Ch32vx03Desk {
    using Chip = Ch32vx03Spi;
    using Pull = PinPull;
    static constexpr PinSpeed speed = PinSpeed::medium;
    static constexpr uint8_t host = 3;
    static constexpr uint8_t client = 2;
    static constexpr I2sPins host_pins = i2s_default_pins<3>;
    static constexpr I2sPins client_pins = i2s_default_pins<2>;
    static constexpr uint32_t fastest_ck_hz = 9'000'000;
    static uint32_t i2s_kernel_hz() { return i2s_clock_hz(clock); }
    using HostRx = DmaRxEngine<2, 1, uint16_t>;
    using HostTx = DmaTxEngine<2, 2, uint16_t>;
    using ClientRx = DmaRxEngine<1, 4, uint16_t>;
    using ClientTx = DmaTxEngine<1, 5, uint16_t>;
};
using Suite = WchI2sV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(spi3_handler) { Suite::host_isr(); }
BRIO_CH32_VECTOR(spi2_handler) { Suite::client_isr(); }
BRIO_CH32_VECTOR(dma2_channel1_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(dma2_channel2_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(dma1_channel4_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(dma1_channel5_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_wch_i2s_v1 - the audio face of a CH32V303's SPI2 and SPI3");
    Suite::letters();
    Desk::serve();
}
