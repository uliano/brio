// test_wch_spi_v1 (ch32v00x) - the suite of the SPI of the CH32V006 and the CH32V003.
//
// The letters and what each judges are test/wch/spi_v1_suite.hpp; the driver
// under test is brio/wch/spi_v1.hpp through this family's table
// (brio/ch32v00x/spi.hpp). This file states the pads, the engines and the
// vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_ch32v00x.hpp). The hand that clocks the block as a client is the
// kernel's tick, a half bit each millisecond.
//
// ONE WIRE: PC6 (SPI1's MOSI, column 0 of AFIO's table) to PC7 (its MISO), and
// neither to anything else. PC5 (SCK), PC1 (NSS), PC3 and PC4 (a request's two
// lines) are driven, or held by a pull alone, and nothing outside may hold them.
// What that means on each board (docs/boards/):
//   v006f8  take off the pair's wires on PC5, PC6 and PC7 (SPI) and on PC1
//           (I2C's SDA, with its 1.5 kOhm to the other board's PB3). PC0 and
//           PC2 may stay. The LED on PC4 lights with the D/C line.
//   v006k8  take off whatever joins PC1, PC5, PC6 and PC7 to another board: an
//           SPI link, an I2C line with its pull-up.
//   v003f4  nothing stands on these pads; a jumper to one of the board's LEDs
//           comes off.
//
// The console is USART1 on PD5 (TX) and PD6 (RX), 115200 baud.
//
// build: boards = v006k8,v006f8,v003f4
// build: groups = abq,cde,fgp,hi,jk,l,mn,o,r
// build: groups.v006k8 = abcdefghiq,jklmnopr
// build: groups.v006f8 = abcdefghiq,jklmnopr
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32v00x.hpp"
#include "../../../test/wch/spi_v1_suite.hpp"
#include "ch32v00x/dma.hpp"
#include "ch32v00x/spi.hpp"

namespace {

using namespace brio;

struct Desk : Ch32v00xDesk {
    using Chip = Ch32v00xSpi;
    using Pull = PinPull;
    static constexpr auto speed = Chip::PinSpeed::fast;
    static constexpr SpiClock exact_from = SpiClock::div8;
    static constexpr uint8_t spi = 1;
    static constexpr SpiPins pins = spi1_default_pins;
    static constexpr Pad cs{'C', 3};
    static constexpr Pad dc{'C', 4};
    using Tx = DmaTxEngine<3, uint16_t>;
    using Rx = DmaRxEngine<2, uint16_t>;
    static constexpr uint32_t hand_cycles = Clock::hz / Ticker::ticks_per_second;
    static constexpr uint32_t line_us = 10'000;
    /// The transmit loop's turn is eight instructions, and none of them takes
    /// more than eight cycles from the flash.
    static constexpr uint32_t loop_cycles = 64;
    static constexpr uint32_t beat_cycles = 32;
    /// The first byte past the flash, where a channel's access raises the error.
    static volatile void* reserved() { return reinterpret_cast<volatile void*>(device::flash_bytes); }
};
using Suite = WchSpiV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(spi1_handler) { Suite::spi_isr(); }
BRIO_CH32_VECTOR(dma1_channel2_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(dma1_channel3_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) {
    brio::Ticker::tick();
    Suite::hand();
}

int main() {
    Desk::begin("test_wch_spi_v1 - the SPI of a CH32V00x");
    Suite::letters();
    Desk::serve();
}
