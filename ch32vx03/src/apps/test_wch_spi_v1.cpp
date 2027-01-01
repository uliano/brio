// test_wch_spi_v1 (ch32vx03) - the suite of the SPI of the CH32V203 and the CH32V303.
//
// The letters and what each judges are test/wch/spi_v1_suite.hpp; the driver
// under test is brio/wch/spi_v1.hpp through this family's table
// (brio/ch32vx03/spi.hpp). This file states the pads, the engines and the
// vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_ch32vx03.hpp). The hand that clocks the block as a client is the
// kernel's tick, a half bit each millisecond.
//
// ONE WIRE: PA7 (SPI1's MOSI, its default column) to PA6 (its MISO), and
// neither to an output of anything else. PA5 (SCK), PA4 (NSS), PA0 and PA2 (a
// request's two lines) are driven, or held by a pull alone, and nothing outside
// may hold them. What that means on each board (docs/boards/):
//   v203c8, v303cb  the wire is there already, PA8 to PA6 and PA8 to PA7: this
//                   program leaves PA8 alone, so add nothing. PA2 to PB1 stays
//                   on the v203c8, PB1 being left alone too. KEY ties PA0 to
//                   3.3 V: do not press it.
//   v303vc          take off PA6 to PA1, and the pair's wire from PA4 to the
//                   other board's PB12; then wire PA7 to PA6. KEY on PA0 is a
//                   10 kOhm pull-down while pressed: do not press it.
//   v203c6          no board of this repository.
//
// The outputs are of the port's 10 MHz class and not of its fastest, whose
// edges couple from one jumper into the next (docs/ch32vx03/spi.md); so the
// wire is asked to be exact from HCLK/16, 9 MHz, down.
//
// The console is USART1 on PA9 (TX) and PA10 (RX), 115200 baud.
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: groups = abcdefg,hijkl,mnopqr
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32vx03.hpp"
#include "../../../test/wch/spi_v1_suite.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/spi.hpp"

namespace {

using namespace brio;

struct Desk : Ch32vx03Desk {
    using Chip = Ch32vx03Spi;
    using Pull = PinPull;
    static constexpr PinSpeed speed = PinSpeed::medium;
    static constexpr SpiClock exact_from = SpiClock::div16;
    static constexpr uint8_t spi = 1;
    static constexpr SpiPins pins = spi1_default_pins;
    static constexpr Pad cs{'A', 0};
    static constexpr Pad dc{'A', 2};
    using Tx = DmaTxEngine<1, 3, uint16_t>;
    using Rx = DmaRxEngine<1, 2, uint16_t>;
    static constexpr uint32_t hand_cycles = Clock::hz / Ticker::ticks_per_second;
    static constexpr uint32_t line_us = 10'000;
    /// The transmit loop's turn is eight instructions, and none of them takes
    /// more than eight cycles from the flash.
    static constexpr uint32_t loop_cycles = 64;
    static constexpr uint32_t beat_cycles = 32;
    /// The top of the SRAM's region, where a channel's access raises the error.
    static volatile void* reserved() { return reinterpret_cast<volatile void*>(0x2FFF'F000u); }
    /// The end of the flash's first 64 KB, read alone: no letter writes there.
    static const uint8_t* across() { return reinterpret_cast<const uint8_t*>(0x0801'0000u); }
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
    Desk::begin("test_wch_spi_v1 - the SPI of a CH32V203 or CH32V303");
    Suite::letters();
    Desk::serve();
}
