// test_wch_spi_v1 (ch32x035) - the suite of the SPI of the CH32X035.
//
// The letters and what each judges are test/wch/spi_v1_suite.hpp; the driver
// under test is brio/wch/spi_v1.hpp through this family's table
// (brio/ch32x035/spi.hpp). This file states the pads, the engines and the
// vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_ch32x035.hpp). The hand that clocks the block as a client is the
// kernel's tick, a half bit each millisecond.
//
// ONE WIRE: PA7 (SPI1's MOSI, its default column) to PA6 (its MISO), and
// neither to anything else. PA5 (SCK), PA4 (NSS), PA0 and PA1 (a request's two
// lines) are driven, or held by a pull alone, and nothing outside may hold them.
// On both boards (docs/boards/weact-ch32x035f8.md, ch32x035-evt-f8u6.md) the
// pair's four SPI wires, PA4 to PA7, come off. The evaluation board's LED1 may
// stay on PA0: that pad is always an output here.
//
// The console is USART2 on PA2 (TX) and PA3 (RX), 115200 baud.
//
// build: boards = x035f8
// build: groups = abcdefg,hijkl,mnopqrs
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32x035.hpp"
#include "../../../test/wch/spi_v1_suite.hpp"
#include "ch32x035/dma.hpp"
#include "ch32x035/spi.hpp"

namespace {

using namespace brio;

struct Desk : Ch32x035Desk {
    using Chip = Ch32x035Spi;
    using Pull = PinPull;
    static constexpr auto speed = Chip::PinSpeed::fast;
    static constexpr SpiClock exact_from = SpiClock::div8;
    static constexpr uint8_t spi = 1;
    static constexpr SpiPins pins = spi1_default_pins;
    static constexpr Pad cs{'A', 0};
    static constexpr Pad dc{'A', 1};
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
BRIO_CH32_VECTOR(usart2_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) {
    brio::Ticker::tick();
    Suite::hand();
}

int main() {
    Desk::begin("test_wch_spi_v1 - the SPI of a CH32X035");
    Suite::letters();
    Desk::serve();
}
