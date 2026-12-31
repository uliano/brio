// test_st_bdma_v1 (ch32x035) - the suite of the basic DMA controller of
// the CH32X035, the block of ST's basic DMA version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/bdma_v1_suite.hpp (a to q) and test/wch/dma_engines_suite.hpp (r to
// y); the driver under test is brio/st/bdma_v1.hpp through this family's
// table (brio/ch32x035/dma.hpp). This file states the requester, the addresses
// and the vectors; the clock, the counter and the console are the family's
// desk (test/st/desk_ch32x035.hpp).
//
// ONE WIRE: PA7 (SPI1's MOSI, its default column) to PA6 (its MISO), and
// neither to anything else: the wires of an SPI link to another board come
// off. PA5, the clock's pad, is not handed over and may stay as it is. The
// console is USART2 on PA2 (TX) and PA3 (RX), 115200 baud.
//
// build: boards = x035f8
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32x035.hpp"
#include "../../../test/wch/dma_engines_suite.hpp"
#include "ch32x035/dma.hpp"
#include "ch32x035/spi.hpp"
#include "../../../test/wch/port_spi.hpp"

namespace {

using namespace brio;

struct Desk : Ch32x035Desk {
    using Chip = Ch32x035Dma;
    using Port = SpiLoopPort<Spi<1>, Pin<'A', 7>, Pin<'A', 6>>;
    /// The first byte past the flash, where a channel's access raises the error.
    static volatile void* reserved() { return reinterpret_cast<volatile void*>(device::flash_bytes); }
    /// A hole of the map, where nothing is raised.
    static volatile void* silent() { return reinterpret_cast<volatile void*>(0x5000'0000u); }
};
using Suite = WchDmaSuite<Desk>;

} // namespace

BRIO_CH32_VECTOR(dma1_channel1_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(dma1_channel2_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(dma1_channel3_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(dma1_channel4_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(dma1_channel5_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(dma1_channel6_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(dma1_channel7_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(dma1_channel8_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(usart2_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_bdma_v1 - ST's basic DMA, version 1, on a CH32X035");
    Suite::letters();
    Desk::serve();
}
