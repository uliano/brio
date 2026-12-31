// test_st_bdma_v1 (ch32vx03) - the suite of the basic DMA controller of
// the CH32V203 and the two of the CH32V303, the block of ST's basic DMA
// version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/bdma_v1_suite.hpp (a to q) and test/wch/dma_engines_suite.hpp (r to
// y); the driver under test is brio/st/bdma_v1.hpp through this family's
// table (brio/ch32vx03/dma.hpp). This file states the requester, the addresses
// and the vectors; the clock, the counter and the console are the family's
// desk (test/st/desk_ch32vx03.hpp).
//
// ONE WIRE: PA7 (SPI1's MOSI, its default column) to PA6 (its MISO), and
// neither to anything else. PA5, the clock's pad, is not handed over and may
// stay as it is. The console is USART1 on PA9 (TX) and PA10 (RX), 115200 baud.
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: groups = abcde,fghijk,lmnopqr,stuvwxy
// build: groups.v203c8 = abcdefghi,jklmnopqrstuvwxy
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32vx03.hpp"
#include "../../../test/wch/dma_engines_suite.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/spi.hpp"
#include "../../../test/wch/port_spi.hpp"

namespace {

using namespace brio;

struct Desk : Ch32vx03Desk {
    using Chip = Ch32vx03Dma;
    using Port = SpiLoopPort<Spi<1>, Pin<'A', 7>, Pin<'A', 6>>;
    /// The top of the SRAM's region, where a channel's access raises the error.
    static volatile void* reserved() { return reinterpret_cast<volatile void*>(0x2FFF'F000u); }
    /// A hole of the map, where nothing is raised.
    static volatile void* silent() { return reinterpret_cast<volatile void*>(0x3000'0000u); }
    template <uint8_t n, uint8_t ch>
    static bool told() {
        return Dma<n>::counted(ch);
    }
    /// The end of the flash's first 64 KB, read alone: no letter writes there.
    static const uint8_t* across() { return reinterpret_cast<const uint8_t*>(0x0801'0000u); }
};
using Suite = WchDmaSuite<Desk>;

} // namespace

// Which body runs is a pointer's to say, so what it reaches cannot be read in
// the image: on the CH32V303 the entry saves the float registers.
BRIO_CH32_VECTOR_FLOAT(dma1_channel1_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma1_channel2_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma1_channel3_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma1_channel4_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma1_channel5_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma1_channel6_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma1_channel7_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma1_channel8_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma2_channel1_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma2_channel2_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma2_channel3_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma2_channel4_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma2_channel5_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma2_channel6_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma2_channel7_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma2_channel8_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma2_channel9_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma2_channel10_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma2_channel11_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_bdma_v1 - ST's basic DMA, version 1, on a CH32V203 or a CH32V303");
    Suite::letters();
    Desk::serve();
}
