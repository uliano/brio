// test_st_bdma_v1 (ch32v00x) - the suite of the basic DMA controller of
// the CH32V006 and the CH32V003, the block of ST's basic DMA version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/bdma_v1_suite.hpp (a to q) and test/wch/dma_engines_suite.hpp (r to
// y); the driver under test is brio/st/bdma_v1.hpp through this family's
// table (brio/ch32v00x/dma.hpp). This file states the requester, the addresses
// and the vectors; the clock, the counter and the console are the family's
// desk (test/st/desk_ch32v00x.hpp).
//
// ONE WIRE: PC6 (SPI1's MOSI, column 0 of AFIO's table) to PC7 (its MISO),
// and neither to anything else: the wires of an SPI link to another board come
// off. PC5, the clock's pad, is not handed over and may stay as it is. The
// console is USART1 on PD5 (TX) and PD6 (RX), 115200 baud.
//
// build: boards = v006k8,v006f8,v003f4
// build: groups = abd,cfm,enlo,gsx,hu,iktv,jry
// build: groups.v006k8 = abcdefgh,ijklmnorstuvxy
// build: groups.v006f8 = abcdefgh,ijklmnorstuvxy
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32v00x.hpp"
#include "../../../test/wch/dma_engines_suite.hpp"
#include "ch32v00x/dma.hpp"
#include "ch32v00x/spi.hpp"
#include "../../../test/wch/port_spi.hpp"

namespace {

using namespace brio;

struct Desk : Ch32v00xDesk {
    using Chip = Ch32v00xDma;
    using Port = SpiLoopPort<Spi<1>, Pin<'C', 6>, Pin<'C', 7>>;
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
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_bdma_v1 - ST's basic DMA, version 1, on a CH32V00x");
    Suite::letters();
    Desk::serve();
}
