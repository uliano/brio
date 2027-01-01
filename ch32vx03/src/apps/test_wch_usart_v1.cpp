// test_wch_usart_v1 (ch32vx03) - the suite of the USARTs of the CH32V203 and the CH32V303, the block of WCH's
// USART version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/wch/usart_v1_suite.hpp; the driver under test is brio/wch/usart_v1.hpp
// through this family's table (brio/ch32vx03/usart.hpp). This file states the
// instance, its pads, its DMA channels and the vectors; the clock, the counter
// and the console are the family's desk (test/st/desk_ch32vx03.hpp).
//
// THE WIRES, on one board and between its own pads alone: PA2 (USART2's TX, its
// default column) to PA3 (its RX), and PA0 (its CTS) to PA1 (its RTS). PA4 (its
// CK) stays free: letters k and m read it as a pad. The wires of a link to
// another board come off all five: letters drive them as outputs. On the WeAct
// boards PA0 carries the KEY button, which ties it to 3.3 V: not to be pressed
// while letter j runs. The console is USART1 on PA9 (TX) and PA10 (RX), 115200
// baud.
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: groups = abcdefgh,ijklmno,pqrs,tuv,wx
// build: groups.v203c8 = abcdefghijkl,mnopqrstuvwx
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32vx03.hpp"
#include "../../../test/wch/usart_v1_suite.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/usart.hpp"

namespace {

using namespace brio;

struct Desk : Ch32vx03Desk {
    using Chip = Ch32vx03Usart;
    using Pull = PinPull;
    static constexpr uint8_t port = 2, code = 0;
    static constexpr bool open_drain = true;
    static constexpr bool flow_joined = true;
    static constexpr bool clock_pad = true;
    static void hand_clock_over() { Pin<'A', 4>::function(); }
    /// The pad the block's, as an open drain with nothing to send: so a
    /// CH32V203C8 was measured to hear the wire.
    static void tx_listens() { Pin<'A', 2>::function(PinDrive::open_drain); }
    using TxEngine = DmaTxEngine<1, usart_dma_tx_channel(port), uint8_t>;
    using RxEngine = DmaRxEngine<1, usart_dma_rx_channel(port), uint8_t>;
    /// The receive channel sent to the top of the SRAM's region, where an access
    /// raises the error; a stopped channel is enabled with its count written.
    static void rx_fails() {
        auto& r = Ch32vx03Dma::dma_regs<1>().channel[RxEngine::channel - 1u];
        const uint32_t ccr = r.CCR;
        r.CCR = ccr & ~uint32_t{BdmaV1Regs::Ccr::en};
        r.CMAR = 0x2FFF'F000u;
        r.CNDTR = static_cast<uint32_t>(r.CNDTR);
        r.CCR = ccr;
    }
};
using Suite = WchUsartV1Suite<Desk>;

} // namespace

// Which body runs is a pointer's to say, so what it reaches cannot be read in
// the image: on the CH32V303 the entry saves the float registers.
BRIO_CH32_VECTOR_FLOAT(usart2_handler) { Suite::isr(); }
BRIO_CH32_VECTOR_FLOAT(dma1_channel6_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR_FLOAT(dma1_channel7_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_wch_usart_v1 - WCH's USART, version 1, on a CH32V203 or a CH32V303");
    Suite::letters();
    Desk::serve();
}
