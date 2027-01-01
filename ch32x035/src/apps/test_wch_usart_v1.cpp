// test_wch_usart_v1 (ch32x035) - the suite of the USARTs of the CH32X035, the block of WCH's
// USART version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/wch/usart_v1_suite.hpp; the driver under test is brio/wch/usart_v1.hpp
// through this family's table (brio/ch32x035/usart.hpp). This file states the
// instance, its pads, its DMA channels and the vectors; the clock, the counter
// and the console are the family's desk (test/st/desk_ch32x035.hpp).
//
// THE WIRE, on one board and between its own pads alone: PB0 (USART4's TX, its
// default column) to PB1 (its RX). The wires of a serial link to another board
// come off both: letters drive them as outputs. The CH32X035F8U6 brings out
// neither USART4's CTS and RTS nor its CK, so letters j and k say so and judge
// nothing, and letter m judges a card's timing alone; this family's pads are no
// open drain, so letter n's bus is judged as the wire's other end alone. The
// console is USART2 on PA2 (TX) and PA3 (RX), 115200 baud.
//
// build: boards = x035f8
// build: groups = abcdefghijkl,mnopqrstuvwx
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32x035.hpp"
#include "../../../test/wch/usart_v1_suite.hpp"
#include "ch32x035/dma.hpp"
#include "ch32x035/usart.hpp"

namespace {

using namespace brio;

struct Desk : Ch32x035Desk {
    using Chip = Ch32x035Usart;
    using Pull = PinPull;
    static constexpr uint8_t port = 4, code = 0;
    static constexpr bool open_drain = false;
    static constexpr bool flow_joined = false;
    static constexpr bool clock_pad = false;
    /// The pad an input: the block hears a foreign frame there on one wire
    /// (measured on a CH32X035F8U6).
    static void tx_listens() { (void)Pin<'B', 0>::input(PinPull::up); }
    using TxEngine = DmaTxEngine<usart_dma_tx_channel(port)>;
    using RxEngine = DmaRxEngine<usart_dma_rx_channel(port)>;
    using Placement = InRam;
    /// The receive channel sent to the first byte past the flash, where an access
    /// raises the error; a stopped channel is enabled with its count written.
    static void rx_fails() {
        auto& r = Ch32x035Dma::dma_regs<1>().channel[RxEngine::channel - 1u];
        const uint32_t ccr = r.CCR;
        r.CCR = ccr & ~uint32_t{BdmaV1Regs::Ccr::en};
        r.CMAR = static_cast<uint32_t>(device::flash_bytes);
        r.CNDTR = static_cast<uint32_t>(r.CNDTR);
        r.CCR = ccr;
    }
};
using Suite = WchUsartV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(usart4_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(dma1_channel1_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(dma1_channel8_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(usart2_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_wch_usart_v1 - WCH's USART, version 1, on a CH32X035");
    Suite::letters();
    Desk::serve();
}
