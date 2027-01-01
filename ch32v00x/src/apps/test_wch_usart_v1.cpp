// test_wch_usart_v1 (ch32v00x) - the suite of the second USART of the CH32V006, the block of WCH's
// USART version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/wch/usart_v1_suite.hpp; the driver under test is brio/wch/usart_v1.hpp
// through this family's table (brio/ch32v00x/usart.hpp). This file states the
// instance, its pads, its DMA channels and the vectors; the clock, the counter
// and the console are the family's desk (test/st/desk_ch32v00x.hpp).
//
// THE WIRES, on one board and between its own pads alone: PD2 (USART2's TX,
// column 3 of AFIO's table 7-11) to PD3 (its RX); and on the CH32V006K8's board
// PA0 (its CTS) to PA1 (its RTS). The CH32V006F8 bonds no PA0, so letter j says
// so there and judges nothing. The wires of a serial link to another board come
// off both pads: letters drive them as outputs. On the WeAct board the USB-C
// connector stays unplugged, PD3 reaching its D+ through 33 Ohm. The console is
// USART1 on PD5 (TX) and PD6 (RX), 115200 baud.
//
// NOT FOR THE CH32V003: its one USART is the console's.
//
// build: boards = v006k8,v006f8
// build: groups.v006k8 = abcdefghijklmn,opqrs,tuvwx
// build: groups.v006f8 = abcdefghijklmn,opqrs,tuvwx
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32v00x.hpp"
#include "../../../test/wch/usart_v1_suite.hpp"
#include "ch32v00x/dma.hpp"
#include "ch32v00x/usart.hpp"

namespace {

using namespace brio;

struct Desk : Ch32v00xDesk {
    using Chip = Ch32v00xUsart;
    using Pull = PinPull;
    static constexpr uint8_t port = 2, code = 3;
    static constexpr bool open_drain = true;
    static constexpr bool flow_joined = pad_bonded(usart_column_for(port, code).cts);
    static constexpr bool clock_pad = false;
    /// The pad the block's, as an open drain with nothing to send: a CH32V006K8
    /// was measured to hear the wire so, and not with the pad an input.
    static void tx_listens() { Pin<'D', 2>::function(PinDrive::open_drain); }
    using TxEngine = DmaTxEngine<usart_dma_tx_channel(port)>;
    using RxEngine = DmaRxEngine<usart_dma_rx_channel(port)>;
    using Placement = InRam;
    /// The receive channel sent to the first byte past the flash, where an access
    /// raises the error; a stopped channel is enabled with its count written.
    static void rx_fails() {
        auto& r = Ch32v00xDma::dma_regs<1>().channel[RxEngine::channel - 1u];
        const uint32_t ccr = r.CCR;
        r.CCR = ccr & ~uint32_t{BdmaV1Regs::Ccr::en};
        r.CMAR = static_cast<uint32_t>(device::flash_bytes);
        r.CNDTR = static_cast<uint32_t>(r.CNDTR);
        r.CCR = ccr;
    }
};
using Suite = WchUsartV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(usart2_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(dma1_channel6_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(dma1_channel7_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_wch_usart_v1 - WCH's USART, version 1, on a CH32V006");
    Suite::letters();
    Desk::serve();
}
