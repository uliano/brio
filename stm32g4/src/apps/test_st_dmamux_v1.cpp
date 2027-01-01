// test_st_dmamux_v1 (stm32g4) - the suite of ST's DMA request multiplexer,
// version 1, on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/dmamux_v1_suite.hpp; the driver under test is brio/st/dmamux_v1.hpp
// through this family's table (brio/stm32g4/dma.hpp). This file states the
// requester and the vector; the clock, the counter and the console are the
// family's desk (test/st/desk_stm32g4.hpp). The family has neither an EXTI nor
// an LPTIM driver, the two that could hold a level on a trigger input, so the
// letter that asks for one skips itself.
//
// NO WIRE. The requester is USART3 in single-wire mode on PB10 (DS12288 table
// 13, AF7), the near end of the net `tx_rx` (test/st/nets_stm32g4.hpp), whose
// other pads are released: nothing else may drive it. The console is the board's
// (boards/g474ce/board.hpp).
//
// IF `d`, `e` AND `f` ALONE FAIL, the first suspect is the edge they give a
// synchronized channel: a DMAMUX event, a pulse of one AHB cycle, where RM0440
// 13.4.4 asks for a level that lasts more than two. An event as a
// synchronization input, and its falling edge (`e`), were never measured.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/dmamux_v1_suite.hpp"
#include "../../../test/st/nets_stm32g4.hpp"
#include "../../../test/st/port_usart.hpp"
#include "stm32g4/dma.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Dma;
    using Port = UsartPort<Usart<3>, Nets::PinOf<Nets::near(Net::tx_rx)>, PinFunction::af7>;
    template <uint8_t n, uint8_t ch>
    static constexpr uint8_t mux_channel = DmaChannel<n, ch>::mux_channel;
    static constexpr IRQn_Type overrun_line = dmamux_irq();
    using Level = DmamuxNoLevel;
};
using Suite = DmamuxV1Suite<Desk>;

} // namespace

extern "C" void DMAMUX_OVR_IRQHandler() { Suite::overrun_isr(); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_dmamux_v1 - ST's DMA multiplexer, version 1, on an STM32G4");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
