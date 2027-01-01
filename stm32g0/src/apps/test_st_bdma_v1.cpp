// test_st_bdma_v1 (stm32g0) - the suite of ST's basic DMA controller, version
// 1, on an STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/bdma_v1_suite.hpp; the driver under test is brio/st/bdma_v1.hpp
// through this family's table (brio/stm32g0/dma.hpp). This file states the
// requester and the vectors; the clock, the counter and the console are the
// family's desk (test/st/desk_stm32g0.hpp).
//
// NO WIRE. The requester is USART1 in single-wire mode on PB6 (DS13560 table
// 14, AF0). Nothing else drives it: where the board's table
// (test/st/nets_stm32g0.hpp) has it on a net, the net's other pad is released.
// The console is USART2 on PA2 (TX) and
// PA3 (RX), 115200 baud. The address nobody owns, 0x30000000, is between the
// SRAM and the peripherals (RM0444 2.2.2).
//
// build: boards = g0b1cb,g0b1re,g071rb
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/bdma_v1_suite.hpp"
#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/nets_stm32g0.hpp"
#include "../../../test/st/port_usart.hpp"
#include "stm32g0/dma.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Dma;
    using Port = UsartPort<Usart<1>, Nets::PinOf<Nets::alone('B', 6)>, PinFunction::af0>;
    static volatile void* reserved() { return reinterpret_cast<volatile void*>(0x3000'0000u); }
};
using Suite = BdmaV1Suite<Desk>;

} // namespace

extern "C" void DMA1_Channel1_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Channel2_3_IRQHandler() { Suite::isr(); }
extern "C" void BRIO_STM32G0_DMA1_CH4_UP_HANDLER() { Suite::isr(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_bdma_v1 - ST's basic DMA, version 1, on an STM32G0");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
