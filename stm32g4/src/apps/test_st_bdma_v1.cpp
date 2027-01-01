// test_st_bdma_v1 (stm32g4) - the suite of ST's basic DMA controller, version
// 1, on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/bdma_v1_suite.hpp; the driver under test is brio/st/bdma_v1.hpp
// through this family's table (brio/stm32g4/dma.hpp). This file states the
// requester and the vectors, one a channel; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32g4.hpp).
//
// NO WIRE. The requester is USART3 in single-wire mode on PB10 (DS12288 table
// 13, AF7), the near end of the net `tx_rx` (test/st/nets_stm32g4.hpp), whose
// other pads are released: nothing else may drive it. The console is the board's
// (boards/g474ce/board.hpp). The address nobody owns, 0x30000000, is between
// the SRAM and the peripherals (RM0440 2.2.2).
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/bdma_v1_suite.hpp"
#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/nets_stm32g4.hpp"
#include "../../../test/st/port_usart.hpp"
#include "stm32g4/dma.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Dma;
    using Port = UsartPort<Usart<3>, Nets::PinOf<Nets::near(Net::tx_rx)>, PinFunction::af7>;
    static volatile void* reserved() { return reinterpret_cast<volatile void*>(0x3000'0000u); }
};
using Suite = BdmaV1Suite<Desk>;

} // namespace

extern "C" void DMA1_Channel1_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Channel2_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Channel3_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Channel4_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Channel5_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Channel6_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Channel7_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Channel8_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Channel1_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Channel2_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Channel3_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Channel4_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Channel5_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Channel6_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Channel7_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Channel8_IRQHandler() { Suite::isr(); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_bdma_v1 - ST's basic DMA, version 1, on an STM32G4");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
