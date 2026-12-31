// test_st_dma2d_v1 (stm32f4) - the suite of ST's Chrom-Art accelerator
// (DMA2D), version 1, on an STM32F4 that carries it.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/dma2d_v1_suite.hpp; the driver under test is
// brio/st/dma2d_v1.hpp through this family's table
// (brio/stm32f4/dma2d.hpp). This file states where the buffers are, the
// address nothing answers and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32f4.hpp).
//
// No wire and no display: the engine works in the chip's own SRAM. The
// board's glass, if it has one, stays as the reset left it.
//
// The address nothing answers is the core-coupled memory's: the CPU reaches
// it on a bus of its own, and the bus matrix, the accelerator's only way to
// memory, has nothing there (RM0090 2.1, RM0386 2.1).
//
// build: boards = f429zi,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "stm32f4/dma2d.hpp"
#include "../../../test/st/dma2d_v1_suite.hpp"

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Dma2d;
    static uint32_t address(const volatile void* at) {
        return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(at));
    }
    static constexpr uint32_t unreachable = 0x1000'0000;
};

using Suite = Dma2dV1Suite<Desk>;

} // namespace

#if defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void DMA2D_IRQHandler() { Suite::isr(); }

int main() {
    Desk::begin("test_st_dma2d_v1 - ST's DMA2D, version 1, on an STM32F4");
    Suite::letters();
    Desk::serve();
}
