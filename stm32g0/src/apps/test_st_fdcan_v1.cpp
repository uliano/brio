// test_st_fdcan_v1 (stm32g0) - the suite of ST's FDCAN, version 1, on an STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/fdcan_v1_suite.hpp; the driver under test is brio/st/fdcan_v1.hpp
// through this family's table (brio/stm32g0/fdcan.hpp). This file states the
// two pads, the kernel clock and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32g0.hpp).
//
// NO WIRE. The node is FDCAN1, its receive pad PD0 and its transmit pad PD1,
// both AF3 and bonded by both packages. Both are bare by the board's table
// (test/st/nets_stm32g0.hpp): the pull of the first is the bus of the letters
// that need one.
//
// THE KERNEL CLOCK is PCLK, 64 MHz.
//
// The console is USART2 on PA2 (TX) and PA3 (RX), 115200 baud.
//
// build: boards = g0b1cb,g0b1re
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/fdcan_v1_suite.hpp"
#include "../../../test/st/nets_stm32g0.hpp"
#include "stm32g0/fdcan.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Fdcan;

    static constexpr uint8_t node = 1;
    static constexpr PinSel rx = Nets::bare('D', 0, PinFunction::af3);
    static constexpr PinSel tx = Nets::bare('D', 1, PinFunction::af3);
    static constexpr FdcanClock kernel = FdcanClock::pclk;
    static constexpr uint32_t kernel_hz = Clock::pclk_hz;

    /// No two instances share a wire here: the letters of two nodes are out.
    static constexpr uint8_t left = 0;
    static constexpr uint8_t right = 0;

    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;
};

using Suite = FdcanV1Suite<Desk>;

} // namespace

extern "C" void TIM16_FDCAN_IT0_IRQHandler() { Suite::isr(0); }
extern "C" void TIM17_FDCAN_IT1_IRQHandler() { Suite::isr(1); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_fdcan_v1 - ST's FDCAN, version 1, on an STM32G0");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
