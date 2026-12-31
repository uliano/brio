// test_st_fdcan_v1 (stm32g0) - the suite of ST's FDCAN, version 1, on an STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/fdcan_v1_suite.hpp; the driver under test is brio/st/fdcan_v1.hpp
// through this family's table (brio/stm32g0/fdcan.hpp). This file states the
// two pads, the kernel clock and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32g0.hpp).
//
// NO WIRE. The node is FDCAN1, its receive pad PC4 and its transmit pad PC5,
// or PD0 and PD1 on the LQFP48, which does not bond the first two; all AF3
// (DS13560 tables 17 and 18). Nothing may be connected to the receive pad:
// its pull is the bus of the letters that need one. The far end of a wire on
// the transmit pad must drive nothing.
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
#include "stm32g0/fdcan.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Fdcan;

    static constexpr uint8_t node = 1;
    /// The LQFP48 does not bond PC4 and PC5.
    static constexpr bool on_port_d = package == Package::lqfp48;
    static constexpr PinSel rx = on_port_d ? PinSel{'D', 0, PinFunction::af3} : PinSel{'C', 4, PinFunction::af3};
    static constexpr PinSel tx = on_port_d ? PinSel{'D', 1, PinFunction::af3} : PinSel{'C', 5, PinFunction::af3};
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
    Suite::letters();
    Desk::serve();
}
