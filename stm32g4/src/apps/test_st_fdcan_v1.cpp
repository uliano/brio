// test_st_fdcan_v1 (stm32g4) - the suite of ST's FDCAN, version 1, on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/fdcan_v1_suite.hpp; the driver under test is brio/st/fdcan_v1.hpp
// through this family's table (brio/stm32g4/fdcan.hpp). This file states the
// two pads, the kernel clock and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32g4.hpp).
//
// NO WIRE. The node is FDCAN2, its receive pad PB12 and its transmit pad
// PB13, both AF9 (DS12288 table 13): the pads of FDCAN1 are the USB
// connector's and the boot key's on this board. Nothing may be connected to
// PB12: its pull is the bus of the letters that need one. The far end of a
// wire on PB13 must drive nothing.
//
// THE KERNEL CLOCK is PCLK1, 170 MHz.
//
// The console is USART2 on PA2 (TX) and PA3 (RX), 115200 baud.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/fdcan_v1_suite.hpp"
#include "stm32g4/fdcan.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Fdcan;

    static constexpr uint8_t node = 2;
    static constexpr PinSel rx{'B', 12, PinFunction::af9};
    static constexpr PinSel tx{'B', 13, PinFunction::af9};
    static constexpr FdcanClock kernel = FdcanClock::pclk;
    static constexpr uint32_t kernel_hz = Clock::pclk1_hz;

    /// No two instances share a wire here: the letters of two nodes are out.
    static constexpr uint8_t left = 0;
    static constexpr uint8_t right = 0;

    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;
};

using Suite = FdcanV1Suite<Desk>;

} // namespace

extern "C" void FDCAN2_IT0_IRQHandler() { Suite::isr(0); }
extern "C" void FDCAN2_IT1_IRQHandler() { Suite::isr(1); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_fdcan_v1 - ST's FDCAN, version 1, on an STM32G4");
    Suite::letters();
    Desk::serve();
}
