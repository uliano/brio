// test_st_fdcan_v1 (stm32g4) - the suite of ST's FDCAN, version 1, on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/fdcan_v1_suite.hpp; the driver under test is brio/st/fdcan_v1.hpp
// through this family's table (brio/stm32g4/fdcan.hpp). This file states the
// two pads, the kernel clock and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32g4.hpp).
//
// NO WIRE. The node is FDCAN3, its receive pad PB3 and its transmit pad PB4,
// both AF11 (DS12288 table 13): the pads of FDCAN1 are the USB connector's and
// the boot key's on this board, and PB12, where FDCAN2 receives, is on a net.
// PB3 is bare by the board's table (test/st/nets_stm32g4.hpp): its pull is the
// bus of the letters that need one. PB4 is on the net `tx_rx`, whose other pads
// are released.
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
#include "../../../test/st/nets_stm32g4.hpp"
#include "stm32g4/fdcan.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Fdcan;

    static constexpr uint8_t node = 3;
    static constexpr PinSel rx = Nets::bare('B', 3, PinFunction::af11);
    static constexpr PinSel tx = Nets::third(Net::tx_rx, PinFunction::af11);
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

extern "C" void FDCAN3_IT0_IRQHandler() { Suite::isr(0); }
extern "C" void FDCAN3_IT1_IRQHandler() { Suite::isr(1); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_fdcan_v1 - ST's FDCAN, version 1, on an STM32G4");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
