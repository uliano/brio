// test_st_fdcan_v1 (stm32h5) - the suite of ST's FDCAN, version 1, on an STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/fdcan_v1_suite.hpp; the driver under test is brio/st/fdcan_v1.hpp
// through this family's table (brio/stm32h5/fdcan.hpp). This file states the
// two pads, the kernel clock and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32h5.hpp).
//
// NO WIRE. The node is FDCAN1, its receive pad PB8 and its transmit pad PB7,
// both AF9. PB8 is bare by the board's table (test/st/nets_stm32h5.hpp): its
// pull is the bus of the letters that need one. PB7 is the near end of the net
// `sda`, whose other pads are released and whose pull-up does no harm.
// The STM32H562 has this instance alone, so the letters of two nodes are not
// there, and the letter of what the instances share skips the part that
// needs a second one; the STM32H523 has it.
//
// THE KERNEL CLOCK is the board's crystal of 8 MHz, the source the selector
// holds after a reset: 1 Mbit/s is 8 of its periods, and the fastest data
// rate is 2 Mbit/s, 4 of them.
//
// The console is USART1 on PA9 (TX) and PA10 (RX), 115200 baud.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/fdcan_v1_suite.hpp"
#include "../../../test/st/nets_stm32h5.hpp"
#include "stm32h5/fdcan.hpp"

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Fdcan;

    static constexpr uint8_t node = 1;
    static constexpr PinSel rx = Nets::bare('B', 8, PinFunction::af9);
    static constexpr PinSel tx = Nets::near(Net::sda, PinFunction::af9);
    static constexpr FdcanClock kernel = FdcanClock::hse;
    static constexpr uint32_t kernel_hz = fdcan_kernel_hz<Clock>(kernel);

    /// No two instances share a wire here: the letters of two nodes are out.
    static constexpr uint8_t left = 0;
    static constexpr uint8_t right = 0;

    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;
};

using Suite = FdcanV1Suite<Desk>;

} // namespace

extern "C" void FDCAN1_IT0_IRQHandler() { Suite::isr(0); }
extern "C" void FDCAN1_IT1_IRQHandler() { Suite::isr(1); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_fdcan_v1 - ST's FDCAN, version 1, on an STM32H5");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
