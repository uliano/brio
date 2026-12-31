// test_st_gpio_v2 (stm32h5) - the suite of ST's GPIO port, version 2, on an
// STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/gpio_v2_suite.hpp; the driver under test is brio/st/gpio_v2.hpp
// through this family's table (brio/stm32h5/pin.hpp). This file states the pads
// and the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32h5.hpp).
//
// THE WIRE. One jumper, PC6 to PA3, with no pull-up on it and nothing else.
// The board's other jumpers may stay: no letter takes a pad of theirs.
//
// THE FREE PADS, with nothing connected: PC1 to PC4 (the set), PB1 and PB8 (a
// pin of 0 to 7 and one of 8 to 15), PC5 (the one letter k freezes). Both
// packages of the STM32H562 bond them (DS14258 figures 5 and 8). The LQFP48 of
// the STM32H523 has no PC0 to PC12: a board of that part needs other pads. The
// console is the board's (boards/<type>/board.hpp).
//
// Letter a judges what the registers held when the program started, so the
// board is reset, not only restarted by a debugger, before it. Letter k
// freezes one pad until the next reset; run again, it judges what the lock
// holds and skips the key.
//
// build: boards = h562rg,h562vg
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/gpio_v2_suite.hpp"

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Gpio;
    using Sel = PinSel;
    static constexpr Sel near{'C', 6}, far{'A', 3};
    static constexpr Sel low{'B', 1}, high{'B', 8};
    static constexpr char group_port = 'C';
    static constexpr uint16_t group = 0x001E;
    static constexpr Sel lock{'C', 5};
};

using Suite = GpioV2Suite<Desk>;

} // namespace

extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Suite::note_reset();
    Desk::begin("test_st_gpio_v2 - ST's GPIO, version 2, on an STM32H5");
    Suite::letters();
    Desk::serve();
}
