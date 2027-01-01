// test_st_gpio_v2 (stm32h5) - the suite of ST's GPIO port, version 2, on an
// STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/gpio_v2_suite.hpp; the driver under test is brio/st/gpio_v2.hpp
// through this family's table (brio/stm32h5/pin.hpp). This file states the pads
// and the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32h5.hpp).
//
// THE WIRE is the net `rx_tx` of the board's table (test/st/nets_stm32h5.hpp),
// PC6 to PA3, which has no pull-up. The other nets may stay: no letter takes a
// pad of theirs.
//
// THE FREE PADS, bare by the same table: PC1 to PC4 (the set), PB1 and PB8 (a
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
#include "../../../test/st/nets_stm32h5.hpp"

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Gpio;
    using Sel = PinSel;
    static constexpr Sel near = Nets::far(Net::rx_tx), far = Nets::near(Net::rx_tx);
    static constexpr Sel low = Nets::bare('B', 1), high = Nets::bare('B', 8);
    static constexpr char group_port = 'C';
    static constexpr uint16_t group = Nets::bare_set('C', 1, 2, 3, 4);
    static constexpr Sel lock = Nets::bare('C', 5);
};

using Suite = GpioV2Suite<Desk>;

} // namespace

extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Suite::note_reset();
    Desk::begin("test_st_gpio_v2 - ST's GPIO, version 2, on an STM32H5");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
