// test_st_harness (stm32h5) - the suite that checks the wires of an STM32H5
// board, before any other is run.
//
// The letters, how a wire is walked and why no pad is driven into a short are
// test/st/harness_suite.hpp; the wires are the board's table
// (test/st/nets_stm32h5.hpp), and this program names none of them. The clock,
// the counter and the console are the family's desk
// (test/st/desk_stm32h5.hpp).
//
// What it finds wrong it says by the pads: "one end: PB3", "apart from it:
// PB13" is a jumper to put back. The wires of the ten nets are in place, and
// what another suite alone needs beside them is out, but for letter e, which
// says whether it is in.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/harness_suite.hpp"
#include "../../../test/st/nets_stm32h5.hpp"

namespace {

struct Desk : brio::Stm32h5Desk {
    using Chip = brio::Stm32h5Gpio;
    using Nets = brio::Nets;
};
using Suite = brio::HarnessSuite<Desk>;

} // namespace

extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_harness - the wires of an STM32H5 board");
    Desk::Nets::rest();
    Suite::letters();
    Desk::serve();
}
