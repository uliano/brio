// test_st_harness (stm32g0) - the suite that checks the wires of an STM32G0
// board, before any other is run.
//
// The letters, how a wire is walked and why no pad is driven into a short are
// test/st/harness_suite.hpp; the wires are the board's table
// (test/st/nets_stm32g0.hpp), and this program names none of them. The clock,
// the counter and the console are the family's desk
// (test/st/desk_stm32g0.hpp).
//
// What it finds wrong it says by the pads: "one end: PB3", "apart from it:
// PB13" is a jumper to put back. The wires of the ten nets are in place, and
// what another suite alone needs beside them is out, but for letter e, which
// says whether it is in.
//
// build: boards = g0b1cb,g0b1re,g071rb
// build: monitor_speed = 115200

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/harness_suite.hpp"
#include "../../../test/st/nets_stm32g0.hpp"

namespace {

struct Desk : brio::Stm32g0Desk {
    using Chip = brio::Stm32g0Gpio;
    using Nets = brio::Nets;
};
using Suite = brio::HarnessSuite<Desk>;

} // namespace

extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_harness - the wires of an STM32G0 board");
    Desk::Nets::rest();
    Suite::letters();
    Desk::serve();
}
