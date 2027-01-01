// test_st_harness (stm32f4) - the suite that checks the wires of an STM32F4
// board, before any other is run.
//
// The letters, how a wire is walked and why no pad is driven into a short are
// test/st/harness_suite.hpp; the wires are the board's table
// (test/st/nets_stm32f4.hpp), and this program names none of them. The clock,
// the counter and the console are the family's desk
// (test/st/desk_stm32f4.hpp).
//
// What it finds wrong it says by the pads: "one end: PB3", "apart from it:
// PB13" is a jumper to put back. The wires of the ten nets are in place, and
// what another suite alone needs beside them is out, but for letter e, which
// says whether it is in.
//
// build: boards = f446re,f411ce,f469ni,f429zi
// build: monitor_speed = 115200

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/harness_suite.hpp"
#include "../../../test/st/nets_stm32f4.hpp"

namespace {

struct Desk : brio::Stm32f4Desk {
    using Chip = brio::Stm32f4Gpio;
    using Nets = brio::Nets;
};
using Suite = brio::HarnessSuite<Desk>;

} // namespace

#if defined(STM32F411xE) || defined(STM32F429xx)
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_harness - the wires of an STM32F4 board");
    Desk::Nets::rest();
    Suite::letters();
    Desk::serve();
}
