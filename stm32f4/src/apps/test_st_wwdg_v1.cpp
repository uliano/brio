// test_st_wwdg_v1 (stm32f4) - the suite of ST's system window watchdog on an
// STM32F4, whose block is version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/wwdg_v1_suite.hpp; the driver under test is brio/st/wwdg_v1.hpp
// through this family's table (brio/stm32f4/reset.hpp). This file states the
// bus clock and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32f4.hpp).
//
// NOTHING TO WIRE. `z` never starts the watchdog. t, w and f are run by name,
// reset the board once or twice each and go on by themselves; a debugger that
// halts the core meanwhile spoils their times.
//
// build: boards = f429zi,f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/desk_reboot.hpp"
#include "../../../test/st/wwdg_v1_suite.hpp"
#include "stm32f4/reset.hpp"

namespace {

using namespace brio;

struct Desk : StRebootDesk<Stm32f4Desk, Reset, ResetFlag> {
    using Chip = Stm32f4Wwdg;
    /// PCLK1, a quarter of the core's clock at 180 MHz.
    static constexpr uint32_t bus_hz = Clock::pclk1_hz;
};

using Suite = WwdgV1Suite<Desk>;

} // namespace

extern "C" void WWDG_IRQHandler() { Suite::isr(); }
#if defined(STM32F446xx)
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_wwdg_v1 - ST's system window watchdog, version 1, on an STM32F4");
    Suite::letters();
    Suite::resume();
    Desk::serve();
}
