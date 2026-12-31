// test_st_wwdg_v1 (stm32h5) - the suite of ST's system window watchdog on an
// STM32H5, whose block is version 2.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/wwdg_v1_suite.hpp; the driver under test is brio/st/wwdg_v1.hpp
// through this family's table (brio/stm32h5/reset.hpp). This file states the
// bus clock and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32h5.hpp).
//
// NOTHING TO WIRE. `z` never starts the watchdog. t, w and f are run by name,
// reset the board once or twice each and go on by themselves; a debugger that
// halts the core meanwhile spoils their times.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/desk_reboot.hpp"
#include "../../../test/st/wwdg_v1_suite.hpp"
#include "stm32h5/reset.hpp"

namespace {

using namespace brio;

struct Desk : StRebootDesk<Stm32h5Desk, Reset, ResetFlag> {
    using Chip = Stm32h5Wwdg;
    /// PCLK1, which the clock task keeps at HCLK.
    static constexpr uint32_t bus_hz = Clock::pclk1_hz;
};

using Suite = WwdgV1Suite<Desk>;

} // namespace

extern "C" void WWDG_IRQHandler() { Suite::isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_wwdg_v1 - ST's system window watchdog, version 2, on an STM32H5");
    Suite::letters();
    Suite::resume();
    Desk::serve();
}
