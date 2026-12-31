// test_st_iwdg_v1 (stm32h5) - the suite of ST's independent watchdog on an
// STM32H5, whose block is version 3.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/iwdg_v1_suite.hpp; the driver under test is brio/st/iwdg_v1.hpp
// through this family's table (brio/stm32h5/reset.hpp). This file states the
// data sheet's range of the oscillator and the vectors; the
// clock, the counter and the console are the family's desk
// (test/st/desk_stm32h5.hpp).
//
// NOTHING TO WIRE. `z` never starts the watchdog. t, f, w and e are run by
// name, reset the board two or three times each and go on by themselves; a
// debugger that halts the core meanwhile spoils their times.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/desk_reboot.hpp"
#include "../../../test/st/iwdg_v1_suite.hpp"
#include "stm32h5/reset.hpp"

namespace {

using namespace brio;

struct Desk : StRebootDesk<Stm32h5Desk, Reset, ResetFlag> {
    using Chip = Stm32h5Iwdg;

    /// DS14258 table 47 (STM32H562), DS14540 table 45 (STM32H523), over the
    /// whole range of supply and temperature.
    static constexpr uint32_t lsi_low_hz = 29'400;
    static constexpr uint32_t lsi_high_hz = 33'600;
    static bool lsi_on() {
        Rcc::lsi_enable(true);
        return wait_until<Ruler>([] { return Rcc::lsi_ready(); }, 2'000);
    }
};

using Suite = IwdgV1Suite<Desk>;

} // namespace

extern "C" void IWDG_IRQHandler() { Suite::isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_iwdg_v1 - ST's independent watchdog, version 3, on an STM32H5");
    Suite::letters();
    Suite::resume();
    Desk::serve();
}
