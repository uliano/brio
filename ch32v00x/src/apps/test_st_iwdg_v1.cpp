// test_st_iwdg_v1 (ch32v00x) - the suite of the independent watchdog on a
// CH32V006 or a CH32V003, whose block is ST's version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/iwdg_v1_suite.hpp; the driver under test is brio/st/iwdg_v1.hpp
// through this family's table (brio/ch32v00x/reset.hpp). This file states
// the data sheets' range of the oscillator and the vectors; the clock, the
// counter and the console are the family's desk (test/st/desk_ch32v00x.hpp).
//
// NOTHING TO WIRE. `z` never starts the watchdog. t and f are run by name,
// reset the board two or three times each and go on by themselves; a
// debugger that halts the core meanwhile spoils their times.
//
// build: boards = v006k8,v006f8,v003f4
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32v00x.hpp"
#include "../../../test/st/desk_reboot.hpp"
#include "../../../test/st/iwdg_v1_suite.hpp"
#include "ch32v00x/reset.hpp"

namespace {

using namespace brio;

struct Desk : StRebootDesk<Ch32v00xDesk, Reset, ResetFlag> {
    using Chip = Ch32v00xIwdg;

    /// Table 3-12 of either data sheet: the CH32V003's V1.6, the CH32V006's
    /// V2.0. The oscillator is ready within tens of microseconds of its
    /// enable, well inside the suite's own allowance.
    static constexpr uint32_t lsi_low_hz = device::part == Ch32Part::v003 ? 100'000 : 90'000;
    static constexpr uint32_t lsi_high_hz = device::part == Ch32Part::v003 ? 150'000 : 172'000;
};

using Suite = IwdgV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_iwdg_v1 - the independent watchdog, ST's version 1, on a CH32V00x");
    Suite::letters();
    Suite::resume();
    Desk::serve();
}
