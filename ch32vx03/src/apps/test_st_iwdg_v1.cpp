// test_st_iwdg_v1 (ch32vx03) - the suite of the independent watchdog on a
// CH32V203 or a CH32V303, whose block is ST's version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/iwdg_v1_suite.hpp; the driver under test is brio/st/iwdg_v1.hpp
// through this family's table (brio/ch32vx03/watchdog.hpp). This file states
// the data sheets' range of the oscillator and how it is started and the
// vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_ch32vx03.hpp).
//
// NOTHING TO WIRE. `z` never starts the watchdog. t and f are run by name,
// reset the board two or three times each and go on by themselves; a
// debugger that halts the core meanwhile spoils their times.
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32vx03.hpp"
#include "../../../test/st/desk_reboot.hpp"
#include "../../../test/st/iwdg_v1_suite.hpp"
#include "ch32vx03/reset.hpp"
#include "ch32vx03/watchdog.hpp"

namespace {

using namespace brio;

struct Desk : StRebootDesk<Ch32vx03Desk, Reset, ResetFlag> {
    using Chip = Ch32vx03Iwdg;

    /// CH32V203 data sheet V2.8 table 4-14, CH32V303 data sheet V3.5 table
    /// 4-15, by part (brio/ch32vx03/parts/).
    static constexpr uint32_t lsi_low_hz = device::lsi_min_hz;
    static constexpr uint32_t lsi_high_hz = device::lsi_max_hz;
    /// The same tables: 5 ms typical from the enable to the first edge with
    /// the LSE stopped, no maximum given. Twice the typical is allowed.
    static constexpr uint32_t lsi_start_us = 10'000;
    /// A keyed write crosses with the oscillator running and never without
    /// it, whether the watchdog has started or not.
    static bool oscillator_on() { return Rcc::lsi_start(); }
};

using Suite = IwdgV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_iwdg_v1 - the independent watchdog, ST's version 1, on a CH32V203 or CH32V303");
    Suite::letters();
    Suite::resume();
    Desk::serve();
}
