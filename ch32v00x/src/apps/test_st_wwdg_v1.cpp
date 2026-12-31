// test_st_wwdg_v1 (ch32v00x) - the suite of the window watchdog on a
// CH32V006 or a CH32V003, whose block is ST's version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/wwdg_v1_suite.hpp; the driver under test is brio/st/wwdg_v1.hpp
// through this family's table (brio/ch32v00x/reset.hpp). This file states
// the bus clock and the vectors; the clock, the counter and the console are
// the family's desk (test/st/desk_ch32v00x.hpp).
//
// NOTHING TO WIRE. In `z`, letters d and e start the watchdog, because its
// counter stands still until then, and stop it through the block's own reset
// line. t, w and f are run by name, reset the board once or twice each and go
// on by themselves; a debugger that halts the core meanwhile spoils the times.
//
// build: boards = v006k8,v006f8,v003f4
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32v00x.hpp"
#include "../../../test/st/desk_reboot.hpp"
#include "../../../test/st/wwdg_v1_suite.hpp"
#include "ch32v00x/reset.hpp"

namespace {

using namespace brio;

struct Desk : StRebootDesk<Ch32v00xDesk, Reset, ResetFlag> {
    using Chip = Ch32v00xWwdg;
    /// HCLK: the block hangs from it with no divider between
    /// (CH32V003RM 5.2, CH32V00XRM 5.2).
    static constexpr uint32_t bus_hz = Clock::hz;
};

using Suite = WwdgV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(wwdg_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_wwdg_v1 - the window watchdog, ST's version 1, on a CH32V00x");
    Suite::letters();
    Suite::resume();
    Desk::serve();
}
