// test_st_wwdg_v1 (ch32vx03) - the suite of the window watchdog on a
// CH32V203 or a CH32V303, whose block is ST's version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/wwdg_v1_suite.hpp; the driver under test is brio/st/wwdg_v1.hpp
// through this family's table (brio/ch32vx03/watchdog.hpp). This file states
// the bus clock and the vectors; the clock, the counter and the console are
// the family's desk (test/st/desk_ch32vx03.hpp).
//
// NOTHING TO WIRE. In `z`, letters d and e start the watchdog, because its
// counter stands still until then, and stop it through the block's own reset
// line. t, w and f are run by name, reset the board once or twice each and go
// on by themselves; a debugger that halts the core meanwhile spoils the times.
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32vx03.hpp"
#include "../../../test/st/desk_reboot.hpp"
#include "../../../test/st/wwdg_v1_suite.hpp"
#include "ch32vx03/reset.hpp"
#include "ch32vx03/watchdog.hpp"

namespace {

using namespace brio;

struct Desk : StRebootDesk<Ch32vx03Desk, Reset, ResetFlag> {
    using Chip = Ch32vx03Wwdg;
    /// PCLK1, half the core's clock at 144 MHz.
    static constexpr uint32_t bus_hz = Clock::pclk1_hz;
};

using Suite = WwdgV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(wwdg_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_wwdg_v1 - the window watchdog, ST's version 1, on a CH32V203 or CH32V303");
    Suite::letters();
    Suite::resume();
    Desk::serve();
}
