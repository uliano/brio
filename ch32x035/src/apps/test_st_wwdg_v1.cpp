// test_st_wwdg_v1 (ch32x035) - the suite of the window watchdog on a
// CH32X035, whose block is ST's version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/wwdg_v1_suite.hpp; the driver under test is brio/st/wwdg_v1.hpp
// through this family's table (brio/ch32x035/watchdog.hpp). This file states
// the bus clock and the vectors; the clock, the counter and the console are
// the family's desk (test/st/desk_ch32x035.hpp).
//
// NOTHING TO WIRE. In `z`, letters d and e start the watchdog, because its
// counter stands still until then, and stop it through the block's own reset
// line. t, w and f are run by name, reset the board once or twice each and go
// on by themselves; a debugger that halts the core meanwhile spoils the times.
//
// build: boards = x035f8
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32x035.hpp"
#include "../../../test/st/desk_reboot_ch32x035.hpp"
#include "../../../test/st/wwdg_v1_suite.hpp"
#include "ch32x035/watchdog.hpp"

namespace {

using namespace brio;

struct Desk : Ch32x035RebootDesk {
    using Chip = Ch32x035Wwdg;
    /// HCLK: the block hangs from it with no divider between
    /// (CH32X035RM 6.2).
    static constexpr uint32_t bus_hz = Clock::hz;
};

using Suite = WwdgV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(wwdg_handler) { Suite::isr(); }
BRIO_CH32_VECTOR(usart2_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_wwdg_v1 - the window watchdog, ST's version 1, on a CH32X035");
    Suite::letters();
    Suite::resume();
    Desk::serve();
}
