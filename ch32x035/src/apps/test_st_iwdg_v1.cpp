// test_st_iwdg_v1 (ch32x035) - the suite of the independent watchdog on a
// CH32X035, whose block is ST's version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/iwdg_v1_suite.hpp; the driver under test is brio/st/iwdg_v1.hpp
// through this family's table (brio/ch32x035/watchdog.hpp). This file states
// the data sheets' range of the oscillator and the vectors; the clock, the
// counter and the console are the family's desk (test/st/desk_ch32x035.hpp).
//
// NOTHING TO WIRE. `z` never starts the watchdog. t and f are run by name,
// reset the board two or three times each and go on by themselves; a
// debugger that halts the core meanwhile spoils their times.
//
// build: boards = x035f8
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32x035.hpp"
#include "../../../test/st/desk_reboot_ch32x035.hpp"
#include "../../../test/st/iwdg_v1_suite.hpp"
#include "ch32x035/watchdog.hpp"

namespace {

using namespace brio;

struct Desk : Ch32x035RebootDesk {
    using Chip = Ch32x035Iwdg;

    /// The watchdog's clock is the HSI over 1024 (CH32X035RM 5.2.1), so its
    /// range is the HSI's: -2.6 to +2.2 % over the whole range of
    /// temperature (CH32X035 data sheet table 3-9). The HSI is the core's own
    /// clock here: it never starts late.
    static constexpr uint32_t lsi_low_hz = iwdg_clock_hz / 1000u * 974u;
    static constexpr uint32_t lsi_high_hz = iwdg_clock_hz / 1000u * 1022u + 1022u;
};

using Suite = IwdgV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(usart2_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_iwdg_v1 - the independent watchdog, ST's version 1, on a CH32X035");
    Suite::letters();
    Suite::resume();
    Desk::serve();
}
