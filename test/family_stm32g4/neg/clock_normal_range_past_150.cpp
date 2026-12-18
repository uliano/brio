// Range 1 in normal mode stops at 150 MHz (RM0440 6.1.5): 160 MHz named
// in range 1 without boost is refused, not quietly boosted.
// mcu: stm32g474xx
// expect: above the range's ceiling
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 160'000'000, brio::PowerRegime::range1, 8'000'000>;
void f() { (void)C::init(); }
