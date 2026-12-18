// 169.999 MHz has no exact PLL ratio from an 8 MHz crystal.
// mcu: stm32g474xx
// expect: no exact PLL ratio
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 169'999'000, brio::PowerRegime::range1_boost, 8'000'000>;
void f() { (void)C::init(); }
