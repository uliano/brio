// In range 2 the HSE itself is at most 26 MHz (DS12288 table 39), even
// when the PLL divides it down to a rate range 2 allows.
// mcu: stm32g474xx
// expect: the HSE is at most 26 MHz in range 2
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 24'000'000, brio::PowerRegime::range2, 32'000'000>;
void f() { (void)C::init(); }
