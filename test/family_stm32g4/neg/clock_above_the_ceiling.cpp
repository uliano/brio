// 170 MHz is range 1 boost's ceiling (RM0440 6.1.5, table 9).
// mcu: stm32g474xx stm32g431xx stm32g491xx
// expect: above the range's ceiling
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 180'000'000, brio::PowerRegime::range1_boost, 8'000'000>;
void f() { (void)C::init(); }
