// 22 MHz from an 8 MHz crystal in range 2: the only ratios are VCOs of 132
// (R 6) and 176 MHz (R 8), past range 2's 128 MHz (DS12288 table 46); the
// same rate in range 1 compiles. The range 2 VCO ceiling is what refuses it.
// mcu: stm32g474xx
// expect: no exact PLL ratio
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 22'000'000, brio::PowerRegime::range2, 8'000'000>;
void f() { (void)C::init(); }
