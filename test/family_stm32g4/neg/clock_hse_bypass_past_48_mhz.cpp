// An external clock on OSC_IN is at most 48 MHz (DS12288 table 39); 50 MHz
// in bypass is refused, the crystal's 4..48 MHz check not applying to it.
// mcu: stm32g474xx
// expect: an external HSE clock is at most 48 MHz
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 150'000'000, brio::PowerRegime::range1, 50'000'000,
                      brio::HseMode::bypass>;
void f() { (void)C::init(); }
