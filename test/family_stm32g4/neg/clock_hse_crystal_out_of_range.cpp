// A 3 MHz crystal is below the HSE oscillator's 4..48 MHz (DS12288 table 41).
// mcu: stm32g474xx
// expect: an HSE crystal is 4..48 MHz
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::hse, 3'000'000, brio::PowerRegime::range1, 3'000'000>;
void f() { (void)C::init(); }
