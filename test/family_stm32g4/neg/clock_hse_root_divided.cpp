// The hse root runs the HSE's rate undivided: SYSCLK 4 MHz from an 8 MHz
// crystal is not a rate this task builds.
// mcu: stm32g474xx
// expect: the hse root runs the HSE rate undivided
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::hse, 4'000'000, brio::PowerRegime::range1, 8'000'000>;
void f() { (void)C::init(); }
