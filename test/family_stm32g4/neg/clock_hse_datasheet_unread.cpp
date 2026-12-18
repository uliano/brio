// The HSE undivided on a part whose data sheet was not read: refused by
// name, as the PLL is.
// mcu: stm32g441xx stm32g484xx stm32g4a1xx
// expect: this part's data sheet was not read
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::hse, 8'000'000, brio::PowerRegime::range1, 8'000'000>;
void f() { (void)C::init(); }
