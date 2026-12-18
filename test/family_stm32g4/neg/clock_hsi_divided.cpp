// The hsi root runs the HSI16 undivided: 8 MHz is not a rate this task builds.
// mcu: stm32g474xx
// expect: the hsi root runs 16 MHz undivided
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::hsi, 8'000'000>;
void f() { (void)C::init(); }
