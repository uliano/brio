// An HSE root needs its rate.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 250'000'000>;
void f() { (void)C::init(); }
