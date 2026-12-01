// The HSE takes 4..50 MHz (DS14258 table 42).
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::hse, 60'000'000, 60'000'000, brio::HseMode::bypass>;
void f() { (void)C::init(); }
