// No exact integer PLL1 ratio for 249.999 MHz from an 8 MHz crystal.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 249'999'000, 8'000'000>;
void f() { (void)C::init(); }
