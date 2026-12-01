// 250 MHz is every RM0481 class's ceiling (table 48's VOS0 column).
// mcu: stm32h562xx stm32h523xx stm32h543xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 260'000'000, 8'000'000>;
void f() { (void)C::init(); }
