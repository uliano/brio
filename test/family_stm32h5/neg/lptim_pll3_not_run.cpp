// LPTIM1 on PLL3's R output, checked against a Clock type that does not run
// it: refused.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
#include "stm32h5/lptim.hpp"
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
uint32_t f() { return brio::Lptim<1>::kernel_clock<brio::LptimClock::pll3_r>(SysClock{}); }
