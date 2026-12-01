// On a tickless timebase the deadline's wake is the LPTIM's, and RM0481
// table 108 promises a peripheral's wake at SVOS3 only: a Stop price at
// SVOS5 is refused.
// mcu: stm32h562xx
#include "stm32h5/lptim_ticker.hpp"
#include "stm32h5/sleep.hpp"
using Clk = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Site = brio::Stm32h5SleepSite<Clk, brio::LptimTicker<>, brio::stop_fast, brio::stop_low_power>;
bool f() { return Site::arm(brio::SleepDepth::deep); }
