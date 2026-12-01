// SVOS5 forces the flash into low-power mode (RM0481 10.11.1): a Stop price
// that says otherwise is refused.
// mcu: stm32h562xx
#include "stm32h5/sleep.hpp"
using Clk = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Site = brio::Stm32h5SleepSite<Clk, brio::Ticker, brio::StopConfig{brio::StopScale::svos5, false, 0u}>;
bool f() { return Site::arm(brio::SleepDepth::standby); }
