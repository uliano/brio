// The timed site repairs a timebase that stops in Stop; a tickless
// platform's keeps counting and takes the plain site.
// mcu: stm32h562xx
#include "stm32h5/lptim_ticker.hpp"
#include "stm32h5/sleep.hpp"
using Clk = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
using P = brio::Stm32h5Platform<brio::LptimTicker<>>;
bool f() { return brio::Stm32h5TimedSleepSite<P, Clk>::init(); }
