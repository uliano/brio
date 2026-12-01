// The HSE through RTCPRE stops in Stop (RM0481 11.8.45): the timed site
// takes the LSE or the LSI.
// mcu: stm32h562xx
#include "stm32h5/sleep.hpp"
using Clk = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Site = brio::Stm32h5TimedSleepSite<brio::Stm32h5Platform<>, Clk,
                                         brio::TimedSleepConfig{brio::RtcClockSource::hse, 1'000'000u, false}>;
bool f() { return Site::init(); }
