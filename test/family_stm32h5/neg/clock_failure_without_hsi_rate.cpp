// The clock security system falls to the HSI: a pack that names no `hsi`
// rate could not say where the clock is after a failure, so its failure
// body is REFUSED.
// mcu: stm32h562xx@64 stm32h523xx
// expect: must name that rate
#include "stm32h5/clock.hpp"
using Top = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Mid = brio::Clock<brio::ClockSource::pll_hse, 100'000'000, 8'000'000>;
using Sys = brio::DynamicClock<brio::Rates<Top, Mid>>;
bool f() { return Sys::failure_isr(); }
