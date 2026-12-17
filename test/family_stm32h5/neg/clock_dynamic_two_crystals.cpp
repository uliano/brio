// Rule e: one HSE across the pack - one rate, one mode of its pins.
// mcu: stm32h562xx@64 stm32h523xx
// expect: one HSE across the pack
#include "stm32h5/clock.hpp"
using Top = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Other = brio::Clock<brio::ClockSource::hse, 24'000'000, 24'000'000>;
using Sys = brio::DynamicClock<brio::Rates<Top, Other>>;
bool f() { return Sys::init(); }
