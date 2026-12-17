// Rule e, the pins: a crystal at one rate and a bypassed clock at another
// is two boards.
// mcu: stm32h562xx@64 stm32h523xx
// expect: one HSE across the pack
#include "stm32h5/clock.hpp"
using Top = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Other = brio::Clock<brio::ClockSource::hse, 8'000'000, 8'000'000, brio::HseMode::bypass_digital>;
using Sys = brio::DynamicClock<brio::Rates<Top, Other>>;
bool f() { return Sys::init(); }
