// One HSE across the pack, the pins: a crystal at one rate and an external
// clock at another is two boards.
// mcu: stm32g474xx
// expect: one HSE across the pack
#include "stm32g4/clock.hpp"
using Top = brio::Clock<brio::ClockSource::pll_hse, 170'000'000, brio::PowerRegime::range1_boost, 8'000'000>;
using Other = brio::Clock<brio::ClockSource::hse, 8'000'000, brio::PowerRegime::range1, 8'000'000, brio::HseMode::bypass>;
using Hsi = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
using Sys = brio::DynamicClock<brio::Rates<Top, Other, Hsi>>;
bool f() { return Sys::init(); }
