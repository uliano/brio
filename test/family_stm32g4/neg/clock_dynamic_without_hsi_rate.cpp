// Every pack names the HSI16's rate: the clock security system falls to
// the HSI16 (RM0440 7.2.9), and a switch whose entry and way back both
// fail parks there; a pack without it could not say where the clock is
// afterwards, so the pack itself is REFUSED.
// mcu: stm32g474xx
// expect: must name the HSI16's rate
#include "stm32g4/clock.hpp"
using Top = brio::Clock<brio::ClockSource::pll_hse, 170'000'000, brio::PowerRegime::range1_boost, 8'000'000>;
using Mid = brio::Clock<brio::ClockSource::pll_hse, 26'000'000, brio::PowerRegime::range2, 8'000'000>;
using Sys = brio::DynamicClock<brio::Rates<Top, Mid>>;
bool f() { return Sys::init(); }
