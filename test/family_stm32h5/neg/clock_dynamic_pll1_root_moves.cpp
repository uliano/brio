// Rule d: PLL1SRC takes a write only while every PLL is off (RM0481
// 11.8.7), and a switch never stops PLL2: with PLL2 running, PLL1 on the
// HSE at one rate and on the HSI at another is REFUSED.
// mcu: stm32h562xx@64 stm32h523xx
// expect: every rate of the pack runs PLL1 from one root
#include "stm32h5/clock.hpp"
constexpr brio::PllOutputs k{.pll2_q = 50'000'000, .pll2_root = brio::PllRoot::hse};
using Top = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal, k>;
using Other = brio::Clock<brio::ClockSource::pll_hsi, 200'000'000, 8'000'000, brio::HseMode::crystal, k>;
using Sys = brio::DynamicClock<brio::Rates<Top, Other>>;
bool f() { return Sys::init(); }
