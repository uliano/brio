// Rule c: PLL1 stops in every switch, so no rate of a pack runs its Q or
// R output for a peripheral.
// mcu: stm32h562xx@64 stm32h523xx
// expect: no rate of the pack runs PLL1's Q or R
#include "stm32h5/clock.hpp"
using Top = brio::Clock<brio::ClockSource::pll_hse, 240'000'000, 8'000'000, brio::HseMode::crystal,
                        brio::PllOutputs{.pll1_q = 48'000'000}>;
using Low = brio::Clock<brio::ClockSource::hsi, 32'000'000>;
using Sys = brio::DynamicClock<brio::Rates<Top, Low>>;
bool f() { return Sys::init(); }
