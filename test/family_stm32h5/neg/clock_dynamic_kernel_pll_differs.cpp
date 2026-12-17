// Rule b: every rate runs PLL2 and PLL3 alike, root as resolved. A root
// left at `system` is the HSE on a `pll_hse` rate and the HSI on an `hsi`
// one, so the two rates below run PLL2 from two roots: REFUSED, the
// message naming the remedy (.pll2_root = brio::PllRoot::hse).
// mcu: stm32h562xx@64 stm32h523xx
// expect: name it in every rate's PllOutputs
#include "stm32h5/clock.hpp"
constexpr brio::PllOutputs k{.pll2_q = 50'000'000};
using Top = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal, k>;
using Low = brio::Clock<brio::ClockSource::hsi, 32'000'000, 8'000'000, brio::HseMode::crystal, k>;
using Sys = brio::DynamicClock<brio::Rates<Top, Low>>;
bool f() { return Sys::init(); }
