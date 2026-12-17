// The RNG on PLL1's Q output under a DynamicClock: no rate of a pack runs
// PLL1's Q (rule c, every switch stops PLL1), so the pack's pll1_q_hz is 0
// and the RNG's own assert refuses it.
// mcu: stm32h562xx
// expect: does not run PLL1's Q output
#include "stm32h5/clock.hpp"
#include "stm32h5/rng.hpp"
using Top = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Low = brio::Clock<brio::ClockSource::hsi, 32'000'000>;
using SysClock = brio::DynamicClock<brio::Rates<Top, Low>>;
bool f() { return brio::Rng::init<brio::RngClock::pll1_q>(SysClock{}); }
