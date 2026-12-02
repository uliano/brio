// The RNG on PLL1's Q output under a Clock type that does not ask for it:
// refused.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
#include "stm32h5/rng.hpp"
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
bool f() { return brio::Rng::init<brio::RngClock::pll1_q>(SysClock{}); }
