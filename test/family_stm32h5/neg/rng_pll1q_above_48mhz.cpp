// The RNG on PLL1's Q output at 50 MHz: above the 48 MHz the noise source
// is sampled at (RM0481 table 360 note 3), refused.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
#include "stm32h5/rng.hpp"
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal,
                             brio::PllOutputs{.pll1_q = 50'000'000}>;
bool f() { return brio::Rng::init<brio::RngClock::pll1_q>(SysClock{}); }
