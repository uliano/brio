// The H543/H553 have no PLL3 (RM0481 11.4.5 note a): a PLL3 output is
// refused by name.
// mcu: stm32h543xx stm32h553xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal,
                      brio::PllOutputs{.pll3_q = 48'000'000}>;
bool f() { return C::init(); }
