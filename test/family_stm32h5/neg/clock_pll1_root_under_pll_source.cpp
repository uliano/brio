// PLL1 runs the system clock from the HSE: naming another root for it in
// PllOutputs is refused.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal,
                      brio::PllOutputs{.pll1_q = 125'000'000, .pll1_root = brio::PllRoot::hsi}>;
bool f() { return C::init(); }
