// PLL3 on the HSE under a system clock on the HSI, the HSE's rate not
// given: the task cannot search PLL3's ratio, and refuses.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::hsi, 64'000'000, 0, brio::HseMode::crystal,
                      brio::PllOutputs{.pll3_q = 48'000'000, .pll3_root = brio::PllRoot::hse}>;
bool f() { return C::init(); }
