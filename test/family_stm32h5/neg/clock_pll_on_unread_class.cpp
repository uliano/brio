// The reset clock with a kernel PLL on a class whose manual was not read
// (the H503's RM0492): refused, as every rate above the reset state is.
// mcu: stm32h503xx stm32h5f5xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::hsi, 32'000'000, 0, brio::HseMode::crystal,
                      brio::PllOutputs{.pll2_q = 32'000'000}>;
bool f() { return C::init(); }
