// The H503 (RM0492) and the H5Ex/H5Fx classes: their manuals were not
// read, so every clock but the reset state is refused by name.
// mcu: stm32h503xx stm32h5e4xx stm32h5f5xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::hsi, 64'000'000>;
void f() { (void)C::init(); }
