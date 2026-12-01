// The sleep sites are RM0481's: refused by name on the H503 and the
// H5Ex/H5Fx.
// mcu: stm32h503xx stm32h5e5xx
#include "stm32h5/sleep.hpp"
using Clk = brio::Clock<brio::ClockSource::hsi, 32'000'000>;
bool f() { return brio::Stm32h5SleepSite<Clk>::arm(brio::SleepDepth::standby); }
