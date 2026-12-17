// Rule a: every rate of a pack runs the HSI through one HSIDIV, the HSI
// after it being the SPIs' and the I2Cs' default kernel clock. An `hsi`
// rate at 64 MHz beside a PLL rate (HSIDIV /2) is REFUSED.
// mcu: stm32h562xx@64 stm32h523xx
// expect: runs the HSI through the same HSIDIV
#include "stm32h5/clock.hpp"
using Top = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Fast = brio::Clock<brio::ClockSource::hsi, 64'000'000>;
using Sys = brio::DynamicClock<brio::Rates<Top, Fast>>;
bool f() { return Sys::init(); }
