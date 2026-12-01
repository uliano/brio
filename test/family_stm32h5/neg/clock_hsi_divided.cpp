// The HSI runs at 64, 32, 16 or 8 MHz through HSIDIV: 48 MHz would need
// the AHB prescaler, which is declared and not built.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::hsi, 48'000'000>;
void f() { (void)C::init(); }
