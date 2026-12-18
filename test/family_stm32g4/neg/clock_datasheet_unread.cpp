// The HSE's and the PLL's limits are DS12288's, the STM32G474's data sheet:
// on a part RM0440 covers whose own data sheet was not read, the PLL (from
// the HSI16 as from the crystal) and the HSE are refused by name, the HSI16
// alone running there.
// mcu: stm32g431xx stm32g473xx stm32g491xx
// expect: this part's data sheet was not read
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hsi, 64'000'000>;
void f() { (void)C::init(); }
