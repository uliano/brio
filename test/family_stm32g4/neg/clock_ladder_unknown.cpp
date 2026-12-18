// The G411, G414 and GBK1CB: RM0440 Rev 9 is not their manual, so every
// clock but the reset state (the HSI16 in range 1) is refused by name.
// mcu: stm32g411xb stm32g411xc stm32g414xx stm32gbk1cb
// expect: is not this part's manual
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::hsi, 16'000'000, brio::PowerRegime::range2>;
void f() { (void)C::init(); }
