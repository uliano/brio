// RM0440 does not cover the STM32G411: its converter is refused by name.
// mcu: stm32g411xc
// expect: this part's manual was not read
#include "stm32g4/dac.hpp"
void f() { (void)brio::Dac<1>::write(0, 0); }
