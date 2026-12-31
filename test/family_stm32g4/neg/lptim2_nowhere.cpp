// mcu: stm32g474xx stm32g431xx stm32g411xb
// RM0440 table 326: the family has one low-power timer.
#include "stm32g4/lptim.hpp"
void f() { brio::Lptim<2>::init(); }
