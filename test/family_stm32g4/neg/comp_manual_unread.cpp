// RM0440 is not these parts' manual, so their comparators are refused.
// mcu: stm32g411xc stm32g414xx stm32gbk1cb
// expect: this part's manual was not read
#include "stm32g4/comp.hpp"
void go() { brio::Comp<1>::init(); }
