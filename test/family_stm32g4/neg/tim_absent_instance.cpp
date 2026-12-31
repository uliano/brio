// TIM5 is on category 3's parts with DACs 2 and 4 alone: the G431, G471 and
// G491 headers declare none.
// mcu: stm32g431xx stm32g471xx stm32g491xx
// expect: this device has no such timer
#include "stm32g4/tim.hpp"
void f() { brio::Tim<5>::init(); }
