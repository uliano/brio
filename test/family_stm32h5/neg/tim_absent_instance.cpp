// TIM16 is declared by the H56x/H57x headers only (the H523..H553 classes
// have TIM1..8, 12 and 15).
// mcu: stm32h523xx stm32h543xx
#include "stm32h5/tim.hpp"
void f() { brio::Tim<16>::init(); }
