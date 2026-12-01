// LPTIM3..6 are declared by the H56x/H57x headers only.
// mcu: stm32h523xx stm32h543xx
#include "stm32h5/lptim.hpp"
void f() { brio::Lptim<3>::init(); }
