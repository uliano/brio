// The H503's LPTIMs are RM0492's, not read: no Lptim<n> compiles there.
// mcu: stm32h503xx stm32h5f5xx
#include "stm32h5/lptim.hpp"
void f() { brio::Lptim<1>::init(); }
