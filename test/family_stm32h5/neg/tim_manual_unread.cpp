// The H503's timers are RM0492's, not read: no Tim<n> compiles there.
// mcu: stm32h503xx stm32h5e5xx
#include "stm32h5/tim.hpp"
void f() { brio::Tim<2>::init(); }
