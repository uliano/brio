// WKUP8 is PD3, which the LQFP64 does not bond (DS14258's pinout), nor
// the STM32H523's LQFP48 (DS14540's); WKUP3 is PI8, on neither the LQFP64
// nor the LQFP100.
// mcu: stm32h562xx@64 stm32h523xx@48
#include "stm32h5/pwr.hpp"
bool f() { return brio::Pwr::wakeup_pin<8>(true); }
