// WKUP8 is PD3, which the LQFP64 does not bond; WKUP3 is PI8, on neither
// the LQFP64 nor the LQFP100 (DS14258's pinout).
// mcu: stm32h562xx@64
#include "stm32h5/pwr.hpp"
bool f() { return brio::Pwr::wakeup_pin<8>(true); }
