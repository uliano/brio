// WKUP3 is PI8, bonded on neither the LQFP64 nor the LQFP100.
// mcu: stm32h562xx@64 stm32h562xx@100
#include "stm32h5/pwr.hpp"
bool f() { return brio::Pwr::wakeup_pin<3>(true); }
