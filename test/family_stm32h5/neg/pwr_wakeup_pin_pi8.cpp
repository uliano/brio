// WKUP3 is PI8, bonded on neither the LQFP64 nor the LQFP100; the
// STM32H523 has no port I, and DS14540 puts WKUP3 on no pad.
// mcu: stm32h562xx@64 stm32h562xx@100 stm32h523xx stm32h523xx@48
#include "stm32h5/pwr.hpp"
bool f() { return brio::Pwr::wakeup_pin<3>(true); }
