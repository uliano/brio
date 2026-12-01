// Table 527: LPTIM4 has no capture channel.
// mcu: stm32h562xx
#include "stm32h5/lptim.hpp"
bool f() { return brio::LptimCapture<brio::Lptim<4>, 0>::setup(brio::LptimPrescaler::div1); }
