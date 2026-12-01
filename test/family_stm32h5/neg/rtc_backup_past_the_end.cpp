// mcu: stm32h562xx stm32h503xx
// Thirty-two backup registers (RM0481 52.7.19), so there is no BKP32R.
#include "stm32h5/rtc.hpp"
unsigned f() { return brio::Tamp::backup<32>(); }
