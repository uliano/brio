// Table 527: LPTIM4 has no encoder mode.
// mcu: stm32h562xx
#include "stm32h5/lptim.hpp"
bool f() { return brio::LptimEncoder<brio::Lptim<4>>::setup(99); }
