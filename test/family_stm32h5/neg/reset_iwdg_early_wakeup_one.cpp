// 49.7.6: EWIT must be bigger than 1.
// mcu: stm32h562xx
#include "stm32h5/reset.hpp"
void f() { (void)brio::Iwdg::configure<brio::IwdgConfig{.early_wakeup = 1}>(); }
