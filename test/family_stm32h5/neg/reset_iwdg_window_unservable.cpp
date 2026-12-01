// 49.7.5: a refresh is legal only below WIN + 1 and above 1, so WIN = 1 leaves no instant.
// mcu: stm32h562xx stm32h523xx
#include "stm32h5/reset.hpp"
void f() { (void)brio::Iwdg::configure<brio::IwdgConfig{.window = 1}>(); }
