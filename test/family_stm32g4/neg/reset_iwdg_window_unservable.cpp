// An IWDG window of zero leaves no counter value below it, so no refresh is
// ever legal and the reset is certain (RM0440 35.3.2). Iwdg::force_reset() is
// the deliberate spelling.
// mcu: stm32g474xx stm32g431xx stm32g491xx
#include "stm32g4/reset.hpp"
void f() { (void)brio::Iwdg::configure<brio::IwdgConfig{.window = 0}>(); }
