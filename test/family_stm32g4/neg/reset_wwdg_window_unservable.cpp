// A WWDG refresh is legal only while the counter is at or below W and above
// 0x3F (RM0440 36.3.3), so a window below 0x40 leaves no legal instant.
// mcu: stm32g474xx stm32g431xx stm32g491xx
#include "stm32g4/reset.hpp"
void f() { (void)brio::Wwdg::configure<brio::WwdgConfig{.window = 0x3F}>(); }
