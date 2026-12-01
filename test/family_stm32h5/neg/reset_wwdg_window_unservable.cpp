// RM0481 50.4.4: a WWDG window below 0x40 can never be served.
// mcu: stm32h562xx
#include "stm32h5/reset.hpp"
void f() { (void)brio::Wwdg::configure<brio::WwdgConfig{.window = 0x3F}>(); }
