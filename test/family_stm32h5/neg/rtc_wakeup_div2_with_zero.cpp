// mcu: stm32h562xx stm32h503xx
// RM0481 51.6.6: "Setting WUT[15:0] to 0x0000 with WUCKSEL[2:0] = 011
// (RTCCLK/2) is forbidden."
#include "stm32h5/rtc.hpp"
bool f() { return brio::Rtc::set_wakeup<brio::RtcWakeupClock::div2, 0>(); }
