// mcu: stm32h562xx stm32h503xx
// BCDU is three bits (RM0481 51.6.4): a mixed-mode second of 2^16 ticks is
// not a setting, and Rtc::init<setup>()'s static_assert refuses it.
#include "stm32h5/rtc.hpp"
bool f() { return brio::Rtc::init<brio::RtcSetup{.mode = brio::RtcMode::mixed, .bcdu = 8}>(); }
