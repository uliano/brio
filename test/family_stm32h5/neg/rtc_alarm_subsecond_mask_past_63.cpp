// mcu: stm32h562xx stm32h503xx
// MASKSS is six bits (RM0481 51.6.17): 64 is not a mask, and the
// compile-time form of Rtc::set_alarm refuses it.
#include "stm32h5/rtc.hpp"
bool f() { return brio::Rtc::set_alarm<brio::RtcAlarm{.subsecond_mask = 64}>(brio::RtcAlarmId::a); }
