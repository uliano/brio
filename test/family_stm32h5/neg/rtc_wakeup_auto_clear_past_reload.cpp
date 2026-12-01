// mcu: stm32h562xx stm32h503xx
// WUTOCLR clears WUTF when the down-counter reaches it, so it is at most
// WUT (RM0481 51.6.6: 0x0000 < WUTOCLR <= WUT): 101 over a reload of 100 is
// a count the counter never reaches.
#include "stm32h5/rtc.hpp"
bool f() { return brio::Rtc::set_wakeup<brio::RtcWakeupClock::div16, 100, 101>(); }
