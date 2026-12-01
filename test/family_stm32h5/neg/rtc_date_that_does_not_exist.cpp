// mcu: stm32h562xx stm32h503xx
// The calendar spans one century, so its leap rule is "divisible by four"
// and nothing else - 29 February 2025 is not a date, and the compile-time
// form of Rtc::init refuses it (RM0481 51.3.11: "no hardware protection
// against incorrect calendar value initialization").
#include "stm32h5/rtc.hpp"
bool f() {
    return brio::Rtc::init<brio::RtcSetup{}, brio::RtcDateTime{.day = 29, .month = 2, .year = 25}>();
}
