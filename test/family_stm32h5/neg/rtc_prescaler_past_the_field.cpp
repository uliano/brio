// mcu: stm32h562xx stm32h503xx
// PREDIV_A is seven bits (RM0481 51.6.5): 128 does not fit, and a setup
// known at build time is refused by Rtc::init<setup>()'s static_assert.
#include "stm32h5/rtc.hpp"
bool f() { return brio::Rtc::init<brio::RtcSetup{.prescalers = {.async = 128}}>(); }
