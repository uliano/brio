// mcu: stm32h562xx stm32h503xx
// The internal tampers are ITAMP1..9, 11, 12, 13 and 15 (RM0481 52.7.1):
// there is no ITAMP10.
#include "stm32h5/rtc.hpp"
bool f() { return brio::Tamp::internal_tamper<10>(true); }
