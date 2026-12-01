// mcu: stm32h562xx stm32h503xx
// In the 8-second window CALM[1:0] are stuck at 00 (RM0481 51.6.11): CALM 2
// would be rounded to 0 by the hardware, so it is refused at compile time.
#include "stm32h5/rtc.hpp"
bool f() {
    return brio::Rtc::calibrate<brio::RtcCalibration{.minus = 2, .window = brio::RtcCalibrationWindow::seconds8}>();
}
