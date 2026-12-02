// SCL and SDA named on one pad.
// mcu: stm32h562xx@64
#include "stm32h5/i2c.hpp"
constexpr brio::I2cPins pins{.scl = {'B', 6, brio::PinFunction::af4}, .sda = {'B', 6, brio::PinFunction::af4}};
void f() { (void)brio::I2cHost<1, pins>::status(); }
