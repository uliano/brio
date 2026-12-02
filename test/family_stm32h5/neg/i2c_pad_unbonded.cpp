// I2C4's PD12/PD13 are not bonded on the LQFP64 (its port D is PD2 alone):
// a host on them does not compile there.
// mcu: stm32h562xx@64
#include "stm32h5/i2c.hpp"
constexpr brio::I2cPins pins{.scl = {'D', 12, brio::PinFunction::af4}, .sda = {'D', 13, brio::PinFunction::af4}};
void f() { (void)brio::I2cHost<4, pins>::status(); }
