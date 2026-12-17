// PB6/PB7 carry I2C1 at AF4 and I2C4 at AF6 (DS14258 table 15; I2C1 at
// AF4 alone on the STM32H523, DS14540 table 14): I2C1 named with I2C4's
// number does not compile.
// mcu: stm32h562xx@64 stm32h563xx@100 stm32h523xx@48
#include "stm32h5/i2c.hpp"
constexpr brio::I2cPins pins{.scl = {'B', 6, brio::PinFunction::af6}, .sda = {'B', 7, brio::PinFunction::af6}};
void f() { (void)brio::I2cHost<1, pins>::status(); }
