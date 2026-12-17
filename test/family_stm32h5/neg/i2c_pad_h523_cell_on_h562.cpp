// I2C3_SDA on PB4 at AF9 is a cell of the STM32H523's table (DS14540
// table 15) and not of the STM32H562's (DS14258): each class is checked
// against its own sheet.
// mcu: stm32h562xx@64 stm32h563xx@100
#include "stm32h5/i2c.hpp"
constexpr brio::I2cPins pins{.scl = {'A', 8, brio::PinFunction::af4}, .sda = {'B', 4, brio::PinFunction::af9}};
void f() { (void)brio::I2cHost<3, pins>::status(); }
