// PA5 carries no I2C signal at any AF (DS14258 tables 15 and 16).
// mcu: stm32h562xx@64 stm32h562xx@100
#include "stm32h5/i2c.hpp"
constexpr brio::I2cPins pins{.scl = {'A', 5, brio::PinFunction::af4}, .sda = {'B', 7, brio::PinFunction::af4}};
void f() { (void)brio::I2cClient<1, pins>::flags(); }
