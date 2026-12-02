// I2C1_SMBA is PB5 at AF4 alone (DS14258 table 15): an alert pad elsewhere
// does not compile.
// mcu: stm32h562xx@64
#include "stm32h5/i2c.hpp"
constexpr brio::I2cPins pins{.scl = {'B', 6, brio::PinFunction::af4},
                             .sda = {'B', 7, brio::PinFunction::af4},
                             .smba = {'B', 8, brio::PinFunction::af4}};
void f() { (void)brio::I2cHost<1, pins>::status(); }
