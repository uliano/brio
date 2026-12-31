// Only the category 3 parts have an I2C4: the G411, G431 and G491 headers
// declare none, and the instance is refused rather than pointed at an
// address the device has not got.
// mcu: stm32g411xb stm32g431xx stm32g491xx
// expect: this device has no such I2C instance
#include "stm32g4/i2c.hpp"
void f() { (void)brio::I2c<4>::regs(); }
