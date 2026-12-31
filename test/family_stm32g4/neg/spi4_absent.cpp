// Only the category 3 parts have a SPI4: the G411, G431 and G491 headers
// declare none, and the instance is refused rather than pointed at an
// address the device has not got.
// mcu: stm32g411xb stm32g431xx stm32g491xx
// expect: this device has no such SPI instance
#include "stm32g4/spi.hpp"
void f() { (void)brio::Spi<4>::regs(); }
