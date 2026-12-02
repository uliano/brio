// An I2C on a part whose reference manual was not read (the H503's RM0492,
// the H5Ex/H5Fx classes') is refused by name.
// mcu: stm32h503xx stm32h5e5xx
#include "stm32h5/i2c.hpp"
void f() { (void)brio::I2c<1>::disable(); }
