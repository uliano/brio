// A SPI on a part whose reference manual was not read (the H503's RM0492,
// the H5Ex/H5Fx classes') is refused by name.
// mcu: stm32h503xx stm32h5e5xx
#include "stm32h5/spi.hpp"
void f() { brio::Spi<1>::disable(); }
