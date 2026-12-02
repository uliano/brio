// SPI5 and SPI6 are the H562/H563/H573's (and the H5Ex/H5Fx's): the H523
// header declares no SPI5.
// mcu: stm32h523xx
#include "stm32h5/spi.hpp"
void f() { brio::Spi<5>::disable(); }
