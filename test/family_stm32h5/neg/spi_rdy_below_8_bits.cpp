// RDIOM "must be kept at zero" below 8-bit frames (RM0481 58.11.4).
// mcu: stm32h562xx@64
#include "stm32h5/spi.hpp"
void f() { (void)brio::Spi<1>::configure<brio::SpiConfig{.bits = brio::SpiDataSize::bits6, .ready = true}>(); }
