// The H503's DAC (RM0492) and the H5Ex/H5Fx's were not read: the converter
// is refused by name.
// mcu: stm32h503xx stm32h5e5xx
#include "stm32h5/dac.hpp"
void f() { (void)brio::Dac::enabled(0); }
