// The H503's ADC (RM0492) and the H5Ex/H5Fx's were not read: the
// converter is refused by name.
// mcu: stm32h503xx stm32h5e4xx stm32h5f5xx
#include "stm32h5/adc.hpp"
void f() { (void)brio::Adc<1>::enabled(); }
