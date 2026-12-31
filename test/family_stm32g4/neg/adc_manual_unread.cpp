// The G411's and the G414's ADC is in a manual this stratum has not read: the
// converter is refused by name.
// mcu: stm32g411xb stm32g414xx
// expect: brio Adc: this part has no such converter
#include "stm32g4/adc.hpp"
void f() { (void)brio::Adc<1>::enabled(); }
