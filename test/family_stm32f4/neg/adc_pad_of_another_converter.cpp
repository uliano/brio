// ADC3's channel 4 is PF6 and not PA4: a pad named with another converter's
// channel is refused, for the conversion would read a pad nobody named.
// mcu: stm32f429xx stm32f446xx stm32f407xx
// expect: brio Adc: this pad is not that channel of this converter
#include "stm32f4/adc.hpp"
using namespace brio;
void f() { Adc<3>::select(AnalogIn<Pin<'A', 4>>{}); }
