// PA2 is ADC1's channel 3 alone (DS12288 table 12): ADC2 selecting it is
// refused.
// mcu: stm32g474xx
// expect: this converter does not reach that pad
#include "stm32g4/adc.hpp"
void f() { brio::Adc<2>::select(brio::AnalogIn<brio::Pin<'A', 2>>{}); }
