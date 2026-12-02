// PF13 is ADC2's channel 2 alone (DS14258): ADC1 selecting it is refused.
// mcu: stm32h562xx stm32h563xx
#include "stm32h5/adc.hpp"
void f() { brio::Adc<1>::select(brio::AnalogIn<brio::Pin<'F', 13>>{}); }
