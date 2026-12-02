// VBAT/4 is ADC2's channel 16, never ADC1's (table 282): a constant use of
// ADC1's code for it does not compile (the sampler's list is one) - the
// constant evaluation reaches a function that is not constexpr.
// mcu: stm32h562xx stm32h523xx
#include "stm32h5/adc.hpp"
inline constexpr uint8_t vbat_on_adc1 = brio::Adc<1>::input_code(brio::AdcInput::vbat);
