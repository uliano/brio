// mcu: stm32f429xx stm32f446xx stm32f411xe stm32f401xe
// The ADC's common prescaler is chosen once, at init(), for the PCLK2 in
// force, and the driver has no clock-user verbs to choose it again: a
// DynamicClock is refused where a converter is brought up.
// expect: brio Adc: a DynamicClock is refused
#include "stm32f4/adc.hpp"
#include "stm32f4/clock.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>>;
bool f() { return Adc<1>::init(Dyn{}, AdcConfig{}); }
