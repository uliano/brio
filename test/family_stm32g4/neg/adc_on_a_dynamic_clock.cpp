// The converter's clock is HCLK or SYSCLK divided, its sampling times
// figures of one rate: a DynamicClock is refused.
// mcu: stm32g474xx stm32g431xx
// expect: brio Adc: a DynamicClock is refused
#include "stm32g4/adc.hpp"
#include "stm32g4/clock.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>>;
bool f() { return Adc<1>::init(Dyn{}, AdcConfig{}); }
