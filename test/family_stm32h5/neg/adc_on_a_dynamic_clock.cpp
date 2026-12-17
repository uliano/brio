// The converter's clock is HCLK or SYSCLK divided, its sampling times
// figures of one rate: a DynamicClock is refused.
// mcu: stm32h562xx@64
// expect: brio Adc: a DynamicClock is refused
#include "stm32h5/adc.hpp"
#include "stm32h5/clock.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 32'000'000>>>;
bool f() { return Adc<1>::init(Dyn{}, AdcConfig{}); }
