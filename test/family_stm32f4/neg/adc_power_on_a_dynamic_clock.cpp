// mcu: stm32f429xx stm32f446xx stm32f411xe
// power_on() counts the stabilization, and the wait of every later stop(), in
// looks at one clock rate: a clock whose rate moves is refused there as init()
// refuses it.
// expect: brio Adc: power_on() refuses a DynamicClock
#include "stm32f4/adc.hpp"
#include "stm32f4/clock.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>>;
bool f() { return Adc<1>::power_on(Dyn{}); }
