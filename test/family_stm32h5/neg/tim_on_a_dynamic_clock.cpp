// A timer's periods are timer-clock cycles: a DynamicClock is refused.
// mcu: stm32h562xx@64
// expect: the timers take a static clock
#include "stm32h5/clock.hpp"
#include "stm32h5/tim.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 32'000'000>>>;
uint32_t f() { return tim_clock_hz(Dyn{}); }
