// A timer's periods are timer-clock cycles: a DynamicClock is refused.
// mcu: stm32g474xx
// expect: the timers take a static clock
#include "stm32g4/clock.hpp"
#include "stm32g4/ticker.hpp"
#include "stm32g4/tim.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>, Ticker>;
uint32_t f() { return tim_clock_hz(Dyn{}); }
