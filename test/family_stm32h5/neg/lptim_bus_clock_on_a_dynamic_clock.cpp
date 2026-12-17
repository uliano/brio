// An Lptim follows no rate: its bus clock under a DynamicClock is refused.
// mcu: stm32h562xx@64
// expect: an Lptim follows no rate
#include "stm32h5/clock.hpp"
#include "stm32h5/lptim.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 32'000'000>>>;
uint32_t f() { return Lptim<1>::kernel_clock<LptimClock::pclk>(Dyn{}); }
