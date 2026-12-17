// HFSEL is chosen for one AHB rate: a DynamicClock is refused.
// mcu: stm32h562xx@64
// expect: brio Dac: a DynamicClock is refused
#include "stm32h5/clock.hpp"
#include "stm32h5/dac.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 32'000'000>>>;
bool f() { return Dac::init(Dyn{}); }
