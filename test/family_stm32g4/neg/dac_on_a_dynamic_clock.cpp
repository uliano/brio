// The converter's interface is set for one bus rate, at init(): a
// DynamicClock is refused.
// mcu: stm32g474xx stm32g431xx
// expect: brio Dac: a DynamicClock is refused
#include "stm32g4/clock.hpp"
#include "stm32g4/dac.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>>;
bool f() { return Dac<1>::init(Dyn{}); }
