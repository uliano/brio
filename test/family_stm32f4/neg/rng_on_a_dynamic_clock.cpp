// mcu: stm32f429xx stm32f405xx stm32f469xx
// The generator runs on the main PLL's Q output, which every clock round
// stops (a switch parks SYSCLK on the HSI with the PLL off) and a rate
// without the PLL does not restart: a DynamicClock is refused where the
// generator is brought up.
// expect: brio Rng: a DynamicClock is refused
#include "stm32f4/clock.hpp"
#include "stm32f4/rng.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>>;
bool f() { return Rng::init(Dyn{}); }
