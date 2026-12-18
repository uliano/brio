// An HSE root with no rate given: the task cannot know what it divides.
// mcu: stm32g474xx
// expect: an HSE root needs its rate
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 170'000'000>;
void f() { (void)C::init(); }
