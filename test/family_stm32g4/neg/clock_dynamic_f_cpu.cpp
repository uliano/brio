// F_CPU defined beside a clock that moves: a figure fixed at build time
// would be wrong at every rate but one.
// mcu: stm32g474xx stm32g431xx
// expect: F_CPU must not be defined with a runtime clock
#define F_CPU 32000000UL
#include "stm32g4/clock.hpp"
using Sys = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::hsi, 16'000'000>>>;
bool f() { return Sys::init(); }
