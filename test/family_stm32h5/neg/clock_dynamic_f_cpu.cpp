// F_CPU defined beside a clock that moves: a figure fixed at build time
// would be wrong at every rate but one.
// mcu: stm32h562xx@64 stm32h523xx
// expect: F_CPU must not be defined with a runtime clock
#define F_CPU 32000000UL
#include "stm32h5/clock.hpp"
using Sys = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::hsi, 32'000'000>>>;
bool f() { return Sys::init(); }
