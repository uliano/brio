// A rate's sequence alone, the fetch aids untouched, is no public verb: a
// static clock is brought up by init(), and a rate changes at run time
// through a DynamicClock's clock round, whose users follow it. Program code
// that calls apply() does not compile.
// mcu: stm32g474xx stm32g431xx
// expect: private within this context
#include "stm32g4/clock.hpp"
using C = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
bool f() { return C::apply(); }
