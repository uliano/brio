// A fixed clock's failure body on a rate that does not use the HSE: the
// security system has nothing to watch, and the body is REFUSED.
// mcu: stm32g474xx stm32g431xx
// expect: this rate does not use it
#include "stm32g4/clock.hpp"
#include "stm32g4/platform.hpp"
using C = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
bool f() { return C::failure_isr<brio::Stm32g4Platform<>>(); }
