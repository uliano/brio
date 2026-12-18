// The failure body watches the HSE: a pack none of whose rates runs it has
// nothing to fail, and its failure body is REFUSED.
// mcu: stm32g474xx stm32g431xx
// expect: no rate of the pack runs it
#include "stm32g4/clock.hpp"
using Sys = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::hsi, 16'000'000>>>;
bool f() { return Sys::failure_isr(); }
