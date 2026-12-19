// The failure body watches the HSE: a pack none of whose rates runs it has
// nothing to fail, and its failure body is REFUSED.
// mcu: stm32f411xe stm32f446xx
// expect: no rate of the pack runs it
#include "stm32f4/clock.hpp"
using Sys = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::hsi, 16'000'000>>>;
bool f() { return Sys::failure_isr(); }
