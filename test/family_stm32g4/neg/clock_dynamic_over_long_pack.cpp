// Seventeen rates: the pack's index is a byte and its tables are sized by
// it, sixteen at most.
// mcu: stm32g474xx stm32g431xx
// expect: sixteen rates is more than any program needs
#include "stm32g4/clock.hpp"
using L = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
using Sys = brio::DynamicClock<brio::Rates<L, L, L, L, L, L, L, L, L, L, L, L, L, L, L, L, L>>;
bool f() { return Sys::init(); }
