// Seventeen rates: the pack's index is a byte and its tables are sized by
// it, sixteen at most.
// mcu: stm32h562xx@64 stm32h523xx
// expect: sixteen rates is more than any program needs
#include "stm32h5/clock.hpp"
using L = brio::Clock<brio::ClockSource::hsi, 32'000'000>;
using Sys = brio::DynamicClock<brio::Rates<L, L, L, L, L, L, L, L, L, L, L, L, L, L, L, L, L>>;
bool f() { return Sys::init(); }
