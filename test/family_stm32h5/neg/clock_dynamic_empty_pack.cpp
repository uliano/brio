// A pack with no rate: the boot rate is the pack's first, so there must be one.
// mcu: stm32h562xx@64 stm32h523xx
// expect: at least the boot rate
#include "stm32h5/clock.hpp"
using Sys = brio::DynamicClock<brio::Rates<>>;
bool f() { return Sys::init(); }
