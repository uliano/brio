// A pack with no rate: the boot rate is the pack's first, so there must be one.
// mcu: stm32g474xx stm32g431xx
// expect: at least the boot rate
#include "stm32g4/clock.hpp"
using Sys = brio::DynamicClock<brio::Rates<>>;
bool f() { return Sys::init(); }
