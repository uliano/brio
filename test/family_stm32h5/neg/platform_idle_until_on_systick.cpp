// idle_until() exists only on a Tickless timebase: the SysTick ticker has
// no wake to place.
// mcu: stm32h562xx
#include "stm32h5/platform.hpp"
void f() { brio::Stm32h5Platform<>::idle_until(std::nullopt); }
