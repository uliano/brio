// The LQFP64 bonds no PB11: its line cannot be reached through it.
// mcu: stm32h562xx@64
#include "stm32h5/exti.hpp"
using I = brio::ExtInt<brio::Pin<'B', 11>>;
bool f() { return I::claim(); }
