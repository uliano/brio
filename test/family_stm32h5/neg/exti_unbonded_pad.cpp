// The LQFP64 and the LQFP48 bond no PB11: its line cannot be reached through it.
// mcu: stm32h562xx@64 stm32h523xx@48
#include "stm32h5/exti.hpp"
using I = brio::ExtInt<brio::Pin<'B', 11>>;
bool f() { return I::claim(); }
