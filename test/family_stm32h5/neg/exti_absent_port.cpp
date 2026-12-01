// The H503's header declares no port E, so no EXTICR code selects it.
// mcu: stm32h503xx
#include "stm32h5/exti.hpp"
using I = brio::ExtInt<brio::Pin<'E', 3>>;
bool f() { return I::select(); }
