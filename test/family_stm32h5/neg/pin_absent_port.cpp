// The H503's header declares no port E (ports A..D and H).
// mcu: stm32h503xx
#include "stm32h5/pin.hpp"
void f() { brio::Pin<'E', 3>::output(); }
