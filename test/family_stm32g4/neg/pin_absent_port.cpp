// No G4 header declares a port H.
// mcu: stm32g474xx stm32g431xx stm32g411xb
// expect: no GPIO port of that letter
#include "stm32g4/pin.hpp"
void f() { brio::Pin<'H', 0>::output(); }
