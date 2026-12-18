// The board's LED pad, PC6, is bonded on the UFQFPN48 and NOT on the
// LQFP48 (DS12288 table 12): the pin count alone cannot carry the package.
// mcu: stm32g474xx@lqfp48
// expect: does not bond this pad
#include "stm32g4/pin.hpp"
void f() { brio::Pin<'C', 6>::output(); }
