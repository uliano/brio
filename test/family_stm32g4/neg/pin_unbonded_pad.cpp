// PC0 is bonded on neither 48-pin package, PC6 on the LQFP48 alone not
// (DS12288 table 12).
// mcu: stm32g474xx@ufqfpn48 stm32g474xx@lqfp48
// expect: does not bond this pad
#include "stm32g4/pin.hpp"
void f() {
    brio::Pin<'C', 0>::output();
}
