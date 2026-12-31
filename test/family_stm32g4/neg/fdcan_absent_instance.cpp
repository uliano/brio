// FDCAN2 is on the G471, G473, G474, G483, G484, G491 and G4A1, FDCAN3 on
// the G473, G474, G483 and G484: the other headers declare no base for it.
// mcu: stm32g431xx stm32g411xb stm32g414xx
// expect: no such FDCAN instance
#include "stm32g4/fdcan.hpp"
void f() { brio::Fdcan<2>::release(); }
