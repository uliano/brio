// An FDCAN on a part whose reference manual was not read (the H503's
// RM0492, the H5Ex/H5Fx classes') is refused by name.
// mcu: stm32h503xx stm32h5e5xx
// expect: no such FDCAN instance
#include "stm32h5/fdcan.hpp"
void f() { brio::Fdcan<1>::release(); }
