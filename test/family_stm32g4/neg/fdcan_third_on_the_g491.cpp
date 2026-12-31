// Two modules on the G491 (its header declares no FDCAN3_BASE).
// mcu: stm32g491xx
// expect: no such FDCAN instance
#include "stm32g4/fdcan.hpp"
void f() { brio::Fdcan<3>::release(); }
