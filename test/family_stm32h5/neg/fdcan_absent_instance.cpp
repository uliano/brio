// The STM32H562 has one FDCAN (its header declares no FDCAN2_BASE).
// mcu: stm32h562xx
// expect: no such FDCAN instance
#include "stm32h5/fdcan.hpp"
void f() { brio::Fdcan<2>::release(); }
