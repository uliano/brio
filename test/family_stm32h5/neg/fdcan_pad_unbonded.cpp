// The LQFP64 of the STM32H562 bonds no PB9 (DS14258 figure 5).
// mcu: stm32h562xx@64
// expect: no such pad
#include "stm32h5/fdcan.hpp"
void f() { brio::FdcanPad<brio::PinSel{'B', 9, brio::PinFunction::af9}>::claim_tx(); }
