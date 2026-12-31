// The F405 class, the F412 and the F413/F423 carry the FSMC and not the
// FMC: the same static banks under other register names, and no SDRAM
// controller anywhere. Naming a verb of the block is refused there.
// mcu: stm32f407xx stm32f405xx stm32f412zx stm32f413xx
// expect: brio Fmc: this device has no FMC
#include "stm32f4/fmc.hpp"
void f() { brio::Fmc::clock(true); }
