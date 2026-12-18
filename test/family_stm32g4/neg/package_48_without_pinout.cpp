// 48 pins name two pinouts (UFQFPN48 and LQFP48 bond different pads):
// a 48-pin build must say which.
// mcu: stm32g474xx@48
// expect: a 48-pin build names its package
#include "stm32g4/device_tables.hpp"
