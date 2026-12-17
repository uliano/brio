// mcu: stm32g0b1xx@36
// The package the build names must be one the reserve knows: no STM32G0
// ordering code has a 36-pin letter.
// expect: BRIO_STM32G0_PACKAGE_PINS names no package
#include "stm32g0/device_tables.hpp"
