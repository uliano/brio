// The 48-pin package is the STM32H523's (DS14540); DS14258 lists none for
// the STM32H562 and H563, so a build naming it for them is refused.
// mcu: stm32h562xx@48 stm32h563xx@48
// expect: come in no 48-pin package
#include "stm32h5/device_tables.hpp"
