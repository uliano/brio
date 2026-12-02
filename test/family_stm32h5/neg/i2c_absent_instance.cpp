// I2C4 is the H562/H563/H573's (table 578's note 2): the H523 header declares
// none, and no part has a fifth.
// mcu: stm32h523xx stm32h562xx@64
#include "stm32h5/i2c.hpp"
#if defined(STM32H523xx)
void f() { (void)brio::I2c<4>::disable(); }
#else
void f() { (void)brio::I2c<5>::disable(); }
#endif
