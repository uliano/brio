// I2CnSEL's code 01 is PLL3's R on a part with a PLL3 (RM0481 11.8.43): the
// PLL2 spelling of the code, the H543/H553's, does not compile there.
// mcu: stm32h562xx stm32h573xx stm32h523xx
#include "stm32h5/i2c.hpp"
brio::I2cClock f() { return brio::i2c_pll2_r<>; }
