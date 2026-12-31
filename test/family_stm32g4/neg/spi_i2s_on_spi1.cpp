// RM0440 table 390's I2S row: SPI1 has none, on any part. The resource's
// constant is what a program is allowed to believe.
// mcu: stm32g474xx stm32g431xx
// expect: SPI1 carries no I2S
#include "stm32g4/spi.hpp"
static_assert(brio::Spi<1>::has_i2s_mode, "this static_assert MUST fail: SPI1 carries no I2S (table 390)");
