// A timing the kernel clock cannot give, asked of the chooser at compile
// time: Fm on the CSI's 4 MHz is under ES0565 2.14.1's 10 MHz floor, so a
// constexpr configuration naming it does not compile.
// mcu: stm32h562xx@64
#include "stm32h5/i2c.hpp"
constexpr brio::I2cConfig c{.timing = *brio::i2c_timing_for(brio::csi_hz, brio::I2cSpeed::fast_400k)};
void f() { (void)brio::I2c<1>::configure(c); }
