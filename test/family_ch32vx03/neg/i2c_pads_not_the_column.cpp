// mcu: ch32v203rb ch32v203c8 ch32v303vc
// expect: these pads are not a bus on this part
// A column is the code's pads in the code's order (AFIO's table): I2C1's
// code 0 is PB6 and PB7, so PB8 and PB9 named with it are not a bus.
#include "ch32vx03/i2c.hpp"

using Host = brio::I2cHost<1, brio::I2cPins{.scl = {'B', 8}, .sda = {'B', 9}, .remap = 0}>;
void f() { (void)Host::isr(); }
