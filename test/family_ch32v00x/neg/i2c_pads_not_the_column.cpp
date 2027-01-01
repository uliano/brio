// mcu: ch32v006k8 ch32v003f4
// expect: these pads are not a bus on this part
// A column is the code's pads in the code's order (AFIO's table): the default
// column's SCL beside another pad is not a bus, and the two lines swapped are
// not either.
#include "ch32v00x/i2c.hpp"

using Host = brio::I2cHost<1, brio::I2cPins{.scl = {'C', 1}, .sda = {'C', 2}, .remap = 0}>;
void f() { (void)Host::isr(); }
