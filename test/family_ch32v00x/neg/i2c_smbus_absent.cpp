// mcu: ch32v006k8 ch32v003f4
// The block of these parts has none of the SMBus bits (the manuals' CTLR1 has
// them reserved): the resource has no verb for them.
#include "ch32v00x/i2c.hpp"

void f() { brio::I2c<1>::smbus(true, false); }
