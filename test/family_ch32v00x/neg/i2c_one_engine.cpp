// mcu: ch32v006k8 ch32v003f4
// expect: name both DMA engines or neither
// A write-then-read needs both directions inside one tenure: an I2C host with
// a transmit engine and no receive engine is refused.
#include "ch32v00x/dma.hpp"
#include "ch32v00x/i2c.hpp"

using Host = brio::I2cHost<1, brio::i2c1_default_pins, brio::DmaTxEngine<6>>;
void f() { (void)Host::isr(); }
