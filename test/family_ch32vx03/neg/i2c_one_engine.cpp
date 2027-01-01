// mcu: ch32v203f8 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// expect: name both DMA engines or neither
// A write-then-read needs both directions inside one tenure: an I2C host with
// a transmit engine and no receive engine is refused.
#include "ch32vx03/dma.hpp"
#include "ch32vx03/i2c.hpp"

using Host = brio::I2cHost<1, brio::i2c_default_pins<1>, brio::DmaTxEngine<1, 6>>;
void f() { (void)Host::isr(); }
