// A host with a transmit engine and no receive one: a write-then-read needs
// both directions inside one tenure.
// mcu: stm32h562xx@64
#include "stm32h5/dma.hpp"
#include "stm32h5/i2c.hpp"
constexpr brio::I2cPins pins{.scl = {'B', 6, brio::PinFunction::af4}, .sda = {'B', 7, brio::PinFunction::af4}};
void f() { (void)brio::I2cHost<1, pins, brio::DmaTxEngine<1, 0>>::status(); }
