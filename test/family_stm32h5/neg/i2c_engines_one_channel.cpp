// The two engines of a host on one GPDMA channel.
// mcu: stm32h562xx@64
#include "stm32h5/dma.hpp"
#include "stm32h5/i2c.hpp"
constexpr brio::I2cPins pins{.scl = {'B', 6, brio::PinFunction::af4}, .sda = {'B', 7, brio::PinFunction::af4}};
void f() { (void)brio::I2cHost<1, pins, brio::DmaTxEngine<1, 0>, brio::DmaRxEngine<1, 0>>::status(); }
