// One GPDMA channel claimed by two hosts' engines in one image (the
// ownership rule, docs/design/dma.md).
// mcu: stm32h562xx@64
#include "stm32h5/dma.hpp"
#include "stm32h5/i2c.hpp"
constexpr brio::I2cPins p1{.scl = {'B', 6, brio::PinFunction::af4}, .sda = {'B', 7, brio::PinFunction::af4}};
constexpr brio::I2cPins p4{.scl = {'B', 6, brio::PinFunction::af6}, .sda = {'B', 7, brio::PinFunction::af6}};
void f() {
    (void)brio::I2cHost<1, p1, brio::DmaTxEngine<1, 0>, brio::DmaRxEngine<1, 1>>::status();
    (void)brio::I2cHost<4, p4, brio::DmaTxEngine<1, 0>, brio::DmaRxEngine<1, 2>>::status();
}
