// SPI1..3 reach the CSI only through per_ck, a selector this driver does
// not write: a SPI1 host on the CSI does not compile.
// mcu: stm32h562xx@64
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'A', 5, brio::PinFunction::af5},
                             .miso = {'A', 6, brio::PinFunction::af5},
                             .mosi = {'A', 7, brio::PinFunction::af5}};
void f() { (void)brio::SpiHost<1, pins, brio::NoDmaEngine, brio::NoDmaEngine, brio::SpiKernel::csi>::status(); }
