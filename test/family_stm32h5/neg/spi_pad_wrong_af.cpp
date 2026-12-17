// PA5 is SPI1_SCK at AF5 and SPI6_SCK at AF8 (DS14258 tables 15 and 16;
// on the STM32H523, DS14540's, SPI1_SCK at AF5 alone): SPI1 named on AF8
// is not a link of SPI1.
// mcu: stm32h562xx@64 stm32h562xx@100 stm32h523xx@48
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'A', 5, brio::PinFunction::af8},
                             .miso = {'A', 6, brio::PinFunction::af5},
                             .mosi = {'A', 7, brio::PinFunction::af5}};
void f() { (void)brio::SpiHost<1, pins>::status(); }
