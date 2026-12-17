// SPI2_RDY on PB11 at AF5 is a cell of the STM32H562's table (DS14258)
// and not of the STM32H523's, which has no PB11 (DS14540 table 14): a
// host naming it does not compile there, packaged or not.
// mcu: stm32h523xx stm32h523xx@48
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'B', 13, brio::PinFunction::af5},
                             .miso = {'B', 14, brio::PinFunction::af5},
                             .mosi = {'B', 15, brio::PinFunction::af5},
                             .rdy = {'B', 11, brio::PinFunction::af5}};
void f() { (void)brio::SpiHost<2, pins>::status(); }
