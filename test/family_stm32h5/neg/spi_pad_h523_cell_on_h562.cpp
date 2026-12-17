// SPI1_MOSI on PB15 at AF6 is a cell of the STM32H523's table (DS14540
// table 14) and not of the STM32H562's (DS14258 tables 15 and 16, where
// PB15 is SPI2_MOSI at AF5): each class is checked against its own sheet.
// mcu: stm32h562xx@64 stm32h563xx@100
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'B', 3, brio::PinFunction::af5},
                             .miso = {'B', 4, brio::PinFunction::af5},
                             .mosi = {'B', 15, brio::PinFunction::af6}};
void f() { (void)brio::SpiHost<1, pins>::status(); }
