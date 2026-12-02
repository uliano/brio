// PA8 is SPI1_RDY (AF5); SPI6's RDY is on PH4/PH5 alone, which neither
// package read bonds: a SPI6 host with a RDY pad does not compile.
// mcu: stm32h562xx@64 stm32h562xx@100
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'A', 5, brio::PinFunction::af8},
                             .miso = {'A', 6, brio::PinFunction::af8},
                             .mosi = {'A', 7, brio::PinFunction::af8},
                             .rdy = {'A', 8, brio::PinFunction::af5}};
void f() { (void)brio::SpiHost<6, pins>::status(); }
