// SPI4's pads are on port E (DS14258 table 15), which the LQFP64 does not
// bond: a host on them does not compile.
// mcu: stm32h562xx@64
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'E', 2, brio::PinFunction::af5},
                             .miso = {'E', 5, brio::PinFunction::af5},
                             .mosi = {'E', 6, brio::PinFunction::af5}};
void f() { (void)brio::SpiHost<4, pins>::status(); }
