// A host with a transmit engine and no receive engine: the data phase's
// completion is the receive block's, so both or neither.
// mcu: stm32h562xx@64
#include "stm32h5/dma.hpp"
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'A', 5, brio::PinFunction::af5},
                             .miso = {'A', 6, brio::PinFunction::af5},
                             .mosi = {'A', 7, brio::PinFunction::af5}};
void f() { (void)brio::SpiHost<1, pins, brio::DmaTxEngine<1, 0>, brio::NoDmaEngine>::status(); }
