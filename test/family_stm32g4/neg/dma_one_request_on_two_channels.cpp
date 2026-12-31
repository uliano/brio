// mcu: stm32g474xx stm32g431xx
// One channel a request: the DMAMUX forbids one request on two channels that
// are active together (RM0440 13.4.4), and the ownership rule forbids it
// altogether (util/dma_owner.hpp): SPI1's transmit on two channels.
#include "stm32g4/dma.hpp"
#include "stm32g4/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'A', 5, brio::PinFunction::af5},
                             .miso = {'A', 6, brio::PinFunction::af5},
                             .mosi = {'A', 7, brio::PinFunction::af5},
                             .nss = {}};
using First = brio::SpiHost<1, pins, brio::DmaTxEngine<1, 1>, brio::DmaRxEngine<1, 2>>;
using Second = brio::SpiHost<1, pins, brio::DmaTxEngine<1, 3>, brio::DmaRxEngine<1, 2>>;
void use() {
    (void)First::has_dma;
    (void)Second::has_dma;
}
