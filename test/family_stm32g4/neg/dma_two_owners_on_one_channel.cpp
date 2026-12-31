// mcu: stm32g474xx stm32g431xx
// One owner a channel, for the whole image (docs/design/dma.md, "The
// ownership rule"): SPI1's transmit and USART2's transmit both named on DMA1's
// channel 1 are two owners on one slot (util/dma_owner.hpp).
#include "stm32g4/dma.hpp"
#include "stm32g4/spi.hpp"
#include "stm32g4/usart.hpp"
constexpr brio::SpiPins spi_pins{.sck = {'A', 5, brio::PinFunction::af5},
                                 .miso = {'A', 6, brio::PinFunction::af5},
                                 .mosi = {'A', 7, brio::PinFunction::af5},
                                 .nss = {}};
constexpr brio::UartPins uart_pins{.tx = {'A', 2, brio::PinFunction::af7},
                                   .rx = {'A', 3, brio::PinFunction::af7}};
using Bus = brio::SpiHost<1, spi_pins, brio::DmaTxEngine<1, 1>, brio::DmaRxEngine<1, 2>>;
using Serial = brio::Uart<2, uart_pins, 64, 256, brio::DmaTxEngine<1, 1>>;
void use() {
    (void)Bus::has_dma;
    (void)Serial::has_tx_engine;
}
