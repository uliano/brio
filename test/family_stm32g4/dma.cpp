// Family smoke TU: stm32g4/dma.hpp, the STM32G4's table for version 1 of ST's
// basic DMA and DMAMUX, checked against each header of the pack, and every
// verb of the names it gives (test/st/dma_v1_verbs.hpp) instantiated on every
// channel the header declares. Instantiation only - no main(), no hardware.
//
// The geometry is the part's: eight channels a controller, or six on the
// category 2 parts, whose multiplexer numbers its registers with a hole.
// Every channel has a vector of its own, and a wrong one is a handler that
// never runs, so each is named here.

#include <stdint.h>

#include "stm32g4/dma.hpp"
#include "stm32g4/spi.hpp"
#include "stm32g4/usart.hpp"

using namespace brio;

static_assert(dma_present(1) && dma_present(2) && !dma_present(3) && !dma_present(0));
static_assert(dma_channels(1) == dma_channels(2) && dma_channels(3) == 0);
static_assert(dma_base(1) + 8u == DMA1_Channel1_BASE && dma_base(2) + 8u + 5u * 0x14u == DMA2_Channel6_BASE);
#if defined(DMA1_Channel8_BASE)
static_assert(dma_channels(1) == 8 && dmamux_channels() == 16);
static_assert(dmamux_channel_of(1, 8) == 7 && dmamux_channel_of(2, 1) == 8 && dmamux_channel_of(2, 8) == 15);
static_assert(DMAMUX1_BASE + 4u * dmamux_register_of(7) == DMAMUX1_Channel7_BASE &&
              DMAMUX1_BASE + 4u * dmamux_register_of(15) == DMAMUX1_Channel15_BASE);
static_assert(dma_channel_irq(1, 7) == 17 && dma_channel_irq(1, 8) == 96);
static_assert(dma_channel_irq(2, 6) == 97 && dma_channel_irq(2, 7) == 98 && dma_channel_irq(2, 8) == 99);
#else
static_assert(dma_channels(1) == 6 && dmamux_channels() == 12);
static_assert(dmamux_channel_of(1, 6) == 5 && dmamux_channel_of(2, 1) == 6 && dmamux_channel_of(2, 6) == 11);
static_assert(dmamux_register_of(6) == 8 && dmamux_register_of(11) == 13);
static_assert(DMAMUX1_BASE + 4u * dmamux_register_of(11) == DMAMUX1_Channel11_BASE);
static_assert(dma_channel_irq(2, 6) == 97);
#endif
static_assert(DMAMUX1_BASE + 4u * dmamux_register_of(5) == DMAMUX1_Channel5_BASE &&
              DMAMUX1_BASE + 4u * dmamux_register_of(6) == DMAMUX1_Channel6_BASE);
static_assert(dmamux_channel_of(1, 0) == 0xFF && dmamux_channel_of(1, dma_channels(1) + 1u) == 0xFF);
static_assert(dma_channel_irq(1, 1) == 11 && dma_channel_irq(1, 2) == 12 && dma_channel_irq(1, 3) == 13 &&
              dma_channel_irq(1, 4) == 14 && dma_channel_irq(1, 5) == 15 && dma_channel_irq(1, 6) == 16);
static_assert(dma_channel_irq(2, 1) == 56 && dma_channel_irq(2, 2) == 57 && dma_channel_irq(2, 3) == 58 &&
              dma_channel_irq(2, 4) == 59 && dma_channel_irq(2, 5) == 60);
static_assert(dmamux_irq() == 94);
static_assert(dma_clock_mask(1) == dma_reset_mask(1) && dma_clock_mask(2) == dma_reset_mask(2) &&
              dma_clock_mask(1) == 1u << 0 && dma_clock_mask(2) == 1u << 1 && dmamux_clock_mask == 1u << 2);

// The serial ports' requests, receive and transmit (RM0440 table 93).
static_assert(Usart<1>::dma_rx_request() == 24 && Usart<1>::dma_tx_request() == 25);
static_assert(Usart<2>::dma_rx_request() == 26 && Usart<2>::dma_tx_request() == 27);
#if defined(USART3_BASE)
static_assert(Usart<3>::dma_rx_request() == 28 && Usart<3>::dma_tx_request() == 29);
#endif
#if defined(UART4_BASE)
static_assert(Usart<4>::dma_rx_request() == 30 && Usart<4>::dma_tx_request() == 31);
#endif
#if defined(UART5_BASE)
static_assert(Usart<5>::dma_rx_request() == 32 && Usart<5>::dma_tx_request() == 33);
#endif
static_assert(Lpuart<1>::dma_rx_request() == 34 && Lpuart<1>::dma_tx_request() == 35);

#include "../st/dma_v1_verbs.hpp"

namespace {

/// The Uart, the LpUart and the SpiHost with their slots filled.
constexpr UartPins uart_pins{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
using EngineUart = Uart<2, uart_pins, 64, 256, DmaTxEngine<1, 4>, DmaRxEngine<1, 5>>;
constexpr UartPins lpuart_pins{.tx = {'A', 2, PinFunction::af12}, .rx = {'A', 3, PinFunction::af12}};
using EngineLpUart = LpUart<1, lpuart_pins, 64, 64, DmaTxEngine<2, 4>, DmaRxEngine<2, 5>>;
constexpr SpiPins spi_pins{.sck = {'A', 5, PinFunction::af5},
                           .miso = {'A', 6, PinFunction::af5},
                           .mosi = {'A', 7, PinFunction::af5},
                           .nss = {}};
using EngineSpi = SpiHost<1, spi_pins, DmaTxEngine<2, 1, uint16_t>, DmaRxEngine<2, 2, uint16_t>>;

void engined_transports() {
    constexpr Clock<ClockSource::hsi, 16'000'000> clock;
    (void)EngineUart::init(clock, 115200);
    (void)EngineUart::write_bulk(std::span<const uint8_t>(bytes, 4));
    (void)EngineUart::dma_isr();
    (void)EngineUart::isr();
    (void)EngineUart::read_bulk(std::span<uint8_t>(bytes, 4));
    EngineUart::release();
    (void)EngineLpUart::init(clock, 115200);
    (void)EngineLpUart::dma_isr();
    (void)EngineLpUart::isr();
    EngineLpUart::release();
    (void)EngineSpi::init(clock);
    (void)EngineSpi::start({});
    (void)EngineSpi::dma_isr();
    (void)EngineSpi::error_isr();
    EngineSpi::release();
}

} // namespace

void family_stm32g4_dma();
void family_stm32g4_dma() {
    one_controller<1>();
    one_controller<2>();
    the_multiplexer();

    engines_at<1, 1, uint8_t>(bytes, rx_bytes[0], rx_bytes[1]);
    engines_at<1, 2, uint16_t>(halves, rx_halves[0], rx_halves[1]);
    engines_at<2, dma_channels(2), uint32_t>(words, rx_words[0], rx_words[1]);
    circular_receive<1, 1, uint8_t, ring_bytes>();
    circular_receive<1, 2, uint16_t, ring_halves>();
    circular_receive<2, 3, uint32_t, ring_words>();
    copy_engine<1, 3>();
    copy_engine<2, 6>();
    engined_transports();
}
