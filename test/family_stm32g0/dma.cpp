// Family smoke TU: stm32g0/dma.hpp instantiated for every DMA controller
// and every channel each device header of the pack declares, plus the
// whole DMAMUX surface and the four engines at every element width.
// Instantiation only - no main(), no hardware.
//
// WHAT THIS FIXTURE IS REALLY FOR. Three things this stratum cannot check
// any other way:
//
//  1. THE PER-PART GEOMETRY. DMA2 exists on the G0Bx/G0C1 class alone;
//     DMA1 has seven channels there and on the G05x/G06x/G07x/G08x, five
//     on the G03x/G04x; the DMAMUX has twelve, seven and five multiplexer
//     channels to match. All of it is counted off the device header's own
//     DMAn_ChannelK_BASE / DMAMUX1_ChannelK_BASE symbols in
//     stm32g0/device_tables.hpp, and this file is where the counts are
//     re-stated as static_asserts - HEADER-AGNOSTICALLY, each keyed on
//     the presence symbol that decides it.
//
//  2. THE VECTOR MAP. Three lines serve twelve channels and the third
//     one's NAME comes in three spellings
//     (DMA1_Ch4_7_DMA2_Ch1_5_DMAMUX1_OVR / DMA1_Ch4_7_DMAMUX1_OVR /
//     DMA1_Ch4_5_DMAMUX1_OVR). A wrong line is a silent Default_Handler
//     spin - the samc21 stratum's NMI lesson - so every present channel's
//     irq() is evaluated here on every header, and the third line's
//     spelling is demanded from the presence that names it.
//
//  3. THE util CONTRACTS. util/block_stream.hpp was written BEFORE its
//     second implementation exactly so that friction would show up as a
//     concept that does not fit. These static_asserts are that
//     measurement: DmaLoopEngine is a BlockPlayer and DmaPingPongEngine a
//     BlockSource at every width, unchanged, on this architecture -
//     and DmaTxEngine is NEITHER, which is what makes the two concepts
//     say something (test/family_stm32g0/neg/dma_tx_engine_is_no_source.cpp
//     is the refusal side of the same claim).

#include <stdint.h>

#include "stm32g0/dma.hpp"
#include "stm32g0/tim.hpp"
#include "stm32g0/usart.hpp"
#include "util/block_stream.hpp"
#include "util/ring.hpp"
#include "util/stream.hpp"

using namespace brio;

// ---- presence and geometry, as the header states it ------------------------
static_assert(dma_present(1), "every part of this family has DMA1");
static_assert(!dma_present(3), "there is no third controller anywhere");

#if defined(DMA2_BASE)
static_assert(dma_present(2), "this part has a second controller");
static_assert(dma_channels(1) == 7 && dma_channels(2) == 5);
static_assert(dmamux_channels() == 12, "table 54: twelve on the G0Bx/G0C1");
static_assert(dma_channel_irq(1, 4) == DMA1_Ch4_7_DMA2_Ch1_5_DMAMUX1_OVR_IRQn &&
              dma_channel_irq(2, 5) == DMA1_Ch4_7_DMA2_Ch1_5_DMAMUX1_OVR_IRQn);
#elif defined(DMA1_Channel7_BASE)
static_assert(!dma_present(2), "one controller on this part");
static_assert(dma_channels(1) == 7);
static_assert(dmamux_channels() == 7, "table 54: seven on the G05x/G06x/G07x/G08x");
static_assert(dma_channel_irq(1, 4) == DMA1_Ch4_7_DMAMUX1_OVR_IRQn &&
              dma_channel_irq(1, 7) == DMA1_Ch4_7_DMAMUX1_OVR_IRQn);
#else
static_assert(!dma_present(2), "one controller on this part");
static_assert(dma_channels(1) == 5);
static_assert(dmamux_channels() == 5, "table 54: five on the G03x/G04x");
static_assert(dma_channel_irq(1, 4) == DMA1_Ch4_5_DMAMUX1_OVR_IRQn &&
              dma_channel_irq(1, 5) == DMA1_Ch4_5_DMAMUX1_OVR_IRQn);
#endif
static_assert(dma_channel_irq(1, 1) == DMA1_Channel1_IRQn &&
              dma_channel_irq(1, 2) == DMA1_Channel2_3_IRQn &&
              dma_channel_irq(1, 3) == DMA1_Channel2_3_IRQn);
static_assert(dmamux_irq() == dma_channel_irq(1, 4),
              "the DMAMUX overrun shares the third channel line");

static_assert(dmamux_generators() == 4, "table 54: four request generators everywhere");

// 11.3.2's hardwired map, at both ends of it.
static_assert(dmamux_channel_of(1, 1) == 0);
static_assert(dmamux_channel_of(1, dma_channels(1)) == dma_channels(1) - 1u);
#if defined(DMA2_BASE)
static_assert(dmamux_channel_of(2, 1) == 7);
static_assert(dmamux_channel_of(2, 5) == 11);
#endif
static_assert(dmamux_channel_of(1, 8) == 0xFF, "no controller of this family has eight");

#include "../st/dma_v1_verbs.hpp"

namespace {

/// A byte transport on both engines: pump_tx()'s claim under the guard
/// and its launch outside it, the receive engine's ring and the view the
/// transport reads it through, the ISR body.
constexpr UartPins engine_pins{.tx = {'A', 2, PinFunction::af1}, .rx = {'A', 3, PinFunction::af1}};
using EngineUart = Uart<2, engine_pins, 64, 256, DmaTxEngine<1, 4>, DmaRxEngine<1, 5>>;
/// The receive ring ranked by the program (docs/design/dma.md's knob), and
/// the same engines with the FIFO off - no kick to compile there.
using RankedUart = Uart<2, engine_pins, 64, 256, DmaTxEngine<1, 4>, DmaRxEngine<1, 5>,
                        UartOptions{.rx_priority = DmaPriority::low}>;
using NoFifoUart = Uart<2, engine_pins, 64, 256, DmaTxEngine<1, 4>, DmaRxEngine<1, 5>,
                        UartOptions{.fifo = false}>;
/// Both bodies in SRAM (util/placement.hpp): the completion with the next
/// block's launch flattened into it, the receive marks, and isr().
using RamEngineUart =
    Uart<2, engine_pins, 64, 256, DmaTxEngine<1, 4>, DmaRxEngine<1, 5>, UartOptions{}, InRam>;
static_assert(RankedUart::options.rx_priority == DmaPriority::low &&
              EngineUart::options.rx_priority == DmaPriority::very_high);
static_assert(EngineUart::rx_kick == EngineUart::fifo_mode && !NoFifoUart::rx_kick);
static_assert(EngineUart::rx_threshold_in_force == UartFifoThreshold::seven_eighths,
              "under a receive engine the threshold is the wedge's watch");

void engined_transport() {
    constexpr Clock<ClockSource::pll, 64'000'000> clock;
    (void)EngineUart::init(clock, 115200);
    (void)EngineUart::write_byte(0x55);
    (void)EngineUart::write_bulk(std::span<const uint8_t>(bytes, 4));
    (void)EngineUart::dma_isr();
    (void)EngineUart::harvest();
    static_assert(SpanSource<EngineUart>, "the engined transport lends the ring in place");
    uint8_t b = 0;
    (void)EngineUart::read_byte(b);
    (void)EngineUart::read_bulk(std::span<uint8_t>(bytes, 4));
    const bool intact = EngineUart::consume(static_cast<uint32_t>(EngineUart::read_span().size()));
    (void)intact;
    (void)EngineUart::rx_pending();
    (void)EngineUart::rx_overruns();
    (void)EngineUart::rx_kicks();
    (void)EngineUart::isr();
    EngineUart::clear_errors();
    EngineUart::release();
    (void)RankedUart::init(clock, 115200);
    (void)RankedUart::isr();
    (void)RankedUart::dma_isr();
    RankedUart::release();
    (void)NoFifoUart::init(clock, 115200);
    (void)NoFifoUart::isr();
    (void)NoFifoUart::rx_kicks();
    (void)RamEngineUart::init(clock, 115200);
    (void)RamEngineUart::write_bulk(std::span<const uint8_t>(bytes, 4));
    (void)RamEngineUart::isr();
    (void)RamEngineUart::dma_isr();
    RamEngineUart::release();
    Usart<2>::rx_request_restart();
    Usart<2>::dma_receive(true);
    Usart<2>::dma_transmit(false);
}

}   // namespace

void family_stm32g0_dma();
void family_stm32g0_dma() {
    one_controller<1>();
#if defined(DMA2_BASE)
    one_controller<2>();
#endif
    the_multiplexer();

    engines_at<1, 1, uint8_t>(bytes, rx_bytes[0], rx_bytes[1]);
    engines_at<1, 2, uint16_t>(halves, rx_halves[0], rx_halves[1]);
    engines_at<1, 3, uint32_t>(words, rx_words[0], rx_words[1]);
    circular_receive<1, 1, uint8_t, ring_bytes>();
    circular_receive<1, 2, uint16_t, ring_halves>();
    circular_receive<1, 3, uint32_t, ring_words>();
    circular_receive<1, 4, uint32_t, ring_halves>();   // a half-word ring on a word binding
#if defined(DMA2_BASE)
    engines_at<2, 5, uint32_t>(words, rx_words[0], rx_words[1]);
    circular_receive<2, 5, uint8_t, ring_bytes>();
    copy_engine<2, 1>();
#endif
    copy_engine<1, 1>();
    engined_transport();
}

// ---- what the peripherals publish ------------------------------------------
// The request ids are RM0444 table 55's and no header of this pack declares
// one, so the fixture is where the two publishing drivers are held to the
// SAME table: a request line belongs to exactly one peripheral function,
// and a duplicate here would be two channels fighting over one row
// (11.4.4's caution).
static_assert(Usart<1>::dma_rx_request() == 50 && Usart<1>::dma_tx_request() == 51);
static_assert(Usart<2>::dma_rx_request() == 52 && Usart<2>::dma_tx_request() == 53);
static_assert(Tim<1>::dma_update_request() == 25);
#if defined(TIM2_BASE)
static_assert(Tim<2>::dma_update_request() == 31 && Tim<2>::dma_compare_request(0) == 26);
static_assert(Tim<2>::dma_compare_request(4) == dma_request_none,
              "a fifth channel is not a request row");
#endif
static_assert(Tim<3>::dma_update_request() == 37 && Tim<3>::dma_trigger_request() == 36);
static_assert(Tim<16>::dma_update_request() == 46 && Tim<16>::dma_compare_request(0) == 44);
static_assert(Tim<14>::dma_update_request() == dma_request_none,
              "DS13560 table 7: TIM14 generates no DMA request at all");
static_assert(!Tim<14>::has_dma_request);
static_assert(Tim<3>::dma_compare_request(4) == dma_request_none,
              "a channel past the count has no request line");
