// GPDMA family smoke TU: the controller, every channel of both, the raw
// block, the two transport engines in both shapes, the copy engine and the
// USART's engine slots, on every RM0481 class; the H503 and the H5Ex/H5Fx
// refuse a channel by name (neg/dma_manual_unread.cpp), so the verbs are
// compiled where the reserve knows the GPDMA.
#include <span>

#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/usart.hpp"
#include "util/ring.hpp"

using namespace brio;

// The vocabulary: the flags' byte form, the widths, the burst words.
static_assert(DmaFlag::byte(DmaFlag::complete) == 0x01u && DmaFlag::byte(DmaFlag::half) == 0x02u &&
              DmaFlag::byte(DmaFlag::error) == 0x1Cu);
static_assert(dma_width_bytes(DmaWidth::half) == 2u && dma_width_of<uint32_t>() == DmaWidth::word);
static_assert(gpdma_detail::tr1_word(DmaWidth::word, true, 4, 0, DmaWidth::word, true, 4, 1) ==
              (DMA_CTR1_SINC | DMA_CTR1_DINC | DMA_CTR1_DAP | (3u << DMA_CTR1_SBL_1_Pos) |
               (3u << DMA_CTR1_DBL_1_Pos) | (2u << DMA_CTR1_SDW_LOG2_Pos) | (2u << DMA_CTR1_DDW_LOG2_Pos)));
static_assert(static_cast<uint32_t>(DmaPriority::high) == 3u);
// Table 140 and table 144.
static_assert(gpdma_fifo_bytes(0) == 8u && gpdma_fifo_bytes(3) == 8u && gpdma_fifo_bytes(4) == 32u &&
              gpdma_fifo_bytes(7) == 32u);
static_assert(!gpdma_two_d(5) && gpdma_two_d(6) && gpdma_early_termination(0) && !gpdma_early_termination(3));
static_assert(gpdma_channel_base(1, 0) == GPDMA1_Channel0_BASE && gpdma_channel_base(2, 7) == GPDMA2_Channel7_BASE);
// The raw block's rules.
static_assert(dma_block_valid(DmaBlock{.source = 0x20000000u, .destination = 0x20001000u, .bytes = 16u}));
static_assert(!dma_block_valid(DmaBlock{.source = 0x20000001u, .destination = 0x20001000u, .bytes = 16u,
                                        .source_width = DmaWidth::half, .destination_width = DmaWidth::half}));
static_assert(!dma_block_valid(DmaBlock{.source = 0x20000000u, .destination = 0x20001000u, .bytes = 0u}));
static_assert(!dma_block_valid(DmaBlock{.source = 0x20000000u, .destination = 0x20001000u, .bytes = 0x10000u}));

#if !defined(STM32H503xx) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)
// Table 142's serial rows.
static_assert(gpdma_usart_rx_request(1) == 21u && gpdma_usart_tx_request(1) == 22u &&
              gpdma_usart_rx_request(3) == 25u && gpdma_lpuart_tx_request(1) == 46u);
#if defined(STM32H562xx) || defined(STM32H563xx) || defined(STM32H573xx)
static_assert(gpdma_usart_rx_request(12) == 43u && gpdma_usart_tx_request(12) == 44u);
#endif
static_assert(DmaCopyEngine<1, 4>::burst_bytes == 16u && DmaCopyEngine<2, 2>::burst_bytes == 4u);
// The copy's port choice: one slave within an SRAM, two across a boundary of
// the three, the rest told apart by the top byte.
static_assert(Stm32h5Gpdma::one_slave(SRAM1_BASE_NS, sram2_base - 1u) &&
              Stm32h5Gpdma::one_slave(sram2_base, sram3_base - 1u) &&
              Stm32h5Gpdma::one_slave(sram3_base, sram3_base + sram3_bytes - 1u));
static_assert(!Stm32h5Gpdma::one_slave(sram2_base - 1u, sram2_base) &&
              !Stm32h5Gpdma::one_slave(sram2_base, sram2_base - 1u) &&
              !Stm32h5Gpdma::one_slave(sram3_base - 1u, sram3_base) &&
              !Stm32h5Gpdma::one_slave(SRAM1_BASE_NS, sram3_base));
static_assert(!Stm32h5Gpdma::one_slave(FLASH_BASE_NS, SRAM1_BASE_NS) &&
              !Stm32h5Gpdma::one_slave(SRAM1_BASE_NS, FLASH_BASE_NS) &&
              !Stm32h5Gpdma::one_slave(FLASH_BASE_NS, sram3_base) &&
              Stm32h5Gpdma::one_slave(FLASH_BASE_NS, FLASH_BASE_NS + 0x1000u));

template <uint8_t N, uint8_t C>
void channel_verbs() {
    using Ch = DmaChannel<N, C>;
    (void)Ch::enabled();
    (void)Ch::idle();
    (void)Ch::status();
    (void)Ch::flags();
    Ch::clear(DmaFlag::all);
    (void)Ch::fifo_level();
    (void)Ch::remaining_bytes();
    (void)Ch::source();
    (void)Ch::destination();
    (void)Ch::control();
    (void)Ch::reset();
    static uint32_t a[4];
    static uint32_t b[4];
    if (Ch::load(DmaBlock{.source = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(a)),
                          .destination = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(b)),
                          .bytes = sizeof(a),
                          .source_width = DmaWidth::word,
                          .destination_width = DmaWidth::word,
                          .source_burst = 4,
                          .destination_burst = 4})) {
        Ch::enable();
    }
}

template <uint8_t N, uint8_t... C>
void every_channel(std::integer_sequence<uint8_t, C...>) {
    (channel_verbs<N, C>(), ...);
}

void controllers() {
    Dma<1>::init();
    Dma<2>::bus_clock(true);
    (void)Dma<2>::bus_clock();
    (void)Dma<1>::pending();
    Dma<2>::reset();
    every_channel<1>(std::make_integer_sequence<uint8_t, 8>{});
    every_channel<2>(std::make_integer_sequence<uint8_t, 8>{});
}

// The engines by hand: a transmit engine of half-words, a receive engine in
// both shapes, the copy engine at every beat. A program that arms an engine
// by hand claims its channel beside it.
struct HandTag {};
using HandTx = DmaTxEngine<1, 2, uint16_t>;
using HandRx = DmaRxEngine<2, 3, uint16_t>;
static_assert(dma_claim<DmaSlotId<1, 2>, DmaOwner<DmaPeriph::spi, 1, DmaSignal::tx>>);
static_assert(dma_claim<DmaSlotId<2, 3>, HandTag>);
uint16_t ring16[256];
using Ring16 = HardwareRing<ring16, HandRx>;

void hand_engines(volatile void* reg) {
    HandTx::arm(reg, 7u);
    HandTx::arm(reg, 7u, DmaPriority::high, DmaIrq::error_only);
    static const uint8_t bytes[4] = {1, 2, 3, 4};
    static const uint16_t halves[4] = {1, 2, 3, 4};
    (void)HandTx::start(std::span<const uint8_t>(bytes));
    (void)HandTx::start(std::span<const uint16_t>(halves));
    (void)HandTx::start_fixed(&halves[0], 4);
    if (HandTx::claim()) {
        if (!HandTx::launch(std::span<const uint16_t>(halves))) {
            HandTx::unclaim();
        }
    }
    HandTx::mark_busy();
    const uint8_t f = HandTx::service();
    if ((f & HandTx::flag_error) != 0u) {
        (void)HandTx::abandon();
    } else if ((f & HandTx::flag_complete) != 0u) {
        (void)HandTx::complete();
    }
    (void)HandTx::busy();
    (void)HandTx::in_flight();
    (void)HandTx::faults();
    HandTx::clear_faults();
    HandTx::stop();

    HandRx::arm(reg, 6u);
    static uint16_t run[8];
    static uint8_t cell;
    (void)HandRx::start(std::span<uint16_t>(run));
    (void)HandRx::start_discard(&cell, 8);
    (void)HandRx::take();
    (void)HandRx::full();
    (void)HandRx::capacity();
    (void)HandRx::taken();
    HandRx::arm(reg, 6u, ring16, DmaPriority::high);
    (void)HandRx::start();
    (void)Ring16::read_span();
    (void)Ring16::consume(1);
    (void)HandRx::idle();
    (void)HandRx::complete();
    (void)HandRx::service();
    (void)HandRx::abandon();
    HandRx::stop();
}

void copies() {
    using Copier = DmaCopyEngine<1, 4>;
    Copier::arm();
    Copier::arm(DmaPriority::high);
    static uint8_t b8[64];
    static uint16_t b16[32];
    static uint32_t b32[16];
    static const uint32_t word = 0xA5A5A5A5u;
    static const uint16_t half = 0x001Fu;
    static const uint8_t byte = 0x5Au;
    (void)Copier::copy(b8, b8 + 32, 32u);
    (void)Copier::copy(b16, b16 + 16, 16u);
    (void)Copier::copy(b32, b32 + 8, 8u);
    (void)Copier::fill(b32, &word, 16u);
    (void)Copier::fill(b16, &half, 32u);
    (void)Copier::fill(b8, &byte, 64u);
    while (Copier::busy()) {
    }
    (void)Copier::abandon();
    (void)Copier::faults();
    using Small = DmaCopyEngine<2, 2>;
    Small::arm();
    (void)Small::copy(b8, b8 + 32, 32u);
}

// The USART's two slots filled: the console's engines on GPDMA1, a second
// instance's on GPDMA2, a transmit engine alone on USART2, USART6 (its two
// engines on the two controllers) and the basic UART4 with both, LPUART1's
// beside them; each task claims its channels for its requests.
using Clk = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>;
constexpr Clk clk;
constexpr UartPins console_pins{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
using Console = Uart<1, console_pins, 256, 256, DmaTxEngine<1, 0>, DmaRxEngine<1, 1>>;
#if defined(BRIO_STM32H5_PACKAGE_PINS) && BRIO_STM32H5_PACKAGE_PINS == 48
// The STM32H523's LQFP48 bonds no PC4: USART3_RX on PB1 (DS14540 table 14).
constexpr UartPins second_pins{.tx = {'B', 10, PinFunction::af7}, .rx = {'B', 1, PinFunction::af7}};
#else
constexpr UartPins second_pins{.tx = {'B', 10, PinFunction::af7}, .rx = {'C', 4, PinFunction::af7}};
#endif
using Second = Uart<3, second_pins, 64, 64, DmaTxEngine<2, 0>, DmaRxEngine<2, 1>,
                    UartOptions{.rx_priority = DmaPriority::low_weight_high}>;
using TxOnly = Uart<2, UartPins{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}}, 64, 64,
                    DmaTxEngine<1, 5>>;

using LowPower = LpUart<1, UartPins{.tx = {'B', 6, PinFunction::af8}, .rx = {'B', 7, PinFunction::af8}}, 64, 64,
                        DmaTxEngine<2, 5>, DmaRxEngine<2, 6>>;
static_assert(Stm32h5Usart::dma_rx_request<StUsartKind::lpuart, 1>() == 45u &&
              Stm32h5Usart::dma_tx_request<StUsartKind::lpuart, 1>() == 46u);
#if defined(BRIO_STM32H5_PACKAGE_PINS) && BRIO_STM32H5_PACKAGE_PINS == 48
// No PC6/PC7 on the STM32H523's LQFP48: USART6 on PB5/PB6 at AF6 (DS14540 table 14).
constexpr UartPins sixth_pins{.tx = {'B', 5, PinFunction::af6}, .rx = {'B', 6, PinFunction::af6}};
#else
constexpr UartPins sixth_pins{.tx = {'C', 6, PinFunction::af7}, .rx = {'C', 7, PinFunction::af7}};
#endif
using Sixth = Uart<6, sixth_pins, 64, 64, DmaTxEngine<1, 3>, DmaRxEngine<2, 4>>;
static_assert(Stm32h5Usart::dma_rx_request<StUsartKind::usart, 6>() == 31u &&
              Stm32h5Usart::dma_tx_request<StUsartKind::usart, 6>() == 32u);
#if defined(UART4_BASE)
// A basic UART (no synchronous or smartcard mode, table 625) takes the
// engines like a full USART: table 142's rows 27 and 28.
using Basic = Uart<4, UartPins{.tx = {'A', 0, PinFunction::af8}, .rx = {'A', 1, PinFunction::af8}}, 64, 64,
                   DmaTxEngine<1, 6>, DmaRxEngine<1, 7>>;
static_assert(!Usart<4>::is_full && Stm32h5Usart::dma_rx_request<StUsartKind::usart, 4>() == 27u &&
              Stm32h5Usart::dma_tx_request<StUsartKind::usart, 4>() == 28u);
#endif

void uarts() {
    (void)LowPower::init(clk, 115200);
    LowPower::release();
    (void)Console::init(clk, 115200);
    (void)Console::dma_isr();
    (void)Console::isr();
    (void)Console::harvest();
    (void)Console::dma_faults();
    Console::release();
    (void)Second::init(clk, 1'000'000);
    Second::release();
    (void)TxOnly::init(clk, 115200);
    TxOnly::release();
    (void)Sixth::init(clk, 115200);
    (void)Sixth::dma_isr();
    Sixth::release();
#if defined(UART4_BASE)
    (void)Basic::init(clk, 115200);
    (void)Basic::dma_isr();
    Basic::release();
#endif
}
#endif
