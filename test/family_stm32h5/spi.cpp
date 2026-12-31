// SPI family smoke TU: the Spi<n> resource, the SpiHost task polled and on
// the GPDMA's engines, the SpiClient task, on every instance the header
// declares; the H503 and the H5Ex/H5Fx refuse a SPI by name
// (neg/spi_manual_unread.cpp), so the verbs are compiled where the reserve
// knows the SPI. The pads are PA4..PA8, the bench pair's wires: SPI1 at
// AF5 and SPI6 at AF8 (DS14258 tables 15 and 16), bonded in every package;
// the other instances on pads of port B and C every package bonds.
#include <span>

#include "kernel/event_queue.hpp"
#include "kernel/tenuto.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/spi.hpp"
#include "util/spi_bus.hpp"

using namespace brio;

// Table 645's two classes and table 142's requests.
static_assert(spi_max_bits(1) == 32u && spi_max_bits(3) == 32u && spi_max_bits(4) == 16u && spi_max_bits(6) == 16u);
static_assert(spi_fifo_bytes(2) == 16u && spi_fifo_bytes(5) == 8u);
static_assert(spi_clock_select_pos(1) == 0u && spi_clock_select_pos(6) == 15u);
static_assert(spi_present(1) && spi_present(2) && spi_present(3) && !spi_present(0) && !spi_present(7));
static_assert(spi_bus_clock(1).bus == UsartBus::apb2 && spi_bus_clock(2).bus == UsartBus::apb1l);
static_assert(spi_irq(1) == SPI1_IRQn && spi_irq(3) == SPI3_IRQn);
static_assert(spi_kernel_code(1, SpiKernel::hsi) == 4u && spi_kernel_code(1, SpiKernel::pclk) == 0xFFu);
static_assert(spi_kernel_code(4, SpiKernel::hsi) == 3u && spi_kernel_code(4, SpiKernel::hse) == 5u);
static_assert(spi_kernel_ceiling_hz(VoltageScale::vos0) == 125'000'000u &&
              spi_kernel_ceiling_hz(VoltageScale::vos3) == 50'000'000u);
static_assert(spi_sck_pad_ceiling_hz(PinSel{'B', 13, PinFunction::af5}) == 3'000'000u);
// Table 115's master row without VDD known: 1.71 V's 120 MHz, under table 21's 125.
static_assert(spi_sck_pad_ceiling_hz(PinSel{'A', 5, PinFunction::af5}) == 120'000'000u);

#if defined(STM32H562xx) || defined(STM32H563xx)
// DS14258's map, a cell of each table and a pad with no such function.
static_assert(spi_pad_function(1, SpiSignal::sck, 'A', 5) == 5u);
static_assert(spi_pad_function(6, SpiSignal::sck, 'A', 5) == 8u);
static_assert(spi_pad_function(1, SpiSignal::rdy, 'A', 8) == 5u);
static_assert(spi_pad_function(6, SpiSignal::rdy, 'A', 8) == 0xFFu);
static_assert(spi_pad_function(3, SpiSignal::mosi, 'D', 6) == 5u);
static_assert(spi_has_bonded_rdy(1));
#endif

#if defined(STM32H523xx)
// DS14540's map: SPI4 on ports A to C, SPI1's MOSI on PB15 at AF6, no
// SPI6; on the LQFP48 SPI2's RDY (PC0, PD5) is not bonded.
static_assert(spi_pad_function(1, SpiSignal::sck, 'A', 5) == 5u);
static_assert(spi_pad_function(4, SpiSignal::sck, 'A', 0) == 5u);
static_assert(spi_pad_function(4, SpiSignal::miso, 'B', 7) == 5u);
static_assert(spi_pad_function(4, SpiSignal::mosi, 'A', 8) == 6u);
static_assert(spi_pad_function(1, SpiSignal::mosi, 'B', 15) == 6u);
static_assert(spi_pad_function(3, SpiSignal::mosi, 'A', 4) == 4u);
static_assert(spi_pad_function(6, SpiSignal::sck, 'A', 5) == 0xFFu);
static_assert(spi_has_bonded_rdy(1) && spi_has_bonded_rdy(3));
static_assert(package != Package::lqfp48 || !spi_has_bonded_rdy(2));
#endif

#if !defined(STM32H503xx) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)
static_assert(gpdma_spi_rx_request(1) == 6u && gpdma_spi_tx_request(1) == 7u && gpdma_spi_rx_request(3) == 10u);

using SysClock = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>;
constexpr SysClock clock{};
// The bus clock as a kernel clock: SPI4's and SPI6's PCLK2, SPI5's PCLK3 (11.8.42).
static_assert(spi_kernel_hz<SysClock>(4, SpiKernel::pclk) == SysClock::pclk2_hz &&
              spi_kernel_hz<SysClock>(5, SpiKernel::pclk) == SysClock::pclk3_hz);
// The PLL outputs (11.8.42): PLL1's Q and PLL2's and PLL3's P on SPI1..3,
// PLL2's and PLL3's Q on SPI4..6, PLL3's codes refused where it is missing.
using PllClock = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000, HseMode::crystal,
                       PllOutputs{.pll1_q = 125'000'000, .pll2_p = 80'000'000, .pll2_q = 60'000'000}>;
static_assert(spi_kernel_code(1, SpiKernel::pll1_q) == 0 && spi_kernel_code(2, SpiKernel::pll2_p) == 1 &&
              spi_kernel_code(4, SpiKernel::pll2_q) == 1 && spi_kernel_code(1, SpiKernel::pll2_q) == 0xFF &&
              spi_kernel_code(6, SpiKernel::pll2_p) == 0xFF);
static_assert(spi_kernel_code(3, SpiKernel::pll3_p) == (pll3_present ? 2 : 0xFF));
static_assert(spi_kernel_runs<PllClock>(SpiKernel::pll2_p) && !spi_kernel_runs<PllClock>(SpiKernel::pll3_q) &&
              !spi_kernel_runs<SysClock>(SpiKernel::pll1_q));
static_assert(spi_kernel_hz<PllClock>(1, SpiKernel::pll1_q) == 125'000'000u);

constexpr SpiPins spi1_pins{
    .sck = {'A', 5, PinFunction::af5},
    .miso = {'A', 6, PinFunction::af5},
    .mosi = {'A', 7, PinFunction::af5},
    .nss = {'A', 4, PinFunction::af5},
    .rdy = {'A', 8, PinFunction::af5},
};
constexpr SpiPins spi1_plain{
    .sck = {'A', 5, PinFunction::af5},
    .miso = {'A', 6, PinFunction::af5},
    .mosi = {'A', 7, PinFunction::af5},
};
#if defined(BRIO_STM32H5_PACKAGE_PINS) && BRIO_STM32H5_PACKAGE_PINS == 48
// The STM32H523's LQFP48 bonds no port C pad but PC13..PC15: SPI2 and SPI3
// on port B (DS14540 table 14).
constexpr SpiPins spi2_pins{
    .sck = {'B', 10, PinFunction::af5},
    .miso = {'B', 14, PinFunction::af5},
    .mosi = {'B', 15, PinFunction::af5},
    .speed = PinSpeed::low,
};
constexpr SpiPins spi3_pins{
    .sck = {'B', 3, PinFunction::af6},
    .miso = {'B', 4, PinFunction::af6},
    .mosi = {'B', 5, PinFunction::af7},
};
#else
constexpr SpiPins spi2_pins{
    .sck = {'B', 10, PinFunction::af5},
    .miso = {'C', 2, PinFunction::af5},
    .mosi = {'C', 1, PinFunction::af5},
    .speed = PinSpeed::low,
};
constexpr SpiPins spi3_pins{
    .sck = {'C', 10, PinFunction::af6},
    .miso = {'C', 11, PinFunction::af6},
    .mosi = {'C', 12, PinFunction::af6},
};
#endif

using Host = SpiHost<1, spi1_plain>;
using ReadyHost = SpiHost<1, spi1_pins, DmaTxEngine<1, 0, uint32_t>, DmaRxEngine<1, 1, uint32_t>>;
using ByteHost = SpiHost<2, spi2_pins, DmaTxEngine<1, 2>, DmaRxEngine<1, 3>>;
using Host3 = SpiHost<3, spi3_pins>;
using Client = SpiClient<1, spi1_pins>;
static_assert(!Host::has_dma && ReadyHost::has_dma && ReadyHost::has_ready && !Host::has_ready);
static_assert(Client::has_nss_pad && Client::has_ready);

template <typename H>
void host_verbs() {
    (void)H::init(clock, 8'000'000);
    (void)H::init(clock, typename H::Config{.max_sck_hz = 1'000'000, .frame_gap = 2, .sample_late = spi_has_sampling_delay});
    (void)H::init(clock, typename H::Config{.ready_wait_min_us = 500, .ready_active_low = true});
    static uint8_t buf[8];
    typename H::Request r{};
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(buf));
    r.rx = lend<Lease::reply>(buf);
    r.len = 8;
    r.bits = SpiDataSize::bits16;
    (void)H::start(r);
    r.engine = SpiEngine::dma;
    (void)H::start(r);
    (void)H::dma_isr();
    (void)H::status();
    H::prime(SpiMode::mode3, SpiClock::div8);
    H::bit_order(true);
    (void)H::clock_for(2'000'000);
    (void)H::sck_hz(SpiClock::div4);
    (void)H::reference_hz();
    (void)H::recover();
    H::release();
}

/// The arbiter over the engined host, posted to and stepped.
using P = Stm32h5Platform<>;
using Arb = SpiBus<ReadyHost, P, 4>;
class Sink {
public:
    using Event = SpiDone;
    static inline EventQueue<Event, 4, P> queue;
    static void init() {}
    static void dispatch(const Event&) {}
};
using Kernel = Tenuto<P, Sink, Arb>;

void kernel() {
    Kernel::init_all();
    static uint8_t out[8];
    ReadyHost::Request r{};
    r.engine = SpiEngine::dma;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
    r.len = 8;
    r.reply = reply_to<Sink, SpiDone>();
    post<Arb>(r);
    (void)Kernel::step();
    post<Arb>(TransferDone{ReadyHost::status()});
    (void)Kernel::step();
}

void verbs() {
    kernel();
    host_verbs<Host>();
    host_verbs<ReadyHost>();
    host_verbs<ByteHost>();
    host_verbs<Host3>();
    using Host1Pll = SpiHost<1, spi1_plain, NoDmaEngine, NoDmaEngine, SpiKernel::pll2_p>;
    (void)Host1Pll::init(PllClock{}, 1'000'000);
    using Client1Pll = SpiClient<1, spi1_pins, SpiKernel::pll1_q>;
    (void)Client1Pll::init(PllClock{});


    // The client: a window, the runs, the flags.
    (void)Client::init(clock, {.mode = SpiMode::mode1, .bits = SpiDataSize::bits16, .underrun_pattern = 0xA5A5u});
    (void)Client::init<Client::Config{.bits = SpiDataSize::bits8, .underrun = SpiUnderrun::repeat}>(clock);
    (void)Client::init(clock, {.nss_active_high = true, .nss_pull = false});
    const bool armed = Client::arm(16);
    (void)armed;
    Client::select(true);
    static_assert(Client::RunEnd::refused != Client::RunEnd::stalled);
    static uint8_t out8[4];
    static uint8_t in8[4];
    static uint16_t in16[4];
    static uint32_t in32[4];
    (void)Client::exchange(std::span<const uint8_t>(out8), std::span<uint8_t>(in8), 1000u);
    (void)Client::receive(std::span<uint16_t>(in16), 1000u);
    (void)Client::receive(std::span<uint32_t>(in32), 1000u);
    (void)Client::answer(std::span<const uint8_t>(out8), 1000u);
    Client::write(0x55u);
    (void)Client::poll();
    (void)Client::selected();
    (void)Client::overrun();
    (void)Client::isr();
    Client::release();

    // The resource, every register verb.
    using S = Spi<1>;
    S::bus_clock(true);
    S::reset();
    S::kernel_clock(4);
    (void)Stm32h5Spi::per_ck();
    (void)S::kernel_clock();
    (void)S::configure(SpiConfig{.role = SpiRole::host, .nss = SpiNss::hardware_pulse, .frame_gap = 3, .select_lead = 2});
    (void)S::configure<SpiConfig{.bits = SpiDataSize::bits24, .crc = true, .crc_bits = 24, .crc_polynomial = 0x1864CFBu}>();
    (void)S::size(10);
    (void)S::enable();
    S::start();
    S::suspend();
    S::clear(SpiFlag::eot);
    (void)S::remaining();
    (void)S::rx_frames_hint();
    S::write32(0);
    (void)S::read16();
    (void)S::tx_crc();
    (void)S::finish(100);
    S::interrupts(SpiInterrupt::eot, true);
    (void)S::pending();
    (void)S::lock();
#if defined(SPI6_BASE)
    constexpr SpiPins spi6_pins{
        .sck = {'A', 5, PinFunction::af8},
        .miso = {'A', 6, PinFunction::af8},
        .mosi = {'A', 7, PinFunction::af8},
        .nss = {'A', 4, PinFunction::af8},
    };
    using Host6 = SpiHost<6, spi6_pins, DmaTxEngine<2, 0, uint16_t>, DmaRxEngine<2, 1, uint16_t>>;
    using Host6Hse = SpiHost<6, spi6_pins, NoDmaEngine, NoDmaEngine, SpiKernel::hse>;
    host_verbs<Host6>();
    host_verbs<Host6Hse>();
    using Host6Pll = SpiHost<6, spi6_pins, NoDmaEngine, NoDmaEngine, SpiKernel::pll2_q>;
    (void)Host6Pll::init(PllClock{}, 1'000'000);
    using Client6 = SpiClient<6, spi6_pins>;
    (void)Client6::init(clock);
    static_assert(gpdma_spi_rx_request(6) == 51u);
#endif
#if defined(SPI4_BASE)
    static_assert(gpdma_spi_rx_request(4) == 47u && gpdma_spi_tx_request(4) == 48u);
#endif
}

// The forced commit's form of the clock user, on an engined host.
bool spi_fail_over() { return ReadyHost::fail_over(64'000'000u) && !ReadyHost::clock_lost(); }
#endif
