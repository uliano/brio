// I2C family smoke TU: the I2c<n> resource, the I2cHost task on the
// interrupt and on the GPDMA's engines, the I2cClient task, on every
// instance the header declares; the H503 and the H5Ex/H5Fx refuse an I2C
// by name (neg/i2c_manual_unread.cpp), so the verbs are compiled where the
// reserve knows the I2C. The pads are PB6/PB7 (I2C1 at AF4, I2C4 at AF6),
// the bench pair's wires, and PB10/PB12 for I2C2 and PA8/PC9 for I2C3,
// bonded in every package.
#include <span>

#include "kernel/event_queue.hpp"
#include "kernel/tenuto.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/i2c.hpp"
#include "stm32h5/platform.hpp"
#include "util/i2c_bus.hpp"

using namespace brio;

// The reserve: the four instances, their gates, selectors, requests and
// wake-up lines.
static_assert(i2c_present(1) && i2c_present(2) && !i2c_present(0) && !i2c_present(5));
static_assert(i2c_bus_clock(1).bus == UsartBus::apb1l && i2c_bus_clock(2).bus == UsartBus::apb1l);
static_assert(i2c_clock_select_pos(1) == 16u && i2c_clock_select_pos(4) == 22u);
static_assert(i2c_event_irq(1) == I2C1_EV_IRQn && i2c_error_irq(2) == I2C2_ER_IRQn);
static_assert(i2c_exti_line(1) == 21u && i2c_exti_line(3) == 23u && i2c_exti_line(4) == 52u);
static_assert(i2c_clock_valid(I2cClock::hsi) && !i2c_clock_valid(static_cast<I2cClock>(4)));
// Code 01 is a PLL output where RM0481 was read: PLL3's R, PLL2's on the
// H543/H553 (11.8.43).
static_assert(i2c_clock_valid(I2cClock::pll3_r) == rm0481_class);
static_assert(i2c_pll_output == (pll3_present ? PllOutput::pll3_r : PllOutput::pll2_r));
#if defined(STM32H543xx) || defined(STM32H553xx)
static_assert(i2c_pll2_r<> == I2cClock::pll3_r);   // elsewhere: neg/i2c_pll2_r_absent.cpp
#endif

#if defined(STM32H562xx) || defined(STM32H563xx)
// DS14258's map: a cell of each instance, and a pad with no such function.
static_assert(i2c_pad_function(1, I2cSignal::scl, 'B', 6) == 4u);
static_assert(i2c_pad_function(4, I2cSignal::scl, 'B', 6) == 6u);
static_assert(i2c_pad_function(4, I2cSignal::sda, 'B', 7) == 6u);
static_assert(i2c_pad_function(2, I2cSignal::sda, 'B', 3) == 4u);
static_assert(i2c_pad_function(3, I2cSignal::smba, 'A', 9) == 4u);
static_assert(i2c_pad_function(1, I2cSignal::scl, 'B', 7) == 0xFFu);
static_assert(i2c_pad_fm_plus('B', 3) && i2c_pad_fm_plus('B', 12));
#endif

#if defined(STM32H523xx)
// DS14540's map: I2C3's SDA on PB4 at AF9, no I2C4 on PB6, and the pads
// without the Fm+ structure (table 13).
static_assert(i2c_pad_function(1, I2cSignal::scl, 'B', 6) == 4u);
static_assert(i2c_pad_function(3, I2cSignal::sda, 'B', 4) == 9u);
static_assert(i2c_pad_function(3, I2cSignal::scl, 'A', 8) == 4u);
static_assert(i2c_pad_function(4, I2cSignal::scl, 'B', 6) == 0xFFu);
static_assert(i2c_pad_function(2, I2cSignal::sda, 'B', 11) == 0xFFu);
static_assert(i2c_pad_fm_plus('B', 6) && i2c_pad_fm_plus('B', 7) && i2c_pad_fm_plus('A', 8));
static_assert(!i2c_pad_fm_plus('B', 3) && !i2c_pad_fm_plus('B', 4) && !i2c_pad_fm_plus('B', 12));
constexpr I2cPins i2c2_on_pb3{.scl = {'B', 10, PinFunction::af4}, .sda = {'B', 3, PinFunction::af4}};
static_assert(!I2cHost<2, i2c2_on_pb3>::fast_plus_drive_offered);
constexpr I2cPins i2c1_on_pb6{.scl = {'B', 6, PinFunction::af4}, .sda = {'B', 7, PinFunction::af4}};
static_assert(I2cHost<1, i2c1_on_pb6>::fast_plus_drive_offered);
#endif

#if !defined(STM32H503xx) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)
static_assert(gpdma_i2c_rx_request(1) == 12u && gpdma_i2c_tx_request(1) == 13u);
static_assert(gpdma_i2c_rx_request(2) == 15u && gpdma_i2c_tx_request(3) == 19u);

using SysClock = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>;
// The PLL output I2CnSEL's code 01 names, run at 50 MHz.
using PllClock = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000, HseMode::crystal,
                       (pll3_present ? PllOutputs{.pll3_r = 50'000'000} : PllOutputs{.pll2_r = 50'000'000})>;
static_assert(i2c_kernel_hz<PllClock>(1, I2cClock::pll3_r) == 50'000'000u);
static_assert(i2c_kernel_hz<SysClock>(1, I2cClock::pll3_r) == 0u);
constexpr SysClock clock{};
static_assert(i2c_kernel_hz<SysClock>(1, I2cClock::hsi) == 32'000'000u);
static_assert(i2c_kernel_hz<SysClock>(1, I2cClock::pclk) == 250'000'000u);
static_assert(i2c_kernel_hz<SysClock>(1, I2cClock::csi) == 4'000'000u);

constexpr I2cPins i2c1_pins{
    .scl = {'B', 6, PinFunction::af4},
    .sda = {'B', 7, PinFunction::af4},
    .smba = {'B', 5, PinFunction::af4},
};
constexpr I2cPins i2c2_pins{
    .scl = {'B', 10, PinFunction::af4},
    .sda = {'B', 12, PinFunction::af4},
    .speed = PinSpeed::low,
};

using Host = I2cHost<1, i2c1_pins>;
using DmaHost = I2cHost<1, i2c1_pins, DmaTxEngine<1, 0>, DmaRxEngine<1, 1>>;
using Host2 = I2cHost<2, i2c2_pins, DmaTxEngine<2, 6>, DmaRxEngine<2, 7>>;
using Client = I2cClient<1, i2c1_pins>;
static_assert(!Host::has_dma && DmaHost::has_dma);

template <typename H>
void host_verbs() {
    (void)H::init(clock);
    (void)H::init(clock, I2cClock::pclk, I2cFilters{.analog = false, .digital = 2});
    (void)H::init(clock, I2cClock::csi, {}, I2cBusTiming{300, 300, 100, 400});
    (void)H::init(PllClock{}, I2cClock::pll3_r);
    static uint8_t buf[8];
    typename H::Request r{};
    r.addr = 0x50;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(buf));
    r.tx_len = 2;
    r.rx = lend<Lease::reply>(buf);
    r.rx_len = 4;
    r.speed = I2cSpeed::fast_400k;
    (void)H::start(r);
    r.engine = I2cEngine::dma;
    (void)H::start(r);
    (void)H::isr();
    (void)H::error_isr();
    (void)H::dma_isr();
    (void)H::status();
    (void)H::speed_ok(I2cSpeed::fast_plus_1m);
    (void)H::scl_hz(I2cSpeed::fast_400k);
    (void)H::timing_of(I2cSpeed::standard_100k);
    (void)H::kernel_hz();
    (void)H::reference_hz();
    H::fast_plus_drive(true);
    (void)H::fast_plus_drive();
    (void)H::idle();
    (void)H::spurious_bus_errors();
    H::claim_smba_pad(true);
    H::commit(64'000'000u);
    (void)H::fail_over(64'000'000u);
    (void)H::clock_lost();
    (void)H::unstick();
    (void)H::recover();
    H::release();
}

/// The arbiter over the engined host, posted to and stepped.
using P = Stm32h5Platform<>;
using Arb = I2cBus<DmaHost, P, 4>;
class Sink {
public:
    using Event = I2cDone;
    static inline EventQueue<Event, 4, P> queue;
    static void init() {}
    static void dispatch(const Event&) {}
};
using Kernel = Tenuto<P, Sink, Arb>;

void kernel() {
    Kernel::init_all();
    static uint8_t reg = 0x0F;
    static uint8_t id = 0;
    post<Arb>(DmaHost::Request{
        .addr = 0x1D,
        .tx = lend<Lease::reply>(&reg),
        .tx_len = 1,
        .rx = lend<Lease::reply>(&id),
        .rx_len = 1,
        .reply = reply_to<Sink, I2cDone>(),
        .speed = I2cSpeed::fast_400k,
        .engine = I2cEngine::dma,
    });
    (void)Kernel::step();
    post<Arb>(TransferDone{DmaHost::status()});
    (void)Kernel::step();
}

void verbs() {
    kernel();
    host_verbs<Host>();
    host_verbs<DmaHost>();
    host_verbs<Host2>();

    // The client: the addresses, both clears, byte control, the wake.
    (void)Client::init(clock, {.own = 0x2C}, I2cSpeed::fast_plus_1m);
    (void)Client::init(clock, {.own = 0x2C5, .mode = I2cAddressMode::ten_bit, .second = 0x40,
                               .second_mask = I2cOa2Mask::low_2, .second_enable = true},
                       I2cSpeed::fast_400k, I2cClock::pclk, {}, true);
    Client::general_call(true);
    (void)Client::byte_control(true);
    Client::auto_clear(true, true);
    (void)Client::addressed();
    (void)Client::host_reads();
    (void)Client::matched_address();
    Client::answer_address();
    (void)Client::data_ready();
    (void)Client::take();
    (void)Client::data_wanted();
    Client::give(0x55);
    Client::flush();
    (void)Client::answer_byte(false);
    (void)Client::stop_seen();
    Client::clear_stop();
    (void)Client::host_nacked();
    Client::clear_nack();
    (void)Client::overrun();
    Client::clear_overrun();
    (void)Client::smbus_timeout_release();
    (void)Client::wake_from_stop(true);
    (void)Client::isr();
    (void)Client::error_isr();
    Client::interrupt(I2cInterrupt::addr, true);
    (void)Client::kernel_hz();
    Client::release();

    // The resource, the verbs a task does not use.
    using S = I2c<1>;
    S::bus_clock(true);
    S::reset();
    (void)S::kernel_clock(I2cClock::hsi);
    (void)S::kernel_clock();
    (void)S::configure(I2cConfig{.timing = *i2c_timing_for(32'000'000u, I2cSpeed::fast_400k), .pec = true,
                                 .fast_plus = true, .addr_auto_clear = true});
    (void)S::filters(I2cFilters{});
    (void)S::no_stretch(true);
    (void)S::transfer(0x2C5, true, 3, true, false, I2cAddressMode::ten_bit, true);
    (void)S::reload(4, true, false);
    (void)S::pec_byte(true);
    (void)S::pec();
    S::raise_txis();
    (void)S::timeouts(*i2c_timeout_code_for(32'000'000u, 25'000u, false), false, true, 0x3E, true);
    (void)S::timeouts();
    S::dma_transmit(true);
    (void)S::dma_receive();
    (void)S::pending_errors();
    (void)S::cycle();
    S::release();
#if defined(I2C3_BASE)
#if defined(BRIO_STM32H5_PACKAGE_PINS) && BRIO_STM32H5_PACKAGE_PINS == 48
    // No PC9 on the STM32H523's LQFP48: I2C3_SDA on PB4 at AF9 (DS14540 table 15).
    constexpr I2cPins i2c3_pins{.scl = {'A', 8, PinFunction::af4}, .sda = {'B', 4, PinFunction::af9}};
#else
    constexpr I2cPins i2c3_pins{.scl = {'A', 8, PinFunction::af4}, .sda = {'C', 9, PinFunction::af4}};
#endif
    using Host3 = I2cHost<3, i2c3_pins>;
    host_verbs<Host3>();
    static_assert(i2c_bus_clock(3).bus == UsartBus::apb3 && gpdma_i2c_rx_request(3) == 18u);
#endif
#if defined(I2C4_BASE)
    constexpr I2cPins i2c4_pins{.scl = {'B', 6, PinFunction::af6}, .sda = {'B', 7, PinFunction::af6}};
    using Host4 = I2cHost<4, i2c4_pins, DmaTxEngine<1, 4>, DmaRxEngine<1, 5>>;
    host_verbs<Host4>();
    using Client4 = I2cClient<4, i2c4_pins>;
    (void)Client4::init(clock, {.own = 0x6B});
    static_assert(gpdma_i2c_rx_request(4) == 124u && gpdma_i2c_tx_request(4) == 125u);
#endif
}
#endif
