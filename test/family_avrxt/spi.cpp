// SPI family smoke TU: every package must compile this (instantiation
// only). Both instances exist on every package of the family, so what
// varies here is the ROUTE table - and one route is refused not by the
// device header but by an erratum (SPI1 ALT2 on 48 pins).
#include "avrxt/clock.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/platform.hpp"
#include "avrxt/spi.hpp"
#include "kernel/time.hpp"
#include "util/spi_bus.hpp"

using namespace brio;

using SysClock = Clock<ClockSource::internal, has_oschf_frqsel ? 24'000'000 : 20'000'000>;

// ---- the route table against the device header's route enums --------------

// The default routes exist on every package: SPI0 PA4-PA7, SPI1 PC0-PC3
// (SPI1 where the part has one: the AVR DA/DB).
static_assert(spi_route_exists(0, SpiRoute::def));
static_assert(spi_route_exists(0, SpiRoute::none));
static_assert(spi_pin(0, SpiRoute::def, SpiSignal::mosi).port == 'A');
static_assert(spi_pin(0, SpiRoute::def, SpiSignal::mosi).pin == 4);
static_assert(spi_pin(0, SpiRoute::def, SpiSignal::ss).pin == 7);
#if defined(SPI1)
static_assert(spi_route_exists(1, SpiRoute::def));
static_assert(spi_route_exists(1, SpiRoute::none));
static_assert(spi_pin(1, SpiRoute::def, SpiSignal::sck).port == 'C');
static_assert(spi_pin(1, SpiRoute::def, SpiSignal::sck).pin == 2);
#else
static_assert(spi_count == 1 && !spi_route_exists(1, SpiRoute::def));
#endif

// The instance the client half of this TU uses: SPI1 where it exists.
constexpr uint8_t client_spi = spi_count - 1;

// A pinless route has no pins at all - that is what makes it pinless.
static_assert(!spi_pin(0, SpiRoute::none, SpiSignal::sck).bonded);

// ---- the rate table (28.5.1) ---------------------------------------------

static_assert(spi_division(SpiClock::div2) == 2);
static_assert(spi_division(SpiClock::div128) == 128);
static_assert(spi_presc_bits(SpiClock::div2) == (SPI_PRESC_DIV4_gc | SPI_CLK2X_bm));
static_assert(spi_presc_bits(SpiClock::div64) == SPI_PRESC_DIV64_gc);
static_assert(spi_clock_of(spi_presc_bits(SpiClock::div32)) == SpiClock::div32);
static_assert(spi_sck_hz(24'000'000u, SpiClock::div4) == 6'000'000u);
// The chooser takes the FASTEST division that stays under the ceiling.
static_assert(*spi_clock_for(24'000'000u, 6'000'000u) == SpiClock::div4);
static_assert(*spi_clock_for(24'000'000u, 5'999'999u) == SpiClock::div8);
static_assert(*spi_clock_for(24'000'000u, 200'000u) == SpiClock::div128);
static_assert(!spi_clock_for(24'000'000u, 100'000u).has_value());
static_assert(spi_max_host_sck_hz(24'000'000u) == 12'000'000u);
static_assert(spi_max_client_sck_hz(24'000'000u) == 4'000'000u);
static_assert(spi_cpol(SpiMode::mode2) && spi_cpol(SpiMode::mode3));
static_assert(!spi_cpol(SpiMode::mode1) && spi_cpha(SpiMode::mode1));

// ---- configuration legality ----------------------------------------------

// A pinless host must disable Client Select (DA errata 2.10.1).
static_assert(spi_config_valid<0>({.route = SpiRoute::none, .client_select_disable = true}));
static_assert(!spi_config_valid<0>({.route = SpiRoute::none, .client_select_disable = false}));
// A pinless client has nothing to be clocked by.
static_assert(!spi_config_valid<0>({.route = SpiRoute::none, .role = SpiRole::client}));
// BUFWR without BUFEN means nothing.
static_assert(!spi_config_valid<0>({.role = SpiRole::client, .buffer_wait = true}));
static_assert(spi_config_valid<0>({.role = SpiRole::client, .buffer_mode = true,
                                   .buffer_wait = true}));

// ---- per-package route tables --------------------------------------------

#if PORTMUX_SPI0_gm == 0x07
// The AVR EA (DS40002443A 17.3.5): SPI0 alone; code 2 reserved (no ALT2
// name at all), NONE 7;
// ALT4 PD4-PD7 and ALT5 PC0-PC3 on every package, ALT1 PE0-PE3 on 48
// pins; ALT3 (PA0, PA1, PC0, PC1) and ALT6 (SS on PF7, the UPDI pin)
// exist in the silicon and are refused by the tasks (neg/).
static_assert(spi_route_code(0, SpiRoute::none) == 7 && spi_route_codes[0][2] == route_absent);
static_assert(spi_route_of_code(0, 7) == SpiRoute::none && spi_route_of_code(0, 5) == SpiRoute::alt5);
static_assert(spi_route_exists(0, SpiRoute::alt4) && spi_route_exists(0, SpiRoute::alt5));
static_assert(spi_pin(0, SpiRoute::alt4, SpiSignal::mosi).port == 'D' &&
              spi_pin(0, SpiRoute::alt4, SpiSignal::ss).pin == 7);
static_assert(spi_pin(0, SpiRoute::alt5, SpiSignal::sck).port == 'C' &&
              spi_pin(0, SpiRoute::alt5, SpiSignal::sck).pin == 2);
static_assert(spi_route_on_updi_pin(0, SpiRoute::alt6) && spi_route_crosses_ports(0, SpiRoute::alt3));
static_assert(!spi_config_valid<0>({.route = SpiRoute::alt6}));
static_assert(!spi_config_valid<0>({.route = SpiRoute::alt3}));
#if defined(PORTE)
static_assert(spi_route_exists(0, SpiRoute::alt1));
static_assert(PORTMUX_SPI0_ALT1_gv == spi_route_code(0, SpiRoute::alt1));
static_assert(spi_pin(0, SpiRoute::alt1, SpiSignal::sck).port == 'E');
#else
static_assert(!spi_route_exists(0, SpiRoute::alt1));
#endif
void use_ea() {
    (void)SpiHost<0, SpiRoute::alt4>::init(SysClock{});
    (void)SpiClient<0, SpiRoute::alt5>::init(SysClock{});
}
#elif defined(PORTG)
// 64 pins: every route of both instances, ALT2 included.
static_assert(package_pins == 64);
static_assert(spi_route_exists(0, SpiRoute::alt1));
static_assert(spi_route_exists(0, SpiRoute::alt2));
static_assert(spi_route_exists(1, SpiRoute::alt1));
static_assert(spi_route_exists(1, SpiRoute::alt2));
static_assert(spi_pin(0, SpiRoute::alt1, SpiSignal::mosi).port == 'E');
static_assert(spi_pin(0, SpiRoute::alt2, SpiSignal::mosi).port == 'G');
static_assert(spi_pin(0, SpiRoute::alt2, SpiSignal::ss).pin == 7);
static_assert(spi_pin(1, SpiRoute::alt1, SpiSignal::ss).pin == 7);      // PC7
static_assert(spi_pin(1, SpiRoute::alt2, SpiSignal::sck).port == 'B');  // PB6
static_assert(spi_pin(1, SpiRoute::alt2, SpiSignal::sck).bonded);
void use_64() {
    (void)SpiHost<0, SpiRoute::alt2>::init(SysClock{});
    (void)SpiClient<1, SpiRoute::alt2>::init(SysClock{});
}
#elif defined(PORTE)
// 48 pins: ALT1 on both instances; SPI0 ALT2 (PORTG) does not exist and
// SPI1 ALT2 is refused - the header bonds PB4/PB5 only and DB errata
// 2.11.1 declares the position non-functional.
static_assert(package_pins == 48);
static_assert(spi_route_exists(0, SpiRoute::alt1));
static_assert(!spi_route_exists(0, SpiRoute::alt2));
static_assert(spi_route_exists(1, SpiRoute::alt1));
static_assert(!spi_route_exists(1, SpiRoute::alt2));
static_assert(spi_pin(0, SpiRoute::alt1, SpiSignal::sck).port == 'E');
static_assert(spi_pin(0, SpiRoute::alt1, SpiSignal::sck).pin == 2);
static_assert(spi_pin(0, SpiRoute::alt1, SpiSignal::ss).bonded);        // PE3
static_assert(!spi_pin(1, SpiRoute::alt2, SpiSignal::sck).bonded);      // no PB6 here
void use_48() {
    (void)SpiHost<0, SpiRoute::alt1>::init(SysClock{}, 2'000'000u);
    (void)SpiHost<0, SpiRoute::alt1>::clock_for(1'000'000u);
    SpiHost<0, SpiRoute::alt1>::prime(SpiMode::mode3, SpiClock::div16);
    (void)SpiClient<0, SpiRoute::alt1>::init(SysClock{});
    (void)SpiHost<1, SpiRoute::alt1>::init(SysClock{});
}
#else
// 28/32 pins: DEFAULT and NONE only, for both instances.
static_assert(package_pins <= 32);
static_assert(!spi_route_exists(0, SpiRoute::alt1));
static_assert(!spi_route_exists(0, SpiRoute::alt2));
static_assert(!spi_route_exists(1, SpiRoute::alt1));
static_assert(!spi_route_exists(1, SpiRoute::alt2));
void use_small() {
    (void)SpiHost<1>::init(SysClock{});
    (void)SpiClient<1>::init(SysClock{});
}
#endif

// ---- the resource and the tasks on what every package has ----------------

using S0 = Spi<0>;
using S1 = Spi<client_spi>;
using Host0 = SpiHost<0>;                       // DEFAULT route
using Pinless = SpiHost<0, SpiRoute::none>;     // a host with no pins at all
using Client1 = SpiClient<client_spi>;

static_assert(Host0::available);
static_assert(Pinless::available);
static_assert(Client1::available);
static_assert(!SpiClient<0, SpiRoute::none>::available);
static_assert(!Host0::has_dma);                 // no DMA: an asynchronous request is refused
static_assert(Client1::frames_ahead == 1);       // the client pump's one integer

void use_resource() {
    (void)S0::init<SpiConfig{.route = SpiRoute::def, .clock = SpiClock::div32}>();
    (void)S0::init({.route = SpiRoute::none, .clock = SpiClock::div2});
    (void)S1::init<SpiConfig{.role = SpiRole::client, .mode = SpiMode::mode3,
                             .buffer_mode = true, .buffer_wait = true}>();
    S0::enable(false);
    S0::clock(SpiClock::div8);
    S0::mode(SpiMode::mode2);
    S0::lsb_first(true);
    S0::client_select_disable(false);
    S0::buffer_mode(true, true);
    S0::write(0x5A);
    (void)S0::read();
    (void)S0::poll();
    (void)S0::transfer(0xFF, 100);
    (void)S0::if_flag();
    (void)S0::write_collision();
    S0::clear_if();
    S0::clear_flags_by_data_access();
    (void)S0::rxc_flag();
    (void)S0::txc_flag();
    (void)S0::dre_flag();
    (void)S0::ss_flag();
    (void)S0::overflow_flag();
    S0::clear_rxc();
    S0::clear_txc();
    S0::clear_ss_flag();
    S0::clear_overflow();
    S0::enable_interrupt(true);
    S0::enable_rxc_interrupt(true);
    S0::enable_txc_interrupt(true);
    S0::enable_dre_interrupt(true);
    S0::enable_ss_interrupt(true);
    (void)S0::take_normal().data;
    (void)S0::take_buffer();
    (void)S0::is_host();
    (void)S0::demoted();
    S0::restore_host();
    (void)S0::sck_hz(24'000'000u);
    (void)S0::routed();
    S0::release();
    S1::release();
    // The SCK event generator is legal on every channel.
    static_assert(S0::SckEvent::legal_on(0));
}

uint8_t rx_buf[4];

void use_tasks() {
    (void)Host0::init(SysClock{});
    (void)Pinless::init(SysClock{});
    (void)Host0::start(typename Host0::Request{
        PinRef{}, PinRef{}, {}, 0, {}, lend<Lease::reply>(rx_buf), 4, {},
        SpiClock::div64, SpiMode::mode3, SpiEngine::polled, 10});
    typename Host0::Request refused{};
    refused.engine = SpiEngine::dma;
    (void)Host0::start(refused);   // asynchronous: refused, spi_rejected
    (void)Host0::status();
    Host0::commit(12'000'000u);
    (void)Host0::max_sck_hz();
    (void)Host0::ceiling_clock();
    (void)Host0::sck_hz(SpiClock::div4);
    Host0::release();

    (void)Client1::init(SysClock{}, {.mode = SpiMode::mode1, .buffer_mode = true});
    (void)Client1::selected();
    Client1::preload(0xA5);
    (void)Client1::poll();
    (void)Client1::exchange(0x5A, 100);
    (void)Client1::ready_for_data();
    (void)Client1::transfer_complete();
    (void)Client1::overflow();
    (void)Client1::write_collision();
    Client1::enable_rxc_interrupt(true);
    (void)Client1::take_normal().complete();
    // The runs: eight-bit characters, both layouts behind one surface.
    static uint8_t tx_run[8];
    static uint8_t rx_run[8];
    const auto a = Client1::answer(std::span<const uint8_t>(tx_run), 1000u);
    const auto x = Client1::exchange(std::span<const uint8_t>(tx_run), std::span<uint8_t>(rx_run),
                                     1000u);
    const auto v = Client1::receive(std::span<uint8_t>(rx_run), 1000u, 0x00);
    (void)(a.count + x.count + v.count);
    (void)(a.end == Client1::RunEnd::closed || x.end == Client1::RunEnd::late ||
           v.end == Client1::RunEnd::complete || v.end == Client1::RunEnd::stalled);
    (void)Client1::flags();
    (void)Client1::take_buffer();
    // The readbacks hold the rate init() was given: CLK_PER/6 under the
    // static clock, the host's SCK judged against it.
    (void)Client1::max_sck_hz();
    (void)Client1::can_follow(1'000'000u);
    Client1::release();
}

// ---- the per-bus timeout instantiates over this engine ---------------------
// A timed SpiBus static_asserts Bus::recover(); SpiHost's re-arms a
// demoted host and empties the receive FIFO. Compile proof on every
// package (the pinless host included); the timeout itself cannot fire
// over this host, every transaction ending inside start().
using TimedSpiBus = SpiBus<Host0, AvrPlatform, 4, BusPassThrough,
                           ticks_from_ms<AvrPlatform>(100)>;

void timed_bus_surface() {
    TimedSpiBus::init();
    (void)TimedSpiBus::rejected_count();
    (void)TimedSpiBus::stale_events();
    Pinless::recover();
}
