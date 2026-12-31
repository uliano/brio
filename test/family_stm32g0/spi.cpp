// SPI/I2S family smoke TU: the STM32G0's table for version 3 of ST's SPI
// block, checked, and the driver's every verb (test/st/spi_v3_verbs.hpp)
// instantiated over it - on SPI1 and SPI2, which every G0 has, and on SPI3
// where the header declares one (the G0B1/G0C1). The pads are the
// Nucleo-G0B1RE self-link's (DS13560 tables 13, 15, 17, 18): SPI1
// PB3/PB4/PB5 with PA15 as NSS, SPI2 PB10/PC2/PD4 with PB12, and on a
// package that does not bond a pad, the stand-in below.
#include "stm32g0/clock.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/spi.hpp"

#include "../st/spi_v3_verbs.hpp"

using namespace brio;

using SysClock = Clock<ClockSource::pll, 64'000'000>;

// ---- the reserve ------------------------------------------------------------

static_assert(spi_present(1) && spi_present(2));
static_assert(!spi_present(0) && !spi_present(4));
static_assert(spi_bus_clock(1).apb2 && spi_bus_clock(1).mask == RCC_APBENR2_SPI1EN);
static_assert(!spi_bus_clock(2).apb2 && spi_bus_clock(2).mask == RCC_APBENR1_SPI2EN);
static_assert(spi_dma_rx_request(1) == 16 && spi_dma_tx_request(1) == 17);
static_assert(spi_dma_rx_request(2) == 18 && spi_dma_tx_request(2) == 19);
static_assert(spi_dma_rx_request(3) == 66 && spi_dma_tx_request(3) == 67);
static_assert(spi_has_i2s(1));
static_assert(!spi_has_i2s(3));
static_assert(i2s_clock_select(1).pos != 0xFF);
static_assert(i2s_clock_select(3).pos == 0xFF);
#if defined(SPI3_BASE)
static_assert(spi_present(3));
static_assert(spi_bus_clock(3).mask == RCC_APBENR1_SPI3EN);
static_assert(spi_has_i2s(2));
static_assert(i2s_clock_select(2).pos != 0xFF && i2s_clock_select(2).ccipr2);
static_assert(i2s_clock_select(1).ccipr2);
#else
static_assert(!spi_present(3));
static_assert(!spi_has_i2s(2));
static_assert(i2s_clock_select(2).pos == 0xFF);
static_assert(!i2s_clock_select(1).ccipr2);
#endif

// ---- the pads ---------------------------------------------------------------

constexpr SpiPins host_pins{
    .sck = {'B', 3, PinFunction::af0},    // SPI1_SCK
    .miso = {'B', 4, PinFunction::af0},   // SPI1_MISO
    .mosi = {'B', 5, PinFunction::af0},   // SPI1_MOSI
    .nss = {'A', 15, PinFunction::af0},   // SPI1_NSS
};
// THE PACKAGED VARIANTS: the family sweep builds this TU for the packages
// the bench carries too, and a `Pin` on a pad the build's package does
// not bond is refused (stm32g0/device_tables.hpp, pad_bonded()). A pad
// below that a package does not bond is replaced there by a pad that
// does bond, chosen to compile and claiming nothing about the alternate
// function it names: these TUs never run.
constexpr PinSel bonded_or(PinSel s, PinSel other, PinSel last = {}) {
    return pad_bonded(s.port, s.pin) ? s : pad_bonded(other.port, other.pin) ? other : last;
}
constexpr SpiPins client_pins{
    .sck = bonded_or({'B', 10, PinFunction::af5}, {'A', 0, PinFunction::af0}),    // SPI2_SCK
    .miso = bonded_or({'C', 2, PinFunction::af1}, {'B', 14, PinFunction::af0},
                      {'A', 3, PinFunction::af0}),                                  // SPI2_MISO
    .mosi = bonded_or({'D', 4, PinFunction::af1}, {'B', 11, PinFunction::af0},
                      {'A', 4, PinFunction::af1}),                                  // SPI2_MOSI
    .nss = bonded_or({'B', 12, PinFunction::af0}, {'A', 8, PinFunction::af0}),    // SPI2_NSS
};
static_assert(spi_pins_valid(host_pins) && spi_pins_valid(client_pins));
static_assert(host_pins.has_nss() && client_pins.has_nss());
static_assert(spi_v3_test::spi_v3_pins_rules<PinSel>());

using Host = SpiHost<1, host_pins>;
using Peer = SpiClient<2, client_pins>;
/// A client with no NSS pad: a software select.
constexpr SpiPins client_no_select{.sck = client_pins.sck,
                                   .miso = client_pins.miso,
                                   .mosi = client_pins.mosi,
                                   .nss = {}};
using NoSelectPeer = SpiClient<2, client_no_select>;
using Tx = DmaTxEngine<1, 1>;
using Rx = DmaRxEngine<1, 2>;
using EngineHost = SpiHost<1, host_pins, Tx, Rx>;
// The half-word engines: the same two channels, a frame of either width
// on the DMA (the beat per start()).
using WideHost = SpiHost<1, host_pins, DmaTxEngine<1, 1, uint16_t>, DmaRxEngine<1, 2, uint16_t>>;
#if defined(SPI3_BASE)
constexpr SpiPins third_pins{
    .sck = bonded_or({'C', 10, PinFunction::af4}, {'B', 3, PinFunction::af9}),    // SPI3_SCK
    .miso = bonded_or({'C', 11, PinFunction::af4}, {'B', 4, PinFunction::af9}),   // SPI3_MISO
    .mosi = bonded_or({'C', 12, PinFunction::af4}, {'B', 5, PinFunction::af9}),   // SPI3_MOSI
    .nss = {},                             // software select
};
using Third = SpiHost<3, third_pins>;
#endif

static_assert(Spi<1>::has_i2s_mode);

// ---- the driver, over this table ---------------------------------------------

void spi_verbs() {
    spi_v3_test::spi_v3_resource_verbs<Spi<1>>(I2sClock::hsi16);
    // The shared vector and the second APB register.
    spi_v3_test::spi_v3_instance_verbs<Spi<2>>(SpiRole::client, I2sMode::slave_receive);
    spi_v3_test::spi_v3_host_verbs<Host, SysClock>();
    spi_v3_test::spi_v3_engine_host_verbs<EngineHost, SysClock>();
    spi_v3_test::spi_v3_wide_host_verbs<WideHost, SysClock>();
    spi_v3_test::spi_v3_client_verbs<Peer, NoSelectPeer, SysClock>();
#if defined(SPI3_BASE)
    spi_v3_test::spi_v3_instance_verbs<Spi<3>>(SpiRole::host, I2sMode::master_transmit);
    spi_v3_test::spi_v3_host_lifecycle<Third, SysClock>();
#endif
}

// ---- the vector name the reserve derives -------------------------------------

extern "C" void BRIO_STM32G0_SPI2_HANDLER();

// ---- the placement (util/placement.hpp) -----------------------------------------
// The host's last parameter: InFlash by default (Host above), InRam here -
// the polled transaction ONE instance in `.fast_text.brio`, on both shapes
// of host. A program's own placed function names `.fast_text` in the SAME
// translation unit as those COMDAT instances (the section-type trap
// util/placement.hpp states): this TU is the proof it compiles. An unknown
// tag is refused (neg/spi_host_placement_unknown.cpp).
static_assert(platform_places_fast_text<Stm32g0Platform<>>);
static_assert(HotPlacement<InRam, Stm32g0Platform<>> && HotPlacement<InFlash, Stm32g0Platform<>>);
using RamHost = SpiHost<1, host_pins, NoDmaEngine, NoDmaEngine, InRam>;
using RamEngineHost = SpiHost<1, host_pins, Tx, Rx, InRam>;

extern "C" [[gnu::section(".fast_text")]] void fixture_placed_spi_vector() {
    (void)RamEngineHost::dma_isr();
    (void)EngineHost::dma_isr();
}

void ram_host_verbs() {
    spi_v3_test::spi_v3_placed_host_verbs<RamHost, Host, SysClock>();
    spi_v3_test::spi_v3_placed_engine_host_verbs<RamEngineHost, EngineHost, SysClock>();
    fixture_placed_spi_vector();
}
