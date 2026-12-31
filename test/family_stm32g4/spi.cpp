// SPI/I2S family smoke TU: the STM32G4's table for version 3 of ST's SPI
// block, checked, and the driver's every verb (test/st/spi_v3_verbs.hpp)
// instantiated over it - on SPI1 and SPI2, which every G4 has, on SPI3 and
// SPI4 where the header declares them. The pads are DS12288 table 13's:
// SPI1 PA5/PA6/PA7 with PA4 as NSS and SPI2 PB13/PB14/PB15 with PB12, AF5,
// SPI3 PB3/PB4/PB5, AF6 - bonded in every package - and SPI4 PE12/PE13/PE14,
// AF5, where the package bonds port E. The shared templates that want a platform that places code in SRAM are not
// instantiated: this family has none.
#include "stm32g4/clock.hpp"
#include "stm32g4/dma.hpp"
#include "stm32g4/spi.hpp"

#include "../st/spi_v3_verbs.hpp"

using namespace brio;

using SysClock = Clock<ClockSource::hsi, 16'000'000>;   // the reset state: every header has it

// ---- the reserve ------------------------------------------------------------

static_assert(spi_present(1) && spi_present(2));
static_assert(!spi_present(0) && !spi_present(5));
static_assert(spi_bus_clock(1).apb2 && spi_bus_clock(1).mask == RCC_APB2ENR_SPI1EN);
static_assert(!spi_bus_clock(2).apb2 && spi_bus_clock(2).mask == RCC_APB1ENR1_SPI2EN);
// One mask serves the enable and the reset registers.
static_assert(RCC_APB2ENR_SPI1EN == RCC_APB2RSTR_SPI1RST && RCC_APB1ENR1_SPI2EN == RCC_APB1RSTR1_SPI2RST);
static_assert(spi_irq(1) == 35 && spi_irq(2) == 36);
static_assert(spi_dma_rx_request(1) == 10 && spi_dma_tx_request(1) == 11);
static_assert(spi_dma_rx_request(2) == 12 && spi_dma_tx_request(2) == 13);
static_assert(spi_dma_rx_request(3) == 14 && spi_dma_tx_request(3) == 15);
static_assert(spi_dma_rx_request(4) == 106 && spi_dma_tx_request(4) == 107);
static_assert(!spi_has_i2s(1) && spi_has_i2s(2) && !spi_has_i2s(4));
static_assert(i2s_clock_select(1).pos == 0xFF && i2s_clock_select(4).pos == 0xFF);
#if defined(SPI3_BASE)
static_assert(spi_present(3) && spi_has_i2s(3));
static_assert(!spi_bus_clock(3).apb2 && spi_bus_clock(3).mask == RCC_APB1ENR1_SPI3EN);
static_assert(RCC_APB1ENR1_SPI3EN == RCC_APB1RSTR1_SPI3RST);
static_assert(spi_irq(3) == 51);
#else
static_assert(!spi_present(3) && !spi_has_i2s(3));
#endif
#if defined(SPI4_BASE)
static_assert(rm0440_category == 3 && spi_present(4));
static_assert(spi_bus_clock(4).apb2 && spi_bus_clock(4).mask == RCC_APB2ENR_SPI4EN);
static_assert(RCC_APB2ENR_SPI4EN == RCC_APB2RSTR_SPI4RST);
static_assert(spi_irq(4) == 84);
#else
static_assert(rm0440_category != 3 && !spi_present(4));
#endif
// One selector for the two I2S; none declared on the G414.
#if defined(STM32G414xx)
static_assert(i2s_clock_select(2).pos == 0xFF && i2s_clock_select(3).pos == 0xFF);
#else
static_assert(i2s_clock_select(2).pos == 22);
static_assert(i2s_clock_select(3).pos == (spi_present(3) ? 22 : 0xFF));
#endif

// ---- the common layer ---------------------------------------------------------

static_assert(!NoDmaEngine::present);
static_assert(!HotPlacement<InRam, Stm32g4Platform<>> && HotPlacement<InFlash, Stm32g4Platform<>>);

// ---- the pads ---------------------------------------------------------------

constexpr SpiPins host_pins{
    .sck = {'A', 5, PinFunction::af5},    // SPI1_SCK
    .miso = {'A', 6, PinFunction::af5},   // SPI1_MISO
    .mosi = {'A', 7, PinFunction::af5},   // SPI1_MOSI
    .nss = {'A', 4, PinFunction::af5},    // SPI1_NSS
};
constexpr SpiPins client_pins{
    .sck = {'B', 13, PinFunction::af5},    // SPI2_SCK
    .miso = {'B', 14, PinFunction::af5},   // SPI2_MISO
    .mosi = {'B', 15, PinFunction::af5},   // SPI2_MOSI
    .nss = {'B', 12, PinFunction::af5},    // SPI2_NSS
};
/// A client with no NSS pad: a software select.
constexpr SpiPins client_no_select{.sck = client_pins.sck,
                                   .miso = client_pins.miso,
                                   .mosi = client_pins.mosi,
                                   .nss = {}};
constexpr SpiPins third_pins{
    .sck = {'B', 3, PinFunction::af6},    // SPI3_SCK
    .miso = {'B', 4, PinFunction::af6},   // SPI3_MISO
    .mosi = {'B', 5, PinFunction::af6},   // SPI3_MOSI
    .nss = {},                            // software select
};
constexpr SpiPins fourth_pins{
    .sck = {'E', 12, PinFunction::af5},    // SPI4_SCK
    .miso = {'E', 13, PinFunction::af5},   // SPI4_MISO
    .mosi = {'E', 14, PinFunction::af5},   // SPI4_MOSI
    .nss = {},                             // software select
};
static_assert(spi_pins_valid(host_pins) && spi_pins_valid(client_pins) && spi_pins_valid(third_pins));
static_assert(host_pins.has_nss() && client_pins.has_nss());
static_assert(spi_v3_test::spi_v3_pins_rules<PinSel>());

using Host = SpiHost<1, host_pins>;
// DMA engines, of bytes alone and of half-words.
using EngineHost = SpiHost<1, host_pins, DmaTxEngine<1, 1>, DmaRxEngine<1, 2>>;
using WideHost = SpiHost<1, host_pins, DmaTxEngine<1, 1, uint16_t>, DmaRxEngine<1, 2, uint16_t>>;
using Peer = SpiClient<2, client_pins>;
using NoSelectPeer = SpiClient<2, client_no_select>;

static_assert(!Spi<1>::has_i2s_mode && Spi<2>::has_i2s_mode);

// ---- the driver, over this table ---------------------------------------------

/// An instance some parts lack, and pads some packages do not bond.
template <uint8_t n, SpiPins pins>
void spi_where_present() {
    if constexpr (spi_present(n)) {
        spi_v3_test::spi_v3_instance_verbs<Spi<n>>(SpiRole::host, I2sMode::master_transmit);
        if constexpr (pad_bonded(pins.sck.port, pins.sck.pin)) {
            spi_v3_test::spi_v3_host_lifecycle<SpiHost<n, pins>, SysClock>();
        }
    }
}

void spi_verbs() {
    spi_v3_test::spi_v3_resource_verbs<Spi<1>>(I2sClock::hsi16);
    // The first APB register, and an instance with the I2S half.
    spi_v3_test::spi_v3_resource_verbs<Spi<2>>(I2sClock::hsi16);
    spi_v3_test::spi_v3_host_verbs<Host, SysClock>();
    spi_v3_test::spi_v3_engine_host_verbs<EngineHost, SysClock>();
    spi_v3_test::spi_v3_wide_host_verbs<WideHost, SysClock>();
    spi_v3_test::spi_v3_client_verbs<Peer, NoSelectPeer, SysClock>();
    spi_where_present<3, third_pins>();
    spi_where_present<4, fourth_pins>();
}

// ---- a host among a dynamic clock's users ------------------------------------------

using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>, Host>;
bool spi_on_a_dynamic_clock() { return Host::init(Dyn{}, 8'000'000); }
