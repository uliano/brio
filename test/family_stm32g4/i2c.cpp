// I2C family smoke TU: the STM32G4's table for ST's I2C block, checked, and
// the driver's every verb (test/st/i2c_v2_verbs.hpp) instantiated over it -
// on I2C1 and I2C2, which every G4 has, on I2C3 and I2C4 where the header
// declares them. The pads are DS12288 table 13's: I2C1 PA15/PB7 and I2C2
// PA9/PA8, AF4, I2C3 PA8 (AF2) and PB5 (AF8), I2C4 PC6/PC7, AF8, where the
// package bonds them. The engined host's channels are two of DMA1.
#include "stm32g4/clock.hpp"
#include "stm32g4/dma.hpp"
#include "stm32g4/i2c.hpp"

#include "../st/i2c_v2_verbs.hpp"

using namespace brio;

using SysClock = Clock<ClockSource::hsi, 16'000'000>;   // the reset state: every header has it

// ---- the reserve ------------------------------------------------------------

static_assert(i2c_present(1) && i2c_present(2) && !i2c_present(0) && !i2c_present(5));
static_assert(!i2c_bus_clock(1).second && i2c_bus_clock(1).mask == RCC_APB1ENR1_I2C1EN);
static_assert(!i2c_bus_clock(2).second && i2c_bus_clock(2).mask == RCC_APB1ENR1_I2C2EN);
// One mask serves the enable and the reset registers.
static_assert(RCC_APB1ENR1_I2C1EN == RCC_APB1RSTR1_I2C1RST && RCC_APB1ENR1_I2C2EN == RCC_APB1RSTR1_I2C2RST);
static_assert(i2c_event_irq(1) == 31 && i2c_error_irq(1) == 32 && i2c_event_irq(2) == 33 && i2c_error_irq(2) == 34);
static_assert(i2c_clock_select(1).pos == 12 && i2c_clock_select(2).pos == 14);
static_assert(i2c_exti_line(1) == 23 && i2c_exti_line(2) == 24);
static_assert(i2c_instance_fmp_bit(1) == (1UL << 20) && i2c_instance_fmp_bit(2) == (1UL << 21));
static_assert(i2c_dma_rx_request(1) == 16 && i2c_dma_tx_request(1) == 17);
static_assert(i2c_dma_rx_request(2) == 18 && i2c_dma_tx_request(2) == 19);
static_assert(i2c_dma_rx_request(3) == 20 && i2c_dma_tx_request(3) == 21);
static_assert(i2c_dma_rx_request(4) == 22 && i2c_dma_tx_request(4) == 23);
#if defined(I2C3_BASE)
static_assert(i2c_present(3) && !i2c_bus_clock(3).second && i2c_bus_clock(3).mask == RCC_APB1ENR1_I2C3EN);
static_assert(RCC_APB1ENR1_I2C3EN == RCC_APB1RSTR1_I2C3RST);
static_assert(i2c_event_irq(3) == 92 && i2c_error_irq(3) == 93);
static_assert(i2c_clock_select(3).pos == 16 && i2c_exti_line(3) == 27 && i2c_instance_fmp_bit(3) == (1UL << 22));
#else
static_assert(!i2c_present(3) && i2c_exti_line(3) == 0xFF && i2c_instance_fmp_bit(3) == 0u);
#endif
#if defined(I2C4_BASE)
static_assert(rm0440_category == 3 && i2c_present(4));
static_assert(i2c_bus_clock(4).second && i2c_bus_clock(4).mask == RCC_APB1ENR2_I2C4EN);
static_assert(RCC_APB1ENR2_I2C4EN == RCC_APB1RSTR2_I2C4RST);
static_assert(i2c_event_irq(4) == 82 && i2c_error_irq(4) == 83);
static_assert(i2c_clock_select(4).second && i2c_clock_select(4).pos == 0 && i2c_exti_line(4) == 42);
static_assert(i2c_instance_fmp_bit(4) == (1UL << 23));
#else
static_assert(rm0440_category != 3 && !i2c_present(4) && i2c_instance_fmp_bit(4) == 0u);
#endif
static_assert(i2c_clock_valid(I2cClock::hsi16) && !i2c_clock_valid(static_cast<I2cClock>(3)));

// ---- the pads ---------------------------------------------------------------

constexpr I2cPins host_pins{
    .scl = {'A', 15, PinFunction::af4},    // I2C1_SCL
    .sda = {'B', 7, PinFunction::af4},     // I2C1_SDA
    .smba = {'B', 5, PinFunction::af4},    // I2C1_SMBA
};
constexpr I2cPins client_pins{
    .scl = {'A', 9, PinFunction::af4},    // I2C2_SCL
    .sda = {'A', 8, PinFunction::af4},    // I2C2_SDA
};
constexpr I2cPins third_pins{
    .scl = {'A', 8, PinFunction::af2},    // I2C3_SCL
    .sda = {'B', 5, PinFunction::af8},    // I2C3_SDA
};
constexpr I2cPins fourth_pins{
    .scl = {'C', 6, PinFunction::af8},    // I2C4_SCL
    .sda = {'C', 7, PinFunction::af8},    // I2C4_SDA
};
static_assert(i2c_pins_valid(host_pins) && i2c_pins_valid(client_pins) && host_pins.has_alert());
static_assert(!i2c_pins_valid(I2cPins{.scl = host_pins.scl}) &&
              !i2c_pins_valid(I2cPins{.scl = host_pins.scl, .sda = host_pins.scl}));

using Host = I2cHost<1, host_pins>;
using Peer = I2cClient<2, client_pins>;
static_assert(!Host::has_dma && Host::fast_plus_drive_offered);
using DmaHost = I2cHost<1, host_pins, DmaTxEngine<1, 1>, DmaRxEngine<1, 2>>;
static_assert(DmaHost::has_dma);
static_assert(I2c<1>::has_smbus && I2c<1>::wakes_from_stop && !I2c<1>::one_line && !I2c<1>::has_auto_clear);

// The data sheet's filter figure enters the hold delay: 32.4.5's bounds are
// met with it at the chip's ceiling and at the HSI16.
static_assert(i2c_hold_ok(170'000'000u, *i2c_timing_for(170'000'000u, I2cSpeed::fast_plus_1m), I2cFilters{},
                          i2c_bus_timing(I2cSpeed::fast_plus_1m)));
static_assert(i2c_hold_ok(16'000'000u, *i2c_timing_for(16'000'000u, I2cSpeed::fast_400k), I2cFilters{},
                          i2c_bus_timing(I2cSpeed::fast_400k)));

// ---- the driver, over this table ---------------------------------------------

/// An instance some parts lack, and pads some packages do not bond.
template <uint8_t n, I2cPins pins>
void i2c_where_present() {
    if constexpr (i2c_present(n)) {
        i2c_v2_test::i2c_v2_resource_verbs<I2c<n>>(I2cClock::hsi16);
        if constexpr (pad_bonded(pins.scl.port, pins.scl.pin) && pad_bonded(pins.sda.port, pins.sda.pin)) {
            i2c_v2_test::i2c_v2_host_verbs<I2cHost<n, pins>, SysClock>();
        }
    }
}

void i2c_verbs() {
    i2c_v2_test::i2c_v2_resource_verbs<I2c<1>>(I2cClock::hsi16);
    i2c_v2_test::i2c_v2_host_verbs<Host, SysClock>();
    i2c_v2_test::i2c_v2_engine_host_verbs<DmaHost, SysClock>();
    i2c_v2_test::i2c_v2_client_verbs<Peer, SysClock>();
    i2c_where_present<3, third_pins>();
    i2c_where_present<4, fourth_pins>();
}

// ---- a host and a client among a dynamic clock's users ------------------------------

using Dyn = DynamicClock<Rates<SysClock>, Host, Peer>;
void i2c_on_a_dynamic_clock() {
    (void)Host::init(Dyn{});
    (void)Peer::init(Dyn{}, {.own = 0x42});
}
