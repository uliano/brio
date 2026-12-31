// FMPI2C family smoke TU: the Fast-mode Plus I2C's whole vocabulary and
// arithmetic on every header of the pack, and its resource and two tasks
// wherever the header declares the block - the F410, F412, F413/F423 and
// F446, and nowhere else. The arithmetic half of stm32f4/fmpi2c.hpp names
// no register and must therefore compile on all twenty-three; the
// register half is behind FMPI2C1_BASE, as dac.hpp's is behind DAC_BASE,
// and this TU checks that the split holds by exercising each half where it
// belongs.
#include <type_traits>

#include "stm32f4/clock.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/fmpi2c.hpp"
#include "stm32f4/syscfg.hpp"

#include "../st/i2c_v2_verbs.hpp"

using namespace brio;

// ---- the reserve's facts, against the header's own symbols -------------------------

#if defined(FMPI2C1_BASE)
static_assert(fmpi2c_present() && fmpi2c_base() == FMPI2C1_BASE);
static_assert(fmpi2c_clock_mask() == RCC_APB1ENR_FMPI2C1EN);
static_assert(fmpi2c_event_irq() == FMPI2C1_EV_IRQn && fmpi2c_error_irq() == FMPI2C1_ER_IRQn);
// The two vectors are not one another's, and neither is any I2C's.
static_assert(fmpi2c_event_irq() != fmpi2c_error_irq());
static_assert(fmpi2c_event_irq() != i2c_event_irq(1));
// The Fm+ pad drive lives in SYSCFG_CFGR, and the register exists exactly
// where the peripheral does.
static_assert(Syscfg::has_fast_mode_plus());
#else
static_assert(!fmpi2c_present() && fmpi2c_clock_mask() == 0u);
static_assert(fmpi2c_event_irq() == NonMaskableInt_IRQn);
static_assert(fmpi2c_error_irq() == NonMaskableInt_IRQn);
static_assert(!Syscfg::has_fast_mode_plus());
#endif

// TABLE 127's DASH: no part of this pack gives this block a wake from
// Stop, and the header says so in the only way it can - CR1's bit 18 has
// no name anywhere.
static_assert(!fmpi2c_has_wakeup());

// The SMBus row is a MANUAL's claim and only the F446's was read.
#if defined(STM32F446xx)
static_assert(fmpi2c_smbus_claimed());
#else
static_assert(!fmpi2c_smbus_claimed());
#endif

// ---- the DMA request mapping, per part class ---------------------------------------

#if defined(STM32F446xx)
// RM0390 table 28: one cell per direction, both on DMA1 channel 2.
static_assert(fmpi2c_dma_placements(true).known && fmpi2c_dma_placements(true).count == 1);
static_assert(fmpi2c_dma_placement_valid(true, 1, 5, 2));
static_assert(fmpi2c_dma_placement_valid(false, 1, 2, 2));
static_assert(!fmpi2c_dma_placement_valid(true, 1, 2, 2));   // the receive cell, not this one
static_assert(!fmpi2c_dma_placement_valid(false, 2, 2, 2));  // never the other controller
#else
// Every other part class - the ones with the block and no manual on this
// desk, and the ones without the block at all - has no table, and an
// engine is refused there rather than run on a guessed stream.
static_assert(!fmpi2c_dma_placements(true).known);
static_assert(!fmpi2c_dma_placement_valid(true, 1, 5, 2));
#endif

// ---- the arithmetic, on every header ------------------------------------------------

// The three speeds and their rates.
static_assert(fmpi2c_speed_count == 3);
static_assert(fmpi2c_speed_hz(FmpI2cSpeed::standard_100k) == 100'000UL);
static_assert(fmpi2c_speed_hz(FmpI2cSpeed::fast_400k) == 400'000UL);
static_assert(fmpi2c_speed_hz(FmpI2cSpeed::fast_plus_1m) == 1'000'000UL);
static_assert(fmpi2c_clock_valid(FmpI2cClock::hsi) &&
              !fmpi2c_clock_valid(static_cast<FmpI2cClock>(3)));

// The chapter's own tables, at the two kernel clocks it prints and at the
// three a 180 MHz part can put under the block. (The header carries the
// full set; these are the cells this TU is the only check for on a part
// with no board.)
static_assert(fmpi2c_scl_hz(8'000'000UL, FmpI2cTiming{0x1, 0x13, 0xF, 2, 4}, 1000u) == 100'000);
static_assert(fmpi2c_scl_hz(16'000'000UL, FmpI2cTiming{0x0, 0x4, 0x2, 0, 2}, 500u) == 1'000'000);
static_assert(fmpi2c_timing_for(45'000'000UL, FmpI2cSpeed::fast_plus_1m).has_value());
static_assert(fmpi2c_timing_for(180'000'000UL, FmpI2cSpeed::fast_plus_1m).has_value());
static_assert(!fmpi2c_timing_for(16'000'000UL, FmpI2cSpeed::fast_plus_1m).has_value());
// At 16 MHz - the HSI, the one kernel rate every part of the family can
// reach whatever its core is doing - two of the three speeds are legal and
// the third is refused by ES0298 2.12.2's floor.
static_assert(fmpi2c_timing_for(16'000'000UL, FmpI2cSpeed::standard_100k).has_value());
static_assert(fmpi2c_timing_for(16'000'000UL, FmpI2cSpeed::fast_400k).has_value());
static_assert(fmpi2c_scl_hz(16'000'000UL,
                            *fmpi2c_timing_for(16'000'000UL, FmpI2cSpeed::standard_100k),
                            FmpI2cFilters{}, fmpi2c_bus_timing(FmpI2cSpeed::standard_100k)) ==
              98'765);
static_assert(fmpi2c_scl_hz(16'000'000UL,
                            *fmpi2c_timing_for(16'000'000UL, FmpI2cSpeed::fast_400k),
                            FmpI2cFilters{}, fmpi2c_bus_timing(FmpI2cSpeed::fast_400k)) ==
              400'000);
// The chosen value meets 23.4.5's two bounds and the chapter's minimum
// stretch is what its two delays make it.
static_assert(fmpi2c_setup_ok(16'000'000UL,
                              *fmpi2c_timing_for(16'000'000UL, FmpI2cSpeed::standard_100k),
                              fmpi2c_bus_timing(FmpI2cSpeed::standard_100k)));
static_assert(fmpi2c_hold_ok(16'000'000UL,
                             *fmpi2c_timing_for(16'000'000UL, FmpI2cSpeed::standard_100k),
                             FmpI2cFilters{},
                             fmpi2c_bus_timing(FmpI2cSpeed::standard_100k)));
static_assert(fmpi2c_hold_upper_ok(16'000'000UL,
                                   *fmpi2c_timing_for(16'000'000UL,
                                                      FmpI2cSpeed::standard_100k),
                                   FmpI2cFilters{},
                                   fmpi2c_bus_timing(FmpI2cSpeed::standard_100k),
                                   FmpI2cSpeed::standard_100k));
static_assert(fmpi2c_min_stretch_cycles(FmpI2cTiming{0x3, 0x13, 0xF, 2, 4}) == 29);
// A bus with measured edges, which is what the argument is for: a fast
// wire buys a shorter setup delay than the standard's worst case.
static_assert(fmpi2c_timing_for(45'000'000UL, FmpI2cSpeed::standard_100k, FmpI2cFilters{},
                                FmpI2cBusTiming{100, 100, 250, 1000})
                  ->scldel <=
              fmpi2c_timing_for(45'000'000UL, FmpI2cSpeed::standard_100k)->scldel);

// ---- the pads -----------------------------------------------------------------------

// DS10693 table 11: FMPI2C1_SCL on PC6, PD12, PD14 and PF14, SDA on PC7,
// PD13, PD15 and PF15, SMBA on PD11 and PF13 - AF4 on every one of them.
// The pair a 64-pin package bonds is PC6/PC7.
constexpr FmpI2cPins fmp_pins{.scl = {'C', 6, PinFunction::af4},
                              .sda = {'C', 7, PinFunction::af4}};
static_assert(fmpi2c_pins_valid(fmp_pins));
static_assert(!fmp_pins.has_alert());
constexpr FmpI2cPins fmp_alt{.scl = {'B', 10, PinFunction::af4},
                             .sda = {'B', 11, PinFunction::af4},
                             .smba = {'B', 12, PinFunction::af4}};
static_assert(fmpi2c_pins_valid(fmp_alt) && fmp_alt.has_alert());
// A bus needs both lines, and two signals may not share a pad.
static_assert(!fmpi2c_pins_valid(FmpI2cPins{.scl = {'C', 6, PinFunction::af4}}));
static_assert(!fmpi2c_pins_valid(FmpI2cPins{.sda = {'C', 7, PinFunction::af4}}));
static_assert(!fmpi2c_pins_valid(FmpI2cPins{.scl = {'C', 6, PinFunction::af4},
                                            .sda = {'C', 7, PinFunction::af4},
                                            .smba = {'C', 6, PinFunction::af4}}));

// ---- the clock ------------------------------------------------------------------------

using SysClock = Clock<ClockSource::hsi, 16'000'000>;
constexpr SysClock sys_clock;

#if defined(FMPI2C1_BASE)

// ---- the driver, over this table --------------------------------------------------------

using One = FmpI2c<1>;
static_assert(One::index == 1 && !One::one_line && !One::has_auto_clear);
static_assert(One::event_irq == fmpi2c_event_irq() && One::error_irq == fmpi2c_error_irq());
static_assert(!One::wakes_from_stop && One::exti_line == 0xFF);
static_assert(One::has_smbus == fmpi2c_smbus_claimed());

using Bus = FmpI2cHost<1, fmp_pins>;
static_assert(!Bus::has_dma && Bus::fast_plus_drive_offered);
static_assert(std::is_same_v<Bus::Resource, FmpI2c<1>>);
static_assert(Bus::pin_pads.scl.pin == 6);
// The Request is the arbiter's, field for field (docs/design/i2c-bus.md).
static_assert(sizeof(Bus::Request) == 28u);
static_assert(std::is_same_v<decltype(Bus::Request::addr), uint8_t>);
static_assert(std::is_same_v<decltype(Bus::Request::reply), ReplyTo<I2cDone>>);

/// The engine slots are behind the reserve's `known`: on a part class whose
/// request table was not read the two slots stay empty, because a stream on
/// a guessed channel is exactly what the static_assert refuses.
template <bool known = fmpi2c_dma_placements(true).known>
void engined_verbs() {
    if constexpr (known) {
        using Tx = std::conditional_t<known, DmaTxEngine<1, 5, 2>, NoDmaEngine>;
        using Rx = std::conditional_t<known, DmaRxEngine<1, 2, 2>, NoDmaEngine>;
        i2c_v2_test::i2c_v2_engine_host_verbs<FmpI2cHost<1, fmp_pins, Tx, Rx>, SysClock>();
    }
}

void driver_verbs() {
    i2c_v2_test::i2c_v2_resource_verbs<One>(FmpI2cClock::hsi);
    i2c_v2_test::i2c_v2_host_verbs<Bus, SysClock>();
    i2c_v2_test::i2c_v2_host_verbs<FmpI2cHost<1, fmp_alt>, SysClock>();   // with the alert's pad
    i2c_v2_test::i2c_v2_client_verbs<FmpI2cClient<1, fmp_pins>, SysClock>();
    engined_verbs();
}

// ---- the client as a clock user ------------------------------------------------------
//
// What instantiates the client's clock verbs on every header with the block:
// the client in a pack, init() given the
// pack's tag (on each kernel clock), serves(), prepare(), commit() and
// fail_over() called. A one-rate pack (the HSI) everywhere, a two-rate
// pack where the part's frequency ladder is known (behind a template
// parameter, because a discarded branch of a non-template is still
// checked).

template <bool known = sysclk_ladder().known>
void client_round_smoke() {
    using Peer = FmpI2cClient<1, fmp_pins>;
    using Boot = Clock<ClockSource::hsi, 16'000'000>;
    using One = DynamicClock<Rates<Boot>, Peer>;
    static_assert(One::lists<Peer> && clock_follows<One, Peer>());
    static_assert(Peer::serves(16'000'000u));
    (void)Peer::init(One{}, FmpI2cAddressConfig{.own = 0x2A});
    (void)Peer::init(One{}, FmpI2cAddressConfig{.own = 0x2A}, FmpI2cSpeed::fast_400k,
                     FmpI2cHostConfig{.kernel = FmpI2cClock::sysclk,
                                      .bus = FmpI2cBusTiming{120, 20, 100, 60}});
    (void)Peer::prepare(16'000'000u);
    Peer::commit(16'000'000u);
    (void)Peer::fail_over(16'000'000u);
    if constexpr (known) {
        using Fast = Clock<ClockSource::pll_hsi, known ? 84'000'000 : 16'000'000>;
        using Two = DynamicClock<Rates<Fast, Boot>, Peer>;
        (void)Peer::init(Two{}, FmpI2cAddressConfig{.own = 0x2A}, FmpI2cSpeed::fast_plus_1m);
        (void)Two::init();
    }
}

#endif // FMPI2C1_BASE

int main() {
#if defined(FMPI2C1_BASE)
    driver_verbs();
    client_round_smoke();
#endif
    return 0;
}
