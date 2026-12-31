// I2C family smoke TU: the resource over the whole of the chapter, the
// two bus tasks and the timing arithmetic, on every header of the pack.
// I2C1 and I2C2 exist on every F4; I2C3 is asked of the header (the F410
// has none). Every verb of every type is called once, and the facts the
// reserve derives are asserted against the header's own symbols.
#include <type_traits>

#include "stm32f4/clock.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/i2c.hpp"

#include "../st/i2c_v1_verbs.hpp"

using namespace brio;

// ---- the reserve's presence facts ------------------------------------------------

static_assert(i2c_present(1) && i2c_present(2));
static_assert(!i2c_present(0) && !i2c_present(4));
static_assert(i2c_base(1) == I2C1_BASE);
static_assert(i2c_clock_mask(1) == RCC_APB1ENR_I2C1EN);
static_assert(i2c_event_irq(1) == I2C1_EV_IRQn && i2c_error_irq(1) == I2C1_ER_IRQn);
static_assert(i2c_clock_mask(2) == RCC_APB1ENR_I2C2EN);
static_assert(i2c_event_irq(2) == I2C2_EV_IRQn && i2c_error_irq(2) == I2C2_ER_IRQn);
// Every instance of this family is on APB1, and the reserve asks the
// enable bit's own register rather than saying so twice.
static_assert(!i2c_on_apb2(1) && !i2c_on_apb2(2) && !i2c_on_apb2(3));

#if defined(I2C3_BASE)
static_assert(i2c_present(3) && i2c_clock_mask(3) == RCC_APB1ENR_I2C3EN);
static_assert(i2c_event_irq(3) == I2C3_EV_IRQn && i2c_error_irq(3) == I2C3_ER_IRQn);
#else
// The F410 is the one part class of the pack with two I2C instances.
static_assert(!i2c_present(3));
static_assert(i2c_event_irq(3) == NonMaskableInt_IRQn);
#endif

// The noise filters: everywhere but the F405 class, whose RM0090 27.3.5
// gives the digital one to the F42x/F43x alone and whose header carries
// no I2C_FLTR_ANOFF.
#if defined(STM32F405xx) || defined(STM32F415xx) || defined(STM32F407xx) || defined(STM32F417xx)
static_assert(!i2c_has_filter() && !I2c<1>::has_filter);
#else
static_assert(i2c_has_filter() && I2c<1>::has_filter);
#endif

// FMPI2C1 is another block and has no driver here - the reserve publishes
// what the header knows and nothing more.
#if defined(FMPI2C1_BASE)
static_assert(fmpi2c_present() && fmpi2c_base() == FMPI2C1_BASE);
static_assert(fmpi2c_clock_mask() == RCC_APB1ENR_FMPI2C1EN);
static_assert(fmpi2c_event_irq() == FMPI2C1_EV_IRQn && fmpi2c_error_irq() == FMPI2C1_ER_IRQn);
#else
static_assert(!fmpi2c_present() && fmpi2c_clock_mask() == 0u);
static_assert(fmpi2c_event_irq() == NonMaskableInt_IRQn);
#endif

// ---- the DMA request mapping, per part class ---------------------------------------

#if defined(STM32F411xE)
// RM0383 table 27: the F411 alone gives I2C1_TX a third cell and I2C3_TX
// a second, and it shares the second I2C3_RX cell with the F446.
static_assert(i2c_dma_placements(1, true).known && i2c_dma_placements(1, true).count == 3);
static_assert(i2c_dma_placement_valid(1, true, 1, 1, 0));
static_assert(i2c_dma_placements(3, true).count == 2 && i2c_dma_placement_valid(3, true, 1, 5, 6));
static_assert(i2c_dma_placement_valid(3, false, 1, 1, 1));
#elif defined(STM32F446xx)
static_assert(i2c_dma_placements(1, true).count == 2 && !i2c_dma_placement_valid(1, true, 1, 1, 0));
static_assert(i2c_dma_placements(3, false).count == 2 && i2c_dma_placement_valid(3, false, 1, 1, 1));
static_assert(i2c_dma_placements(3, true).count == 1);
#elif defined(STM32F405xx) || defined(STM32F415xx) || defined(STM32F407xx) || \
    defined(STM32F417xx) || defined(STM32F427xx) || defined(STM32F437xx) || \
    defined(STM32F429xx) || defined(STM32F439xx) || defined(STM32F469xx) || \
    defined(STM32F479xx)
static_assert(i2c_dma_placements(3, false).known && i2c_dma_placements(3, false).count == 1);
static_assert(!i2c_dma_placement_valid(3, false, 1, 1, 1));
#else
// A part class whose manual was not read has no table, and an engine is
// refused there rather than run on a guessed channel.
static_assert(!i2c_dma_placements(1, true).known);
static_assert(!i2c_dma_placement_valid(1, true, 1, 6, 1));
#endif

#if defined(STM32F405xx) || defined(STM32F415xx) || defined(STM32F407xx) || \
    defined(STM32F417xx) || defined(STM32F427xx) || defined(STM32F437xx) || \
    defined(STM32F429xx) || defined(STM32F439xx) || defined(STM32F446xx) || \
    defined(STM32F411xE) || defined(STM32F469xx) || defined(STM32F479xx)
// The cells every read class shares - all of them on DMA1, this block
// having no request on the other controller.
static_assert(i2c_dma_placement_valid(1, false, 1, 0, 1));
static_assert(i2c_dma_placement_valid(1, false, 1, 5, 1));
static_assert(i2c_dma_placement_valid(1, true, 1, 6, 1) && i2c_dma_placement_valid(1, true, 1, 7, 1));
static_assert(i2c_dma_placement_valid(2, false, 1, 2, 7) && i2c_dma_placement_valid(2, false, 1, 3, 7));
static_assert(i2c_dma_placement_valid(2, true, 1, 7, 7));
static_assert(!i2c_dma_placement_valid(1, true, 2, 6, 1));   // never the other controller
#if defined(I2C3_BASE)
static_assert(i2c_dma_placement_valid(3, false, 1, 2, 3) && i2c_dma_placement_valid(3, true, 1, 4, 3));
#endif
#endif

// ---- the clock ---------------------------------------------------------------------

using SysClock = Clock<ClockSource::hsi, 16'000'000>;
constexpr SysClock sys_clock;

// The arithmetic at the rate the HSI leaves on APB1, and at the two APB1
// ceilings of this family. Pinned here as well as in the header, because
// this TU is what compiles for the parts that have no board.
static_assert(i2c_timing_for(16'000'000UL, I2cSpeed::standard_100k)->ccr == 80u);
static_assert(i2c_timing_for(16'000'000UL, I2cSpeed::standard_100k)->freq_mhz == 16u);
static_assert(i2c_timing_for(16'000'000UL, I2cSpeed::standard_100k)->trise == 17u);
static_assert(i2c_timing_for(16'000'000UL, I2cSpeed::fast_400k)->ccr == (I2C_CCR_FS | 14u));
static_assert(i2c_scl_hz(16'000'000UL, *i2c_timing_for(16'000'000UL, I2cSpeed::fast_400k)) ==
              380'952UL);

// ---- the pads ---------------------------------------------------------------------

// I2C1 on PB6/PB7 (AF4), the pair every package of this family bonds.
constexpr I2cPins i2c1_pins{.scl = {'B', 6, PinFunction::af4}, .sda = {'B', 7, PinFunction::af4}};
static_assert(i2c_pins_valid(i2c1_pins));
// The alternate pad of SDA that the datasheets put on AF9, and an SMBus
// alert beside the two lines.
constexpr I2cPins i2c1_alt{.scl = {'B', 8, PinFunction::af4},
                           .sda = {'B', 9, PinFunction::af4},
                           .smba = {'B', 5, PinFunction::af4}};
static_assert(i2c_pins_valid(i2c1_alt));
constexpr I2cPins i2c2_pins{.scl = {'B', 10, PinFunction::af4}, .sda = {'B', 3, PinFunction::af9}};
static_assert(i2c_pins_valid(i2c2_pins));
// A bus needs both lines, and two signals may not share a pad.
static_assert(!i2c_pins_valid(I2cPins{.scl = {'B', 6, PinFunction::af4}}));
static_assert(!i2c_pins_valid(I2cPins{.sda = {'B', 7, PinFunction::af4}}));
static_assert(!i2c_pins_valid(I2cPins{.scl = {'B', 6, PinFunction::af4},
                                      .sda = {'B', 7, PinFunction::af4},
                                      .smba = {'B', 6, PinFunction::af4}}));

// ---- every verb of the driver --------------------------------------------------------

template <uint8_t n>
void resource_smoke() {
    using S = I2c<n>;
    static_assert(S::number == n && S::has_filter == i2c_has_filter());
    static_assert(S::event_irq == i2c_event_irq(n) && S::error_irq == i2c_error_irq(n));
    i2c_v1_test::i2c_v1_resource_verbs<S>();
}

void host_smoke() {
    using Bus = I2cHost<1, i2c1_pins>;
    static_assert(!Bus::has_engines && !Bus::has_dma);
    static_assert(sizeof(Bus::Request) == 28u);
    static_assert(std::is_same_v<Bus::Resource, I2c<1>>);
    static_assert(Bus::pin_sel.scl.pin == 6);
    i2c_v1_test::i2c_v1_host_verbs<Bus, SysClock>();
    // The SMBus alert pad, on a bus that names one.
    i2c_v1_test::i2c_v1_host_verbs<I2cHost<1, i2c1_alt>, SysClock>();
}

/// The engine slots are behind the reserve's `known`: on a part class
/// whose request table was not read the two slots stay empty, because a
/// stream on a guessed channel is exactly what the static_assert refuses.
template <bool known = i2c_dma_placements(2, true).known>
void engined_smoke() {
    using Tx = std::conditional_t<known, DmaTxEngine<1, 7, 7>, NoDmaEngine>;
    using Rx = std::conditional_t<known, DmaRxEngine<1, 2, 7>, NoDmaEngine>;
    static_assert(i2c_engines_distinct<Tx, Rx>());
    static_assert(i2c_engine_placed<2, Tx, true>() && i2c_engine_placed<2, Rx, false>());
    static_assert(!known || !i2c_engine_placed<1, Tx, true>());
    using EnginedBus = I2cHost<2, i2c2_pins, Tx, Rx>;
    static_assert(EnginedBus::has_engines == known && EnginedBus::has_dma == known);
    i2c_v1_test::i2c_v1_host_verbs<EnginedBus, SysClock>();
}

void client_smoke() {
    using Peer = I2cClient<1, i2c1_pins>;
    static_assert(std::is_same_v<Peer::Resource, I2c<1>>);
    i2c_v1_test::i2c_v1_client_verbs<Peer, SysClock>();
}

// ---- the client as a clock user ------------------------------------------------------
//
// Only the STM32F446RE's FMPI2C suite lists an I2cClient in a DynamicClock,
// so this is what instantiates its verbs on every header: the client in a
// pack, init() given the pack's tag, serves(), prepare() and commit()
// called. A one-rate pack (the HSI, which every header runs) everywhere, and
// a two-rate pack where the part's frequency ladder is known (behind a
// template parameter, because a discarded branch of a non-template is still
// checked).

// The row is standard_100k: FREQ's window is 2 to 50 MHz of APB1 (RM0090
// 27.6.2), and serves() answers it from the rate alone.
static_assert(I2cClient<1, i2c1_pins>::serves(16'000'000u));
static_assert(!I2cClient<1, i2c1_pins>::serves(1'000'000u));

template <bool known = sysclk_ladder().known>
void client_round_smoke() {
    using Peer = I2cClient<1, i2c1_pins>;
    using Boot = Clock<ClockSource::hsi, 16'000'000>;
    using One = DynamicClock<Rates<Boot>, Peer>;
    static_assert(One::lists<Peer> && clock_follows<One, Peer>());
    (void)Peer::init(One{}, I2cAddressConfig{.own = 0x2A});
    (void)Peer::prepare(16'000'000u);
    Peer::commit(16'000'000u);
    if constexpr (known) {
        using Fast = Clock<ClockSource::pll_hsi, known ? 84'000'000 : 16'000'000>;
        using Two = DynamicClock<Rates<Fast, Boot>, Peer>;
        static_assert(Peer::serves(Two::rate_hz(0)) && Peer::serves(Two::rate_hz(1)));
        (void)Peer::init(Two{}, I2cAddressConfig{.own = 0x2A});
        (void)Two::init();
    }
}

int main() {
    resource_smoke<1>();
    resource_smoke<2>();
#if defined(I2C3_BASE)
    resource_smoke<3>();
#endif
    host_smoke();
    engined_smoke();
    client_smoke();
    client_round_smoke();
    return 0;
}
