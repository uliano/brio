// DynamicClock family smoke TU: the clock a program moves at run time, on
// every header whose reference manual was read and whose SPI and I2C the
// reserve knows (the H503 and the H5Ex/H5Fx refuse every rate above the
// reset state, neg/clock_ladder_unknown.cpp). The packs: the bench ladder
// 250 and 100 MHz from the crystal, the HSI's 32 MHz and the bare HSE at
// 8 MHz, the same ladder with PLL2 and PLL3 running through every switch
// on the HSE, a pack with the CSI's 4 MHz as a rate and one with PLL1 on
// the CSI; the HSI's wait-state floor; every user the stratum lists compiled with its clock
// verbs (SPI6 on its bus clock under a pack that keeps it under its
// ceiling), the boot's three forms, the index forms, the failure's two verbs
// and the sleep sites' restore over it.
#include <stdint.h>

#include "stm32h5/clock.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/i2c.hpp"
#include "stm32h5/lptim_ticker.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/rng.hpp"
#include "stm32h5/sleep.hpp"
#include "stm32h5/spi.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usart.hpp"

using namespace brio;

#if !defined(STM32H503xx) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)

constexpr UartPins u1{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
using Console = Uart<1, u1>;
constexpr SpiPins spi1_plain{
    .sck = {'A', 5, PinFunction::af5},
    .miso = {'A', 6, PinFunction::af5},
    .mosi = {'A', 7, PinFunction::af5},
};
using HostHsi = SpiHost<1, spi1_plain>;
constexpr I2cPins i2c1_pins{.scl = {'B', 6, PinFunction::af4}, .sda = {'B', 7, PinFunction::af4}};
constexpr I2cPins i2c2_pins{.scl = {'B', 10, PinFunction::af4}, .sda = {'B', 12, PinFunction::af4}};
using Wire = I2cHost<1, i2c1_pins>;
using Target = I2cClient<2, i2c2_pins>;
#if defined(SPI6_BASE)
constexpr SpiPins spi6_pins{
    .sck = {'A', 5, PinFunction::af8},
    .miso = {'A', 6, PinFunction::af8},
    .mosi = {'A', 7, PinFunction::af8},
};
using HostBus = SpiHost<6, spi6_pins, NoDmaEngine, NoDmaEngine, SpiKernel::pclk>;
using HostPll = SpiHost<6, spi6_pins, NoDmaEngine, NoDmaEngine, SpiKernel::pll2_q>;
#else
using HostBus = HostHsi;
using HostPll = HostHsi;
#endif

// The bench ladder: the first rate the boot's.
using Top = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>;
using Mid = Clock<ClockSource::pll_hse, 100'000'000, 8'000'000>;
using Low = Clock<ClockSource::hsi, 32'000'000>;
using Bare = Clock<ClockSource::hse, 8'000'000, 8'000'000>;
using Ladder = DynamicClock<Rates<Top, Mid, Low, Bare>, Ticker, Console, HostHsi, Wire, Target>;
constexpr Ladder ladder;
static_assert(!Ladder::is_static && Ladder::rate_count == 4);
static_assert(Ladder::rate_hz(0) == 250'000'000 && Ladder::rate_hz(3) == 8'000'000);
static_assert(Ladder::index_of(32'000'000) == 2 && Ladder::index_of<Bare>() == 3 && !Ladder::can_run_at(48'000'000));
static_assert(Ladder::rates_named_by_hz() && Ladder::fallback_index() == 2);
static_assert(Ladder::rate_from_crystal(0) && !Ladder::rate_from_crystal(2) && Ladder::rate_from_crystal(3));
static_assert(Ladder::rate_regime(0).scale == VoltageScale::vos0 && Ladder::rate_regime(1).scale == VoltageScale::vos3);
static_assert(Ladder::rate_source(3) == SysclkSource::hse && Ladder::rate_source(2) == SysclkSource::hsi);
// The pack's constants: HSIDIV /2 on every rate (rule a), the HSE not on
// every rate (the HSI's runs without it), no kernel PLL, PLL1's outputs 0.
static_assert(Ladder::hsidiv == 1 && !Ladder::hse_runs && !Ladder::csi_runs && Ladder::hse_clock_hz == 0);
static_assert(Ladder::pll1_p_hz == 0 && Ladder::pll2_q_hz == 0 && Ladder::kernel_pll_ready_bits == 0);
static_assert(Ladder::lists<HostHsi> && !Ladder::lists<Rng>);

// The RNG on the HSI48 asks its ratio of every rate; used where the
// reserve knows chapter 36 (rng.cpp says where).
template <uint8_t chapter>
void rng_under_ladder() {
    if constexpr (chapter == 36u) {
        (void)RngOn<chapter>::init(Ladder{});
    }
}
template void rng_under_ladder<rng_chapter>();
static_assert(clock_fastest_hz<Ladder>() == 250'000'000 && clock_fastest_hz<Top>() == 250'000'000);
// A kernel clock that does not move answers a constant; the bus clock is
// the commit's to learn.
static_assert(spi_kernel_hz<Ladder>(1, SpiKernel::hsi) == 32'000'000 && spi_kernel_hz<Ladder>(6, SpiKernel::pclk) == 0);
static_assert(i2c_kernel_hz<Ladder>(1, I2cClock::hsi) == 32'000'000 && i2c_kernel_hz<Ladder>(1, I2cClock::pclk) == 0);
static_assert(usart_kernel_clock_hz<Ladder>(UsartClock::hsi) == 32'000'000);
// The every-rate question, true where each rate answers true.
static_assert(clock_every_rate<Ladder>([]<typename R>() { return R::hz >= 8'000'000; }));
static_assert(!clock_every_rate<Ladder>([]<typename R>() { return R::hz > 8'000'000; }));

// SPI6 on its bus clock follows the rate, which every rate of the pack
// keeps under DS14258 table 21's ceiling for its scale (50 MHz at VOS3):
// the 250 and 100 MHz rates refuse it at compile time.
using SMid = Clock<ClockSource::pll_hse, 48'000'000, 8'000'000>;
using Slow = DynamicClock<Rates<SMid, Low, Bare>, Ticker, HostBus>;
static_assert(Slow::fallback_index() == 1 && clock_fastest_hz<Slow>() == 48'000'000);

// PLL2 and PLL3 through every switch: their root named, the HSE, on every
// rate (rule b), PLL1 on the HSE too (rule d). PLL2's Q is SPI6's kernel.
constexpr PllOutputs kernels{.pll2_q = 50'000'000,
                             .pll3_r = (pll3_present ? 50'000'000u : 0u),
                             .pll2_root = PllRoot::hse,
                             .pll3_root = PllRoot::hse};
using KTop = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000, HseMode::crystal, kernels>;
using KMid = Clock<ClockSource::pll_hse, 100'000'000, 8'000'000, HseMode::crystal, kernels>;
using KLow = Clock<ClockSource::hsi, 32'000'000, 8'000'000, HseMode::crystal, kernels>;
using KBare = Clock<ClockSource::hse, 8'000'000, 8'000'000, HseMode::crystal, kernels>;
using Kernels = DynamicClock<Rates<KTop, KMid, KLow, KBare>, Ticker, SysTickCounter, Console, HostPll, Wire>;
static_assert(Kernels::pll2_runs && Kernels::pll3_runs == pll3_present && Kernels::hse_runs &&
              Kernels::hse_clock_hz == 8'000'000);
static_assert(Kernels::pll2_q_hz == 50'000'000 && Kernels::pll_root(2) == PllRoot::hse &&
              Kernels::pll1_root == PllRoot::hse && Kernels::pll1_idle_src == 3);
static_assert(pll_output_hz<Kernels>(PllOutput::pll2_q) == 50'000'000 &&
              pll_output_root<Kernels>(PllOutput::pll2_q) == PllRoot::hse);
static_assert(Kernels::kernel_pll_ready_bits == (Rcc::pll_ready_bit(2) | (pll3_present ? Rcc::pll_ready_bit(3) : 0u)));
static_assert(spi_kernel_runs<Kernels>(SpiKernel::pll2_q) && spi_kernel_hz<Kernels>(6, SpiKernel::pll2_q) == 50'000'000);

// The CSI as a rate: its 4 MHz undivided beside the crystal's PLL and the
// HSI, no kernel PLL - PLL1SRC rewritten at each switch, every PLL off by
// then (rule d). The CSI is not on every rate, so the switch turns it off
// leaving it - never the CSI a driver asked for (Rcc::csi_asked()).
using CTop = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000>;
using CCsi = Clock<ClockSource::csi, 4'000'000>;
using CsiPack = DynamicClock<Rates<CTop, Low, CCsi>, Ticker, Console, HostHsi>;
static_assert(CsiPack::rate_source(2) == SysclkSource::csi && !CsiPack::csi_runs && !CsiPack::hse_runs);
static_assert(CsiPack::rate_regime(2).scale == VoltageScale::vos3 && CsiPack::rate_regime(2).wait_states == 0 &&
              CsiPack::rate_wait_states(2) == 1 && CsiPack::fallback_index() == 1);
static_assert(CsiPack::index_of(4'000'000) == 2 && !CsiPack::rate_from_crystal(2));

// PLL1 from the CSI at 100 MHz beside the bare CSI and the HSI: the CSI on
// every rate but the HSI's, PLL1's root the CSI's code where it runs.
using PCsi = Clock<ClockSource::pll_csi, 100'000'000>;
using PllCsiPack = DynamicClock<Rates<PCsi, Low, CCsi>, Ticker, Console, HostHsi>;
static_assert(PllCsiPack::rate_source(0) == SysclkSource::pll1 && PllCsiPack::rate_regime(0).wait_states == 4 &&
              PllCsiPack::rate_wait_states(0) == 4 && !PllCsiPack::csi_runs && PllCsiPack::pll1_idle_src == 0);
static_assert(clock_fastest_hz<PllCsiPack>() == 100'000'000 && PllCsiPack::fallback_index() == 1);

// The HSI's floor on a static clock too: a rate of 20 MHz or less whose
// source is not the HSI keeps the 1 wait state the HSI's 32 MHz needs.
static_assert(Bare::regime.wait_states == 0 && Bare::wait_states == 1 && CCsi::wait_states == 1);
static_assert(Low::wait_states == 1 && Clock<ClockSource::hsi, 16'000'000>::wait_states == 0);
static_assert(Top::wait_states == Top::regime.wait_states && Ladder::rate_wait_states(3) == 1);

template <typename D, typename Ru, bool crystal = true>
void dynamic_verbs(D clock) {
    (void)D::init();
    (void)D::init(32'000'000);
    (void)D::template init<D::rate_hz(D::rate_count - 1u)>(IcacheMode::off);
    (void)D::state();
    D::run_begins();
    (void)D::hz();
    (void)D::pclk2_hz();
    (void)D::rate_index();
    (void)D::regime();
    (void)D::switching();
    (void)D::restore();
    (void)D::kernel_plls_running();
    (void)D::kernel_lost();
    if constexpr (crystal) {   // the failure verbs are refused where no rate runs the HSE
        (void)D::failure_isr();
        (void)D::follow_failure();
    }
    (void)clock_hz(clock);
    (void)delay_us(clock, 10);
    (void)Ru{};
}

// The users' clock verbs, compiled as the clock's folds call them.
template <typename U>
void user_verbs() {
    (void)U::serves(100'000'000);
    (void)U::prepare(100'000'000);
    U::commit(100'000'000);
}

void dynamic_clock() {
    dynamic_verbs<Ladder, Top>(ladder);
    dynamic_verbs<Kernels, KTop>(Kernels{});
    dynamic_verbs<Slow, SMid>(Slow{});
    dynamic_verbs<CsiPack, CTop>(CsiPack{});
    dynamic_verbs<PllCsiPack, PCsi, false>(PllCsiPack{});
    (void)Console::init(CsiPack{}, 115200);
    (void)HostHsi::init(PllCsiPack{}, 4'000'000);
    (void)Ticker::init(ladder);
    (void)Console::init(ladder, 115200);
    (void)HostHsi::init(ladder, 4'000'000);
    (void)HostBus::init(Slow{}, typename HostBus::Config{.max_sck_hz = 8'000'000});
    (void)Wire::init(ladder, I2cClock::pclk);
    (void)Target::init(ladder, {.own = 0x2C}, I2cSpeed::fast_400k, I2cClock::pclk);
    (void)HostPll::init(Kernels{}, 10'000'000);
    user_verbs<HostHsi>();
    user_verbs<HostBus>();
    user_verbs<Wire>();
    user_verbs<Target>();
    (void)HostBus::fail_over(32'000'000);
    (void)Target::fail_over(32'000'000);
    (void)Wire::fail_over(32'000'000);
    using Plain = Stm32h5SleepSite<Ladder>;
    (void)Plain::resume_clock();
}
#endif
