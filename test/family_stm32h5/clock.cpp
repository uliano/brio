// Clock family smoke TU: the RCC resource, the regulator's scale, the
// flash latency, the instruction cache and the Clock task on every header
// of the pack. The reset state (hsi at 32 MHz) compiles everywhere; every
// other rate only where RM0481 is the part's manual (`rm0481_class`), the
// refusal on the other classes being neg/clock_ladder_unknown.cpp's.
#include "stm32h5/clock.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/icache.hpp"
#include "stm32h5/pwr.hpp"

using namespace brio;

// The PLL1 search, folded: 250 MHz from an 8 MHz crystal is M = 2, N = 125,
// P = 2 on the wide VCO with a 4 MHz reference (RGE 10).
constexpr Pll1Config p250 = pll1_config_for(8'000'000u, 250'000'000u);
static_assert(p250.m == 2 && p250.n == 125 && p250.p == 2 && p250.rge == 2 && !p250.medium);
// From the HSI at 32 MHz: no integer N at 16 or 8 MHz, so M = 8 (4 MHz,
// RGE 10), N = 125, P = 2.
constexpr Pll1Config h250 = pll1_config_for(32'000'000u, 250'000'000u);
static_assert(h250.m == 8 && h250.n == 125 && h250.p == 2 && h250.rge == 2);
// From the CSI: M = 1 (4 MHz), N = 125, P = 2.
static_assert(pll1_config_for(4'000'000u, 250'000'000u).n == 125);
// No integer ratio: 249.999 MHz from 8 MHz.
static_assert(pll1_config_for(8'000'000u, 249'999'000u).m == 0);

// The two-scale policy over table 48 (RM0481 classes only).
constexpr bool ladder_read = sysclk_ladder().known;
static_assert(!ladder_read || regime_for(250'000'000u).scale == VoltageScale::vos0);
static_assert(!ladder_read || regime_for(250'000'000u).wait_states == 5);
static_assert(!ladder_read || regime_for(150'000'000u).scale == VoltageScale::vos0);   // never VOS1/VOS2
static_assert(!ladder_read || regime_for(150'000'000u).wait_states == 3);
static_assert(!ladder_read || regime_for(100'000'000u).scale == VoltageScale::vos3);
static_assert(!ladder_read || regime_for(100'000'000u).wait_states == 4);
static_assert(!ladder_read || regime_for(32'000'000u).wait_states == 1);
static_assert(!ladder_read || regime_for(8'000'000u).wait_states == 0);
static_assert(!ladder_read || !regime_for(251'000'000u).known);

static_assert(FlashLatency::wrhighfreq_for(0) == 0 && FlashLatency::wrhighfreq_for(1) == 0);
static_assert(FlashLatency::wrhighfreq_for(3) == 1 && FlashLatency::wrhighfreq_for(5) == 2);

using Reset = Clock<ClockSource::hsi, 32'000'000>;
static_assert(Reset::hz == 32'000'000 && Reset::pclk3_hz == 32'000'000);
static_assert(apb_hz(Reset{}, ApbBus::apb2) == 32'000'000);

// The rates are named through a template parameter, so that on a class
// whose manual was not read they are never instantiated (a discarded
// branch is checked only where it does not depend on the template).
template <bool read, ClockSource pll = ClockSource::pll_hse, ClockSource hsi = ClockSource::hsi>
void rates() {
    if constexpr (read) {
        using Bench = Clock<pll, 250'000'000, 8'000'000>;
        using Hsi64 = Clock<hsi, 64'000'000>;
        using Hsi8 = Clock<hsi, 8'000'000>;
        using Csi = Clock<ClockSource::csi, (hsi == ClockSource::hsi ? 4'000'000u : 0u)>;
        using PllHsi = Clock<ClockSource::pll_hsi, (hsi == ClockSource::hsi ? 200'000'000u : 0u)>;
        using PllCsi = Clock<ClockSource::pll_csi, (hsi == ClockSource::hsi ? 100'000'000u : 0u)>;
        using Bypass = Clock<ClockSource::hse, (hsi == ClockSource::hsi ? 24'000'000u : 0u), 24'000'000,
                             HseMode::bypass_digital>;
        static_assert(Bench::regime.wait_states == 5 && Bench::sysclk_source == SysclkSource::pll1);
        static_assert(Hsi64::hsidiv == 0 && Hsi8::hsidiv == 3 && Bench::hsidiv == 1);
        (void)Bench::init();
        (void)Hsi64::init(IcacheMode::off);
        (void)Hsi8::init();
        (void)Csi::init();
        (void)PllHsi::init();
        (void)PllCsi::init();
        (void)Bypass::init();
    }
}

void clock_verbs() {
    (void)Reset::init();
    rates<ladder_read>();
    Rcc::hsi_enable(true);
    (void)Rcc::hsi_hz();
    (void)Rcc::hsi_divider(1);
    (void)Rcc::hse_enable(HseMode::crystal);
    (void)Rcc::pll1_config();
    (void)Rcc::pll1_source();
    (void)Rcc::sysclk_status();
    (void)Rcc::prescalers_are_undivided();
    Rcc::apb2_clock(1u << 14, true);
    Rcc::apb2_reset(1u << 14);
    (void)Rcc::kernel_clock(1, 0, 3, 0);
    (void)Rcc::kernel_clock(1, 0, 3);
    (void)Rcc::lse_enable(LseDrive::medium_high);
    (void)Rcc::lse_ready();
    Rcc::systick_clock(SysTickClock::hclk_div8);
    (void)LseRuler::cycles_over(8192);
    (void)Pwr::scale();
    (void)Pwr::active_scale();
    (void)Pwr::set_scale(VoltageScale::vos0);
    (void)FlashLatency::wait_states();
    (void)FlashLatency::prefetch(false);
    (void)Icache::enable();
    (void)Icache::disable();
    (void)Icache::two_way(true);
    Icache::monitors_start();
    (void)Icache::hits();
    (void)Icache::misses();
    Icache::monitors_stop();
}
