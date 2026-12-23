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

// The memories' clocks in Sleep: every header, whatever SRAMs it declares.
void sleep_gates() {
    Rcc::sleep_gate(SleepGate::flash);
    Rcc::sleep_gate(SleepGate::memories);
    Rcc::sleep_gate(SleepGate::none);
    (void)(Rcc::sleep_gate() == SleepGate::none);
}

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

// The kernel PLLs' search: every output of one PLL from one VCO. 250 MHz
// with PLL1's Q at 25 and R at 100 from 8 MHz: the same VCO of 500 MHz,
// Q / 20, R / 5.
constexpr PllConfig k1 = pll_config_for(8'000'000u, 250'000'000u, 25'000'000u, 100'000'000u, VoltageScale::vos0, true);
static_assert(k1.m == 2 && k1.n == 125 && k1.p == 2 && k1.q == 20 && k1.r == 5 && !k1.medium);
// 250 and 48 MHz share no VCO in 128..560 MHz: no ratio for PLL1.
static_assert(pll_config_for(8'000'000u, 250'000'000u, 48'000'000u, 0u, VoltageScale::vos0, true).m == 0);
// 240 MHz and 48 MHz do: a VCO of 480 MHz, P / 2, Q / 10.
static_assert(pll_config_for(8'000'000u, 240'000'000u, 48'000'000u, 0u, VoltageScale::vos0, true).q == 10);
// PLL2 and PLL3 divide P by any factor: 48 MHz from 8 MHz is the lowest VCO
// that serves it, 144 MHz (M 1, N 18, Q / 3).
constexpr PllConfig k3 = pll_config_for(8'000'000u, 0u, 48'000'000u, 0u, VoltageScale::vos0, false);
static_assert(k3.m == 1 && k3.n == 18 && k3.q == 3 && k3.p == 0 && k3.r == 0 && k3.rge == 3);
// The P-only search is the one SYSCLK always had.
static_assert(pll1_config_for(8'000'000u, 250'000'000u).n == 125 && pll1_config_for(32'000'000u, 250'000'000u).m == 8);
// 48 MHz, the one rate a driver here demands exactly (the USB's), from every
// crystal of a whole number of megahertz the HSE takes, and from none of the
// common UART crystals (clock.hpp's search comment).
constexpr bool usb_ratio_from(uint32_t hse) {
    return pll_config_for(hse, 0u, 48'000'000u, 0u, VoltageScale::vos0, false).m != 0u;
}
constexpr bool usb_ratio_from_every_megahertz() {
    for (uint32_t mhz = 4; mhz <= 50u; ++mhz) {
        if (!usb_ratio_from(mhz * 1'000'000u)) {
            return false;
        }
    }
    return true;
}
static_assert(usb_ratio_from_every_megahertz());
static_assert(!usb_ratio_from(7'372'800u) && !usb_ratio_from(11'059'200u) && !usb_ratio_from(14'745'600u) &&
              !usb_ratio_from(22'118'400u));
// A PLL the part has not got has no bit and no configuration.
static_assert(!Rcc::pll_exists(0) && Rcc::pll_exists(1) && Rcc::pll_exists(2) && Rcc::pll_exists(3) == pll3_present &&
              !Rcc::pll_exists(4));
static_assert(Rcc::pll_on_bit(0) == 0u && Rcc::pll_ready_bit(4) == 0u && (Rcc::pll_on_bit(3) != 0u) == pll3_present);
// The output windows.
static_assert(pll_out_in_window(250'000'000u, VoltageScale::vos0) && !pll_out_in_window(250'000'001u, VoltageScale::vos0));
static_assert(!pll_out_in_window(100'000'001u, VoltageScale::vos3) && !pll_out_in_window(999'999u, VoltageScale::vos0));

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

// The four scales, asked for: each edge, table 48's wait states there, and
// the same regime as the default's at 100 MHz and below and above 200.
constexpr bool four(uint32_t hz, VoltageScale s, uint8_t ws) {
    const RateRegime r = regime_for(hz, RunScales::four);
    return !ladder_read || (r.known && r.scale == s && r.wait_states == ws);
}
static_assert(four(100'000'000u, VoltageScale::vos3, 4) && four(102'000'000u, VoltageScale::vos2, 3));
static_assert(four(120'000'000u, VoltageScale::vos2, 3) && four(150'000'000u, VoltageScale::vos2, 4));
static_assert(four(152'000'000u, VoltageScale::vos1, 4) && four(170'000'000u, VoltageScale::vos1, 4));
static_assert(four(200'000'000u, VoltageScale::vos1, 5) && four(202'000'000u, VoltageScale::vos0, 4));
static_assert(four(250'000'000u, VoltageScale::vos0, 5) && !regime_for(251'000'000u, RunScales::four).known);
static_assert(!middle_scales_barred(0x1007u) && middle_scales_barred(0x1001u) == (expected_dev_id == 0x484u));

/// `mega` a parameter so that nothing here is looked at where `offered` is
/// false (the names depend on it).
template <bool offered, uint32_t mega = 1'000'000u>
void four_scales() {
    if constexpr (offered) {
        using C200 = FourScaleClock<ClockSource::pll_hse, 200u * mega, 8u * mega>;
        using C150 = FourScaleClock<ClockSource::pll_hse, 150u * mega, 8u * mega>;
        static_assert(C200::regime.scale == VoltageScale::vos1 && C150::regime.scale == VoltageScale::vos2);
        (void)C200::init();
        (void)C150::init();
        (void)C200::restore();
        using Pack = DynamicClock<Rates<C200, C150, Clock<ClockSource::hsi, 32'000'000>>>;
        (void)Pack::init();
        (void)Pack::restore();
    }
}
template void four_scales<middle_scales_read>();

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
        (void)Bench::restore();
        (void)Hsi64::init(IcacheMode::off);
        (void)Hsi8::init();
        (void)Csi::init();
        (void)PllHsi::init();
        (void)PllCsi::init();
        (void)Bypass::init();
        // Kernel PLLs: PLL1's Q and R beside SYSCLK, PLL2 whole; PLL3 where
        // the part has it, on the HSE while SYSCLK runs on the HSI.
        using Kernels = Clock<pll, 250'000'000, 8'000'000, HseMode::crystal,
                              PllOutputs{.pll1_q = 25'000'000, .pll1_r = 100'000'000, .pll2_p = 80'000'000,
                                         .pll2_q = 60'000'000, .pll2_r = 48'000'000}>;
        static_assert(Kernels::requests_plls && Kernels::pll2_config.n == 30 && Kernels::pll1_config.q == 20);
        static_assert(pll_output_hz<Kernels>(PllOutput::pll2_r) == 48'000'000 &&
                      pll_output_hz<Kernels>(PllOutput::pll3_q) == 0 &&
                      pll_output_hz<Kernels>(PllOutput::pll1_p) == 250'000'000);
        static_assert(Kernels::kernel_pll_ready_bits == Rcc::pll_ready_bit(2));
        (void)Kernels::init();
        // PLL2 alone on the CSI under an HSI system clock: the CSI kept on.
        using CsiPll2 = Clock<hsi, 64'000'000, 0, HseMode::crystal,
                              PllOutputs{.pll2_q = 40'000'000, .pll2_root = PllRoot::csi}>;
        static_assert(CsiPll2::csi_runs && !CsiPll2::uses_csi && !CsiPll2::hse_runs);
        (void)CsiPll2::init();
        // PLL1's Q alone, PLL1 not the system clock.
        using Q1 = Clock<hsi, 32'000'000, 0, HseMode::crystal, PllOutputs{.pll1_q = 48'000'000}>;
        static_assert(Q1::pll1_runs && !Q1::uses_pll && Q1::pll1_config.p == 0 && Q1::pll1_config.q != 0);
        (void)Q1::init();
        if constexpr (pll3_present) {
            using Usb48 = Clock<hsi, (pll3_present ? 64'000'000u : 0u), 8'000'000, HseMode::crystal,
                                PllOutputs{.pll3_q = 48'000'000, .pll3_root = PllRoot::hse}>;
            static_assert(Usb48::hse_runs && !Usb48::uses_hse && Usb48::pll3_root == PllRoot::hse);
            static_assert(pll_output_root<Usb48>(PllOutput::pll3_q) == PllRoot::hse);
            (void)Usb48::init();
        }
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
    (void)Rcc::pll_config(2);
    (void)Rcc::pll_source(2);
    (void)Rcc::pll_ready(2);
    // Refused on every part, at run time: a PLL number outside the part's.
    volatile uint8_t none = 4;
    (void)Rcc::pll_configure(none, PllConfig{1, 30, 0, 5, 0, 3, false}, 3);
    Rcc::pll_unconfigure(none);
    Rcc::pll_enable(none, true);
    (void)Rcc::pll_wait(none, true);
    (void)Rcc::kernel_plls_off();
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
