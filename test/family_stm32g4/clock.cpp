// Clock family smoke TU: the RCC resource, the core voltage range, the
// flash latency and fetch aids, the device's signature and the Clock task
// on every header of the pack. The reset state (the HSI16 in range 1)
// compiles everywhere; the HSI16 in every range where RM0440 is the
// part's manual (`rm0440_part`, refused elsewhere by
// neg/clock_ladder_unknown.cpp); an HSE root and the PLL only where the
// data sheet read, DS12288, is the part's (`ds12288_part`, refused
// elsewhere by neg/clock_datasheet_unread.cpp).
#include "stm32g4/clock.hpp"
#include "stm32g4/flash.hpp"
#include "stm32g4/pwr.hpp"

using namespace brio;

// RM0440 table 9, both edges of every band.
static_assert(flash_wait_states_for(34'000'000u, PowerRegime::range1_boost) == 0);
static_assert(flash_wait_states_for(34'000'001u, PowerRegime::range1_boost) == 1);
static_assert(flash_wait_states_for(170'000'000u, PowerRegime::range1_boost) == 4);
static_assert(flash_wait_states_for(170'000'001u, PowerRegime::range1_boost) == 0xFF);
static_assert(flash_wait_states_for(30'000'000u, PowerRegime::range1) == 0);
static_assert(flash_wait_states_for(150'000'000u, PowerRegime::range1) == 4);
static_assert(flash_wait_states_for(150'000'001u, PowerRegime::range1) == 0xFF);
static_assert(flash_wait_states_for(12'000'000u, PowerRegime::range2) == 0);
static_assert(flash_wait_states_for(24'000'000u, PowerRegime::range2) == 1);
static_assert(flash_wait_states_for(26'000'000u, PowerRegime::range2) == 2);
static_assert(flash_wait_states_for(26'000'001u, PowerRegime::range2) == 0xFF);

// The ceilings and the regime a rate picks by default.
static_assert(sysclk_ceiling(PowerRegime::range1_boost) == 170'000'000u);
static_assert(sysclk_ceiling(PowerRegime::range1) == 150'000'000u);
static_assert(sysclk_ceiling(PowerRegime::range2) == 26'000'000u);
static_assert(regime_for(150'000'000u) == PowerRegime::range1 && regime_for(150'000'001u) == PowerRegime::range1_boost);

// The PLL search, folded: 170 MHz from an 8 MHz crystal is M 2 (4 MHz),
// N 85, R 2 (a 340 MHz VCO); from the HSI16, M 4, N 85, R 2.
constexpr PllConfig p170 = pll_config_for(8'000'000u, 170'000'000u, PowerRegime::range1_boost);
static_assert(p170.m == 2 && p170.n == 85 && p170.r == 2);
static_assert(pll_config_for(16'000'000u, 170'000'000u, PowerRegime::range1_boost).m == 4);
// Range 2's VCO (96..128 MHz): 26 MHz is 104 / 4.
constexpr PllConfig p26 = pll_config_for(8'000'000u, 26'000'000u, PowerRegime::range2);
static_assert(p26.m == 1 && p26.n == 13 && p26.r == 4);
// No exact ratio: 169.999 MHz from 8 MHz.
static_assert(pll_config_for(8'000'000u, 169'999'000u, PowerRegime::range1_boost).m == 0);
// A 48 MHz crystal is above the PLL's 16 MHz input at M 1 and 2: the
// search starts at M 3 (DS12288 table 46).
static_assert(pll_config_for(48'000'000u, 168'000'000u, PowerRegime::range1_boost).m == 3);
// M 9..16 exist (RM0440 7.4.4's register; 7.2.4's prose says 1..8): 170
// MHz from a 48 MHz crystal is a 340 MHz VCO, N = 340 x M / 48, whole
// first at M 12 (a 4 MHz input, N 85).
static_assert(pll_config_for(48'000'000u, 170'000'000u, PowerRegime::range1_boost).m == 12);

// The AHB /2 around the switch, each rule apart (RM0440 7.2.7 above 80
// MHz; 6.1.5 into boost from range 1 normal or range 2, at any rate) -
// the decision the rate's sequence takes (init()'s, and a DynamicClock's
// switch), proven here because no letter can see the transient.
static_assert(ahb_transition(170'000'000u, PowerRegime::range1_boost, PowerRegime::range1_boost));   // 7.2.7
static_assert(ahb_transition(96'000'000u, PowerRegime::range1, PowerRegime::range1));                // 7.2.7
static_assert(ahb_transition(96'000'000u, PowerRegime::range1, PowerRegime::range1_boost));          // 7.2.7
static_assert(!ahb_transition(80'000'000u, PowerRegime::range1, PowerRegime::range1));               // neither
static_assert(!ahb_transition(72'000'000u, PowerRegime::range1, PowerRegime::range1_boost));         // out of boost
static_assert(ahb_transition(64'000'000u, PowerRegime::range1_boost, PowerRegime::range1));          // 6.1.5
static_assert(ahb_transition(16'000'000u, PowerRegime::range1_boost, PowerRegime::range2));          // 6.1.5
static_assert(!ahb_transition(64'000'000u, PowerRegime::range1_boost, PowerRegime::range1_boost));   // no step
static_assert(!ahb_transition(26'000'000u, PowerRegime::range2, PowerRegime::range1_boost));         // neither

// The reset state, on every header.
using Reset = Clock<ClockSource::hsi, 16'000'000>;
static_assert(Reset::is_static && Reset::wait_states == 0 && Reset::regime == PowerRegime::range1);

// The HSI16 in every range RM0440 gives it, where the manual is the
// part's.
template <bool known>
bool hsi_rungs() {
    if constexpr (known) {
        using Boost = Clock<ClockSource::hsi, 16'000'000u + (known ? 0u : 1u), PowerRegime::range1_boost>;
        using Low = Clock<ClockSource::hsi, 16'000'000u + (known ? 0u : 1u), PowerRegime::range2>;
        return Boost::init() && Low::init();
    } else {
        return false;
    }
}

// Every rung the bench suite measures, where DS12288 is the data sheet;
// the branch a header discards is never instantiated.
template <bool known>
bool rungs() {
    if constexpr (known) {
        // The crystal's rate depends on the template's argument, so the
        // branch a header discards is never instantiated.
        constexpr uint32_t xtal = known ? 8'000'000u : 1u;
        using C170 = Clock<ClockSource::pll_hse, 170'000'000, PowerRegime::range1_boost, xtal>;
        using C26 = Clock<ClockSource::pll_hse, 26'000'000, PowerRegime::range2, xtal>;
        using Hse = Clock<ClockSource::hse, xtal, PowerRegime::range2, xtal, HseMode::bypass>;
        using PllHsi = Clock<ClockSource::pll_hsi, 160'000'000u + (known ? 0u : 1u)>;
        using Boost64 = Clock<ClockSource::pll_hse, 64'000'000, PowerRegime::range1_boost, xtal>;
        static_assert(C170::wait_states == 4 && C170::pll.n == 85 && C26::wait_states == 2);
        static_assert(PllHsi::regime == PowerRegime::range1_boost);
        static_assert(Boost64::wait_states == 1 && Boost64::regime == PowerRegime::range1_boost);
        // The HSI16's floor: the bare crystal in range 2 is table 9's 0 WS,
        // and keeps the 1 the HSI16's 16 MHz needs there; in range 1 the
        // HSI16 needs none.
        static_assert(Hse::table_wait_states == 0 && Hse::wait_states == 1);
        static_assert(Clock<ClockSource::hse, xtal, PowerRegime::range1, xtal>::wait_states == 0);
        static_assert(Hse::hse_pins == HseMode::bypass && Hse::hse_clock_hz == xtal && PllHsi::hse_clock_hz == 0);
        return C170::init() && C26::init() && Hse::init() && PllHsi::init() && Boost64::init() &&
               apb_hz(C170{}, true) != 0u;
    } else {
        return false;
    }
}
bool all_rungs() { return rungs<ds12288_part>() && hsi_rungs<rm0440_part>() && Reset::init(); }

void resource_verbs() {
    Pwr::clock_on();
    (void)Pwr::range(PowerRegime::range1);
    Pwr::boost(true);
    (void)Pwr::regime();
    Pwr::backup_access(true);
    (void)FlashWaitStates::set(4);
    (void)FlashWaitStates::get();
    FlashAccel::fetch({.prefetch = true, .icache = true, .dcache = false});
    (void)FlashAccel::fetch();
    Rcc::lse_enable(LseDrive::medium_high);
    (void)Rcc::lse_ready();
    (void)LseRuler::cycles_over<8192>();
    (void)DeviceUid::read();
    (void)DeviceIdcode::read();
    (void)flash_size_kbytes();
    (void)package_register();
    (void)option_register();
}
