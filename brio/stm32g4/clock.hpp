/*
 * clock.hpp
 *
 * The STM32G4's main clock: the rate the core and every bus run at, named
 * once by the program as a type and brought up by one call at the top of
 * main(). The smallest use, the bench board's 170 MHz from its 8 MHz
 * crystal:
 *
 *     using SysClock = brio::Clock<brio::ClockSource::pll_hse, 170'000'000,
 *                                  brio::PowerRegime::range1_boost, 8'000'000>;
 *     constexpr SysClock clock;              // the tag every driver's init(clock) takes
 *     int main() {
 *         if (!SysClock::init()) { for (;;) {} }   // a root that did not start
 *         ...
 *     }
 *
 * init() is main()'s, once, before any driver is set up: it masks
 * nothing, and every wait in it is bounded (Rcc::ready_spins polls), so
 * a crystal that does not start is a false answer, not a hang. apply()
 * is the rate alone, from whatever rate the tree runs at; init() is
 * apply() and then the flash's fetch aids on (stm32g4/flash.hpp). Every
 * rate figure of the type - hz, the bus rates, the PLL's ratio, the wait
 * states - is a compile-time constant, so every divisor a driver builds
 * from it folds, and every refusal below is a compile error.
 *
 * What this file decides, each from RM0440 (Rev 9) and DS12288 (Rev 6):
 *  - THE ROOTS (7.2): the HSI16 (16 MHz, the reset root), the HSE (a
 *    crystal of 4 to 48 MHz, DS12288 table 41, or an external clock up
 *    to 48 MHz, table 39 - 26 MHz in range 2 for both), and the main PLL
 *    fed by either. The HSI48 and the CRS are the USB's and not here.
 *  - THE PLL (7.2.4, 7.4.4; DS12288 table 46): the root divided by M (1
 *    to 16, the register's range - 7.2.4's prose says 1 to 8, the
 *    register description and the device header's 4-bit field say 16) to
 *    2.66..16 MHz, times N (8 to 127) to a VCO of 96..344 MHz in range 1
 *    and 96..128 in range 2, divided by R (2, 4, 6 or 8) to SYSCLK. The
 *    type searches the ratio at compile time: the largest input first
 *    (the smallest M), then the smallest R; no exact ratio is a compile
 *    error. P and Q stay off (their users are not on this stratum).
 *  - THE CEILINGS (6.1.5, 7.2.8 table 50, DS12288 table 46): 170 MHz in
 *    range 1 boost, 150 in range 1 normal, 26 in range 2; the buses run at
 *    HCLK at every rate (DS12288 5.3.1: fPCLK up to fHCLK), so APB1 and
 *    APB2 are never divided.
 *  - THE WAIT STATES (3.3.3 table 9), stm32g4/flash.hpp.
 *  - THE SEQUENCE. apply() first goes back to the HSI16 undivided - the
 *    reset root, where every range serves - then up: the range (6.1.5),
 *    the root and the PLL, the latency raised before the switch and
 *    lowered after (3.3.3), the switch. Two rules put the AHB prescaler
 *    at /2 around the switch and hold HCLK there for at least 1 us before
 *    it is undivided again, each on its own condition (ahb_transition()):
 *     - 7.2.7: a switch from the HSE or the HSI16 to the PLL, or back,
 *       with HCLK above 80 MHz - whatever the range;
 *     - 6.1.5: the step from range 1 normal (or from range 2, which goes
 *       through range 1 normal) into range 1 boost - whatever the rate:
 *       its sequence divides by 2, clears R1MODE, raises the latency,
 *       switches, waits 1 us and undivides. The step out of boost
 *       (6.1.5: set R1MODE, the latency, the switch) needs no /2, and
 *       apply() makes it at 16 MHz, after the switch to the HSI16 that
 *       7.2.7 already governs.
 *    The 1 us is a count of loop turns at the target's half rate, each
 *    turn at least one cycle, so it lasts at least that long at any fetch
 *    setting.
 *  - THE PARTS. RM0440 Rev 9 covers the categories 2, 3 and 4
 *    (stm32g4/device_tables.hpp's rm0440_part); on a header outside it
 *    (G411, G414, GBK1CB) only the reset state, the HSI16 in range 1,
 *    compiles. The HSE's and the PLL's limits are DS12288's, the
 *    STM32G474's data sheet: on every other header (`ds12288_part`
 *    false) the HSI16 alone runs, in any range RM0440 gives it.
 *
 * apply() changes the hardware alone: no driver follows a rate it sets,
 * and the dynamic clock (docs/design/clock.md) is what replaces it.
 *
 * Not here (docs/stm32g4/clock.md, "Not covered yet"): a clock that
 * moves at run time under a power manager (a DynamicClock), the clock
 * security system, the MCO output, the HSI16's trim, the LSI, the LSE in
 * bypass, a divided AHB or APB.
 */
#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "cortexm/dwt.hpp"
#include "kernel/platform.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/flash.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/pwr.hpp"

namespace brio {

// ---- the facts -------------------------------------------------------------------------

inline constexpr uint32_t hsi_hz = 16'000'000u;
inline constexpr uint32_t lse_hz = 32'768u;
inline constexpr uint32_t hse_crystal_min_hz = 4'000'000u;     // DS12288 table 41
inline constexpr uint32_t hse_max_hz = 48'000'000u;            // tables 39 and 41, range 1
inline constexpr uint32_t hse_range2_max_hz = 26'000'000u;     // table 39 and RM0440 table 50
inline constexpr uint32_t pll_in_min_hz = 2'660'000u;          // DS12288 table 46
inline constexpr uint32_t pll_in_max_hz = 16'000'000u;
inline constexpr uint32_t vco_min_hz = 96'000'000u;
inline constexpr uint32_t vco_max_range1_hz = 344'000'000u;
inline constexpr uint32_t vco_max_range2_hz = 128'000'000u;
inline constexpr uint32_t pll_r_min_hz = 8'000'000u;
/// Above this HCLK a switch to or from the PLL goes through AHB /2 for
/// at least 1 us (RM0440 7.2.7).
inline constexpr uint32_t ahb_step_hz = 80'000'000u;

/// Whether apply() divides the AHB by 2 around the switch to `sys_hz`
/// in range `to`, the core voltage range being `from` when it begins
/// (after its return to the HSI16): 7.2.7's condition (a switch to the
/// PLL with HCLK above 80 MHz) OR 6.1.5's (a step into range 1 boost from
/// range 1 normal or range 2, at any rate). The header says why each.
constexpr bool ahb_transition(uint32_t sys_hz, PowerRegime to, PowerRegime from) {
    const bool rule_7_2_7 = sys_hz > ahb_step_hz;
    const bool rule_6_1_5 = to == PowerRegime::range1_boost && from != PowerRegime::range1_boost;
    return rule_7_2_7 || rule_6_1_5;
}

/// The SYSCLK ceiling of a range (RM0440 6.1.5 and table 50).
constexpr uint32_t sysclk_ceiling(PowerRegime r) {
    return r == PowerRegime::range1_boost ? 170'000'000u
                                          : (r == PowerRegime::range1 ? 150'000'000u : 26'000'000u);
}

/// The range a rate runs in when the program names none: boost above 150
/// MHz, range 1 normal at and below (6.1.5: boost is recommended only
/// above 150 MHz, to save power).
constexpr PowerRegime regime_for(uint32_t hz) {
    return hz > sysclk_ceiling(PowerRegime::range1) ? PowerRegime::range1_boost : PowerRegime::range1;
}

/// The root SYSCLK is taken from.
enum class ClockSource : uint8_t {
    hsi,        ///< the HSI16 undivided: 16 MHz, the reset state
    hse,        ///< the HSE undivided (crystal or external clock)
    pll_hsi,    ///< the main PLL's R output, fed by the HSI16
    pll_hse,    ///< the main PLL's R output, fed by the HSE
};

/// How the HSE pins are used: a crystal between OSC_IN and OSC_OUT, or an
/// external clock into OSC_IN (HSEBYP).
enum class HseMode : uint8_t { crystal, bypass };

/// The main PLL's ratio: SYSCLK = root / m * n / r. m == 0: none found.
struct PllConfig {
    uint8_t m = 0;
    uint8_t n = 0;
    uint8_t r = 0;
};

/// The ratio for `out_hz` from `root_hz` in `regime` (the header's PLL
/// paragraph): the smallest M whose input lies in 2.66..16 MHz, then the
/// smallest R, with an integer N in 8..127 and the VCO in range.
constexpr PllConfig pll_config_for(uint32_t root_hz, uint32_t out_hz, PowerRegime regime) {
    const uint32_t vco_max = regime == PowerRegime::range2 ? vco_max_range2_hz : vco_max_range1_hz;
    if (out_hz < pll_r_min_hz || out_hz > sysclk_ceiling(regime)) {
        return {};
    }
    for (uint32_t m = 1; m <= 16u; ++m) {
        if (root_hz % m != 0u) {
            continue;
        }
        const uint32_t in = root_hz / m;
        if (in < pll_in_min_hz || in > pll_in_max_hz) {
            continue;
        }
        for (uint32_t r = 2; r <= 8u; r += 2u) {
            const uint64_t vco = static_cast<uint64_t>(out_hz) * r;
            if (vco % in != 0u) {
                continue;
            }
            const uint64_t n = vco / in;
            if (n < 8u || n > 127u || vco < vco_min_hz || vco > vco_max) {
                continue;
            }
            return {static_cast<uint8_t>(m), static_cast<uint8_t>(n), static_cast<uint8_t>(r)};
        }
    }
    return {};
}

/// The LSE's drive (RCC_BDCR.LSEDRV, 7.4.27): low to high. The drive may
/// be lowered while the LSE runs, never raised (7.2.5).
enum class LseDrive : uint8_t { low = 0, medium_low = 1, medium_high = 2, high = 3 };

/// SYSCLK's switch codes (RCC_CFGR.SW and SWS, 7.4.3).
enum class SysclkSource : uint8_t { hsi = 1, hse = 2, pll = 3 };

// ---- the RCC ---------------------------------------------------------------------------

/**
 * The RCC's verbs this stratum's drivers use: the roots, the PLL, the
 * switch, the AHB prescaler, the peripheral clock gates and resets, the
 * kernel-clock fields of RCC_CCIPR and the LSE. Register writes and
 * bounded waits, main context; none masks interrupts.
 */
struct Rcc {
    Rcc() = delete;

    /// The bound of every ready wait: a million polls, tens of
    /// milliseconds at 170 MHz and more at 16 MHz - far beyond the PLL's
    /// 40 us lock (DS12288 table 46) and an 8 MHz crystal's start
    /// (table 41's tSU(HSE), 2 ms typical).
    static constexpr uint32_t ready_spins = 1'000'000u;

    static bool wait(volatile uint32_t& reg, uint32_t mask, bool set) {
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if (((reg & mask) != 0u) == set) {
                return true;
            }
        }
        return false;
    }

    static void hsi_enable() { RCC->CR |= RCC_CR_HSION; }
    static bool hsi_ready() { return (RCC->CR & RCC_CR_HSIRDY) != 0u; }

    /// HSE on (crystal or bypass) or off. HSEBYP is written only with HSE
    /// off (7.4.1).
    static void hse_enable(bool on, bool bypass) {
        if (!on) {
            RCC->CR &= ~RCC_CR_HSEON;
            return;
        }
        if ((RCC->CR & RCC_CR_HSEON) == 0u) {
            if (bypass) {
                RCC->CR |= RCC_CR_HSEBYP;
            } else {
                RCC->CR &= ~RCC_CR_HSEBYP;
            }
        }
        RCC->CR |= RCC_CR_HSEON;
    }
    static bool hse_wait_ready() { return wait(RCC->CR, RCC_CR_HSERDY, true); }
    static bool hse_ready() { return (RCC->CR & RCC_CR_HSERDY) != 0u; }

    /// The main PLL's ratio and root, written with the PLL off (7.2.4),
    /// R enabled, P and Q off.
    static void pll_configure(const PllConfig& c, bool from_hse) {
        const uint32_t r_code = static_cast<uint32_t>(c.r / 2u - 1u);
        RCC->PLLCFGR = ((from_hse ? 3u : 2u) << RCC_PLLCFGR_PLLSRC_Pos) |
                       (static_cast<uint32_t>(c.m - 1u) << RCC_PLLCFGR_PLLM_Pos) |
                       (static_cast<uint32_t>(c.n) << RCC_PLLCFGR_PLLN_Pos) |
                       (r_code << RCC_PLLCFGR_PLLR_Pos) | RCC_PLLCFGR_PLLREN;
    }
    static void pll_enable(bool on) {
        if (on) {
            RCC->CR |= RCC_CR_PLLON;
        } else {
            RCC->CR &= ~RCC_CR_PLLON;
        }
    }
    static bool pll_wait(bool locked) { return wait(RCC->CR, RCC_CR_PLLRDY, locked); }
    static bool pll_ready() { return (RCC->CR & RCC_CR_PLLRDY) != 0u; }

    static void sysclk_select(SysclkSource s) {
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | static_cast<uint32_t>(s);
    }
    static SysclkSource sysclk_status() {
        return static_cast<SysclkSource>((RCC->CFGR & RCC_CFGR_SWS) >> RCC_CFGR_SWS_Pos);
    }
    static bool sysclk_wait(SysclkSource s) {
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if (sysclk_status() == s) {
                return true;
            }
        }
        return false;
    }

    /// HCLK = SYSCLK / 2 (true) or / 1 (false), read back (3.3.3 step 4).
    static bool ahb_half(bool half) {
        const uint32_t code = half ? RCC_CFGR_HPRE_DIV2 : 0u;
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE) | code;
        return wait(RCC->CFGR, RCC_CFGR_HPRE, half) && (RCC->CFGR & RCC_CFGR_HPRE) == code;
    }

    // The peripheral clock gates (7.4.15 to 7.4.19), each written and read
    // back so that the next access to the peripheral sees its clock.
    static void ahb2_clock(uint32_t mask, bool on) { gate(RCC->AHB2ENR, mask, on); }
    static void apb1r1_clock(uint32_t mask, bool on) { gate(RCC->APB1ENR1, mask, on); }
    static void apb1r2_clock(uint32_t mask, bool on) { gate(RCC->APB1ENR2, mask, on); }
    static void apb2_clock(uint32_t mask, bool on) { gate(RCC->APB2ENR, mask, on); }
    // The resets (7.4.9 to 7.4.13): a pulse.
    static void apb1r1_reset(uint32_t mask) { pulse(RCC->APB1RSTR1, mask); }
    static void apb1r2_reset(uint32_t mask) { pulse(RCC->APB1RSTR2, mask); }
    static void apb2_reset(uint32_t mask) { pulse(RCC->APB2RSTR, mask); }

    /// A two-bit kernel-clock field of RCC_CCIPR (7.4.26) at `pos`: written
    /// to `code`, and read.
    static void kernel_clock(uint8_t pos, uint32_t code) {
        RCC->CCIPR = (RCC->CCIPR & ~(3u << pos)) | ((code & 3u) << pos);
    }
    static uint32_t kernel_clock(uint8_t pos) { return (RCC->CCIPR >> pos) & 3u; }

    /// The LSE crystal on at `drive` (7.2.5, 7.4.27): backup-domain write
    /// access opened (Pwr::backup_access), the drive written while LSEON is
    /// clear, then LSEON. Does not wait: LSERDY comes up after the
    /// crystal's start-up, up to 2 s (DS12288 table 42's tSU(LSE)) - the
    /// caller polls lse_ready(). The LSE keeps running across every reset
    /// but a backup-domain one.
    static void lse_enable(LseDrive drive) {
        Pwr::backup_access(true);
        if ((RCC->BDCR & RCC_BDCR_LSEON) == 0u) {
            RCC->BDCR = (RCC->BDCR & ~(RCC_BDCR_LSEDRV | RCC_BDCR_LSEBYP)) |
                        (static_cast<uint32_t>(drive) << RCC_BDCR_LSEDRV_Pos);
        }
        RCC->BDCR |= RCC_BDCR_LSEON;
    }
    static bool lse_ready() { return (RCC->BDCR & RCC_BDCR_LSERDY) != 0u; }

private:
    static void gate(volatile uint32_t& reg, uint32_t mask, bool on) {
        if (on) {
            reg |= mask;
        } else {
            reg &= ~mask;
        }
        const uint32_t readback = reg;
        (void)readback;
    }
    static void pulse(volatile uint32_t& reg, uint32_t mask) {
        reg |= mask;
        reg &= ~mask;
    }
};

// ---- the clock TASK -------------------------------------------------------------------

/**
 * Clock<source, hz, regime, hse_hz, hse_mode>: the static main clock.
 * `hz` is SYSCLK = HCLK = PCLK1 = PCLK2; `regime` the core voltage range,
 * by default the lowest that serves `hz` (regime_for); `hse_hz` the HSE's
 * rate where the source uses it. The header says what each refusal
 * guards.
 */
template <ClockSource src, uint32_t sys_hz, PowerRegime regime_ = regime_for(sys_hz), uint32_t hse_hz = 0,
          HseMode hse_mode = HseMode::crystal>
struct Clock {
    static constexpr ClockSource source = src;
    static constexpr uint32_t hz = sys_hz;
    static constexpr bool is_static = true;
    static constexpr PowerRegime regime = regime_;

    static constexpr bool uses_hse = src == ClockSource::hse || src == ClockSource::pll_hse;
    static constexpr bool uses_pll = src == ClockSource::pll_hsi || src == ClockSource::pll_hse;
    static constexpr uint32_t root_hz = uses_hse ? hse_hz : hsi_hz;

    static_assert(rm0440_part || (src == ClockSource::hsi && regime == PowerRegime::range1),
                  "brio Clock: RM0440 Rev 9 is not this part's manual (stm32g4/device_tables.hpp's "
                  "rm0440_part) - only the reset state, the HSI16 in range 1, runs here");
    static_assert(ds12288_part || src == ClockSource::hsi,
                  "brio Clock: the HSE's and the PLL's limits are DS12288's, the STM32G474's data sheet, "
                  "and this part's data sheet was not read (stm32g4/device_tables.hpp's ds12288_part) - "
                  "the HSI16 alone runs here");
    static_assert(sys_hz <= sysclk_ceiling(regime),
                  "brio Clock: above the range's ceiling (RM0440 6.1.5: 170 MHz in range 1 boost, "
                  "150 in range 1 normal, 26 in range 2)");
    static_assert(!uses_hse || hse_hz != 0u, "brio Clock: an HSE root needs its rate as the fourth argument");
    static_assert(!uses_hse || hse_mode == HseMode::bypass || (hse_hz >= hse_crystal_min_hz && hse_hz <= hse_max_hz),
                  "brio Clock: an HSE crystal is 4..48 MHz (DS12288 table 41)");
    static_assert(!uses_hse || hse_hz <= hse_max_hz, "brio Clock: an external HSE clock is at most 48 MHz "
                                                     "(DS12288 table 39)");
    static_assert(!uses_hse || regime != PowerRegime::range2 || hse_hz <= hse_range2_max_hz,
                  "brio Clock: the HSE is at most 26 MHz in range 2 (DS12288 table 39, RM0440 table 50)");
    static_assert(src != ClockSource::hsi || sys_hz == hsi_hz,
                  "brio Clock: the hsi root runs 16 MHz undivided - the AHB prescaler is not a rate "
                  "this task builds");
    static_assert(src != ClockSource::hse || sys_hz == hse_hz, "brio Clock: the hse root runs the HSE rate undivided");

    static constexpr PllConfig pll = uses_pll ? pll_config_for(root_hz, sys_hz, regime) : PllConfig{};
    static_assert(!uses_pll || pll.m != 0u,
                  "brio Clock: no exact PLL ratio for this rate (RM0440 7.4.4, DS12288 table 46: input / M "
                  "in 2.66..16 MHz with M in 1..16, N in 8..127, VCO 96..344 MHz in range 1 and 96..128 "
                  "in range 2, R in {2, 4, 6, 8}, the R output at least 8 MHz)");

    static constexpr uint8_t wait_states = flash_wait_states_for(sys_hz, regime);
    static_assert(wait_states != 0xFFu, "brio Clock: no wait-state band for this rate (RM0440 table 9)");

    /// The two APB rates, the ones a peripheral's divisor divides: HCLK
    /// (never divided, the header says why).
    static constexpr uint32_t pclk1_hz = sys_hz;
    static constexpr uint32_t pclk2_hz = sys_hz;

    static constexpr SysclkSource sysclk_source =
        src == ClockSource::hsi ? SysclkSource::hsi
                                : (src == ClockSource::hse ? SysclkSource::hse : SysclkSource::pll);

    /// The rate, from the reset state or from any rate a Clock task left,
    /// then the fetch aids on (stm32g4/flash.hpp). False, and the tree
    /// left where it stopped, when a root does not come up or a readback
    /// does not agree.
    static bool init() {
        if (!apply()) {
            return false;
        }
        FlashAccel::fetch(FlashFetch{});
        return true;
    }

    /// The rate alone, the fetch aids untouched (the header's sequence).
    static bool apply() {
        if (!to_hsi()) {
            return false;
        }
        // 1. the range (6.1.5), at 16 MHz, where every range serves.
        const PowerRegime now = Pwr::regime();
        if constexpr (regime == PowerRegime::range2) {
            if (now != PowerRegime::range2) {
                if (!raise_latency(flash_wait_states_for(hsi_hz, PowerRegime::range2))) {
                    return false;
                }
                Pwr::boost(false);
                (void)Pwr::range(PowerRegime::range2);
            }
        } else {
            // Out of range 2 into range 1 NORMAL (6.1.5: VOS = 01, VOSF
            // awaited), R1MODE set first so that a boost target takes the
            // normal-to-boost sequence below whatever R1MODE held.
            if (now == PowerRegime::range2) {
                Pwr::boost(false);
                if (!Pwr::range(PowerRegime::range1)) {
                    return false;
                }
            }
        }
        // 2. the roots.
        if constexpr (uses_hse) {
            Rcc::hse_enable(true, hse_mode == HseMode::bypass);
            if (!Rcc::hse_wait_ready()) {
                return false;
            }
        } else {
            Rcc::hse_enable(false, false);
        }
        if constexpr (uses_pll) {
            Rcc::pll_configure(pll, uses_hse);
            Rcc::pll_enable(true);
            if (!Rcc::pll_wait(true)) {
                return false;
            }
        }
        // 3. AHB /2 on either rule (ahb_transition(): 7.2.7 above 80 MHz,
        // 6.1.5 into boost), then the boost bit, the latency up, the switch.
        const bool step = ahb_transition(sys_hz, regime, now);
        if (step) {
            if (!Rcc::ahb_half(true)) {
                return false;
            }
        }
        if constexpr (regime != PowerRegime::range2) {
            Pwr::boost(regime == PowerRegime::range1_boost);
        }
        if (!raise_latency(wait_states)) {
            return false;
        }
        if constexpr (src != ClockSource::hsi) {
            Rcc::sysclk_select(sysclk_source);
            if (!Rcc::sysclk_wait(sysclk_source)) {
                return false;
            }
        }
        if (step) {
            hold_1us<sys_hz / 2u>();
            if (!Rcc::ahb_half(false)) {
                return false;
            }
        }
        // 4. the latency down where the rate needs fewer (3.3.3).
        return FlashWaitStates::set(wait_states);
    }

private:
    /// At least 1 us at `hclk`: hclk / 1 MHz turns, each at least a cycle.
    template <uint32_t hclk>
    [[gnu::always_inline]] static void hold_1us() {
        for (uint32_t i = 0; i < hclk / 1'000'000u + 1u; ++i) {
            asm volatile("" ::: "memory");
        }
    }

    static bool raise_latency(uint8_t ws) {
        return FlashWaitStates::get() >= ws || FlashWaitStates::set(ws);
    }

    /// Back to the HSI16 undivided, the PLL off: the place every rate is
    /// built from. A switch away from the PLL goes through AHB /2 for at
    /// least 1 us (7.2.7), whatever the rate it left, which it does not
    /// know; the latency stays where the faster rate had it, and step 4
    /// above lowers it.
    static bool to_hsi() {
        Rcc::hsi_enable();
        if (!Rcc::wait(RCC->CR, RCC_CR_HSIRDY, true)) {
            return false;
        }
        if (Rcc::sysclk_status() != SysclkSource::hsi) {
            if (!Rcc::ahb_half(true)) {
                return false;
            }
            Rcc::sysclk_select(SysclkSource::hsi);
            if (!Rcc::sysclk_wait(SysclkSource::hsi)) {
                return false;
            }
            hold_1us<hsi_hz / 2u>();
        }
        if (!Rcc::ahb_half(false)) {
            return false;
        }
        Rcc::pll_enable(false);
        return Rcc::pll_wait(false);
    }
};

/// The rate a peripheral's bus runs at: HCLK on both APBs under this task.
template <typename C>
constexpr uint32_t apb_hz(C, bool on_apb2) {
    static_assert(C::is_static, "brio stm32g4: a static Clock only (no dynamic clock on this stratum)");
    return on_apb2 ? C::pclk2_hz : C::pclk1_hz;
}

// ---- the LSE as a ruler -----------------------------------------------------------------

/**
 * LseRuler: the core clock counted against the LSE crystal, for a suite
 * that measures a rate against a reference the rate does not come from.
 *
 *   brio::Rcc::lse_enable(brio::LseDrive::medium_high);   // then wait lse_ready()
 *   const uint32_t c = brio::LseRuler::cycles_over<1024>();  // 1024 LSE periods, 31.25 ms
 *   // HCLK = c * 32768 / 1024, within the two crystals' tolerances
 *
 * It BORROWS TIM16: the timer's input TI1 is the LSE (TIM16_TISEL.TI1SEL =
 * 5, RM0440 table 305 - the clock-measurement path of 7.2.16), captured on
 * every eighth rising edge (IC1PSC = /8), the timer counting its kernel
 * clock - PCLK2, HCLK under this stratum's Clock task - free over 16 bits.
 * The difference of two captures is the number of HCLK cycles between two
 * LSE edges eight periods apart, latched by the hardware: no polling
 * loop's turn enters the count, only the input's resynchronisation, the
 * same at both ends. Eight periods are 244 us, 41504 cycles at 170 MHz:
 * inside 16 bits at every rate of this family. The captures are polled
 * with interrupts MASKED, so that none is missed (CC1OF, the overcapture
 * flag, makes the answer 0 if one was); the kernel tick stands still for
 * the span and the caller repairs it if it must (Ticker::advance()).
 * TIM16 is reset and its clock gate put back after. `periods` is a
 * multiple of eight, at least 8 and at most 2^19 (16 s), each refused at
 * compile time: the sum is 32 bits, and at the family's 170 MHz one LSE
 * period is 170e6 / 32768 = 5188 cycles, so 2^19 periods are
 * 524288 x 5188 = 2.72e9 cycles, under 2^32 = 4.29e9 with room for an
 * LSE 50 % slow (2^20 periods, 5.44e9 cycles, would wrap).
 * Returns 0 when the LSE does not tick or the cycle counter
 * (CycleCounter, which bounds every wait here: 2^31 cycles an edge) is not
 * running.
 */
struct LseRuler {
    LseRuler() = delete;

    /// The longest count the 32-bit sum carries at 170 MHz (above).
    static constexpr uint32_t max_periods = 1u << 19;

    template <uint32_t periods>
    static uint32_t cycles_over() {
        static_assert(periods >= 8u && periods % 8u == 0u,
                      "brio LseRuler: a count of LSE periods is a multiple of eight (the capture's /8 prescaler)");
        static_assert(periods <= max_periods,
                      "brio LseRuler: at most 2^19 LSE periods (16 s): past it the 32-bit sum wraps at 170 MHz");
        constexpr uint32_t captures = periods / 8u;
        if (!CycleCounter::running()) {
            return 0u;
        }
        const bool gate_was_on = (RCC->APB2ENR & RCC_APB2ENR_TIM16EN) != 0u;
        Rcc::apb2_clock(RCC_APB2ENR_TIM16EN, true);
        Rcc::apb2_reset(RCC_APB2RSTR_TIM16RST);
        TIM16->PSC = 0u;
        TIM16->ARR = 0xFFFFu;
        TIM16->TISEL = 5u << TIM_TISEL_TI1SEL_Pos;                       // tim_ti1_in5: the LSE
        TIM16->CCMR1 = (1u << TIM_CCMR1_CC1S_Pos) | (3u << TIM_CCMR1_IC1PSC_Pos);   // IC1 on TI1, every 8th edge
        TIM16->CCER = TIM_CCER_CC1E;                                     // rising edge
        TIM16->EGR = TIM_EGR_UG;
        TIM16->SR = 0u;
        TIM16->CR1 = TIM_CR1_CEN;

        uint32_t total = 0u;
        bool ok = true;
        {
            InterruptGuard guard;
            uint16_t last = 0u;
            for (uint32_t i = 0; i <= captures && ok; ++i) {
                const uint32_t armed = CycleCounter::now();
                while ((TIM16->SR & TIM_SR_CC1IF) == 0u) {
                    if (CycleCounter::now() - armed >= 0x80000000u) {
                        ok = false;
                        break;
                    }
                }
                if (!ok) {
                    break;
                }
                const uint16_t c = static_cast<uint16_t>(TIM16->CCR1);   // the read clears CC1IF
                if ((TIM16->SR & TIM_SR_CC1OF) != 0u) {
                    ok = false;
                    break;
                }
                if (i != 0u) {
                    total += static_cast<uint16_t>(c - last);
                }
                last = c;
            }
        }
        TIM16->CR1 = 0u;
        Rcc::apb2_reset(RCC_APB2RSTR_TIM16RST);
        Rcc::apb2_clock(RCC_APB2ENR_TIM16EN, gate_was_on);
        return ok ? total : 0u;
    }
};

} // namespace brio
