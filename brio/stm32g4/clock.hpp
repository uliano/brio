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
 * nothing, and every wait in it is bounded (Rcc's bounds, each derived
 * from the data sheet's time for the flag it waits on), so a crystal that
 * does not start is a false answer within about 30 ms, not a hang. It is the
 * rate's own sequence (below), from whatever rate the tree runs at, and
 * then the flash's fetch aids on (stm32g4/flash.hpp). Every rate figure
 * of the type - hz, the bus rates, the PLL's ratio, the wait states - is
 * a compile-time constant, so every divisor a driver builds from it
 * folds, and every refusal below is a compile error.
 *
 * A program that moves its rate while it runs names its rates in a
 * DynamicClock<Rates<...>, Users...> instead (below in this file): each
 * rate is one of these types, the switch to it is that type's sequence,
 * and the drivers listed as Users follow every switch. A fixed Clock has
 * no switch of its own: its sequence is private, reached by init() and by
 * the DynamicClock alone, so no rate can change under drivers that do
 * not follow it.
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
 *  - THE WAIT STATES (3.3.3 table 9), stm32g4/flash.hpp, with one floor:
 *    a rate whose own band needs none still keeps the HSI16's own (1 wait
 *    state in range 2), because a Stop's wake (6.3) and the clock security
 *    system (7.2.9) put the core on the HSI16 with FLASH_ACR as the rate
 *    left it; only a rate of 12 MHz or less in range 2 sits below that
 *    floor (the bare HSE, or the PLL at 12 MHz).
 *  - THE SEQUENCE. A rate's sequence first goes back to the HSI16
 *    undivided - the reset root, where every range serves - then up: the
 *    range (6.1.5), the root and the PLL, the latency raised before the switch and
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
 *       the sequence makes it at 16 MHz, after the switch to the HSI16
 *       that 7.2.7 already governs.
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
 *  - THE HSI16 STAYS ON. No sequence turns it off: it is the root every
 *    switch passes through, the root a Stop wakes on and the crystal's
 *    failure falls to, and a peripheral may run on it as its kernel clock
 *    (stm32g4/usart.hpp). Its cost while unused is DS12288 table 43's
 *    155 uA typical.
 *  - THE CRYSTAL'S FAILURE (7.2.9): the clock security system, armed by
 *    Rcc::css_arm() and live while the HSE runs; on a failure the silicon
 *    turns the HSE off and raises the NMI, and where the HSE drives
 *    SYSCLK, directly or through the PLL, moves SYSCLK to the HSI16 and
 *    stops that PLL. A fixed Clock's failure_isr() ends in a
 *    panic by default; a DynamicClock's falls to its pack's HSI16 rate
 *    and lets the drivers follow.
 *
 * Not here (docs/stm32g4/clock.md, "Not covered yet"): the MCO output, the
 * HSI16's trim, the LSI, the LSE in bypass, a divided AHB or APB, the
 * PLL's P and Q outputs, low-power run.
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
#include "util/clock.hpp"

namespace brio {

// ---- the facts -------------------------------------------------------------------------

inline constexpr uint32_t hsi_hz = 16'000'000u;
inline constexpr uint32_t hsi48_hz = 48'000'000u;               // nominal, RM0440 7.2.3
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

/// Whether a rate's sequence divides the AHB by 2 around the switch to
/// `sys_hz` in range `to`, the core voltage range being `from` when it begins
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

    /**
     * THE BOUNDS OF THE WAITS. Every ready flag is polled for a count
     * derived from a time the data sheet gives and the HCLK the poll runs
     * at (ready_polls(), stm32g4/pwr.hpp), so that the wait lasts at least
     * that time there and longer at a slower clock. Each time, DS12288:
     *  - hse_start_us, 20 ms: tSU(HSE), 2 ms typical, no maximum given
     *    (table 41), ten times over;
     *  - pll_lock_us, 80 us: tLOCK, 40 us at most (table 46), doubled - and
     *    the PLL's stop over a root that runs, which no table times;
     *  - pll_dead_stop_us, 13 ms: the stop of a PLL whose crystal died
     *    under it. RM0440 does not time it. On the STM32G474, PLLON cleared
     *    100 us after the crystal, PLLRDY stood for 0.2 to 6.3 ms in 1,500
     *    stagings, whatever the ratio: the longest, doubled;
     *  - hsi_start_us, 10 us: tsu(HSI16), 1.2 us at most (table 43), eight
     *    times over;
     *  - hsi48_start_us, 12 us: tSU(HSI48), 6 us at most (table 44), doubled;
     *  - switch_us, 10 us: SWS following SW, which RM0440 does not time
     *    (7.2.7: a switch occurs once the target is ready, in a few cycles
     *    of the two clocks);
     *  - readback_polls, 16: a register read back after its own write.
     * The HCLK each runs at: every wait of a rate's sequence after its
     * return to the HSI16 runs at 16 MHz (8 under the AHB's /2, which
     * lasts longer), the template argument's default; the return's own
     * waits (the HSI16's start, the switch to it) run at the rate left, up
     * to 170 MHz, and are counted there. What each wait and a whole round
     * may hold the core for is docs/stm32g4/clock.md's "What a switch
     * costs".
     */
    static constexpr uint32_t hse_start_us = 20'000u;
    static constexpr uint32_t pll_lock_us = 80u;
    static constexpr uint32_t pll_dead_stop_us = 13'000u;
    static constexpr uint32_t hsi_start_us = 10u;
    static constexpr uint32_t hsi48_start_us = 12u;
    static constexpr uint32_t switch_us = 10u;
    static constexpr uint32_t readback_polls = 16u;
    /// The fewest cycles one poll of wait() takes, from its loop in the
    /// release listing: eleven instructions (the count's compare and the
    /// taken branch to the body, the register load, the test, an ITE pair
    /// making the flag 0 or 1, its compare, the exit branch not taken, the
    /// count and the taken branch back), one cycle each but the load (2)
    /// and the two taken branches (2 each at least), the IT folded (Arm
    /// 100166 3.3.1): 13. At most 20: each taken branch's refill at its
    /// 3-cycle worst (+4), the IT unfolded (+1), two wait states on the
    /// RCC's bus (+2).
    static constexpr uint32_t poll_cycles = 13u;
    static constexpr uint32_t poll_cycles_max = 20u;
    /// sysclk_wait()'s loop calls sysclk_status() each poll: the call, a
    /// literal load and the RCC_CFGR load (2 + 1, pipelined), the field's
    /// extraction, the return, the compare, the exit branch not taken, the
    /// count and the taken branch back: at least 13 cycles; at most 22
    /// (four branches' refill at worst, +8; the bus, +1).
    static constexpr uint32_t switch_poll_cycles = 13u;
    static constexpr uint32_t switch_poll_cycles_max = 22u;

    /// Poll `reg & mask` until it reads `set` (nonzero) or not, at most
    /// `polls` times. False when it never did.
    static bool wait(volatile uint32_t& reg, uint32_t mask, bool set, uint32_t polls) {
        for (uint32_t i = 0; i < polls; ++i) {
            if (((reg & mask) != 0u) == set) {
                return true;
            }
        }
        return false;
    }

    static void hsi_enable() { RCC->CR |= RCC_CR_HSION; }
    static bool hsi_ready() { return (RCC->CR & RCC_CR_HSIRDY) != 0u; }

    /// The HSI48 (7.4.29), the 48 MHz domain's clock at reset
    /// (RCC_CCIPR.CLK48SEL = 00): the RNG's and the USB's, and what the CRS
    /// trims. Its users start it; the clock task does not touch it. The wait
    /// is counted at the fastest rate the family reaches.
    static void hsi48_enable(bool on) {
        if (on) {
            RCC->CRRCR |= RCC_CRRCR_HSI48ON;
        } else {
            RCC->CRRCR &= ~RCC_CRRCR_HSI48ON;
        }
    }
    static bool hsi48_ready() { return (RCC->CRRCR & RCC_CRRCR_HSI48RDY) != 0u; }
    static bool hsi48_wait_ready() {
        return wait(RCC->CRRCR, RCC_CRRCR_HSI48RDY, true, ready_polls(hsi48_start_us, 170'000'000u, poll_cycles));
    }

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
    /// HSERDY awaited for at least hse_start_us at `hclk`.
    template <uint32_t hclk = hsi_hz>
    static bool hse_wait_ready() {
        return wait(RCC->CR, RCC_CR_HSERDY, true, ready_polls(hse_start_us, hclk, poll_cycles));
    }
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
    /// PLLRDY awaited high (`locked`) or low for at least pll_lock_us at
    /// `hclk`.
    template <uint32_t hclk = hsi_hz>
    static bool pll_wait(bool locked) {
        return wait(RCC->CR, RCC_CR_PLLRDY, locked, ready_polls(pll_lock_us, hclk, poll_cycles));
    }
    static bool pll_ready() { return (RCC->CR & RCC_CR_PLLRDY) != 0u; }
    /// PLLRDY awaited low ahead of pll_configure(), PLLON clear already: a
    /// PLL that lost its crystal while locked keeps the flag for
    /// milliseconds, and PLLCFGR does not take a write while it stands
    /// (7.2.4: the flag clear is "the PLL is now fully stopped"). With the
    /// crystal running again (`from_hse`, after HSERDY) the flag falls
    /// within the lock's bound; over the HSI16 it is waited out.
    static bool pll_wait_stopped(bool from_hse) {
        return wait(RCC->CR, RCC_CR_PLLRDY, false,
                    from_hse ? ready_polls(pll_lock_us, hsi_hz, poll_cycles)
                             : ready_polls(pll_dead_stop_us, hsi_hz, poll_cycles));
    }
    /// PLLSRC as the register holds it (7.4.4): 2 the HSI16, 3 the HSE, 0
    /// no root.
    static uint8_t pll_source() {
        return static_cast<uint8_t>((RCC->PLLCFGR & RCC_PLLCFGR_PLLSRC) >> RCC_PLLCFGR_PLLSRC_Pos);
    }
    /// M, N and R as the register holds them (7.4.4), in the units
    /// pll_configure() takes.
    static PllConfig pll_config() {
        const uint32_t c = RCC->PLLCFGR;
        return {static_cast<uint8_t>(((c & RCC_PLLCFGR_PLLM) >> RCC_PLLCFGR_PLLM_Pos) + 1u),
                static_cast<uint8_t>((c & RCC_PLLCFGR_PLLN) >> RCC_PLLCFGR_PLLN_Pos),
                static_cast<uint8_t>((((c & RCC_PLLCFGR_PLLR) >> RCC_PLLCFGR_PLLR_Pos) + 1u) * 2u)};
    }

    static void sysclk_select(SysclkSource s) {
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | static_cast<uint32_t>(s);
    }
    static SysclkSource sysclk_status() {
        return static_cast<SysclkSource>((RCC->CFGR & RCC_CFGR_SWS) >> RCC_CFGR_SWS_Pos);
    }
    /// SWS awaited at `s` for at least switch_us at `hclk`.
    template <uint32_t hclk = hsi_hz>
    static bool sysclk_wait(SysclkSource s) {
        constexpr uint32_t polls = ready_polls(switch_us, hclk, switch_poll_cycles);
        for (uint32_t i = 0; i < polls; ++i) {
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
        return wait(RCC->CFGR, RCC_CFGR_HPRE, half, readback_polls) && (RCC->CFGR & RCC_CFGR_HPRE) == code;
    }

    /// The clock security system on (7.2.9, 7.4.1's CSSON): set only,
    /// cleared by a reset alone. Its detector runs while the HSE is ready
    /// and stops when the HSE is stopped - by a switch to a rate that does
    /// not use it, or by a failure - and starts again when the HSE is
    /// ready again. A failure raises the NMI (7.2.9: "The CSSI is linked to
    /// the Cortex-M4 with FPU NMI"), whose handler calls the clock's
    /// failure_isr().
    static void css_arm() { RCC->CR |= RCC_CR_CSSON; }
    /// The failure's flag, CSSF (7.4.6), and its clear, CSSC (7.4.7): the
    /// NMI "is executed indefinitely unless the CSS interrupt pending bit
    /// is cleared" (7.2.9).
    static bool css_failed() { return (RCC->CIFR & RCC_CIFR_CSSF) != 0u; }
    static void clear_css() { RCC->CICR = RCC_CICR_CSSC; }

    // The peripheral clock gates (7.4.14 to 7.4.19), each written and read
    // back so that the next access to the peripheral sees its clock; the
    // forms without `on` read a gate.
    static void ahb1_clock(uint32_t mask, bool on) { gate(RCC->AHB1ENR, mask, on); }
    static void ahb2_clock(uint32_t mask, bool on) { gate(RCC->AHB2ENR, mask, on); }
    static void ahb3_clock(uint32_t mask, bool on) { gate(RCC->AHB3ENR, mask, on); }
    static void apb1r1_clock(uint32_t mask, bool on) { gate(RCC->APB1ENR1, mask, on); }
    static void apb1r2_clock(uint32_t mask, bool on) { gate(RCC->APB1ENR2, mask, on); }
    static void apb2_clock(uint32_t mask, bool on) { gate(RCC->APB2ENR, mask, on); }
    static bool ahb1_clock(uint32_t mask) { return (RCC->AHB1ENR & mask) == mask; }
    static bool ahb2_clock(uint32_t mask) { return (RCC->AHB2ENR & mask) == mask; }
    static bool ahb3_clock(uint32_t mask) { return (RCC->AHB3ENR & mask) == mask; }
    static bool apb1r1_clock(uint32_t mask) { return (RCC->APB1ENR1 & mask) == mask; }
    static bool apb1r2_clock(uint32_t mask) { return (RCC->APB1ENR2 & mask) == mask; }
    static bool apb2_clock(uint32_t mask) { return (RCC->APB2ENR & mask) == mask; }
    // The resets (7.4.8 to 7.4.13): a pulse.
    static void ahb1_reset(uint32_t mask) { pulse(RCC->AHB1RSTR, mask); }
    static void ahb2_reset(uint32_t mask) { pulse(RCC->AHB2RSTR, mask); }
    static void ahb3_reset(uint32_t mask) { pulse(RCC->AHB3RSTR, mask); }
    static void apb1r1_reset(uint32_t mask) { pulse(RCC->APB1RSTR1, mask); }
    static void apb1r2_reset(uint32_t mask) { pulse(RCC->APB1RSTR2, mask); }
    static void apb2_reset(uint32_t mask) { pulse(RCC->APB2RSTR, mask); }

    /// A two-bit kernel-clock field of RCC_CCIPR (7.4.26) at `pos`: written
    /// to `code`, and read.
    static void kernel_clock(uint8_t pos, uint32_t code) {
        RCC->CCIPR = (RCC->CCIPR & ~(3u << pos)) | ((code & 3u) << pos);
    }
    static uint32_t kernel_clock(uint8_t pos) { return (RCC->CCIPR >> pos) & 3u; }
    /// The same over RCC_CCIPR2 (7.4.30), where I2C4's field is.
    static void kernel_clock2(uint8_t pos, uint32_t code) {
        RCC->CCIPR2 = (RCC->CCIPR2 & ~(3u << pos)) | ((code & 3u) << pos);
    }
    static uint32_t kernel_clock2(uint8_t pos) { return (RCC->CCIPR2 >> pos) & 3u; }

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

    /// The 32 kHz RC on or off (7.4.28), and whether it runs. Does not wait:
    /// it starts within 130 us (DS12288 table 45).
    static void lsi_enable(bool on) { RCC->CSR = on ? (RCC->CSR | RCC_CSR_LSION) : (RCC->CSR & ~RCC_CSR_LSION); }
    static bool lsi_ready() { return (RCC->CSR & RCC_CSR_LSIRDY) != 0u; }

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

/// The dynamic clock (below): declared here, so that a static Clock can name
/// it the one friend that switches to a member of its pack.
template <typename RateList, ClockUser... Users>
struct DynamicClock;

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

    /// Table 9's wait states for this rate in its range.
    static constexpr uint8_t table_wait_states = flash_wait_states_for(sys_hz, regime);
    static_assert(table_wait_states != 0xFFu, "brio Clock: no wait-state band for this rate (RM0440 table 9)");
    /// The wait states the task writes: table 9's, and never fewer than the
    /// HSI16 needs in the same range. A Stop's wake (6.3: "The system clock,
    /// when exiting from Stop 0 or Stop 1 mode, is the HSI16 clock", the
    /// range kept) and the clock security system (7.2.9: "a switch of the
    /// system clock to the HSI16 oscillator") put the core on the HSI16
    /// with FLASH_ACR as it was, so a range 2 rate of 12 MHz or less (0 WS)
    /// would fetch at 16 MHz with no wait state, where range 2 asks 1: it
    /// keeps 1. In range 1 the HSI16 needs none.
    static constexpr uint8_t wait_states = table_wait_states > flash_wait_states_for(hsi_hz, regime)
                                               ? table_wait_states
                                               : flash_wait_states_for(hsi_hz, regime);

    /// How the HSE pins are used, and the HSE's rate where the type runs
    /// it, 0 otherwise: what a DynamicClock's pack holds to one HSE.
    static constexpr HseMode hse_pins = hse_mode;
    static constexpr uint32_t hse_clock_hz = uses_hse ? hse_hz : 0u;

    /// Whether `f.template operator()<R>()` holds for every rate this clock
    /// runs at: this type alone (a static clock is a pack of one). The one
    /// question a driver asks of a check that depends on the rate or its
    /// range (clock_every_rate(), below).
    template <typename F>
    static constexpr bool every_rate(F f) {
        return f.template operator()<Clock>();
    }

    /// The two APB rates, the ones a peripheral's divisor divides: HCLK
    /// (never divided, the header says why).
    static constexpr uint32_t pclk1_hz = sys_hz;
    static constexpr uint32_t pclk2_hz = sys_hz;

    static constexpr SysclkSource sysclk_source =
        src == ClockSource::hsi ? SysclkSource::hsi
                                : (src == ClockSource::hse ? SysclkSource::hse : SysclkSource::pll);

    /// The clock security system's interrupt body under this fixed clock,
    /// for a program that armed the system (Rcc::css_arm()) over an HSE
    /// rate: its NMI handler calls it. False when the security system was
    /// not the reason (its flag down: the caller's to handle). Otherwise
    /// the flag is cleared and OnFault::fault() runs: armed after init(),
    /// with the HSE driving SYSCLK, the silicon has moved the system clock
    /// to the HSI16 (7.2.9), nothing in a program with a fixed clock can
    /// follow the new rate, so the default (util/clock.hpp's
    /// CrystalFaultPanic) stops the program on platform P; a program that
    /// would rather carry on names a type of its own with a static fault().
    /// True if fault() returns.
    template <Platform P, class OnFault = CrystalFaultPanic<P>>
    [[gnu::always_inline]] static bool failure_isr() {
        static_assert(uses_hse, "brio Clock: the failure body watches the HSE, and this rate does not use it");
        if (!Rcc::css_failed()) {
            return false;
        }
        Rcc::clear_css();
        OnFault::fault();
        return true;
    }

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

private:
    template <typename RateList, ClockUser... Users>
    friend struct DynamicClock;

    /// The rate alone, the fetch aids untouched (the header's sequence):
    /// init()'s first part, and a DynamicClock's switch to this rate.
    static bool apply() {
        if (!to_hsi()) {
            return false;
        }
        return sequence(false);
    }

    /// The same for a DynamicClock with a crystal in its pack: the PLL it
    /// finds may have lost that crystal while locked, and then stops late
    /// (Rcc::pll_wait_stopped()). What needs that PLL stopped is the next
    /// pll_configure() alone, so it is waited for there; a rate without the
    /// PLL - the HSI16's, entered after the failure - goes on without it.
    static bool apply_after_fall() {
        if (!to_hsi() && !on_hsi_pll_stopping()) {
            return false;
        }
        return sequence(true);
    }

    /// to_hsi()'s work done but for the PLL's ready flag, still standing.
    static bool on_hsi_pll_stopping() {
        return Rcc::sysclk_status() == SysclkSource::hsi && (RCC->CFGR & RCC_CFGR_HPRE) == 0u &&
               (RCC->CR & RCC_CR_PLLON) == 0u;
    }

    /// From the HSI16 on: what apply() and apply_after_fall() share.
    [[gnu::always_inline]] static bool sequence(bool may_fall) {
        // 0. a crystal this rate does not use off BEFORE the range moves:
        // range 2 takes an HSE of 26 MHz at most (RM0440 table 50, DS12288
        // table 39), and a pack's crystal may be faster (the pack's range-2
        // rates then run without it; a range-2 rate on it is refused).
        if constexpr (!uses_hse) {
            Rcc::hse_enable(false, false);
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
        }
        if constexpr (uses_pll) {
            if (may_fall && !Rcc::pll_wait_stopped(uses_hse)) {
                return false;
            }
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
            // The crystal read again right before the switch: the security
            // system may have stopped it since its ready wait, and where
            // SYSCLK is not yet the HSE or a PLL on it, 7.2.9 switches
            // nothing and stops no PLL - a switch made now would go to a
            // root with no reference. HSERDY falls 6 HSE cycles after HSEON
            // clears (7.4.1); what remains is the window from this load to
            // the SW store (docs/stm32g4/clock.md, "After a crystal's
            // failure").
            if constexpr (uses_hse) {
                if (!Rcc::hse_ready()) {
                    return false;
                }
            }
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
    /// SW is written to the HSI16 every time, whatever SWS reads: a
    /// request a timed-out switch left behind (SW at the PLL, SWS at the
    /// HSI16), or a stale read-modify-write of RCC_CFGR across a crystal's
    /// failure, would otherwise stay pending and move SYSCLK by itself the
    /// moment the PLL next locks (7.2.7: "the switch occurs when the clock
    /// source becomes ready"), before the latency is raised.
    static bool to_hsi() {
        // The waits here run at the rate left, up to 170 MHz: counted there.
        constexpr uint32_t fastest = sysclk_ceiling(PowerRegime::range1_boost);
        Rcc::hsi_enable();
        if (!Rcc::wait(RCC->CR, RCC_CR_HSIRDY, true, ready_polls(Rcc::hsi_start_us, fastest, Rcc::poll_cycles))) {
            return false;
        }
        const bool away = Rcc::sysclk_status() != SysclkSource::hsi;
        if (away && !Rcc::ahb_half(true)) {
            return false;
        }
        Rcc::sysclk_select(SysclkSource::hsi);
        if (away) {
            if (!Rcc::sysclk_wait<fastest>(SysclkSource::hsi)) {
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

/// The rate a peripheral's bus runs at: HCLK on both APBs under either
/// clock (the buses are never divided, the header says why). Folds for a
/// static Clock; the rate in force for a DynamicClock.
template <typename C>
constexpr uint32_t apb_hz(C, bool on_apb2) {
    (void)on_apb2;
    return clock_hz(C{});
}

/// Whether `f.template operator()<R>()` holds for EVERY rate clock type C
/// runs at - the type itself for a static Clock, each member of the pack
/// for a DynamicClock. A driver's compile-time check that depends on the
/// rate or its range is asked through it, so one line serves both kinds
/// of clock:
///
///     static_assert(clock_every_rate<Clock>([]<typename R>() { return R::hz <= limit; }), "...");
template <typename C, typename F>
constexpr bool clock_every_rate(F f) {
    return C::every_rate(f);
}

/// The fastest rate clock type C runs at: `hz` for a static Clock, the
/// pack's fastest for a DynamicClock. What a wait counted in core cycles
/// takes as its bound when it must last AT LEAST a time at any rate.
template <typename C>
constexpr uint32_t clock_fastest_hz() {
    if constexpr (C::is_static) {
        return C::hz;
    } else {
        uint32_t top = 0u;
        for (uint8_t i = 0; i < C::rate_count; ++i) {
            top = C::rate_hz(i) > top ? C::rate_hz(i) : top;
        }
        return top;
    }
}

// ---- the dynamic clock ---------------------------------------------------------------

/// The pack of rates a DynamicClock may run at: static Clock tasks, the
/// FIRST the boot rate. A type list and nothing else.
template <typename... Rs>
struct Rates {
    static constexpr uint8_t count = sizeof...(Rs);
};

namespace detail {
template <typename R0, typename... Rs>
struct PackHead {
    using First = R0;
};
}  // namespace detail

/**
 * DynamicClock<Rates<R0, R1, ...>, Users...>: the clock a program moves at
 * run time. `Rates` names the rates - each a static `Clock<source, hz,
 * regime, hse_hz, hse_mode>`, R0 the boot rate - and Users the drivers
 * whose figures follow the rate, each a ClockUser (util/clock.hpp: serves,
 * prepare, commit), checked by the concept where the list is written and
 * their serves() checked here for every rate of the pack.
 *
 *   using Top  = brio::Clock<brio::ClockSource::pll_hse, 170'000'000,
 *                            brio::PowerRegime::range1_boost, 8'000'000>;
 *   using Low  = brio::Clock<brio::ClockSource::pll_hse, 26'000'000,
 *                            brio::PowerRegime::range2, 8'000'000>;
 *   using Hsi  = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
 *   using SysClock = brio::DynamicClock<brio::Rates<Top, Low, Hsi>, brio::Ticker, Serial>;
 *   constexpr SysClock clock;
 *   SysClock::init();                  // Top's own init(): the tree from any state, the fetch aids on
 *   // or SysClock::init<16'000'000>(): start at another rate of the pack
 *   ...
 *   // during run(), the one switch: a clock round, through the power
 *   // manager the platform type declares the clock for (util/power.hpp)
 *   brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::reply_to<Me, brio::RateOutcome>()});
 *
 * A switch asks, then tells (docs/design/clock.md): every user's prepare()
 * answers ready, busy or cannot, waiting for nothing; the switch runs the
 * sequence below, then every user's commit() is told the rate reached, in
 * list order. The answer is a RateChange: done; busy (a user had work in
 * flight, nothing moved); refused (not a rate of the pack, a user cannot
 * follow it, or the switch is not the caller's); failed (a bounded wait of
 * the sequence ran out - the HSE did not start, the PLL did not lock, a
 * readback disagreed - and the clock went back to the rate it left,
 * telling only the tick).
 *
 * THREE ENTRIES:
 *  - init() / init(hz) / init<hz>(): the boot, the rate's own Clock init()
 *    - the whole tree from any state, then the flash's fetch aids on -
 *    telling nobody (nothing is set up yet);
 *  - THE SWITCH: the rate's own sequence, the one its init() runs before
 *    the fetch aids (the header's THE SEQUENCE): back to the HSI16
 *    undivided with the PLL off, the range, the roots and the PLL, the
 *    latency raised before the switch and lowered after, the AHB at /2
 *    around the switch on 7.2.7's rule and on 6.1.5's. This chip has one
 *    PLL and runs nothing on it but SYSCLK (P and Q are not offered), so
 *    no peripheral loses a kernel clock when it stops, and stopping it is
 *    what every PLL rate's switch must do anyway: 7.2.4, "the PLL must be
 *    disabled" before M, N or R change, and 7.4.1, PLLON "cannot be reset
 *    if the PLL clock is used as the system clock". The HSE is turned off
 *    by a switch to a rate that does not use it; the HSI16 is never
 *    turned off (every switch passes through it, and a USART or an I2C may
 *    run on it: docs/stm32g4/clock.md says why HSIKERON is not used). The
 *    fetch aids are init()'s and a switch never writes them. Nothing is
 *    masked;
 *  - restore() after a Stop (6.3: the PLL and the HSE stopped, SYSCLK on
 *    the HSI16, the range and HPRE kept): the rate in force put back by
 *    the same sequence, telling nobody; nothing written when SWS still
 *    reads the rate's source (a Sleep, or a Stop at the HSI16's rate).
 *
 * THE PACK'S RULES, each a compile error with its remedy: at least one
 * rate and at most sixteen, every one a static Clock, no F_CPU; one HSE
 * across the pack - one rate, one mode of its pins (one board); every
 * listed user serves every rate; the HSI16's rate in the pack (where a
 * crystal's failure and a switch that cannot go forward or back land).
 * The STM32H5's rules on the HSI's divider
 * and the kernel PLLs have no meaning here: the HSI16 has no divider, and
 * the one PLL runs SYSCLK alone.
 *
 * The discrete-rate surface (docs/design/clock.md) is the pack's:
 * rate_count, rate_hz(i), rate_index() - what cortexm/delay.hpp dispatches
 * on so that no division runs at wait time. Two rates may share a figure;
 * the crystal's is the default (util/clock.hpp's rate_named_by_hz), and
 * index_of<Rate>() names either exactly.
 *
 * The three situations (util/clock.hpp's ClockState): `boot`, the reset
 * value, where the clock starts at init() or init(hz) and no program code
 * switches it (the unkeyed switch is private); `running`, from
 * run_begins() on - the call the kernel makes as run() begins where the
 * program declares this clock in its platform type - where the keyed
 * set(RateKey, hz), the power manager's clock round (util/power.hpp), is
 * the one switch; `failed`, after the HSE's clock security system moved
 * SYSCLK off the crystal (failure_isr()), until follow_failure() has told
 * every user. Main context only, but failure_isr() and restore().
 */
template <typename... Rs, ClockUser... Users>
struct DynamicClock<Rates<Rs...>, Users...> {
    static constexpr bool is_static = false;
    static constexpr uint8_t rate_count = sizeof...(Rs);
    static_assert(rate_count >= 1, "brio DynamicClock: at least the boot rate");
    static_assert(rate_count <= 16, "brio DynamicClock: sixteen rates is more than any program needs");
    static_assert((Rs::is_static && ...), "brio DynamicClock: every rate is a static Clock task");
#if defined(F_CPU)
    static_assert(false, "brio DynamicClock: F_CPU must not be defined with a runtime clock");
#endif

private:
    using R0 = typename detail::PackHead<Rs...>::First;

public:
    // ---- the pack's rules -------------------------------------------------------------
    static constexpr uint32_t hse_hz = [] {
        uint32_t h = 0u;
        ((h = (h == 0u && Rs::uses_hse) ? Rs::hse_clock_hz : h), ...);
        return h;
    }();
    static constexpr HseMode hse_pins = [] {
        HseMode m = HseMode::crystal;
        bool seen = false;
        ((m = (!seen && Rs::uses_hse) ? (seen = true, Rs::hse_pins) : m), ...);
        return m;
    }();
    static_assert(((!Rs::uses_hse || (Rs::hse_clock_hz == hse_hz && Rs::hse_pins == hse_pins)) && ...),
                  "brio DynamicClock: one HSE across the pack - every rate that runs it names the same rate "
                  "and the same HseMode (one board, one crystal or one external clock)");
    static_assert(((Rs::sysclk_source == SysclkSource::hsi) || ...),
                  "brio DynamicClock: the Rates pack must name the HSI16's rate (Clock<ClockSource::hsi, "
                  "16'000'000>): a crystal's failure and a switch whose entry and way back both fail land "
                  "there, and the clock must know where it is");
    static_assert((users_serve<Users...>(Rs::hz) && ...),
                  "brio DynamicClock: a listed user cannot serve one of the pack's rates (its serves() says "
                  "no)");

    /// Whether `f.template operator()<R>()` holds for every rate of the
    /// pack (clock_every_rate()).
    template <typename F>
    static constexpr bool every_rate(F f) {
        return (f.template operator()<Rs>() && ...);
    }

    // ---- the rate in force and the discrete-rate surface --------------------------------
    /// SYSCLK = HCLK = PCLK1 = PCLK2 now (every prescaler at 1, the header
    /// comment).
    static uint32_t hz() { return hz_; }
    static uint32_t pclk1_hz() { return hz_; }
    static uint32_t pclk2_hz() { return hz_; }

    static constexpr uint32_t rate_hz(uint8_t i) { return rate_hz_[i]; }
    static uint8_t rate_index() { return idx_; }
    /// How many times the rate record - hz() and rate_index() - has been
    /// written since reset, wrapping at 2^32: by every switch's entry, the
    /// boot, the park and the crystal's failure body. A busy-wait in progress
    /// (cortexm/delay.hpp) compares it at each poll, because the failure
    /// body moves the rate from the non-maskable interrupt, under any wait;
    /// when it moved, the wait starts again at the rate then in force. Any
    /// context; one load.
    [[gnu::always_inline]] static uint32_t rate_changes() { return changes_; }
    /// Whether the rate record names the rate the silicon runs: false from
    /// a switch's first store to its return (init(), commit(), and the
    /// entries of restore() and follow_failure()), and from a Stop a sleep site arms
    /// (stop_armed(); no sleep site in this stratum yet) to the next
    /// restore() - a Stop leaves SYSCLK on the HSI16 with the record
    /// unchanged. This is the simpler mark: no read of SWS, and dropped by
    /// any restore() that succeeds, so the wake of a second Stop under one
    /// arm would read settled; the STM32F4's, STM32G0's and STM32H5's keep
    /// the mark to their site's disarm(), and a site written here brings
    /// this clock to that form (docs/stm32g4/clock.md, "Not covered yet").
    /// A busy-wait
    /// (cortexm/delay.hpp) refuses to begin while it is false, because the
    /// record would count its cycles at a rate the core is not running.
    /// Any context; two loads.
    [[gnu::always_inline]] static bool rate_settled() { return !switching_ && !stopped_; }
    /// A sleep site's call as it arms a Stop (its arm() for the deep
    /// rungs; nothing calls it in this stratum yet): the rate is unsettled
    /// from here to the next restore(). Main context.
    static void stop_armed() { stopped_ = true; }
    static constexpr SysclkSource rate_source(uint8_t i) { return rate_source_[i]; }
    static constexpr PowerRegime rate_regime(uint8_t i) { return rate_regime_[i]; }
    /// The wait states written for rate i: table 9's, the HSI16's floor in
    /// the rate's range kept (Clock::wait_states).
    static constexpr uint8_t rate_wait_states(uint8_t i) { return rate_ws_[i]; }
    /// The core voltage range of the rate in force, by the mirror (the
    /// silicon's readback is Pwr::regime()).
    static PowerRegime regime() { return rate_regime_[idx_]; }

    /// Is U one of the users this clock lists? Drivers assert this in
    /// init(clock) (clock_follows): a clocked driver forgotten in the list
    /// would keep running at the old rate in silence - a compile error
    /// instead.
    template <typename U>
    static constexpr bool lists = (std::same_as<U, Users> || ...);

    /// Whether rate i is fed by the HSE - the board's crystal or external
    /// clock, bare or through the PLL - rather than by the HSI16.
    static constexpr bool rate_from_crystal(uint8_t i) { return rate_crystal_[i]; }
    /// The position of the rate `hz` names, or rate_count when it names
    /// none (util/clock.hpp's rate_named_by_hz, docs/design/clock.md "A
    /// rate named by its frequency").
    static constexpr uint8_t index_of(uint32_t hz) {
        if constexpr (!rate_figures_twin(rate_hz_)) {
            for (uint8_t i = 0; i < rate_count; ++i) {
                if (rate_hz_[i] == hz) {
                    return i;
                }
            }
            return rate_count;
        } else {
            return rate_named_by_hz(rate_hz_, rate_crystal_, hz);
        }
    }
    static constexpr bool can_run_at(uint32_t hz) { return index_of(hz) < rate_count; }
    /// Whether every figure of the pack names a rate by that rule: where
    /// one does not, the power manager takes a clock round by index alone.
    static constexpr bool rates_named_by_hz() { return rate_figures_name_rates(rate_hz_, rate_crystal_); }
    /// The index of rate R in the pack, from its type; a rate the pack has
    /// not got does not compile.
    template <class R>
    static constexpr uint8_t index_of() {
        constexpr uint8_t i = [] {
            uint8_t k = 0;
            uint8_t found = rate_count;
            ((found == rate_count && std::same_as<R, Rs> ? void(found = k) : void(), ++k), ...);
            return found;
        }();
        static_assert(i < rate_count, "brio DynamicClock: this rate is not in the Rates pack");
        return i;
    }

    // ---- the boot ---------------------------------------------------------------------

    /// The boot rate (the pack's first), by its own Clock init() - the
    /// whole tree from any state, then the fetch aids on - telling nobody:
    /// nothing is set up yet. The answer is Clock::init()'s, and false too
    /// when the crystal fails inside the call with the security system
    /// armed, or when a failure before it has not been followed: SYSCLK is
    /// then the HSI16, the HSE and the PLL stopped, the record and the
    /// tick at that rate, state() `failed` and follow_failure() owed. Main
    /// context, first thing in main().
    static bool init() { return boot(0); }

    /// Start at `hz`, a rate of the set, instead of the boot rate: the
    /// boot's own act - starting at a rate is not a change, so nobody is
    /// asked or told (call it before any user's init(), as init()). False
    /// when `hz` names no rate of the set (index_of(hz)), or as init()'s
    /// false - a crystal's failure inside the call among them - and false
    /// with nothing done once the kernel runs (the clock's `running`
    /// state) or after a failure that landed before it. The template form
    /// refuses a rate the set has not got at compile time. After this, a
    /// rate changes only through the power manager's clock round
    /// (util/power.hpp's RateRequested): this clock has no other public
    /// switch.
    static bool init(uint32_t hz) {
        if (state() != ClockState::boot) {
            return false;   // not a boot any more: the rate changes through the manager's round
        }
        const uint8_t i = index_of(hz);
        return i < rate_count && boot(i);
    }
    template <uint32_t hz>
    static bool init() {
        static_assert(can_run_at(hz), "brio DynamicClock: this frequency names no rate of the Rates "
                                      "pack - none runs at it, or two do from the same kind of source "
                                      "(two on the HSE, or two on the HSI16), which only an index tells "
                                      "apart; start at the pack's first rate with init()");
        return init(hz);
    }

    // ---- the three situations ----------------------------------------------------------

    /// The situation a switch is in (util/clock.hpp's ClockState).
    static ClockState state() {
        if (failed_) {
            return ClockState::failed;
        }
        return running_ ? ClockState::running : ClockState::boot;
    }
    /// The program's kernel runs from now on: the one switch is the keyed
    /// one, the power manager's. One store; main context, called once as
    /// run() begins.
    static void run_begins() { running_ = true; }

    // ---- the switch: ask, then tell -----------------------------------------------------

private:   // the switch is the power manager's: its key below, nothing else (util/clock.hpp)
    /// Ask every user whether the clock may move to the rate `hz` names
    /// now, waiting for nothing: `ready` (the switch is prepared: commit()
    /// makes it), `busy` (a user has work in flight: nothing prepared, ask
    /// again), `cannot` (the pack has no such rate, a user cannot follow
    /// it, or the clock is not in `boot`). Main context.
    static ClockReady prepare(uint32_t hz) { return prepare_index(index_of(hz)); }
    static ClockReady prepare_index(uint8_t i) {
        if (running_ || failed_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(i);
    }
    /// The keyed forms, the power manager's (util/clock.hpp's RateKey): the
    /// same question in `boot` or `running`; `cannot` only after a failure
    /// that follow_failure() has not followed yet.
    static ClockReady prepare(RateKey key, uint32_t hz) { return prepare_index(key, index_of(hz)); }
    static ClockReady prepare_index(RateKey, uint8_t i) {
        if (failed_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(i);
    }

    /// Make the prepared switch: the clock-tick users' count held, the
    /// rate's sequence (the class comment), then every user told the rate
    /// reached, in list order. `done`; `failed` (a bounded wait ran out:
    /// the clock went back to the rate it left and told nobody but the
    /// tick, restarted there - or, if even that did not take, it landed on
    /// the pack's HSI16 rate, and told every user that; or the crystal
    /// failed inside the switch with the security system armed: the clock
    /// is then on the HSI16 (end_on_hsi()), the tick and the record at that
    /// rate, and the other users are follow_failure()'s); `refused` when nothing
    /// is prepared. Call it right after the prepare() that answered ready,
    /// in the same handler: the users' readiness is a fact of that moment.
    /// Main context.
    static RateChange commit() {
        if (pending_ >= rate_count) {
            return RateChange::refused;
        }
        const uint8_t i = pending_;
        const uint8_t from = idx_;
        pending_ = no_rate;
        const SwitchWindow window;   // unsettled to the return (rate_settled())
        users_hold_tick<Users...>();
        const bool ok = enter(i);
        if (failed_) {
            // The failure landed inside the switch, before or after the
            // root it was bringing up: the HSI16, the record read from it,
            // and the tick the switch held running again at it.
            end_fallen_switch();
            return RateChange::failed;
        }
        if (ok) {
            users_commit<false, Users...>(hz_);
            if constexpr (crystal_in_pack) {
                if (failed_) {
                    // It landed while the users were told: the tick may have
                    // been told the root's rate after the body told it the
                    // fall's.
                    end_on_hsi();
                    return RateChange::failed;
                }
            }
            return RateChange::done;
        }
        const bool back = enter(from);
        if (failed_) {
            end_fallen_switch();
            return RateChange::failed;
        }
        if (back) {
            users_commit_tick<Users...>(hz_);   // the held count restarted at the rate left
            if constexpr (crystal_in_pack) {
                if (failed_) {
                    end_on_hsi();   // it landed while the tick was told, as above
                }
            }
            return RateChange::failed;
        }
        land();
        users_commit<false, Users...>(hz_);
        return RateChange::failed;
    }
    /// Drop a prepared switch: nothing moves.
    static void abandon() { pending_ = no_rate; }

    /// The unkeyed switches, the library's own (refused from `running` on).
    template <uint32_t hz>
    static RateChange set() {
        static_assert(can_run_at(hz), "brio DynamicClock: this frequency names no rate of the Rates "
                                      "pack - none runs at it, or two do from the same kind of source: "
                                      "set_index<i>()");
        return finish(prepare_index(index_of(hz)));
    }
    static RateChange set(uint32_t hz) { return finish(prepare(hz)); }
    template <uint8_t i>
    static RateChange set_index() {
        static_assert(i < rate_count, "brio DynamicClock: no such rate");
        return finish(prepare_index(i));
    }
    static RateChange set_index(uint8_t i) { return finish(prepare_index(i)); }

public:
    /// The keyed switch, the power manager's (util/clock.hpp's RateKey).
    static RateChange set(RateKey key, uint32_t hz) { return finish(prepare(key, hz)); }
    /// The keyed switch to the rate at index `i` of the pack, named exactly
    /// (util/power.hpp's RateIndexRequested).
    static RateChange set_index(RateKey key, uint8_t i) { return finish(prepare_index(key, i)); }

    /// Put the CURRENT rate back after a Stop - the PLL and the HSE
    /// stopped, SYSCLK on the HSI16, the range and HPRE kept (6.3) -
    /// telling nobody (the users hold the figures of exactly this rate).
    /// Nothing happened, and nothing is written, when SWS reads the rate's
    /// source: a Sleep, or a Stop at the HSI16's rate, which loses nothing
    /// it uses. Otherwise the rate's own sequence. True at once, nothing
    /// done, while a switch is in progress in thread mode (this verb is
    /// legal from the wake's own interrupt handler, and a switch parks
    /// SYSCLK on the HSI16 for a moment on its way).
    ///
    /// A CRYSTAL'S FAILURE ENDS IT WHERE THE SILICON IS, AND TRUE: the
    /// program goes on at the rate on record until follow_failure().
    ///  - A failure not followed yet (state() failed): no root is entered,
    ///    a crystal that died waited for by nobody. The record is read
    ///    against the silicon once more (SWS, the PLL's figures, HPRE) and
    ///    written again where they differ: a SYSCLK the failure had left
    ///    running, on the PLL over the HSI16, is on the HSI16 after a Stop.
    ///  - One that lands inside: the entry ends on the HSI16 (end_on_hsi()).
    /// False is left to a bounded wait that ran out with no failure raised:
    /// the security system watches from HSERDY on (7.2.9).
    static bool restore() {
        if (switching_) {
            return true;
        }
        if constexpr (crystal_in_pack) {
            if (failed_) {
                if (tree_hclk() != hz_) {
                    record_fall();
                    users_commit_tick<Users...>(hz_);
                }
            } else if (Rcc::sysclk_status() != rate_source_[idx_]) {
                const SwitchWindow window;   // unsettled to the return (rate_settled())
                const bool ok = enter(idx_);
                if (failed_) {
                    end_on_hsi();
                } else if (!ok) {
                    return false;
                }
            }
            stopped_ = false;   // the record names the silicon's rate again
            return true;
        }
        if (failed_ || Rcc::sysclk_status() == rate_source_[idx_] || enter(idx_)) {
            stopped_ = false;   // the record names the silicon's rate again
            return true;
        }
        return false;
    }
    /// A switch is in progress: commit() from its first store to its
    /// return, or an entry's sequence (init(), restore(),
    /// follow_failure(), the park).
    static bool switching() { return switching_; }

    // ---- the failure of the crystal -------------------------------------------------------

    /// The position of the rate the clock security system falls to - the
    /// HSI16, the pack's first `hsi` rate - in the pack, which every pack
    /// names.
    static constexpr uint8_t fallback_index() {
        for (uint8_t i = 0; i < rate_count; ++i) {
            if (rate_source_[i] == SysclkSource::hsi) {
                return i;
            }
        }
        return rate_count;
    }

    /**
     * The clock security system's interrupt body: the program's NMI handler
     * calls it (through the power manager's failure_isr(), util/power.hpp),
     * for a program that armed the system (Rcc::css_arm()) over a pack that
     * runs the HSE. True when the security system was the reason - its flag
     * stood and is cleared (7.2.9: "The NMI is executed indefinitely unless
     * the CSS interrupt pending bit is cleared") - and false otherwise, the
     * caller's to handle.
     *
     * By the time it runs the silicon has disabled the HSE and, where the
     * HSE drove SYSCLK directly or through the PLL, switched SYSCLK to the
     * HSI16 and disabled that PLL (7.2.9); where it did not - inside a
     * switch, the HSE started and SYSCLK still the HSI16 - nothing else
     * moved. The range, HPRE and the flash latency are as they were. The
     * body reads the silicon (record_fall()) and records the fall - the
     * state `failed`,
     * HCLK as the tree holds it, the index of the pack's smallest rate at
     * or above it - and reloads the kernel tick where it rides the core
     * clock (the users marked `clock_tick`), so kernel time neither races
     * nor crawls. The record moves rate_changes(), so a delay_us() the
     * handler interrupted starts its wait again at the rate fallen to
     * (cortexm/delay.hpp). Everything else is follow_failure()'s, in main
     * context: a non-maskable handler can cut a register sequence inside a
     * masked section.
     *
     * `Css` is where the security system's flag is read and cleared: Rcc,
     * the silicon's CSSF and CSSC, in every program. A suite that stages a
     * fall by hand - SYSCLK moved to the HSI16 and the crystal stopped, as
     * 7.2.9 does, with no failure to raise the flag - names a type whose
     * css_failed() answers true and whose clear_css() clears nothing, and
     * so runs this body whole (test_stm32g4_clock's letter h).
     */
    template <typename Css = Rcc>
    [[gnu::always_inline]] static bool failure_isr() {
        static_assert((Rs::uses_hse || ...),
                      "brio DynamicClock: the failure body watches the HSE, and no rate of the pack runs it");
        if (!Css::css_failed()) {
            return false;
        }
        Css::clear_css();
        failed_ = true;
        record_fall();
        users_commit_tick<Users...>(hz_);
        return true;
    }

    /// The forced commit after a failure, in main context: the pack's
    /// HSI16 rate entered (it waits for the HSI16 alone), then every user
    /// moved to that rate with no prepare() (util/clock.hpp's
    /// users_fail_over(): a user's fail_over() where it has one, ending
    /// what it had in flight, its commit() otherwise), the state back to
    /// what it was before the fall. `done` when the rate was entered and
    /// every user follows; `failed` when a bounded wait of the entry ran
    /// out (the clock is then parked on the HSI16, park()) or a user
    /// cannot; `refused`, nothing done, when there was no failure to
    /// follow. A declaring program's power manager calls it from its next
    /// dispatch (util/power.hpp).
    static RateChange follow_failure() {
        if (!failed_) {
            return RateChange::refused;
        }
        pending_ = no_rate;
        const bool entered = enter(fallback_index());
        if (!entered) {
            park();
        }
        const bool all = users_fail_over<false, Users...>(hz_);
        failed_ = false;
        return all && entered ? RateChange::done : RateChange::failed;
    }

private:
    static constexpr uint8_t no_rate = 0xFFu;
    static constexpr uint32_t rate_hz_[rate_count] = {Rs::hz...};
    static constexpr bool rate_crystal_[rate_count] = {Rs::uses_hse...};
    /// Whether a rate of the pack runs on the HSE. Without one no entry
    /// starts it, so no failure can land inside an entry, and the code that
    /// answers one is not compiled.
    static constexpr bool crystal_in_pack = (Rs::uses_hse || ...);
    static constexpr SysclkSource rate_source_[rate_count] = {Rs::sysclk_source...};
    static constexpr PowerRegime rate_regime_[rate_count] = {Rs::regime...};
    static constexpr uint8_t rate_ws_[rate_count] = {Rs::wait_states...};

    /// Where a switch lands when neither the rate asked nor the rate left
    /// would take: the pack's HSI16 rate (every pack names it, a rule of
    /// the pack); failing that, the HSI16 parked (park()) under the same
    /// index, so the index the clock keeps - what restore() puts back and
    /// delay_us() dispatches on - is the rate the silicon runs. A return
    /// whose switch wait ran out has still written SW at the HSI16, so
    /// SYSCLK goes there the moment the switch completes.
    static void land() {
        if (enter(fallback_index())) {
            return;
        }
        park();
    }
    /// The HSI16 undivided as SYSCLK with the PLL off, the range and the
    /// latency left where they are: the state every switch passes through
    /// (Clock's own first step), waiting for nothing but the HSI16. The
    /// latency in force is never below the HSI16's need in the range in
    /// force: every rate keeps the floor (Clock::wait_states), and a
    /// sequence that stopped half-way stopped before lowering it.
    static void park() {
        const bool outer = switching_;   // commit()'s window, kept
        switching_ = true;
        (void)R0::to_hsi();
        hz_ = hsi_hz;
        idx_ = fallback_index();
        changes_ = changes_ + 1u;
        switching_ = outer;
    }

    /// The position whose rate is the smallest at or above `hz`, or the
    /// fastest when none is: what delay_us() dispatches on after a fall,
    /// so a delay waits as long as asked or longer, never shorter.
    static constexpr uint8_t index_at_or_above(uint32_t hz) {
        uint8_t best = rate_count;
        uint8_t fastest = 0;
        for (uint8_t i = 0; i < rate_count; ++i) {
            if (rate_hz_[i] >= hz && (best == rate_count || rate_hz_[i] < rate_hz_[best])) {
                best = i;
            }
            if (rate_hz_[i] > rate_hz_[fastest]) {
                fastest = i;
            }
        }
        return best < rate_count ? best : fastest;
    }

    /// HCLK as the tree holds it: SWS decoded (7.4.3) - the HSI16's
    /// 16 MHz, the HSE at the pack's rate, the PLL's R from PLLSRC's root
    /// over M, times N, over R (7.4.4) - then HPRE, whether the security
    /// system's switch, or a switch it interrupted at its AHB /2 step, left
    /// it there. Reads alone.
    [[gnu::always_inline]] static uint32_t tree_hclk() {
        uint32_t sysclk = hsi_hz;
        switch (Rcc::sysclk_status()) {
            case SysclkSource::hse: sysclk = hse_hz != 0u ? hse_hz : hsi_hz; break;
            case SysclkSource::pll: {
                const uint8_t s = Rcc::pll_source();
                const uint32_t in = s == 3u ? hse_hz : (s == 2u ? hsi_hz : 0u);
                const PllConfig c = Rcc::pll_config();
                if (in != 0u && c.r != 0u) {
                    sysclk = static_cast<uint32_t>(static_cast<uint64_t>(in / c.m) * c.n / c.r);
                }
                break;
            }
            default: break;   // the HSI16
        }
        static constexpr uint16_t hpre_div[8] = {2u, 4u, 8u, 16u, 64u, 128u, 256u, 512u};
        const uint32_t hpre = (RCC->CFGR & RCC_CFGR_HPRE) >> RCC_CFGR_HPRE_Pos;
        return (hpre & 0x8u) != 0u ? sysclk / hpre_div[hpre & 0x7u] : sysclk;
    }
    /// The fall's record: that HCLK, and index_at_or_above()'s index for
    /// it. Legal in the NMI: reads and three stores of the clock's own.
    static void record_fall() {
        const uint32_t hclk = tree_hclk();
        hz_ = hclk;
        idx_ = index_at_or_above(hclk);
        changes_ = changes_ + 1u;
    }

    /// The last act of init(), init(hz), commit() and restore() when the
    /// failure body ran inside them: the HSI16 as SYSCLK undivided with the
    /// PLL off (Clock's own first step, whose AHB /2 holds a switch off a
    /// fast PLL, 7.2.7), the crystal stopped, then the record read again
    /// from the silicon, and the tick told. Needed because a sequence goes
    /// on after the failure, and the security system moves SYSCLK and stops
    /// the PLL only where the HSE already fed the system clock (7.2.9). One
    /// that lands ahead of the sequence's HSEON is answered by a crystal
    /// started again and its root entered behind the failure; one that lands
    /// between the sequence's last look at HSERDY and its SW store leaves SW
    /// naming a PLL with no input.
    ///
    /// The HSE is stopped last, once nothing uses it (7.4.1: HSEON "cannot
    /// be reset if the HSE oscillator is used directly or indirectly as the
    /// system clock"); with it stopped the detector has nothing left to
    /// fail, so the record read after it stands. The range, the boost bit
    /// and the flash latency stay as the sequence had them until
    /// follow_failure() enters the HSI16's rate: every rate keeps the
    /// HSI16's floor in its own range (Clock::wait_states), and none is
    /// computed from the record, which the body may have written in between.
    /// Main context, or the handler that called restore(), with failed_ set;
    /// the waits are bounded.
    static void end_on_hsi() {
        (void)R0::to_hsi();
        Rcc::hse_enable(false, false);
        record_fall();
        users_commit_tick<Users...>(hz_);
    }
    /// commit()'s end over a failure: end_on_hsi(). A pack no rate of which
    /// runs the HSE never comes here - failure_isr(), which alone records
    /// one, refuses to compile - and its branch keeps end_on_hsi() out of
    /// its image.
    [[gnu::always_inline]] static void end_fallen_switch() {
        if constexpr (crystal_in_pack) {
            end_on_hsi();
        } else {
            record_fall();
            users_commit_tick<Users...>(hz_);
        }
    }

    static ClockReady prepare_rate(uint8_t i) {
        pending_ = no_rate;
        if (i >= rate_count || !users_serve<Users...>(rate_hz_[i])) {
            return ClockReady::cannot;
        }
        const ClockReady r = users_prepare<Users...>(rate_hz_[i]);
        if (r == ClockReady::ready) {
            pending_ = i;
        }
        return r;
    }

    static RateChange finish(ClockReady r) {
        if (r == ClockReady::ready) {
            return commit();
        }
        return r == ClockReady::busy ? RateChange::busy : RateChange::refused;
    }

    /// The boot's entry, init()'s and init(hz)'s: no root entered over a
    /// failure nobody has followed, and the failure asked after the entry,
    /// whose record the body may have written before or after the entry's.
    static bool boot(uint8_t i) {
        if constexpr (crystal_in_pack) {
            const SwitchWindow window;   // unsettled to the return (rate_settled())
            const bool ok = !failed_ && boot_rate(i);
            if (failed_) {
                end_on_hsi();
                return false;
            }
            return ok;
        } else {
            return boot_rate(i);
        }
    }

    /// The rate's own sequence, and its init(): those of a clock whose
    /// crystal may have failed where the pack has one (apply_after_fall()).
    template <typename R>
    [[gnu::always_inline]] static bool sequence_of() {
        if constexpr (crystal_in_pack) {
            return R::apply_after_fall();
        } else {
            return R::apply();
        }
    }
    template <typename R>
    [[gnu::always_inline]] static bool boot_sequence() {
        if constexpr (crystal_in_pack) {
            if (!R::apply_after_fall()) {
                return false;
            }
            FlashAccel::fetch(FlashFetch{});
            return true;
        } else {
            return R::init();
        }
    }

    /// The boot at rate i: the mirror first, then the rate's own init().
    static bool boot_rate(uint8_t i) {
        bool ok = false;
        uint8_t k = 0;
        ((k == i ? (hz_ = Rs::hz, idx_ = k, changes_ = changes_ + 1u, ok = boot_sequence<Rs>(), true) : (++k, false)) ||
         ...);
        return ok;
    }

    /// Dispatch by position: a fold over the pack that stops at the i-th
    /// member (no table, no RAM).
    static bool enter(uint8_t i) {
        bool ok = false;
        uint8_t k = 0;
        ((k == i ? (ok = enter_rate<Rs>(k), true) : (++k, false)) || ...);
        return ok;
    }

    /// The switch for one rate of the pack: its own sequence (Clock's
    /// apply()). The mirror is written FIRST, so that a delay_us
    /// dispatching on the index agrees from the first instruction after
    /// the switch; a failed sequence returns false and the mirror then
    /// names what was ASKED, which the caller corrects by the next entry.
    template <typename R>
    static bool enter_rate(uint8_t i) {
        const bool outer = switching_;   // commit()'s window, kept
        switching_ = true;
        hz_ = R::hz;
        idx_ = i;
        changes_ = changes_ + 1u;
        const bool ok = sequence_of<R>();
        switching_ = outer;
        return ok;
    }

    /// The rate record, hz() and rate_index(): written by every switch's
    /// entry and by the crystal's failure body, which runs from the
    /// non-maskable interrupt and so lands between any two instructions
    /// of main context or of a handler. Volatile, so that every read is
    /// a load of the word as it stands: a plain word lets the compiler
    /// keep a load made before the body wrote it. Each is one aligned
    /// access, so a load sees one side of a store; a reader that needs
    /// the two of one moment reads them between two reads of
    /// rate_changes(), as cortexm/delay.hpp's wait does.
    static inline volatile uint32_t hz_ = rate_hz_[0];
    static inline volatile uint8_t idx_ = 0;
    /// rate_changes(): moved with every write of hz_ and idx_. Volatile, so
    /// that a wait's poll loads it each turn; one word, so a load sees
    /// either side of a store. The failure body's increment can cut a
    /// switch's in main context and be lost in it, which no reader minds:
    /// a wait compares the count with the value it read itself, and every
    /// context that moves the rate under a wait finishes its increment
    /// before the wait polls again.
    static inline volatile uint32_t changes_ = 0;
    static inline uint8_t pending_ = no_rate;
    /// The state, one byte per fact: the failure body runs as the NMI
    /// handler, which no critical section keeps out, so neither side
    /// read-modify-writes a byte the other writes. running_ is main
    /// context's alone; failed_ is set by the body and cleared by
    /// follow_failure(), with the HSE stopped by then - by the security
    /// system (7.2.9), or by end_on_hsi() where an entry had started it
    /// again - so the detector has nothing to fail.
    static inline volatile bool running_ = false;
    static inline volatile bool failed_ = false;
    /// Main context's and restore()'s, which the switch's own flag keeps
    /// apart.
    static inline volatile bool switching_ = false;
    /// A Stop armed and the rate not yet put back: set by stop_armed() in
    /// main context, cleared by restore() (main context, or the wake's
    /// handler) once SYSCLK runs the recorded rate again - plain stores on
    /// both sides, no read-modify-write.
    static inline volatile bool stopped_ = false;
    /// A commit()'s, a boot's or a restore()'s window: switching_ from its first store to whichever
    /// return it takes, so the record is never read as settled between a
    /// failed entry and the way back, or before the landing.
    struct SwitchWindow {
        SwitchWindow() { switching_ = true; }
        ~SwitchWindow() { switching_ = false; }
        SwitchWindow(const SwitchWindow&) = delete;
        SwitchWindow& operator=(const SwitchWindow&) = delete;
    };
};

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
 * clock - PCLK2, which is HCLK at every rate of this stratum - free over
 * 16 bits. It takes no clock type and keeps no rate: it counts the HCLK
 * in force, under a fixed Clock or a DynamicClock alike; a switch is a
 * power manager's round, run by the kernel between two dispatches, so it
 * never falls inside a count, which runs to its end with interrupts
 * masked.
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

/**
 * LseCounter: the LSE crystal's periods counted by a timer, a stopwatch in
 * steps of 30.5 us that no change of the core clock moves - for a suite
 * that times a span across one (a crystal's fall staged by hand).
 *
 *   brio::LseCounter::start();                   // the LSE running (Rcc::lse_ready())
 *   const uint16_t a = brio::LseCounter::now();
 *   // ... the span ...
 *   const uint16_t periods = static_cast<uint16_t>(brio::LseCounter::now() - a);   // under 2 s
 *   brio::LseCounter::stop();
 *
 * It BORROWS TIM15: the timer's input TI1 is the LSE (TIM15_TISEL.TI1SEL =
 * 1, tim_ti1_in1, RM0440 table 305), and the slave mode controller in
 * external clock mode 1 on the filtered input (TIM15_SMCR SMS = 0111, TS =
 * 00101, 31.7.3) steps the counter at each rising edge, free over 16 bits:
 * a wrap every 2 s. Each edge is resynchronised to the timer's kernel
 * clock, PCLK2, which is HCLK at every rate of this stratum, so the count
 * is the LSE's whatever HCLK runs at, as long as HCLK stays above twice the
 * LSE (every rate does, by three orders of magnitude). A span read as the
 * difference of two counts is right within one period at each end: the
 * two reads fall anywhere inside the periods they land in. stop() resets
 * TIM15 and puts its clock gate back as start() found it.
 */
struct LseCounter {
    LseCounter() = delete;

    static void start() {
        gate_was_on_ = (RCC->APB2ENR & RCC_APB2ENR_TIM15EN) != 0u;
        Rcc::apb2_clock(RCC_APB2ENR_TIM15EN, true);
        Rcc::apb2_reset(RCC_APB2RSTR_TIM15RST);
        TIM15->PSC = 0u;
        TIM15->ARR = 0xFFFFu;
        TIM15->TISEL = 1u << TIM_TISEL_TI1SEL_Pos;   // tim_ti1_in1: the LSE
        TIM15->CCMR1 = 1u << TIM_CCMR1_CC1S_Pos;     // IC1 on TI1, no filter
        TIM15->CCER = 0u;                            // rising edges
        TIM15->SMCR = (5u << TIM_SMCR_TS_Pos) | (7u << TIM_SMCR_SMS_Pos);   // TI1FP1, external clock mode 1
        TIM15->EGR = TIM_EGR_UG;
        TIM15->CR1 = TIM_CR1_CEN;
    }

    /// The count of LSE edges since start(), modulo 2^16. One load.
    static uint16_t now() { return static_cast<uint16_t>(TIM15->CNT); }

    static void stop() {
        TIM15->CR1 = 0u;
        Rcc::apb2_reset(RCC_APB2RSTR_TIM15RST);
        Rcc::apb2_clock(RCC_APB2ENR_TIM15EN, gate_was_on_);
    }

private:
    static inline bool gate_was_on_ = false;
};

} // namespace brio
