/*
 * clock.hpp
 *
 * The STM32H5's clock for a program: the one place the system clock's
 * rate is stated, and the task that brings the chip to that rate. A
 * program names its rate as a type and calls init() first thing in
 * main():
 *
 *     using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000,
 *                                  8'000'000>;      // PLL1 on an 8 MHz crystal
 *     constexpr SysClock clock;
 *     const bool clock_ok = SysClock::init();      // false: a root did not come up
 *
 * Every driver then takes `clock` (an empty tag object of the type) in its
 * own init and derives its divisors from the rates the type states - `hz`,
 * and `apb_hz(clock, bus)` for a peripheral's bus - never from the
 * hardware, which is why init() comes first: a driver set up while the
 * chip still runs at its reset rate is wrong by the ratio of the rates,
 * and nothing refuses it. The model is docs/design/clock.md, the
 * reference docs/stm32h5/clock.md.
 *
 * Who calls what. Clock::init() is a main-context verb: it masks
 * interrupts only inside the change of voltage scale (stm32h5/pwr.hpp),
 * and each of its waits on a ready flag or on SWS is bounded by
 * Rcc::ready_spins and turns into a false answer. init() may be called
 * again with another Clock type - it starts by parking the system on the
 * HSI, so it works from any state the tree is in, not only from the reset
 * state - but every driver set up for the old rate is then wrong until
 * set up again: a rate change with its users rebased is a DynamicClock's
 * business, which this stratum does not have yet (docs/stm32h5/clock.md,
 * "Not covered yet"). The Rcc verbs are register accessors with no guard
 * of their own: setup verbs, and a read-modify-write of a register another
 * context also writes is the caller's to serialize. LseRuler is an
 * instrument for a suite and says what it borrows.
 *
 * The header is the STM32H5 clock tree (RCC, RM0481 ch. 11) in the two
 * layers every brio target uses (docs/design/clock.md):
 *
 *  Resources - monostates (all-static types with no instances):
 *    Rcc       the HSI with its divider, the CSI, the HSE (crystal or
 *              bypass, analog or digital), PLL1 (configure, start, lock),
 *              the SYSCLK switch with its status readback, the AHB/APB
 *              prescalers, the peripheral clock enables and resets, the
 *              kernel clock multiplexers, the LSE, SysTick's clock select
 *    (the regulator's voltage scale is stm32h5/pwr.hpp's, the flash
 *    latency stm32h5/flash.hpp's, the instruction cache
 *    stm32h5/icache.hpp's: one chapter, one owner)
 *    LseRuler  the core clock counted against the LSE crystal, for a
 *              suite that measures a rate against an independent ruler
 *
 *  Task - what an application names:
 *    Clock<source, hz, hse_hz, hse_mode>   the static main clock: one
 *              constexpr truth `hz` every driver derives from (there is no
 *              F_CPU in this build); init() composes the resources and
 *              reports whether the requested root runs.
 *
 * THE CLOCK MODEL. One SYSCLK, an AHB prescaler (HPRE) below it, three
 * APB prescalers below that, and an enable bit per peripheral that gates
 * its bus clock. Every bus of this family has the same 250 MHz ceiling as
 * the core (11.4: "the maximum frequency of the AHB and APB domains is
 * 250 MHz"), so the task keeps EVERY prescaler at 1: HCLK = PCLK1 = PCLK2
 * = PCLK3 = SYSCLK = `hz`, at every rate, and `apb_hz()` answers `hz`. A
 * peripheral with a kernel-clock multiplexer (the USARTs among them) runs
 * on its bus clock unless its own driver selects another source.
 *
 * THE ORDER, from RM0481 7.3.4, 10.7.2 and 11.4.8, and the facts that
 * decide it:
 *   0. the flash latency is raised to its maximum, five wait states:
 *      enough for every rate at every scale, so nothing below can outrun
 *      the flash (7.3.4: the latency rises before the rate);
 *   1. the HSI on and the system switched to it (a no-op from reset): the
 *      HSI is up within microseconds, and with SYSCLK on it PLL1, the HSI
 *      divider and the scale may all be written - PLL1 cannot be turned
 *      off while it is SYSCLK (11.8.1), HSIDIV is ignored while the HSI
 *      feeds an enabled PLL (11.8.1), and a scale falls only after the
 *      rate has fallen (10.11.5);
 *   2. PLL1 off and its ready flag low;
 *   3. HSIDIV for the target (8, 16, 32 or 64 MHz; 32 for every target but
 *      an `hsi` one), HSIDIVF waited for;
 *   4. the voltage scale for the target - VOS3 up to 100 MHz, VOS0 above,
 *      never VOS1 or VOS2 (ES0565 2.2.18, stm32h5/pwr.hpp says why) - in
 *      SRAM with interrupts masked;
 *   5. the target's root: the HSE (its bypass bits written while it is
 *      off, 11.8.1) or the CSI, waited for;
 *   6. PLL1 configured while off and started: source, input divider M and
 *      the input range RGE, the VCO range, DIVN and DIVP, integer mode,
 *      the P output enabled and Q and R disabled (11.4.5, 11.8.7,
 *      11.8.10), then PLL1ON and PLL1RDY;
 *   7. the AHB and APB prescalers at 1, then the switch, and SWS read back
 *      (11.4.8: the switch takes effect when the target is ready);
 *   8. the flash latency lowered to the target's band (7.3.4: after the
 *      rate) with the prefetch on wherever there is a wait state;
 *   9. the roots the target does not use turned off - the HSE, the CSI;
 *      the HSI is kept on (it is the clock a Stop wakes on and a kernel
 *      clock a driver may select);
 *  10. the instruction cache enabled (stm32h5/icache.hpp), unless the
 *      caller passes IcacheMode::off.
 *
 * THE PLL RATIO is searched at compile time under 11.4.5 and DS14258
 * tables 48 and 49: the reference (the root over M, M in 1..63) in 2..16
 * MHz for the wide VCO (128..560 MHz) - tried first, smallest M first, so
 * the largest reference the window allows - or in 1..2 MHz for the medium
 * VCO (150..420 MHz, an output of 210 MHz at most at VOS0 and 88 MHz at
 * VOS3, DS14258 table 49), tried only where the wide range has no ratio;
 * DIVN in 4..512; DIVP
 * even, 2..128 ("for PLL1, DIVP can only take odd values" of the
 * register: an even division); an exact ratio or a compile error naming
 * the rule. 250 MHz from an 8 MHz crystal is M = 2, N = 125, P = 2: a
 * 4 MHz reference, a 500 MHz VCO.
 *
 * What is built: `hsi` (the HSI through its divider: 64, 32, 16 or 8 MHz;
 * 32 MHz is the reset state), `csi` (4 MHz), `hse` (the crystal or the
 * bypassed clock undivided), and `pll_hsi`, `pll_csi`, `pll_hse` (PLL1's P
 * output from either root, the HSI at 32 MHz). PLL2 and PLL3, PLL1's Q and
 * R outputs, the fractional mode, the HSI48, the AHB prescaler and the
 * MCO outputs are not this task's (docs/stm32h5/clock.md says why for
 * each). The AHB prescaler is not built, so an `hsi` rate HSIDIV alone
 * cannot make (anything but 64, 32, 16 or 8 MHz) does not compile.
 *
 * Facts that shape the code (RM0481 11.4, 11.8; ES0565 Rev 9):
 *  - out of reset the system runs on the HSI with HSIDIV = /2, 32 MHz, at
 *    VOS3 with FLASH_ACR.LATENCY 3 (RCC_CR 0x0000002B and FLASH_ACR 0x13
 *    read on both bench chips; 11.4 says "configured at 32 MHz". 7.3.4's
 *    prose says the flash is clocked "by the 64 MHz HSI" after power-on:
 *    the register and the measured rate say 32, docs/stm32h5/clock.md);
 *  - the HSE takes a crystal or an external clock of 4..50 MHz (DS14258
 *    table 42 and the external clock's table); HSEBYP and HSEEXT are
 *    written only while the HSE is off (11.8.1);
 *  - ES0565 2.2.3 (revision A only): the HSE does not oscillate with a
 *    crystal. Not the bench chips' revision (X); a revision-A part would
 *    answer init() with false at the HSE's ready wait, which is the
 *    answer;
 *  - ES0565 2.2.27 (every revision): PLL1PEN is unprotected while PLL1P
 *    is SYSCLK, and clearing it then deadlocks the system. Nothing here
 *    writes PLL1CFGR while PLL1 runs, and every configuration written
 *    keeps PLL1PEN set;
 *  - ES0565 2.2.17 (every revision): the LSE's lowest drive (LSEDRV = 00,
 *    the reset value) is not functional; LseDrive has no such member and
 *    Rcc::lse_enable() writes the drive before LSEON;
 *  - ES0565 2.2.1: on the LQFP packages the LSE may be disturbed when PC13
 *    toggles - the user key of both bench boards sits on PC13, so a
 *    measurement against the LSE is taken with the key untouched;
 *  - 11.4.16: a peripheral's registers may be accessed only two bus-clock
 *    cycles after its enable bit is set; every enable verb below reads
 *    the register back, a load that takes longer than that at the
 *    undivided bus rates this task keeps.
 */
#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "stm32h5/device_tables.hpp"
#include "stm32h5/flash.hpp"
#include "stm32h5/icache.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pwr.hpp"
#include "util/clock.hpp"

namespace brio {

// ---- vocabulary -------------------------------------------------------------------

/// RCC_CFGR1.SW / SWS encodings (11.8.5).
enum class SysclkSource : uint8_t { hsi = 0, csi = 1, hse = 2, pll1 = 3 };

/// The root a Clock task runs SYSCLK from.
enum class ClockSource : uint8_t {
    hsi,        ///< the HSI through HSIDIV: 64, 32 (the reset state), 16 or 8 MHz
    csi,        ///< the CSI, 4 MHz
    hse,        ///< the HSE root undivided (crystal or bypass)
    pll_hsi,    ///< PLL1 fed by the HSI at 32 MHz
    pll_csi,    ///< PLL1 fed by the CSI
    pll_hse,    ///< PLL1 fed by the HSE
};

/// How the HSE pins are used (11.8.1): a crystal between OSC_IN and
/// OSC_OUT, an external analog clock into OSC_IN (HSEBYP), or an external
/// digital clock (HSEBYP with HSEEXT).
enum class HseMode : uint8_t { crystal, bypass, bypass_digital };

inline constexpr uint32_t hsi_undivided_hz = 64'000'000u;
inline constexpr uint32_t hsi_reset_hz = 32'000'000u;
inline constexpr uint32_t csi_hz = 4'000'000u;
inline constexpr uint32_t hse_min_hz = 4'000'000u;
inline constexpr uint32_t hse_max_hz = 50'000'000u;

/// RCC_CR.HSIDIV for an HSI rate: 0 for 64 MHz, 1 for 32, 2 for 16, 3 for
/// 8 (11.8.1); 0xFF for a rate the divider cannot make.
constexpr uint8_t hsidiv_code_for(uint32_t hz) {
    switch (hz) {
        case 64'000'000u: return 0;
        case 32'000'000u: return 1;
        case 16'000'000u: return 2;
        case 8'000'000u: return 3;
        default: return 0xFFu;
    }
}

/// PLL1's integer configuration (11.8.7, 11.8.10). `m == 0` means "no
/// configuration". `rge` is PLL1RGE's code for the reference, `medium` the
/// VCO range (PLL1VCOSEL).
struct Pll1Config {
    uint8_t m = 0;
    uint16_t n = 0;
    uint8_t p = 0;
    uint8_t rge = 0;
    bool medium = false;
};

inline constexpr uint32_t pll_wide_ref_min_hz = 2'000'000u;
inline constexpr uint32_t pll_wide_ref_max_hz = 16'000'000u;
inline constexpr uint32_t pll_wide_vco_min_hz = 128'000'000u;
inline constexpr uint32_t pll_wide_vco_max_hz = 560'000'000u;
inline constexpr uint32_t pll_medium_ref_min_hz = 1'000'000u;
inline constexpr uint32_t pll_medium_ref_max_hz = 2'000'000u;
inline constexpr uint32_t pll_medium_vco_min_hz = 150'000'000u;
inline constexpr uint32_t pll_medium_vco_max_hz = 420'000'000u;
/// The medium VCO's output ceiling by scale (DS14258 table 49): 210 MHz
/// at VOS0, 88 MHz at VOS3 - the two scales the clock task uses, VOS3 for
/// every rate up to 100 MHz (stm32h5/pwr.hpp).
inline constexpr uint32_t pll_medium_out_max_hz = 210'000'000u;
inline constexpr uint32_t pll_medium_out_max_vos3_hz = 88'000'000u;
inline constexpr uint32_t pll_vos3_max_hz = 100'000'000u;

/// PLL1RGE for a reference (11.8.7): 00 1..2 MHz, 01 2..4, 10 4..8, 11
/// 8..16 - a reference on a boundary takes the range above it.
constexpr uint8_t pll_rge_for(uint32_t ref_hz) {
    return ref_hz < 2'000'000u ? 0u : (ref_hz < 4'000'000u ? 1u : (ref_hz < 8'000'000u ? 2u : 3u));
}

/// The exact integer ratio for `out_hz` from an `in_hz` root, or a config
/// with m == 0 when none exists under the limits (the header comment).
constexpr Pll1Config pll1_config_for(uint32_t in_hz, uint32_t out_hz) {
    for (uint8_t pass = 0; pass < 2; ++pass) {
        const bool medium = pass == 1;
        if (medium && out_hz > (out_hz <= pll_vos3_max_hz ? pll_medium_out_max_vos3_hz
                                                            : pll_medium_out_max_hz)) {
            break;
        }
        const uint32_t ref_min = medium ? pll_medium_ref_min_hz : pll_wide_ref_min_hz;
        const uint32_t ref_max = medium ? pll_medium_ref_max_hz : pll_wide_ref_max_hz;
        const uint32_t vco_min = medium ? pll_medium_vco_min_hz : pll_wide_vco_min_hz;
        const uint32_t vco_max = medium ? pll_medium_vco_max_hz : pll_wide_vco_max_hz;
        for (uint8_t m = 1; m <= 63; ++m) {
            if (in_hz % m != 0u) {
                continue;
            }
            const uint32_t ref = in_hz / m;
            if (ref < ref_min || ref > ref_max) {
                continue;
            }
            for (uint32_t p = 2; p <= 128u; p += 2u) {
                const uint64_t vco = static_cast<uint64_t>(out_hz) * p;
                if (vco < vco_min || vco > vco_max || vco % ref != 0u) {
                    continue;
                }
                const uint64_t n = vco / ref;
                if (n < 4u || n > 512u) {
                    continue;
                }
                return Pll1Config{m, static_cast<uint16_t>(n), static_cast<uint8_t>(p),
                                  medium ? uint8_t{0} : pll_rge_for(ref), medium};
            }
        }
    }
    return Pll1Config{};
}

/// What a rate needs from the regulator and the flash: the scale and the
/// wait states. `known == false` where the ladder does not reach the rate
/// or the class's manual was not read.
struct RateRegime {
    bool known = false;
    VoltageScale scale = VoltageScale::vos3;
    uint8_t wait_states = 0;
};

/// The two-scale policy (VOS3 to 100 MHz, VOS0 above; stm32h5/pwr.hpp)
/// over table 48's bands. On a class whose manual was not read, the reset
/// rate alone, at the reset scale and latency.
constexpr RateRegime regime_for(uint32_t hz) {
    constexpr SysclkLadder l = sysclk_ladder();
    if (!l.known) {
        return hz == hsi_reset_hz ? RateRegime{true, VoltageScale::vos3, 3} : RateRegime{};
    }
    const bool low = hz <= l.vos3_hz;
    if (!low && hz > l.vos0_hz) {
        return RateRegime{};
    }
    const uint32_t* bands = low ? l.vos3_band_hz : l.vos0_band_hz;
    for (uint8_t ws = 0; ws < 6; ++ws) {
        if (bands[ws] != 0u && hz <= bands[ws]) {
            return RateRegime{true, low ? VoltageScale::vos3 : VoltageScale::vos0, ws};
        }
    }
    return RateRegime{};
}

/// The APB buses (11.4). Every one runs at HCLK under this task.
enum class ApbBus : uint8_t { apb1, apb2, apb3 };

/// The LSE oscillator's drive (RCC_BDCR.LSEDRV, 11.8.45). The lowest
/// drive, the register's reset value, is missing on purpose: ES0565
/// 2.2.17 forbids it.
enum class LseDrive : uint8_t { medium_low = 1, medium_high = 2, high = 3 };

/// How the LSE pins are used (RCC_BDCR.LSEBYP and LSEEXT, 11.4.6): a
/// crystal between OSC32_IN and OSC32_OUT, or a digital clock into
/// OSC32_IN. The analog (low-swing) bypass is missing on purpose: ES0565
/// 2.2.25 says it may not work and names the digital bypass as the
/// workaround.
enum class LseMode : uint8_t { crystal, bypass_digital };

/// SysTick's external clock (RCC_CCIPR4.SYSTICKSEL, 11.8.43). The kernel
/// ticker counts the processor clock instead and never reads this.
enum class SysTickClock : uint8_t { hclk_div8 = 0, lsi = 1, lse = 2 };

// ---- the RCC resource -------------------------------------------------------------

/// The reset and clock control block as a monostate resource.
struct Rcc {
    Rcc() = delete;

    /// Bounded waits on a ready flag: the HSI and the CSI are ready in
    /// microseconds, a crystal in about 2 ms (DS14258 table 42's tSU(HSE)),
    /// PLL1 in 100 us at most (table 48's tLOCK). A poll is about ten
    /// instructions around a peripheral load, some 10 to 20 cycles, so a
    /// million polls is a fault's bound, not a start's: about 0.3 to 0.6 s
    /// on the HSI at 32 MHz, where most of init()'s waits run, and 1 to
    /// 2.5 s at the 8 MHz the slowest `hsi` target leaves it at.
    static constexpr uint32_t ready_spins = 1'000'000u;

    // ---- HSI and its divider (11.4.2, 11.8.1) ------------------------------------
    static void hsi_enable(bool on) { bit(RCC->CR, RCC_CR_HSION, on); }
    static bool hsi_ready() { return (RCC->CR & RCC_CR_HSIRDY) != 0u; }
    static bool hsi_wait_ready() { return wait(RCC->CR, RCC_CR_HSIRDY, true); }

    /// HSIDIV's code (0 = /1 .. 3 = /8) and the rate it gives.
    static uint8_t hsi_divider_code() {
        return static_cast<uint8_t>((RCC->CR & RCC_CR_HSIDIV_Msk) >> RCC_CR_HSIDIV_Pos);
    }
    static uint32_t hsi_hz() { return hsi_undivided_hz >> hsi_divider_code(); }

    /// Write HSIDIV and wait for HSIDIVF: false when the new ratio does not
    /// propagate - which is also what the silicon does while the HSI feeds
    /// an enabled PLL (11.8.1: the write is ignored).
    static bool hsi_divider(uint8_t code) {
        RCC->CR = (RCC->CR & ~RCC_CR_HSIDIV_Msk) | (static_cast<uint32_t>(code & 0x3u) << RCC_CR_HSIDIV_Pos);
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if ((RCC->CR & RCC_CR_HSIDIVF) != 0u && hsi_divider_code() == (code & 0x3u)) {
                return true;
            }
        }
        return false;
    }

    // ---- CSI (11.4.3) -------------------------------------------------------------------
    static void csi_enable(bool on) { bit(RCC->CR, RCC_CR_CSION, on); }
    static bool csi_ready() { return (RCC->CR & RCC_CR_CSIRDY) != 0u; }
    static bool csi_wait_ready() { return wait(RCC->CR, RCC_CR_CSIRDY, true); }

    // ---- HSE (11.4.1, 11.8.1) -----------------------------------------------------------
    /// HSEBYP and HSEEXT are written before HSEON, while the HSE is off
    /// (11.8.1). A HSE already on in another mode is turned off and its
    /// ready flag waited low first; false when it does not go - it is then
    /// in use (SYSCLK, or PLL1's root with PLL1 on) and the hardware keeps
    /// it.
    static bool hse_enable(HseMode mode) {
        const uint32_t want = (mode != HseMode::crystal ? RCC_CR_HSEBYP : 0u) |
                              (mode == HseMode::bypass_digital ? RCC_CR_HSEEXT : 0u);
        if ((RCC->CR & RCC_CR_HSEON) != 0u) {
            if ((RCC->CR & (RCC_CR_HSEBYP | RCC_CR_HSEEXT)) == want) {
                return true;
            }
            RCC->CR &= ~RCC_CR_HSEON;
            if (!wait(RCC->CR, RCC_CR_HSERDY, false)) {
                return false;
            }
        }
        RCC->CR = (RCC->CR & ~(RCC_CR_HSEBYP | RCC_CR_HSEEXT)) | want;
        RCC->CR |= RCC_CR_HSEON;
        return true;
    }
    static void hse_disable() { RCC->CR &= ~RCC_CR_HSEON; }
    static bool hse_ready() { return (RCC->CR & RCC_CR_HSERDY) != 0u; }
    static bool hse_wait_ready() { return wait(RCC->CR, RCC_CR_HSERDY, true); }
    static bool hse_bypassed() { return (RCC->CR & RCC_CR_HSEBYP) != 0u; }

    // ---- PLL1 (11.4.5, 11.8.7, 11.8.10, 11.8.11) ------------------------------------------
    static void pll1_enable(bool on) { bit(RCC->CR, RCC_CR_PLL1ON, on); }
    static bool pll1_ready() { return (RCC->CR & RCC_CR_PLL1RDY) != 0u; }
    static bool pll1_wait(bool ready) { return wait(RCC->CR, RCC_CR_PLL1RDY, ready); }

    /// Write PLL1's configuration from a ratio and a root (PLL1SRC: 1 the
    /// HSI, 2 the CSI, 3 the HSE). Refused (false, nothing written) while
    /// PLL1 is on or not yet unlocked - 11.8.7 allows the writes only then -
    /// or when the ratio is empty. Integer mode (FRACEN 0, FRACN 0), the P
    /// output enabled, Q and R disabled with their dividers at the reset
    /// value.
    static bool pll1_configure(const Pll1Config& c, uint8_t src) {
        if (c.m == 0u || (RCC->CR & (RCC_CR_PLL1ON | RCC_CR_PLL1RDY)) != 0u) {
            return false;
        }
        RCC->PLL1CFGR = (static_cast<uint32_t>(src & 0x3u) << RCC_PLL1CFGR_PLL1SRC_Pos) |
                        (static_cast<uint32_t>(c.rge) << RCC_PLL1CFGR_PLL1RGE_Pos) |
                        (c.medium ? RCC_PLL1CFGR_PLL1VCOSEL : 0u) |
                        (static_cast<uint32_t>(c.m) << RCC_PLL1CFGR_PLL1M_Pos) |
                        RCC_PLL1CFGR_PLL1PEN;
        RCC->PLL1FRACR = 0u;
        RCC->PLL1DIVR = (1u << RCC_PLL1DIVR_PLL1R_Pos) | (1u << RCC_PLL1DIVR_PLL1Q_Pos) |
                        (static_cast<uint32_t>(c.p - 1u) << RCC_PLL1DIVR_PLL1P_Pos) |
                        (static_cast<uint32_t>(c.n - 1u) << RCC_PLL1DIVR_PLL1N_Pos);
        return true;
    }

    /// What PLL1's registers hold, as a ratio (`m == 0` when PLL1M is 0,
    /// the prescaler disabled).
    static Pll1Config pll1_config() {
        const uint32_t cfg = RCC->PLL1CFGR;
        const uint32_t div = RCC->PLL1DIVR;
        Pll1Config c{};
        c.m = static_cast<uint8_t>((cfg & RCC_PLL1CFGR_PLL1M_Msk) >> RCC_PLL1CFGR_PLL1M_Pos);
        c.rge = static_cast<uint8_t>((cfg & RCC_PLL1CFGR_PLL1RGE_Msk) >> RCC_PLL1CFGR_PLL1RGE_Pos);
        c.medium = (cfg & RCC_PLL1CFGR_PLL1VCOSEL) != 0u;
        c.n = static_cast<uint16_t>(((div & RCC_PLL1DIVR_PLL1N_Msk) >> RCC_PLL1DIVR_PLL1N_Pos) + 1u);
        c.p = static_cast<uint8_t>(((div & RCC_PLL1DIVR_PLL1P_Msk) >> RCC_PLL1DIVR_PLL1P_Pos) + 1u);
        return c;
    }
    static uint8_t pll1_source() {
        return static_cast<uint8_t>((RCC->PLL1CFGR & RCC_PLL1CFGR_PLL1SRC_Msk) >> RCC_PLL1CFGR_PLL1SRC_Pos);
    }

    // ---- SYSCLK (11.4.8, 11.8.5) and the prescalers (11.8.6) ------------------------------
    static void sysclk_select(SysclkSource s) {
        RCC->CFGR1 = (RCC->CFGR1 & ~RCC_CFGR1_SW_Msk) | (static_cast<uint32_t>(s) << RCC_CFGR1_SW_Pos);
    }
    static SysclkSource sysclk_status() {
        return static_cast<SysclkSource>((RCC->CFGR1 & RCC_CFGR1_SWS_Msk) >> RCC_CFGR1_SWS_Pos);
    }
    static bool sysclk_wait(SysclkSource s) {
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if (sysclk_status() == s) {
                return true;
            }
        }
        return false;
    }

    /// The AHB prescaler and the three APB prescalers at 1 - the only
    /// setting this task uses (the header comment) - keeping the bus
    /// disable bits as they are.
    static void prescalers_undivided() {
        RCC->CFGR2 &= ~(RCC_CFGR2_HPRE_Msk | RCC_CFGR2_PPRE1_Msk | RCC_CFGR2_PPRE2_Msk | RCC_CFGR2_PPRE3_Msk);
    }
    /// Whether HPRE and the three PPREs all divide by 1 (PPREx 0xx, HPRE
    /// 0xxx are division by one).
    static bool prescalers_are_undivided() {
        const uint32_t v = RCC->CFGR2;
        return (v & RCC_CFGR2_HPRE_3) == 0u && (v & RCC_CFGR2_PPRE1_2) == 0u &&
               (v & RCC_CFGR2_PPRE2_2) == 0u && (v & RCC_CFGR2_PPRE3_2) == 0u;
    }

    // ---- peripheral bus clocks and resets (11.8.19 .. 11.8.32) ----------------------------
    // One verb per register. Each enable reads the register back: 11.4.16's
    // two bus-clock cycles before the peripheral's registers may be used.
    static void ahb1_clock(uint32_t bits, bool on) { gate(RCC->AHB1ENR, bits, on); }
    static void ahb2_clock(uint32_t bits, bool on) { gate(RCC->AHB2ENR, bits, on); }
    static void apb1l_clock(uint32_t bits, bool on) { gate(RCC->APB1LENR, bits, on); }
    static void apb1h_clock(uint32_t bits, bool on) { gate(RCC->APB1HENR, bits, on); }
    static void apb2_clock(uint32_t bits, bool on) { gate(RCC->APB2ENR, bits, on); }
    static void apb3_clock(uint32_t bits, bool on) { gate(RCC->APB3ENR, bits, on); }
    static bool ahb1_clock(uint32_t bits) { return (RCC->AHB1ENR & bits) == bits; }
    static bool ahb2_clock(uint32_t bits) { return (RCC->AHB2ENR & bits) == bits; }
    static bool apb1l_clock(uint32_t bits) { return (RCC->APB1LENR & bits) == bits; }
    static bool apb1h_clock(uint32_t bits) { return (RCC->APB1HENR & bits) == bits; }
    static bool apb2_clock(uint32_t bits) { return (RCC->APB2ENR & bits) == bits; }
    static bool apb3_clock(uint32_t bits) { return (RCC->APB3ENR & bits) == bits; }

    /// A peripheral's reset pulse: set, then clear, in its RSTR register.
    static void ahb1_reset(uint32_t bits) { pulse(RCC->AHB1RSTR, bits); }
    static void ahb2_reset(uint32_t bits) { pulse(RCC->AHB2RSTR, bits); }
    static void apb1l_reset(uint32_t bits) { pulse(RCC->APB1LRSTR, bits); }
    static void apb1h_reset(uint32_t bits) { pulse(RCC->APB1HRSTR, bits); }
    static void apb2_reset(uint32_t bits) { pulse(RCC->APB2RSTR, bits); }
    static void apb3_reset(uint32_t bits) { pulse(RCC->APB3RSTR, bits); }

    // ---- kernel clock multiplexers (11.4.12, RCC_CCIPR1..5) ------------------------------
    /// Write a kernel-clock selector field: `reg` is the CCIPR's number,
    /// 1..5, `pos` and `width` the field's place, `code` the source's
    /// value from 11.8.40..11.8.44. The driver that owns the peripheral
    /// knows the field; false for a register number outside 1..5.
    static bool kernel_clock(uint8_t reg, uint32_t pos, uint32_t width, uint32_t code) {
        volatile uint32_t* r = ccipr(reg);
        if (r == nullptr) {
            return false;
        }
        const uint32_t mask = ((1u << width) - 1u) << pos;
        *r = (*r & ~mask) | ((code << pos) & mask);
        return true;
    }
    static uint32_t kernel_clock(uint8_t reg, uint32_t pos, uint32_t width) {
        volatile uint32_t* r = ccipr(reg);
        return r == nullptr ? 0u : ((*r >> pos) & ((1u << width) - 1u));
    }

    // ---- the LSE (11.4.6, 11.8.45) and SysTick's clock (11.8.43) --------------------------
    /// Start the LSE crystal: backup-domain writes enabled (PWR_DBPCR.DBP,
    /// RM0481 10.11.8), the drive written while the oscillator is off,
    /// then LSEON. It does not wait - a crystal takes about 2 s to start
    /// (DS14258's tSU(LSE)) - so the caller polls lse_ready() under its
    /// own time-out. False when the LSE already runs at another drive or
    /// bypassed (the drive and the mode are written only while it is off),
    /// and for a drive code outside 1..3 cast into the enum (ES0565
    /// 2.2.17's 00 among them); true at once when it runs at this one.
    static bool lse_enable(LseDrive drive) {
        if (static_cast<uint8_t>(drive) < 1u || static_cast<uint8_t>(drive) > 3u) {
            return false;
        }
        PWR->DBPCR |= PWR_DBPCR_DBP;
        const uint32_t readback = PWR->DBPCR;   // the write in force before the BDCR access
        (void)readback;
        const uint32_t drv = static_cast<uint32_t>(drive) << RCC_BDCR_LSEDRV_Pos;
        if ((RCC->BDCR & (RCC_BDCR_LSEON | RCC_BDCR_LSERDY)) != 0u) {
            return (RCC->BDCR & (RCC_BDCR_LSEDRV_Msk | RCC_BDCR_LSEBYP)) == drv;
        }
        RCC->BDCR = (RCC->BDCR & ~(RCC_BDCR_LSEDRV_Msk | RCC_BDCR_LSEBYP | RCC_BDCR_LSEEXT)) | drv;
        RCC->BDCR |= RCC_BDCR_LSEON;
        return true;
    }
    static bool lse_ready() { return (RCC->BDCR & RCC_BDCR_LSERDY) != 0u; }

    /// Start the LSE from a digital clock driven into OSC32_IN (11.4.6:
    /// LSEBYP and LSEEXT written while the oscillator is off, then LSEON;
    /// the drive does not apply). The analog bypass is not offered (LseMode
    /// says why). Like lse_enable() it sets DBP and does not wait. False
    /// when the LSE already runs as a crystal; true at once when it runs
    /// bypassed.
    static bool lse_enable_bypass() {
        PWR->DBPCR |= PWR_DBPCR_DBP;
        const uint32_t readback = PWR->DBPCR;
        (void)readback;
        constexpr uint32_t want = RCC_BDCR_LSEBYP | RCC_BDCR_LSEEXT;
        if ((RCC->BDCR & (RCC_BDCR_LSEON | RCC_BDCR_LSERDY)) != 0u) {
            return (RCC->BDCR & want) == want;
        }
        RCC->BDCR = RCC->BDCR | want;
        RCC->BDCR |= RCC_BDCR_LSEON;
        return true;
    }
    /// Stop the LSE (LSEON clear; LSERDY falls six LSE cycles later,
    /// 11.8.45). Needs DBP, which lse_enable() leaves set.
    static void lse_disable() { RCC->BDCR &= ~RCC_BDCR_LSEON; }
    static bool lse_enabled() { return (RCC->BDCR & RCC_BDCR_LSEON) != 0u; }
    static LseMode lse_mode() {
        return (RCC->BDCR & RCC_BDCR_LSEBYP) != 0u ? LseMode::bypass_digital : LseMode::crystal;
    }
    /// LSEDRV as the register holds it, 0..3 (0, the forbidden lowest drive,
    /// is the backup-domain reset value).
    static uint8_t lse_drive_code() {
        return static_cast<uint8_t>((RCC->BDCR & RCC_BDCR_LSEDRV_Msk) >> RCC_BDCR_LSEDRV_Pos);
    }

    /// RCC_CFGR1.RTCPRE: the HSE divided by `div`, 2..63, is the RTC's
    /// clock when RTCSEL selects the HSE (11.8.5: written before RTCSEL,
    /// and the result kept under 1 MHz - the caller's, who knows the HSE's
    /// rate; stm32h5/rtc.hpp's rtc_hse_divider_for() computes one). False,
    /// nothing written, outside 2..63 (0 and 1 are "no clock").
    static bool rtc_hse_divider(uint8_t div) {
        if (div < 2u || div > 63u) {
            return false;
        }
        RCC->CFGR1 = (RCC->CFGR1 & ~RCC_CFGR1_RTCPRE_Msk) | (static_cast<uint32_t>(div) << RCC_CFGR1_RTCPRE_Pos);
        return true;
    }
    static uint8_t rtc_hse_divider() {
        return static_cast<uint8_t>((RCC->CFGR1 & RCC_CFGR1_RTCPRE_Msk) >> RCC_CFGR1_RTCPRE_Pos);
    }

    // ---- the LSI (11.4.7, RCC_BDCR) and the HSI48 (11.4.4, RCC_CR) -----------------------
    /// The LSI, the IWDG's clock (the IWDG's start key turns it on by
    /// itself and holds it on while the watchdog runs) and a kernel clock
    /// of the RTC, the RNG and SysTick. It does not wait: the caller polls
    /// lsi_ready() under its own time-out (DS14258's tSU(LSI)).
    static void lsi_enable(bool on) { bit(RCC->BDCR, RCC_BDCR_LSION, on); }
    static bool lsi_ready() { return (RCC->BDCR & RCC_BDCR_LSIRDY) != 0u; }
    /// The HSI48, the RNG's kernel clock at reset (RCC_CCIPR5.RNGSEL = 00)
    /// and the USB's. Bounded wait for its ready flag.
    static void hsi48_enable(bool on) { bit(RCC->CR, RCC_CR_HSI48ON, on); }
    static bool hsi48_ready() { return (RCC->CR & RCC_CR_HSI48RDY) != 0u; }
    static bool hsi48_wait_ready() { return wait(RCC->CR, RCC_CR_HSI48RDY, true); }

    // ---- the clocks of a Stop (11.4.9, tables 119 and 120) ----------------------------
    /// RCC_CFGR1.STOPWUCK: the system clock a wake from Stop starts on - the
    /// HSI at the rate HSIDIV gave it before the Stop (clear, the reset
    /// value) or the CSI at 4 MHz (set), which 10.8.5 says wakes sooner.
    /// 11.8.5's caution - not to be changed while the HSE's clock security
    /// system is on with the HSE the system clock - concerns nothing brio
    /// arms (the CSS is not built, docs/stm32h5/clock.md).
    static void stop_wake_on_csi(bool on) { bit(RCC->CFGR1, RCC_CFGR1_STOPWUCK, on); }
    static bool stop_wake_on_csi() { return (RCC->CFGR1 & RCC_CFGR1_STOPWUCK) != 0u; }
    /// RCC_CFGR1.STOPKERWUCK: the kernel clock a wake from Stop starts, the
    /// HSI (clear, the reset value) or the CSI (set); table 119: where it
    /// differs from STOPWUCK both oscillators start at the wake.
    static void stop_kernel_wake_on_csi(bool on) { bit(RCC->CFGR1, RCC_CFGR1_STOPKERWUCK, on); }
    static bool stop_kernel_wake_on_csi() { return (RCC->CFGR1 & RCC_CFGR1_STOPKERWUCK) != 0u; }
    /// RCC_CR.HSIKERON / CSIKERON: the oscillator kept running, its output
    /// gated, through a Stop - available at once at the wake or to a
    /// peripheral's kernel-clock request, at its running current (table 120).
    static void hsi_on_in_stop(bool on) { bit(RCC->CR, RCC_CR_HSIKERON, on); }
    static bool hsi_on_in_stop() { return (RCC->CR & RCC_CR_HSIKERON) != 0u; }
    static void csi_on_in_stop(bool on) { bit(RCC->CR, RCC_CR_CSIKERON, on); }
    static bool csi_on_in_stop() { return (RCC->CR & RCC_CR_CSIKERON) != 0u; }

    /// SysTick's external clock (SYSTICKSEL). 11.8.43's note: HCLK at least
    /// four times the LSE or LSI, which every rate of this task is.
    static void systick_clock(SysTickClock c) {
        RCC->CCIPR4 = (RCC->CCIPR4 & ~RCC_CCIPR4_SYSTICKSEL_Msk) |
                      (static_cast<uint32_t>(c) << RCC_CCIPR4_SYSTICKSEL_Pos);
    }

private:
    static void bit(volatile uint32_t& reg, uint32_t mask, bool on) {
        if (on) {
            reg |= mask;
        } else {
            reg &= ~mask;
        }
    }
    static bool wait(volatile uint32_t& reg, uint32_t mask, bool set) {
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if (((reg & mask) != 0u) == set) {
                return true;
            }
        }
        return false;
    }
    static void gate(volatile uint32_t& reg, uint32_t bits, bool on) {
        bit(reg, bits, on);
        const uint32_t readback = reg;      // 11.4.16's two cycles
        (void)readback;
    }
    static void pulse(volatile uint32_t& reg, uint32_t bits) {
        reg |= bits;
        const uint32_t readback = reg;
        (void)readback;
        reg &= ~bits;
    }
    static volatile uint32_t* ccipr(uint8_t reg) {
        switch (reg) {
            case 1: return &RCC->CCIPR1;
            case 2: return &RCC->CCIPR2;
            case 3: return &RCC->CCIPR3;
            case 4: return &RCC->CCIPR4;
            case 5: return &RCC->CCIPR5;
            default: return nullptr;
        }
    }
};

// ---- the clock TASK -------------------------------------------------------------------

/**
 * Clock<source, hz, hse_hz, hse_mode>: the static main clock.
 *
 *   using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000>;
 *   constexpr SysClock clock;
 *   if (!SysClock::init()) { for (;;) {} }   // false: a root did not come up
 *
 * `hz` is SYSCLK = HCLK = every PCLK. All constexpr, so every divisor
 * built from it folds.
 */
template <ClockSource src, uint32_t sys_hz, uint32_t hse_hz = 0, HseMode hse_mode = HseMode::crystal>
struct Clock {
    static constexpr ClockSource source = src;
    static constexpr uint32_t hz = sys_hz;
    static constexpr bool is_static = true;

    static constexpr bool uses_hse = src == ClockSource::hse || src == ClockSource::pll_hse;
    static constexpr bool uses_csi = src == ClockSource::csi || src == ClockSource::pll_csi;
    static constexpr bool uses_pll =
        src == ClockSource::pll_hsi || src == ClockSource::pll_csi || src == ClockSource::pll_hse;

    static_assert(rm0481_class || (src == ClockSource::hsi && sys_hz == hsi_reset_hz),
                  "brio Clock: this part's reference manual was not read (the H503's RM0492, the "
                  "H5Ex/H5Fx classes'): only the reset state, ClockSource::hsi at 32 MHz, compiles "
                  "(stm32h5/device_tables.hpp)");
    static_assert(!uses_hse || hse_hz != 0u,
                  "brio Clock: an HSE root needs its rate as the third argument");
    static_assert(!uses_hse || (hse_hz >= hse_min_hz && hse_hz <= hse_max_hz),
                  "brio Clock: the HSE takes a crystal or a clock of 4..50 MHz (DS14258 table 42)");
    static_assert(src != ClockSource::hsi || hsidiv_code_for(sys_hz) != 0xFFu,
                  "brio Clock: the hsi root runs at 64, 32, 16 or 8 MHz (HSIDIV) - the AHB "
                  "prescaler is declared and not built");
    static_assert(src != ClockSource::csi || sys_hz == csi_hz,
                  "brio Clock: the csi root runs 4 MHz undivided");
    static_assert(src != ClockSource::hse || sys_hz == hse_hz,
                  "brio Clock: the hse root runs the HSE rate undivided");

    /// HSIDIV's code for this task: the target's for `hsi`, /2 (32 MHz, the
    /// reset value) for every other root.
    static constexpr uint8_t hsidiv = src == ClockSource::hsi ? hsidiv_code_for(sys_hz) : uint8_t{1};

    static constexpr uint32_t root_hz =
        uses_hse ? hse_hz : (uses_csi ? csi_hz : (hsi_undivided_hz >> hsidiv));

    static constexpr Pll1Config pll = uses_pll ? pll1_config_for(root_hz, sys_hz) : Pll1Config{};
    static_assert(!uses_pll || pll.m != 0u,
                  "brio Clock: no exact PLL1 ratio for this rate (RM0481 11.4.5: the reference "
                  "root / M in 2..16 MHz with a 128..560 MHz VCO, or in 1..2 MHz with a 150..420 "
                  "MHz VCO; DIVN 4..512; DIVP even, 2..128)");
    static constexpr uint8_t pll_source =
        src == ClockSource::pll_hse ? uint8_t{3} : (src == ClockSource::pll_csi ? uint8_t{2} : uint8_t{1});

    static constexpr RateRegime regime = regime_for(sys_hz);
    static_assert(!rm0481_class || regime.known,
                  "brio Clock: this rate is above the part's ceiling (250 MHz at VOS0, RM0481 "
                  "table 48)");

    /// Every bus at HCLK (the header comment).
    static constexpr uint32_t hclk_hz = sys_hz;
    static constexpr uint32_t pclk1_hz = sys_hz;
    static constexpr uint32_t pclk2_hz = sys_hz;
    static constexpr uint32_t pclk3_hz = sys_hz;

    static constexpr SysclkSource sysclk_source =
        uses_pll ? SysclkSource::pll1
                 : (src == ClockSource::hse ? SysclkSource::hse
                                            : (src == ClockSource::csi ? SysclkSource::csi : SysclkSource::hsi));

    /// Bring the tree to the named rate, from whatever state it is in (the
    /// header comment's ten steps). False, and the tree left where it
    /// stopped, when a root does not come up or a readback does not agree -
    /// the program is then not at the rate this type states, so the answer
    /// is read. Main context, first thing in main() and before any driver's
    /// init(clock); it masks interrupts only inside the change of scale,
    /// and every wait is bounded. `cache` leaves the instruction cache on
    /// (the default) or off.
    static bool init(IcacheMode cache = IcacheMode::on) {
        // 0. the flash slow enough for anything below.
        if (!FlashLatency::set(FlashLatency::max_wait_states)) {
            return false;
        }
        // 1. park on the HSI.
        Rcc::hsi_enable(true);
        if (!Rcc::hsi_wait_ready()) {
            return false;
        }
        Rcc::sysclk_select(SysclkSource::hsi);
        if (!Rcc::sysclk_wait(SysclkSource::hsi)) {
            return false;
        }
        // 2. PLL1 off.
        Rcc::pll1_enable(false);
        if (!Rcc::pll1_wait(false)) {
            return false;
        }
        // 3. the HSI's divider.
        if (Rcc::hsi_divider_code() != hsidiv && !Rcc::hsi_divider(hsidiv)) {
            return false;
        }
        // 4. the voltage scale.
        if (!Pwr::set_scale(regime.scale)) {
            return false;
        }
        // 5. the root.
        if constexpr (uses_hse) {
            if (!Rcc::hse_enable(hse_mode) || !Rcc::hse_wait_ready()) {
                return false;
            }
        }
        if constexpr (uses_csi) {
            Rcc::csi_enable(true);
            if (!Rcc::csi_wait_ready()) {
                return false;
            }
        }
        // 6. PLL1.
        if constexpr (uses_pll) {
            if (!Rcc::pll1_configure(pll, pll_source)) {
                return false;
            }
            Rcc::pll1_enable(true);
            if (!Rcc::pll1_wait(true)) {
                return false;
            }
        }
        // 7. the buses, then the switch.
        Rcc::prescalers_undivided();
        Rcc::sysclk_select(sysclk_source);
        if (!Rcc::sysclk_wait(sysclk_source)) {
            return false;
        }
        // 8. the flash at the target's band.
        if (!FlashLatency::set(regime.wait_states)) {
            return false;
        }
        // 9. what the target does not use, off.
        if constexpr (!uses_hse) {
            Rcc::hse_disable();
        }
        if constexpr (!uses_csi) {
            Rcc::csi_enable(false);
        }
        // 10. the instruction cache.
        return cache == IcacheMode::on ? Icache::enable() : Icache::disable();
    }
};

/// The rate a peripheral's bus runs at: HCLK on every bus under this task.
/// Folds for a static clock.
template <typename C>
constexpr uint32_t apb_hz(C, ApbBus) {
    return clock_hz(C{});
}

// ---- the LSE as a ruler -----------------------------------------------------------------

/**
 * LseRuler: the core clock counted against the LSE crystal, for a suite
 * that measures a rate against a reference the rate does not come from.
 *
 *   brio::Rcc::lse_enable(brio::LseDrive::medium_high);   // then wait lse_ready()
 *   const uint32_t c = brio::LseRuler::cycles_over(8192);   // 250 ms of LSE
 *   // HCLK = c * 32768 / 8192, within the crystals' tolerances
 *
 * It BORROWS SysTick: for the length of the count SysTick runs on its
 * external clock, the LSE (RCC_CCIPR4.SYSTICKSEL = LSE, CLKSOURCE = 0;
 * RM0481 11.4, PM0264 4.4), and the DWT cycle counter
 * (stm32h5/dwt.hpp, which must be running) counts HCLK between the LSE
 * edge that starts the count and the one `periods` later. Interrupts are
 * MASKED throughout - the kernel tick with them, so the kernel's time
 * stands still for the span and the caller repairs it (Ticker::advance())
 * - and SysTick's LOAD and CTRL are put back after, VAL restarted from
 * zero and the external clock's select written back to HCLK / 8, its
 * reset value (not read first: nothing else in brio selects another). Each end of the count is found by a polling loop,
 * so each end is late by up to one turn of that loop (a few cycles, the
 * suite's bound states its figure). Returns 0 when the LSE does not tick
 * (not started, not ready, or stopped): each edge is awaited for at most
 * 2^31 cycles.
 */
struct LseRuler {
    LseRuler() = delete;

    /// `source` names the external clock counted: the LSE (the default,
    /// and the ruler's purpose) or the LSI, which a watchdog suite weighs
    /// the same way - the LSI is an RC, so a count against it measures the
    /// LSI, not the core.
    static uint32_t cycles_over(uint32_t periods, SysTickClock source = SysTickClock::lse) {
        if (periods == 0u || periods > 0x00FFFFFFu) {
            return 0u;
        }
        InterruptGuard guard;
        const uint32_t ctrl = SysTick->CTRL;
        const uint32_t load = SysTick->LOAD;
        SysTick->CTRL = 0u;
        Rcc::systick_clock(source);
        SysTick->LOAD = 0x00FFFFFFu;
        SysTick->VAL = 0u;
        SysTick->CTRL = SysTick_CTRL_ENABLE_Msk;        // CLKSOURCE = 0: the external clock

        constexpr uint32_t give_up = 0x80000000u;
        uint32_t result = 0u;
        const uint32_t armed = DWT->CYCCNT;
        // The first edge: VAL leaves the value it was found at.
        const uint32_t v0 = SysTick->VAL;
        uint32_t start_val = v0;
        bool ok = false;
        while (DWT->CYCCNT - armed < give_up) {
            start_val = SysTick->VAL;
            if (start_val != v0) {
                ok = true;
                break;
            }
        }
        if (ok) {
            const uint32_t t0 = DWT->CYCCNT;
            ok = false;
            while (DWT->CYCCNT - t0 < give_up) {
                const uint32_t v = SysTick->VAL;
                if (((start_val - v) & 0x00FFFFFFu) >= periods) {
                    result = DWT->CYCCNT - t0;
                    ok = true;
                    break;
                }
            }
        }
        SysTick->CTRL = 0u;
        Rcc::systick_clock(SysTickClock::hclk_div8);
        SysTick->LOAD = load;
        SysTick->VAL = 0u;
        SysTick->CTRL = ctrl;
        return ok ? result : 0u;
    }
};

} // namespace brio
