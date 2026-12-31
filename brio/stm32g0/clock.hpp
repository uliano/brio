/*
 * clock.hpp
 *
 * The STM32G0's clock tree (RCC, RM0444 ch. 5): what a program uses to
 * bring the chip from its reset state (HSI16, the 16 MHz internal
 * oscillator, undivided) to the rate it wants, and the one place that
 * rate is stated - `Clock::hz`, the constexpr truth every driver takes
 * its divisors from (there is no F_CPU in this build). The smallest use
 * is the first thing a kernel program's main() does:
 *
 *     using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
 *     constexpr SysClock clock;
 *     const bool ok = SysClock::init();   // the root, the wait states, the prefetch
 *     Serial::init(clock, 115200);        // every driver takes the tag
 *
 * A program that changes rate while it runs names a pack of such rates
 * instead, `DynamicClock<Rates<Fast, Mid, Slow>, Users...>`, and
 * switches between them with set(); the drivers on the bus clock are
 * listed as Users so that each is told of the change
 * (docs/design/clock.md is the model, docs/stm32g0/clock.md the chapter).
 *
 * Which context calls what. Clock::init() and DynamicClock::init() run
 * once, first in main(), before any driver's init(clock, ...): a
 * driver's divisor is computed from the rate the clock type claims and
 * not read from the hardware, so a driver initialized before the clock
 * task is wrong by the ratio of the two rates, and nothing refuses it.
 * Read the answer: false means a root did not report ready, a switch
 * did not take or the wait states did not land, and the program is
 * then not at the rate its type says. A DynamicClock's set() (and its
 * prepare(), commit() and abandon()) is called from an active object's
 * handler (an active object is a component of a brio program with its
 * own event queue, served one event at a time by the kernel) or from
 * main(), never from an interrupt handler, and never from two contexts
 * at once: it asks every listed user, waiting for none (a user with work
 * in flight answers busy and nothing moves), runs the rate's sequence,
 * then rewrites every user's divisors; the sequence spins, bounded, on
 * the oscillator's and the regulator's ready flags (`Rcc::ready_spins`) and
 * on the flash latency's readback; a switch measures 48..384 us on the
 * bench (docs/stm32g0/clock.md). restore() is the one verb legal from
 * an interrupt handler, the wake's own: it finds the current rate in
 * force and does nothing, or re-runs its sequence telling no user, and
 * it does nothing while a commit() is in progress. The `Rcc` verbs are
 * plain register accesses with no guard: the enable verbs are
 * read-modify-writes of a register every driver's init() shares, so
 * they belong to setup and to an active object's handler, not to an
 * interrupt handler racing one; each reads the register back, the
 * stall that covers the two-cycle enable delay. Nothing in this file
 * masks interrupts. No storage changes hands: a clock is a type with
 * static state, and the tag object `clock` is empty.
 *
 * The header has the two layers every brio target's clock header has:
 *
 *  Resources - monostates (a class with static state and no instances,
 *  since the chip has one of each block), thin typed views with the
 *  discipline built in:
 *    Rcc      the reset and clock control block: the HSI16 root and its
 *             HSISYS divider, the PLL (configure, start, lock), the
 *             SYSCLK switch with its status readback, the AHB/APB
 *             prescalers, the peripheral clock enables (one bit per
 *             peripheral in IOPENR/AHBENR/APBENR1/APBENR2) and the
 *             per-peripheral kernel-clock multiplexers (CCIPR)
 *    (`Pwr`, the whole of chapter 4, lives in stm32g0/pwr.hpp: the
 *    task below reads PWR_CR1.VOS from it, because the flash latency
 *    table is indexed by the voltage range, and opens the PWR block's
 *    bus clock on the way. One chapter, one owner.)
 *
 *  Tasks - what an application names (a task is the driver class over a
 *  resource that a program or a util service calls):
 *    Clock<source, hz, regime>   the static main clock: one constexpr
 *             truth `hz` every driver derives from; init() composes the
 *             resources, reports whether the requested root runs and
 *             turns the flash prefetch on; apply() is the same rate
 *             without that one store, the verb a switch and a Stop's
 *             restore run. `regime` is the voltage side of the rate -
 *             the VCORE range and the regulator (PowerRegime below) -
 *             Range 1 by default, which is the only range a 64 MHz rate
 *             can run in.
 *    DynamicClock<Rates<...>, Users...>   the runtime regime: a pack of
 *             static Clock tasks the program may run at, the first the
 *             boot rate, set<hz>() / set(hz) / set_index() switching
 *             between them under the running program after fanning the
 *             new rate out to Users (util/clock.hpp's ClockUser
 *             contract) - and restore(), the verb the sleep site calls
 *             when a Stop has dropped SYSCLK to HSISYS.
 *
 * The clock model, and what crosses the util contract. This family has
 * shared prescalers (HPRE for AHB, PPRE for APB) below one SYSCLK,
 * an enable bit per peripheral that gates its
 * bus clock (a peripheral whose bit is clear does not even answer
 * register reads - 5.2.17), and a kernel-clock multiplexer for the few
 * peripherals that may run off something other than their bus (USART1..3,
 * I2C1, ADC, LPTIM, RTC). What crosses the contract is unchanged:
 * `clock_hz(clock)` is SYSCLK = HCLK, and this file pins HPRE and
 * PPRE at 1 so that PCLK == HCLK == hz and one number serves every
 * driver - stated as `Clock::pclk_hz` beside `hz`, so that a driver on
 * APB asks for the rate that is really its own and the day the
 * prescalers move nothing above it has to change. A task that divides
 * the buses is a legitimate future member of this file, not a change to
 * util/.
 *
 * Scope. Two roots are built: `internal` = HSI16 through the HSISYS
 * divider (16, 8, 4, 2, 1, 0.5, 0.25, 0.125 MHz) and `pll` = HSI16
 * through the PLL's R output, which is how the part reaches its 64 MHz
 * ceiling (an exact ratio is searched at compile time; an unreachable
 * rate is a compile error naming the rule). HSE (crystal or bypass),
 * LSI, LSE, HSI48 and the P/Q outputs are declared in the enum and
 * refused.
 *
 * The dynamic clock, and why a rate is a tuple here (docs/design/
 * clock.md). A rate on this family is (the SYSCLK root and its rate,
 * the VCORE range, the regulator) - 64 MHz on the PLL in Range 1, 16 MHz
 * on HSISYS, 2 MHz on HSISYS/8 in Range 2 on the low-power regulator -
 * and the reachable rates come from two disjoint families with no single
 * prescaler to index. So the discrete set is an explicit pack the program
 * names, each member a static Clock task with its regime, and the switch
 * is direction-aware around the flash latency and the regulator:
 *   rising:  leave low-power run (REGLPF clear), the range up (VOSF
 *            clear), then the rate's own apply() - wait states up, then
 *            the root;
 *   falling: the rate's apply() - the root, then wait states down - the
 *            range down, and low-power run last, because 4.3.2 wants
 *            SYSCLK at or below 2 MHz before it;
 * and in both directions the users are asked before (prepare) and told
 * after (commit).
 * A rate in Range 2 takes its wait states from table 13's Range 2 column
 * inside its own apply(), which is why the range is safe to lower after
 * it: the stricter column is already in force. What a Stop leaves behind
 * (HSISYS, the PLL off, HSIDIV and LPR kept) is put back by restore() -
 * the current rate, no user told, the sleep site's verb.
 *
 * The flash prefetch is on by default, set once by the boot verbs
 * (Clock::init(), DynamicClock::init()) and by nothing else: a rate's
 * apply() - every switch, every restore after a Stop - touches FLASH_ACR
 * only through FlashWaitStates::set(), a read-modify-write of LATENCY
 * alone, so a program that turned the prefetch off keeps it off. Why on,
 * and why the erratum that forbids it on a dual-bank part cannot bite:
 * Clock::init().
 *
 * The list of users is small by construction: RCC_CCIPR takes a peripheral off
 * SYSCLK (a USART on HSI16 or LSE, the LPTIM on the crystal, the ADC on
 * HSI16, the RTC and the IWDG never on it), and a tickless program's
 * kernel timebase is off it too. What follows SYSCLK and says so as a
 * ClockUser (prepare() and commit()): the Uart on PCLK/SYSCLK (a no-op on HSI16/LSE), the Adc in a
 * PCLK mode (a divider that keeps its clock in range), and SysTick as
 * BasicTicker or SysTickCounter (a new reload). The timers take a static
 * clock only (tim.hpp says why), the FDCAN and the WWDG take the bus
 * rate as a number.
 *
 * Facts that shape the code (RM0444 5.2, 5.4, 3.3.4, 4.1.4; ES0548 Rev 3
 * read on silicon revision Z, DBGMCU_IDCODE 0x10016467):
 *  - out of reset the device runs HSI16 undivided as HSISYS = SYSCLK =
 *    HCLK = PCLK at 16 MHz, VCORE Range 1, FLASH_ACR.LATENCY 0;
 *  - table 13 ties the wait states to HCLK per voltage range, and 3.3.4
 *    orders them before a rise (with a readback) and after a fall;
 *  - 4.1.4: Range 2 serves up to 16 MHz; going up is VOS then VOSF then
 *    the wait states then the frequency, going down is the reverse;
 *    4.3.2: low-power run wants SYSCLK <= 2 MHz first and REGLPF clear
 *    before any rise after leaving it;
 *  - the PLL input after /M must sit in 2.66..16 MHz, the VCO in
 *    96..344 MHz, PLLRCLK <= 64 MHz, N in 8..86, R in 2..8 (5.4.4);
 *    the PLL is configured only while stopped (5.2.4);
 *  - 5.2.7: a SYSCLK switch takes effect only when the target is ready,
 *    and SWS reports which source is in force - init() waits for it;
 *  - 5.2.17: a peripheral's enable bit takes two clock cycles to act;
 *    every bus-enable verb below reads the register back, which is the
 *    stall that covers it;
 *  - ES0548 2.2.4: with HSIDIV != 0 the part cannot enter Stop and
 *    peripherals with clock-request capability cannot wake it - a
 *    divided `internal` rate is therefore a stated caveat for the sleep
 *    site (Pwr::stop_hsidiv_hazard() is the predicate), not a refusal.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "stm32g0xx.h"

#include "stm32g0/device_tables.hpp"
#include "stm32g0/flash.hpp"
#include "stm32g0/pwr.hpp"
#include "util/clock.hpp"

namespace brio {

// =============================================================================
// Resources
// =============================================================================

/// RCC_CFGR.SW / SWS: what SYSCLK may come from (5.4.3).
enum class SysclkSource : uint8_t {
    hsisys = 0,
    hse = 1,
    pllrclk = 2,
    lsi = 3,
    lse = 4,
};

/// A PLL setting: fVCO = fIN x N / M, fPLLR = fVCO / R (5.4.4). Only the
/// R output is driven by this stratum (it is the one SYSCLK can take).
struct PllConfig {
    uint8_t m = 1;   ///< input divider 1..8
    uint8_t n = 8;   ///< VCO multiplier 8..86
    uint8_t r = 2;   ///< R output divider 2..8
};

inline constexpr uint32_t hsi16_hz = 16'000'000UL;
inline constexpr uint32_t sysclk_max_hz = 64'000'000UL;
inline constexpr uint32_t pll_in_min_hz = 2'660'000UL;
inline constexpr uint32_t pll_in_max_hz = 16'000'000UL;
inline constexpr uint32_t pll_vco_min_hz = 96'000'000UL;
inline constexpr uint32_t pll_vco_max_hz = 344'000'000UL;

/// The chapter's limits on a setting, from the HSI16 input.
constexpr bool pll_config_valid(const PllConfig& c) {
    if (c.m < 1 || c.m > 8 || c.n < 8 || c.n > 86 || c.r < 2 || c.r > 8) {
        return false;
    }
    const uint32_t in = hsi16_hz / c.m;
    if (hsi16_hz % c.m != 0u || in < pll_in_min_hz || in > pll_in_max_hz) {
        return false;
    }
    const uint32_t vco = in * c.n;
    if (vco < pll_vco_min_hz || vco > pll_vco_max_hz) {
        return false;
    }
    return vco / c.r <= sysclk_max_hz;
}

/// PLLRCLK a setting produces from HSI16.
constexpr uint32_t pll_output_hz(const PllConfig& c) {
    return (hsi16_hz / c.m) * c.n / c.r;
}

/// The EXACT setting for `hz` from HSI16, or m = 0 when none exists.
/// Deterministic: the smallest M first (an undivided input is the
/// cleanest), then the smallest R, then the smallest N - so 64 MHz is
/// M 1, N 8, R 2 (VCO 128 MHz).
constexpr PllConfig pll_config_for(uint32_t hz) {
    for (uint8_t m = 1; m <= 8; ++m) {
        for (uint8_t r = 2; r <= 8; ++r) {
            for (uint8_t n = 8; n <= 86; ++n) {
                const PllConfig c{m, n, r};
                if (pll_config_valid(c) && pll_output_hz(c) == hz &&
                    ((hsi16_hz / m) * n) % r == 0u) {
                    return c;
                }
            }
        }
    }
    return {0, 0, 0};
}

/// RCC_CR.HSIDIV code for an HSISYS rate, 0xFF when HSI16 cannot produce
/// it: 16 MHz divided by 2^k, k = 0..7.
constexpr uint8_t hsidiv_for(uint32_t hz) {
    for (uint8_t k = 0; k < 8; ++k) {
        if ((hsi16_hz >> k) == hz) {
            return k;
        }
    }
    return 0xFF;
}

/**
 * The RCC block. Every verb is a register-level fact of chapter 5; the
 * ordering rules (latency first, PLL stopped before reconfiguring, wait
 * for READY, wait for SWS) are the task's job below, so that a resource
 * verb never does two things. The verbs are unguarded read-modify-writes
 * and plain reads: setup's and an active object's handler's, not an
 * interrupt handler's (the opening comment); the `*_wait_*` verbs spin
 * for at most `ready_spins` turns and answer false, nothing else waits.
 */
struct Rcc {
    Rcc() = delete;

    static constexpr uint32_t ready_spins = 100'000u;

    // ---- HSI16 and HSISYS ---------------------------------------------------
    static void hsi_enable(bool on) {
        RCC->CR = on ? (RCC->CR | RCC_CR_HSION) : (RCC->CR & ~RCC_CR_HSION);
    }
    static bool hsi_ready() { return (RCC->CR & RCC_CR_HSIRDY) != 0u; }
    static bool hsi_wait_ready() {
        for (uint32_t spins = 0; spins < ready_spins; ++spins) {
            if (hsi_ready()) {
                return true;
            }
        }
        return false;
    }
    // ---- HSI48 --------------------------------------------------------------
    /// The 48 MHz RC oscillator of the G0B1 and the G0C1 (RM0444 5.2.3): the
    /// USB's and the RNG's, and what the CRS trims. Its users start it; the
    /// clock task does not touch it. On the other parts, which have none,
    /// enabling it writes nothing and it is never ready.
    static void hsi48_enable(bool on) {
        if constexpr (rcc_hsi48_on != 0u) {
            RCC->CR = on ? (RCC->CR | rcc_hsi48_on) : (RCC->CR & ~rcc_hsi48_on);
        }
    }
    static bool hsi48_ready() {
        if constexpr (rcc_hsi48_rdy != 0u) {
            return (RCC->CR & rcc_hsi48_rdy) != 0u;
        } else {
            return false;
        }
    }
    static bool hsi48_wait_ready() {
        if constexpr (rcc_hsi48_rdy != 0u) {
            for (uint32_t spins = 0; spins < ready_spins; ++spins) {
                if (hsi48_ready()) {
                    return true;
                }
            }
        }
        return false;
    }

    /// HSIDIV code 0..7 (divide by 2^code). Legal while running from
    /// HSISYS: the divider output is glitch-free by the chapter's
    /// silence, and ST's own drivers change it under a running core.
    static void hsi_div(uint8_t code) {
        RCC->CR = (RCC->CR & ~RCC_CR_HSIDIV_Msk) |
                  ((static_cast<uint32_t>(code) << RCC_CR_HSIDIV_Pos) & RCC_CR_HSIDIV_Msk);
    }
    static uint8_t hsi_div() {
        return static_cast<uint8_t>((RCC->CR & RCC_CR_HSIDIV_Msk) >> RCC_CR_HSIDIV_Pos);
    }

    // ---- the PLL ---------------------------------------------------------------
    static void pll_enable(bool on) {
        RCC->CR = on ? (RCC->CR | RCC_CR_PLLON) : (RCC->CR & ~RCC_CR_PLLON);
    }
    static bool pll_ready() { return (RCC->CR & RCC_CR_PLLRDY) != 0u; }
    static bool pll_wait(bool ready) {
        for (uint32_t spins = 0; spins < ready_spins; ++spins) {
            if (pll_ready() == ready) {
                return true;
            }
        }
        return false;
    }
    /// Write the whole PLLCFGR for the HSI16 source with the R output
    /// enabled and P/Q off. Refused (false, nothing written) while the
    /// PLL runs - 5.4.4 says the fields can be written only when it is
    /// disabled - and for a setting outside the chapter's limits.
    static bool pll_configure(const PllConfig& c) {
        if (!pll_config_valid(c) || (RCC->CR & RCC_CR_PLLON) != 0u) {
            return false;
        }
        RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI |
                       (static_cast<uint32_t>(c.m - 1u) << RCC_PLLCFGR_PLLM_Pos) |
                       (static_cast<uint32_t>(c.n) << RCC_PLLCFGR_PLLN_Pos) |
                       (static_cast<uint32_t>(c.r - 1u) << RCC_PLLCFGR_PLLR_Pos) |
                       RCC_PLLCFGR_PLLREN;
        return true;
    }

    // ---- SYSCLK and the bus prescalers ------------------------------------------
    static void sysclk_select(SysclkSource s) {
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) |
                    (static_cast<uint32_t>(s) << RCC_CFGR_SW_Pos);
    }
    static SysclkSource sysclk_status() {
        return static_cast<SysclkSource>((RCC->CFGR & RCC_CFGR_SWS_Msk) >> RCC_CFGR_SWS_Pos);
    }
    static bool sysclk_wait(SysclkSource s) {
        for (uint32_t spins = 0; spins < ready_spins; ++spins) {
            if (sysclk_status() == s) {
                return true;
            }
        }
        return false;
    }
    /// HPRE and PPRE written to their divide-by-1 codes (0xxx / 0xx).
    static void bus_prescalers_unity() {
        RCC->CFGR = RCC->CFGR & ~(RCC_CFGR_HPRE_Msk | RCC_CFGR_PPRE_Msk);
    }
    static bool bus_prescalers_are_unity() {
        return (RCC->CFGR & (RCC_CFGR_HPRE_Msk | RCC_CFGR_PPRE_Msk)) == 0u;
    }

    // ---- the clock output (5.2.16) --------------------------------------------
    //
    // RCC_CFGR.MCOSEL / MCOPRE: one of the tree's clocks, prescaled by a
    // power of two, as a SIGNAL. It reaches a pad through that pad's
    // alternate function (PA8's AF0 is MCO on every part - the pin's
    // job, not this file's) and, with no pad at all, the timers' input
    // multiplexers: TIM2's ETRSEL (TIM2's alone - TIM3/TIM4's name the
    // comparators only, 22.4.26..27) and TIM14/16/17's TISEL name
    // "MCO" among their sources, which is what makes an internal clock
    // COUNTABLE by a timer that is not on it - HSI16/64 into TIM2's ETR
    // is a 4 us wall that does not move with SYSCLK, and HSI16/8 into it
    // a clock that runs only while the part is awake (a Stop's witness).
    // MCO2 (the G0B1/G0C1's second output) is not built.
    /// The codes common to every header of the pack; 8..11 (PLLP, PLLQ,
    /// RTCCLK, RTC_WAKEUP) are the G0B1 class's own and pass as literals.
    static bool mco(uint8_t source_code, uint8_t log2_div) {
        const uint32_t sel = static_cast<uint32_t>(source_code) << RCC_CFGR_MCOSEL_Pos;
        const uint32_t pre = static_cast<uint32_t>(log2_div) << RCC_CFGR_MCOPRE_Pos;
        if ((sel & ~RCC_CFGR_MCOSEL_Msk) != 0u || (pre & ~RCC_CFGR_MCOPRE_Msk) != 0u) {
            return false;
        }
        RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_MCOSEL_Msk | RCC_CFGR_MCOPRE_Msk)) | sel | pre;
        return true;
    }
    static void mco_off() { RCC->CFGR = RCC->CFGR & ~(RCC_CFGR_MCOSEL_Msk | RCC_CFGR_MCOPRE_Msk); }
    static constexpr uint8_t mco_off_code = 0;
    static constexpr uint8_t mco_sysclk_code = 1;
    static constexpr uint8_t mco_hsi16_code = 3;
    static constexpr uint8_t mco_hse_code = 4;
    static constexpr uint8_t mco_pllr_code = 5;
    static constexpr uint8_t mco_lsi_code = 6;
    static constexpr uint8_t mco_lse_code = 7;

    // ---- LSI, the low-speed RC (5.2.6, 5.2.14) --------------------------------
    //
    // It lives in RCC_CSR, a register whose TOP BYTE belongs to the
    // reset chapter (stm32g0/reset.hpp's flags and RMVF); both owners
    // read-modify-write and neither touches the other's bits. LSI is
    // the IWDG's clock and one of the RTC's, and nothing else here uses
    // it - it is not offered as a SYSCLK root (the task's enum refuses
    // that, see the file header).
    //
    /**
     * RCC_CR.HSIKERON (5.4.1): keep HSI16 running for a KERNEL-CLOCK
     * consumer even when the system does not need it - through a Stop
     * mode, and in Run when SYSCLK is on something else.
     *
     * IT IS NOT THE SAME MECHANISM as a peripheral's own clock request.
     * 33.5.21: a USART whose kernel clock is gated in Stop asks for it
     * back on the falling edge of its RX line (usart_ker_ck_req) and
     * releases it again if the wake-up event is not verified - the
     * oscillator is started ON DEMAND and for as long as the frame
     * lasts. HSIKERON instead keeps it running unconditionally, which
     * costs current and buys latency (no startup time in the path). A
     * wake from Stop works with the request alone; this bit is the
     * escape for a consumer that cannot afford the start-up, and for
     * measuring the difference.
     */
    static void hsi_kernel_request(bool on) {
        RCC->CR = on ? (RCC->CR | RCC_CR_HSIKERON) : (RCC->CR & ~RCC_CR_HSIKERON);
    }
    static bool hsi_kernel_request() { return (RCC->CR & RCC_CR_HSIKERON) != 0u; }

    // 5.2.14: starting the IWDG FORCES LSI on whatever LSION says, and
    // it "cannot be disabled" afterwards - so lsi_ready() standing with
    // lsi_enabled() clear is the witness that something else (the IWDG,
    // the RTC, the CSS on LSE) is asking for it.
    static void lsi_enable(bool on) {
        RCC->CSR = on ? (RCC->CSR | RCC_CSR_LSION) : (RCC->CSR & ~RCC_CSR_LSION);
    }
    static bool lsi_enabled() { return (RCC->CSR & RCC_CSR_LSION) != 0u; }
    static bool lsi_ready() { return (RCC->CSR & RCC_CSR_LSIRDY) != 0u; }
    /// TIM16_TISEL's code for LSI on TI1 (25.6.18). The timer owns the
    /// multiplexer, this block owns the signal - the stratum's rule
    /// again, and what lets a suite weigh this oscillator with no wire.
    static constexpr uint8_t lsi_tim16_ti1_code = 1;

    static bool lsi_wait_ready() {
        for (uint32_t spins = 0; spins < ready_spins; ++spins) {
            if (lsi_ready()) {
                return true;
            }
        }
        return false;
    }

    // ---- peripheral clock enables (5.2.17) ----------------------------------------
    // Each verb reads its register back after the store: that read is
    // the two-cycle stall the chapter asks the software to account for,
    // and it is the same trick ST's own drivers use.
    static void io_clock(char port, bool on) {
        const uint32_t mask = gpio_port_clock_mask(port);
        RCC->IOPENR = on ? (RCC->IOPENR | mask) : (RCC->IOPENR & ~mask);
        (void)RCC->IOPENR;
    }
    static bool io_clock(char port) {
        return (RCC->IOPENR & gpio_port_clock_mask(port)) != 0u;
    }
    static void ahb_clock(uint32_t mask, bool on) {
        RCC->AHBENR = on ? (RCC->AHBENR | mask) : (RCC->AHBENR & ~mask);
        (void)RCC->AHBENR;
    }
    static bool ahb_clock(uint32_t mask) { return (RCC->AHBENR & mask) == mask; }
    static void apb1_clock(uint32_t mask, bool on) {
        RCC->APBENR1 = on ? (RCC->APBENR1 | mask) : (RCC->APBENR1 & ~mask);
        (void)RCC->APBENR1;
    }
    static bool apb1_clock(uint32_t mask) { return (RCC->APBENR1 & mask) == mask; }
    static void apb2_clock(uint32_t mask, bool on) {
        RCC->APBENR2 = on ? (RCC->APBENR2 | mask) : (RCC->APBENR2 & ~mask);
        (void)RCC->APBENR2;
    }
    static bool apb2_clock(uint32_t mask) { return (RCC->APBENR2 & mask) == mask; }

    // ---- peripheral resets (5.4.10 to 5.4.12) --------------------------------
    // RCC_APBRSTRx holds a peripheral in reset while its bit stands, so a
    // reset is a PULSE and not a store: set, read back (the same
    // two-cycle stall the enables pay), clear. It is the only way a
    // driver gets
    // a peripheral to a documented state without writing every register
    // of it by hand - which is what a driver over a block with three
    // dozen registers would otherwise have to promise.
    static void ahb_reset(uint32_t mask) {
        RCC->AHBRSTR |= mask;
        (void)RCC->AHBRSTR;
        RCC->AHBRSTR &= ~mask;
        (void)RCC->AHBRSTR;
    }
    static void apb1_reset(uint32_t mask) {
        RCC->APBRSTR1 |= mask;
        (void)RCC->APBRSTR1;
        RCC->APBRSTR1 &= ~mask;
        (void)RCC->APBRSTR1;
    }
    static void apb2_reset(uint32_t mask) {
        RCC->APBRSTR2 |= mask;
        (void)RCC->APBRSTR2;
        RCC->APBRSTR2 &= ~mask;
        (void)RCC->APBRSTR2;
    }

    // ---- kernel-clock multiplexers (5.4.21) ---------------------------------------
    /// A two-bit CCIPR field at `pos`: the codes are the field's own
    /// (USARTnSEL: 00 PCLK, 01 SYSCLK, 10 HSI16, 11 LSE).
    static void kernel_clock(uint8_t pos, uint8_t code) {
        RCC->CCIPR = (RCC->CCIPR & ~(0x3u << pos)) |
                     ((static_cast<uint32_t>(code) & 0x3u) << pos);
    }
    static uint8_t kernel_clock(uint8_t pos) {
        return static_cast<uint8_t>((RCC->CCIPR >> pos) & 0x3u);
    }

    /// The SAME two-bit field engine over RCC_CCIPR2 (5.4.22), the
    /// SECOND independent-clock register: the I2S, USB and FDCAN
    /// multiplexers live there and not in CCIPR. It is a separate verb
    /// and not a wider `kernel_clock` because it is a separate REGISTER,
    /// and because the register is a struct member only the G0B1/G0C1
    /// header declares - the reserve hands back a null pointer on the
    /// parts without it (rcc_ccipr2(), the same shape as flash_ecc2r()),
    /// so this file still compiles on every header of the pack.
    ///
    /// False when the device has no CCIPR2 at all, with NOTHING written.
    static bool kernel_clock2(uint8_t pos, uint8_t code) {
        volatile uint32_t* reg = rcc_ccipr2();
        if (reg == nullptr || pos > 30u) {
            return false;
        }
        *reg = (*reg & ~(0x3u << pos)) |
               ((static_cast<uint32_t>(code) & 0x3u) << pos);
        return true;
    }
    static uint8_t kernel_clock2(uint8_t pos) {
        volatile uint32_t* reg = rcc_ccipr2();
        if (reg == nullptr || pos > 30u) {
            return 0xFF;
        }
        return static_cast<uint8_t>((*reg >> pos) & 0x3u);
    }
};

// =============================================================================
// Tasks
// =============================================================================

/// Where SYSCLK comes from. `internal` and `pll` are implemented; the
/// rest name the tree's other roots so the vocabulary does not change
/// under an application when they are built, and so asking for one
/// today is a compile error with an explanation instead of a wrong clock.
enum class ClockSource : uint8_t {
    internal,   ///< HSI16 through the HSISYS divider
    pll,        ///< HSI16 x PLL, the R output (the road to 64 MHz)
    crystal,    ///< HSE with a crystal (the Nucleo-64 ships without one)
    external,   ///< HSE in bypass mode (the ST-LINK's MCO reaches it via solder bridges)
    lsi,        ///< the ~32 kHz internal RC as SYSCLK
    lse,        ///< the 32.768 kHz crystal as SYSCLK
};

/// The voltage side of a rate: which VCORE range the main regulator
/// holds (4.1.4) and whether the low-power regulator supplies VCORE
/// instead (4.3.2). Range 1 is the reset state and serves every rate to
/// 64 MHz; Range 2 serves up to 16 MHz with one more wait state at the
/// top of its column and less current; low-power run is Range 2 with
/// the main regulator off, legal at or below 2 MHz - the one lever the
/// other two families have not got, and the reason this target's
/// dynamic clock exists at all.
enum class PowerRegime : uint8_t {
    range1,          ///< VOS = Range 1, main regulator (the reset state)
    range2,          ///< VOS = Range 2, main regulator: SYSCLK <= 16 MHz
    low_power_run,   ///< Range 2 and PWR_CR1.LPR: SYSCLK <= 2 MHz
};

inline constexpr uint32_t range2_max_hz = 16'000'000UL;
inline constexpr uint32_t low_power_run_max_hz = 2'000'000UL;
/// DS13560 table 47: the VCO in Range 2 is 96..128 MHz (344 in Range 1)
/// and the R output 12..16 MHz.
inline constexpr uint32_t pll_vco_max_range2_hz = 128'000'000UL;

/// Table 13's column for a regime: the Range 2 column serves both
/// Range 2 regimes (the low-power regulator's VCORE is the Range 2
/// level, 4.3.2).
constexpr uint8_t flash_wait_states_for(PowerRegime regime, uint32_t hz) {
    return regime == PowerRegime::range1 ? FlashWaitStates::for_hz(hz)
                                         : FlashWaitStates::for_hz_range2(hz);
}

/**
 * The static main clock: `hz` is the ONE compile-time truth about SYSCLK
 * that every driver of this target derives from.
 *
 *   using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
 *   constexpr SysClock clock;
 *   SysClock::init();                // first thing in main()
 *   Serial::init(clock, 115200);     // drivers ask the tag
 *
 * `hz` is SYSCLK = HCLK; `pclk_hz` is the APB rate, equal to `hz`
 * because this task pins both prescalers at 1 (see the file header).
 *
 * `regime` is the rate's voltage side (PowerRegime): Range 1 by default,
 * and the rate's sequence then REFUSES a core it finds in Range 2 rather
 * than raising it, because a range change is a sequence around the wait
 * states that belongs to whoever ordered the rates - DynamicClock below,
 * or the program. A Range 2 rate's sequence is the whole falling
 * sequence of 4.1.4 on its own: the wait states from the Range 2 column
 * (the stricter one, so it is legal to set them in either range), the
 * root, then the range down and, for `low_power_run`, LPR last; it first
 * LEAVES low-power run if a previous life set it, because every step of
 * that sequence is priced for the main regulator. So a static Range 2
 * clock stands alone as a boot clock, and its apply() is exactly the
 * body a dynamic switch runs.
 *
 * TWO VERBS, because a boot and a switch differ by one store: init() is
 * apply() and then the flash prefetch on (the default, below); apply()
 * is the rate alone - what DynamicClock and the sleep site run after the
 * boot, so that neither undoes a choice the program made after it.
 */
template <ClockSource src, uint32_t src_hz, PowerRegime regime = PowerRegime::range1>
struct Clock {
    static constexpr ClockSource source = src;
    static constexpr uint32_t hz = src_hz;        ///< SYSCLK = HCLK (HPRE = 1)
    static constexpr uint32_t pclk_hz = src_hz;   ///< PCLK (PPRE = 1)
    static constexpr bool is_static = true;
    static constexpr PowerRegime power_regime = regime;
    /// The RCC_CFGR.SWS value this task's root reports once in force.
    static constexpr SysclkSource sysclk_source =
        src == ClockSource::pll ? SysclkSource::pllrclk : SysclkSource::hsisys;
    /// Fed by a crystal or an external clock rather than an RC oscillator
    /// (what a pack's figure resolves by: DynamicClock's index_of(hz)).
    static constexpr bool from_crystal =
        src == ClockSource::crystal || src == ClockSource::external || src == ClockSource::lse;

    static_assert(src == ClockSource::internal || src == ClockSource::pll,
                  "brio Clock: only ClockSource::internal (HSI16 / HSIDIV) and "
                  "ClockSource::pll (HSI16 x PLL -> PLLRCLK) are implemented on the "
                  "STM32G0 today - HSE, LSI and LSE arrive with their first consumer");
    static_assert(src != ClockSource::internal || hsidiv_for(src_hz) != 0xFF,
                  "brio Clock: an HSISYS rate is 16 MHz divided by a power of two "
                  "(16, 8, 4, 2, 1, 0.5, 0.25, 0.125 MHz); anything else wants the PLL");
    static_assert(src != ClockSource::pll || pll_config_for(src_hz).m != 0,
                  "brio Clock: no exact PLL ratio reaches this rate from HSI16 - the "
                  "input after /M must sit in 2.66..16 MHz, the VCO in 96..344 MHz, "
                  "R in 2..8, and PLLRCLK must not exceed 64 MHz (RM0444 5.4.4)");
    static_assert(src_hz <= sysclk_max_hz, "SYSCLK must not exceed 64 MHz");
    static_assert(regime == PowerRegime::range1 || src_hz <= range2_max_hz,
                  "brio Clock: VCORE Range 2 serves SYSCLK up to 16 MHz (RM0444 4.1.4) "
                  "- a faster rate is a Range 1 rate");
    static_assert(regime != PowerRegime::low_power_run || src_hz <= low_power_run_max_hz,
                  "brio Clock: low-power run wants SYSCLK at or below 2 MHz (RM0444 4.3.2)");
    static_assert(regime == PowerRegime::range1 || src != ClockSource::pll ||
                      (hsi16_hz / pll_config_for(src_hz).m) * pll_config_for(src_hz).n <=
                          pll_vco_max_range2_hz,
                  "brio Clock: a PLL rate in Range 2 wants its VCO at or below 128 MHz "
                  "(DS13560 table 47) - pll_config_for() picks the smallest R first, so a "
                  "rate whose only exact ratio needs a faster VCO is a Range 1 rate");

    /// The setting `hz` needs (meaningful for the source it belongs to).
    static constexpr uint8_t hsidiv = hsidiv_for(src_hz);
    static constexpr PllConfig pll = pll_config_for(src_hz);
    /// Table 13's wait states for `hz` in this regime's column.
    static constexpr uint8_t wait_states = flash_wait_states_for(regime, src_hz);

    /// Bring SYSCLK to `hz` and turn the flash PREFETCH on - this
    /// family's default. Call first in main(), before any driver init.
    /// The return is apply()'s; refused or failed, init() leaves PRFTEN
    /// as it found it.
    ///
    /// THE PREFETCH (FLASH_ACR.PRFTEN, RM0444 3.3.5) is stored once the
    /// rate is in place: after apply(), so after the wait states in
    /// whichever order they took (raised before the switch on a rise,
    /// lowered after it on a fall) - one store that does not depend on
    /// the rate. WHY ON: measured on the STM32G0B1RE at 64 MHz and two
    /// wait states, one image run with PRFTEN off and then on
    /// (docs/design/benchmark.md), the handler bodies run 12 to 20 per
    /// cent faster, an idle second's busy cycles 19, a copy 14 to 25;
    /// the two NV suites, which read and write bank 2 while the code runs
    /// from bank 1, are green with it on. WHY THE ERRATUM CANNOT BITE:
    /// ES0548 2.2.10 (no workaround) says a prefetch may fail on a branch
    /// or a call ACROSS THE BANKS of a dual-bank part, and the link keeps
    /// the code in one - stm32g0/ld/stm32g0b1re.ld gives `rom` 256K, bank
    /// 1 alone, bank 2 being nvm_flash.hpp's storage READ AS DATA (the
    /// use the erratum's own note lists as safe), and
    /// stm32g0/ld/stm32g071rb.ld and stm32g0/ld/stm32g031k8.ld describe
    /// single-bank parts. A program linked by a script of its own whose
    /// code spans both banks calls FlashAccel::prefetch(false) after
    /// this, and nothing in this file turns it back on (apply() below).
    static bool init() {
        const bool ok = apply();
        if (ok) {
            FlashAccel::prefetch(true);
        }
        return ok;
    }

    /// The rate alone: init() without its store into PRFTEN - what
    /// DynamicClock runs on every switch and on restore(), and what the
    /// sleep site re-runs after a Stop, because those change the RATE and
    /// nothing a program chose at boot. FLASH_ACR is written here only
    /// through FlashWaitStates::set(), a read-modify-write of LATENCY
    /// alone, so PRFTEN and ICEN stand as they were found. Returns false
    /// when a root did not report ready, the switch did not take, or the
    /// wait states did not land - the caller then knows the rate is NOT
    /// the one `hz` claims.
    ///
    /// The whole sequence is RE-STATED rather than assumed: the part
    /// boots on HSI16 undivided, but a debugger or a bootloader may have
    /// left anything behind, and `hz` is a promise.
    static bool apply() {
        // PWR is an APB peripheral with an enable bit of its own
        // (APBENR1.PWREN, clear at reset), and 5.2.17 says a clockless
        // peripheral's registers are not readable - the bench read the
        // right reset value through the closed gate once, which is luck
        // and not a contract, so the gate is opened first and left open
        // (the sleep site wants it anyway).
        Pwr::bus_clock(true);
        bool ok = true;
        if constexpr (regime == PowerRegime::range1) {
            // This regime's latency table is the Range 1 column; a core
            // left in Range 2 by someone else would be under-waited at
            // 64 MHz, and raising the range is the orderer's job (the
            // class comment) - refused, nothing written.
            if (Pwr::range() != 1u) {
                return false;
            }
        } else {
            // A Range 2 rate: leave the low-power regulator first if a
            // previous life is on it (4.3.2's exit - LPR clear, REGLPF
            // clear - is legal at any rate; its 2 MHz limit is the
            // ENTRY's, taken last below). The range itself is lowered
            // after the root, once the Range 2 wait states are in force.
            if (Pwr::low_power_run()) {
                ok = Pwr::low_power_run(false);
            }
        }

        // Wait states BEFORE a rise, AFTER a fall (3.3.4).
        constexpr uint8_t ws = wait_states;
        const bool raising = ws > FlashWaitStates::get();
        if (raising) {
            ok = FlashWaitStates::set(ws) && ok;
        }

        Rcc::hsi_enable(true);
        ok = Rcc::hsi_wait_ready() && ok;

        if constexpr (src == ClockSource::internal) {
            // Park SYSCLK on HSISYS first (it already is, out of reset),
            // then set the divider under it, then put the PLL away.
            Rcc::sysclk_select(SysclkSource::hsisys);
            ok = Rcc::sysclk_wait(SysclkSource::hsisys) && ok;
            Rcc::hsi_div(hsidiv);
            Rcc::pll_enable(false);
        } else {
            // The PLL is configured only while stopped (5.2.4); if SYSCLK
            // is on it from a previous life, step off first.
            if (Rcc::sysclk_status() == SysclkSource::pllrclk) {
                Rcc::hsi_div(0);
                Rcc::sysclk_select(SysclkSource::hsisys);
                ok = Rcc::sysclk_wait(SysclkSource::hsisys) && ok;
            }
            Rcc::pll_enable(false);
            ok = Rcc::pll_wait(false) && ok;
            ok = Rcc::pll_configure(pll) && ok;
            Rcc::pll_enable(true);
            ok = Rcc::pll_wait(true) && ok;
            Rcc::sysclk_select(SysclkSource::pllrclk);
            ok = Rcc::sysclk_wait(SysclkSource::pllrclk) && ok;
        }

        Rcc::bus_prescalers_unity();

        if (!raising) {
            ok = FlashWaitStates::set(ws) && ok;
        }

        if constexpr (regime != PowerRegime::range1) {
            // 4.1.4's falling order: frequency, wait states (the Range 2
            // column is already in force), then VOS - and the low-power
            // regulator last of all, at a rate 4.3.2 allows it (the
            // static_assert above). Pwr::range() waits VOSF out; entering
            // LPR has no readback to wait for (REGLPF rises, and it is
            // the EXIT that waits on it).
            if (Pwr::range() != 2u) {
                ok = Pwr::range(2) && ok;
            }
            if constexpr (regime == PowerRegime::low_power_run) {
                ok = Pwr::low_power_run(true) && ok;
            }
        }
        return ok;
    }
};

/// The pack of rates a DynamicClock may run at: static Clock tasks, the
/// FIRST the boot rate. A type list and nothing else: the discrete set
/// on this family is the program's own choice of tuples (the file
/// header).
template <typename... Rs>
struct Rates {
    static constexpr uint8_t count = sizeof...(Rs);
};

/**
 * The runtime regime: `Rates<R0, R1, ...>` names the rates - each a
 * static `Clock<source, hz, regime>`, R0 the boot rate - and Users the
 * drivers whose divisors follow SYSCLK, each a ClockUser (util/clock.hpp:
 * serves, prepare, commit), checked by the concept where the list is
 * written and their serves() checked here for every rate of the pack.
 *
 * A switch asks, then tells (docs/design/clock.md): prepare(hz) asks every
 * user whether it may move now and answers ready, busy or cannot, waiting
 * for nothing; commit() runs the target rate's own apply(), with this
 * file's direction-aware steps around it (the file header: a rise leaves
 * low-power run and raises the range FIRST, a fall lets the rate's apply()
 * lower them LAST), and then tells every user the rate reached, in list
 * order; abandon() drops a prepared switch. set(hz) is the three in one
 * call and answers RateChange: done; busy (a user had work in flight - a
 * byte in a transmitter, a transfer, a conversion - and nothing moved: ask
 * again later); refused (not a rate of the pack, a user cannot follow it,
 * or the switch is not the caller's: below); failed (the rate's sequence
 * ran out of a bounded wait - the PLL did not lock, VOSF did not clear -
 * and the clock went back to the rate it left, the users untouched).
 *
 *   using Fast = brio::Clock<brio::ClockSource::pll, 64'000'000>;
 *   using Mid  = brio::Clock<brio::ClockSource::internal, 16'000'000,
 *                            brio::PowerRegime::range2>;
 *   using Slow = brio::Clock<brio::ClockSource::internal, 2'000'000,
 *                            brio::PowerRegime::low_power_run>;
 *   using SysClock = brio::DynamicClock<brio::Rates<Fast, Mid, Slow>,
 *                                       brio::SysTickCounter, Link, brio::Adc>;
 *   constexpr SysClock clock;
 *   SysClock::init();                 // Fast: 64 MHz, Range 1, the prefetch on
 *   // or SysClock::init<2'000'000>(): start at another rate of the set
 *   ...
 *   // during run(), the one switch: a clock round, through the power
 *   // manager the platform type declares the clock for (util/power.hpp)
 *   brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::reply_to<Me, brio::RateOutcome>()});
 *
 * The discrete-rate surface (docs/design/clock.md) is the pack's:
 * rate_count, rate_hz(i), rate_index() - what cortexm/delay.hpp
 * dispatches on so that no division runs at wait time. Two rates may
 * share an hz (16 MHz in Range 1 and in Range 2 are different tuples).
 * A figure names a rate by the family-wide rule (index_of(hz)): the
 * crystal's of a crystal rate and its RC twin, and none where two rates
 * fed alike share it - here every rate runs on HSI16, so every such pair
 * is named by index, set_index<i>() / set_index(i).
 *
 * The three situations (util/clock.hpp's ClockState): `boot`, the reset value, where
 * the clock starts at init() or init(hz) and no program code switches it
 * (the unkeyed switch is private: the library's own, refused from
 * `running` on); `running`, from run_begins() on - the call the kernel
 * makes as run() begins where the program declares this clock in its
 * platform type - where the keyed set(RateKey, hz), the power manager's
 * clock round (util/power.hpp), is the one switch. The third, `failed`, never arises here: every rate of this
 * stratum runs on HSI16 or the PLL fed by it, so the HSE's clock security
 * system has nothing to watch. Main context only: main(), or an active
 * object's handler.
 *
 * WHAT A STOP DOES TO THIS: the part comes out of Stop 0/1 on HSISYS
 * with the PLL off, HSIDIV kept, LPR kept (pwr.hpp fact 4). restore()
 * re-runs the CURRENT rate's apply() and tells nobody - the users were
 * configured for that rate and it is that rate that comes back - and
 * is what stm32g0/sleep.hpp's site calls first thing after a wake; a
 * rate already in force (SWS says so: every HSISYS rate, since HSIDIV
 * survives) costs one register read. Between a wake and that call the
 * record names a rate (a PLL rate) the core is not running, so the site's arm()
 * tells the clock (stop_armed()) and, until the site's disarm(), the
 * rate reads unsettled whenever SWS is off the record's root
 * (rate_settled(), what cortexm/delay.hpp refuses on) - the wake of a
 * second Stop under the same arm, after a handler's restore(), included.
 *
 * A WAIT UNDER A ROUND: under the preemptive kernel a clock round of a
 * higher-priority dispatch can land inside a lower one's delay_us(), and
 * the round restarts SysTick (a new LOAD, VAL cleared) whichever of its
 * two writers the program runs (the BasicTicker, or the SysTickCounter
 * beside a tickless timebase). The clock counts every write of its record
 * (rate_changes()), and the wait starts again when the count moves.
 */
template <typename RateList, ClockUser... Users>
struct DynamicClock;

template <typename... Rs, ClockUser... Users>
struct DynamicClock<Rates<Rs...>, Users...> {
    static constexpr bool is_static = false;
    static constexpr uint8_t rate_count = sizeof...(Rs);
    static_assert(rate_count >= 1, "brio DynamicClock: at least the boot rate");
    static_assert(rate_count <= 16, "brio DynamicClock: sixteen rates is more than any program needs");
    static_assert((Rs::is_static && ...), "brio DynamicClock: every rate is a static Clock task");
    static_assert((users_serve<Users...>(Rs::hz) && ...),
                  "brio DynamicClock: a listed user cannot serve one of the pack's rates (its "
                  "serves() says no)");
#if defined(F_CPU)
    static_assert(false, "brio DynamicClock: F_CPU must not be defined with a runtime clock");
#endif

    /// SYSCLK = HCLK now, and PCLK, which equals it (the prescalers are
    /// pinned at 1 by every rate's apply()).
    static uint32_t hz() { return hz_; }
    static uint32_t pclk_hz() { return hz_; }

    /// The discrete-rate surface: the pack, by position.
    static constexpr uint32_t rate_hz(uint8_t i) { return rate_hz_[i]; }
    static uint8_t rate_index() { return idx_; }
    /// How many times the rate record - hz() and rate_index() - has been
    /// written since reset, wrapping at 2^32: by every switch's entry, the
    /// way back and the landing. A busy-wait in progress
    /// (cortexm/delay.hpp) compares it at each poll, because under the
    /// preemptive kernel (Stm32g0RubatoPlatform) a clock round of a
    /// higher-priority dispatch moves the rate - and restarts SysTick -
    /// under a wait of a lower one; when it moved, the wait starts again at
    /// the rate then in force. Any context; one load.
    [[gnu::always_inline]] static uint32_t rate_changes() { return changes_; }
    /// Whether the rate record names the rate the silicon runs: false from
    /// a switch's first store to its return (the whole of commit(), and
    /// restore()'s entry), and while a Stop the sleep site armed on a rate
    /// not on HSISYS (stop_armed()) stands, whenever SWS does not report
    /// the record's root - every wake of an armed Stop, the second under
    /// one arm as much as the first. A busy-wait (cortexm/delay.hpp)
    /// refuses to begin while it is false, because the record would count
    /// its cycles at a rate the core is not running. Any context; two
    /// loads, and RCC's CFGR while a Stop's mark stands.
    [[gnu::always_inline]] static bool rate_settled() {
        return !switching_ && (!stopped_ || Rcc::sysclk_status() == rate_source_[idx_]);
    }
    /// The sleep site's call as it arms a Stop (its arm() for the standby
    /// and deep rungs, Stop 0 and Stop 1). The exit from either leaves
    /// SYSCLK on HSISYS with HSIDIV, the range and the regulator as they
    /// were and the PLL off (RM0444 4.3.6, 5.3; stm32g0/pwr.hpp, fact 4):
    /// the recorded rate itself when it is an HSISYS rate, HSI16 at the
    /// divider the rate left otherwise (every PLL rate leaves HSIDIV at 0).
    /// So a rate not on HSISYS - the PLL's, and the HSE's, LSI's and LSE's
    /// were they built - is marked: from here to the site's disarm() it
    /// reads unsettled whenever SYSCLK is off the record's root. Main
    /// context.
    static void stop_armed() {
        if (rate_source_[idx_] != SysclkSource::hsisys) {
            stopped_ = true;
        }
    }
    static constexpr PowerRegime rate_regime(uint8_t i) { return rate_regime_[i]; }
    static constexpr SysclkSource rate_source(uint8_t i) { return rate_source_[i]; }
    /// The regime in force now, by the mirror (the silicon's own
    /// readbacks are Pwr::range() and Pwr::low_power_run()).
    static PowerRegime power_regime() { return rate_regime_[idx_]; }

    /// Is U one of the users this clock lists? Drivers assert this in
    /// init(clock) (clock_follows): a clocked driver forgotten in the list
    /// would keep running at the old rate in silence - a compile error
    /// instead.
    template <typename U>
    static constexpr bool lists = (std::same_as<U, Users> || ...);

    /// Whether rate i is fed by a crystal or an external clock (the HSE or
    /// the LSE) rather than by an RC oscillator: false for every rate this
    /// stratum builds today (Clock's sources, above).
    static constexpr bool rate_from_crystal(uint8_t i) { return rate_crystal_[i]; }
    /// The position of the rate `hz` names, or rate_count when it names
    /// none (util/clock.hpp's rate_named_by_hz, docs/design/clock.md "A
    /// rate named by its frequency"): the one rate at `hz`; of a crystal's
    /// rate and its RC twin, the crystal's; none where two rates fed alike
    /// share the figure - those are named by index, which on this stratum,
    /// every rate on HSI16, is every pair at one figure.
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

    /// The boot rate (the pack's first), telling nobody: nothing is
    /// initialized yet - and then the flash PREFETCH on, once, for
    /// Clock::init()'s reasons and with its rule (refused or failed, it
    /// leaves PRFTEN as it found it). A switch and restore() run the
    /// rate's apply(), which keeps PRFTEN as it stands. See Clock::init
    /// for the return.
    static bool init() {
        const bool ok = enter(0);
        if (ok) {
            FlashAccel::prefetch(true);
        }
        return ok;
    }

    /// Start at `hz`, a rate of the set, instead of the boot rate: the
    /// boot's own act - starting at a rate is not a change, so nobody is
    /// asked or told (call it before any user's init(), as init()). False
    /// when `hz` names no rate of the set (index_of(hz)), or as init()'s false, and false
    /// with nothing done once the kernel runs (the clock's `running`
    /// state) or after a crystal's failure. The
    /// template form refuses a rate the set has not got at compile time.
    /// After this, a rate changes only through the power manager's clock
    /// round (util/power.hpp's RateRequested): this clock has no other
    /// public switch.
    static bool init(uint32_t hz) {
        if (state() != ClockState::boot) {
            return false;   // not a boot any more: the rate changes through the manager's round
        }
        const uint8_t i = index_of(hz);
        if (i >= rate_count) {
            return false;
        }
        const bool ok = enter(i);
        if (ok) {
            FlashAccel::prefetch(true);
        }
        return ok;
    }
    template <uint32_t hz>
    static bool init() {
        static_assert(can_run_at(hz), "brio DynamicClock: this frequency names no rate of the Rates "
                                      "pack - none runs at it, or two fed alike do (on this stratum, two "
                                      "on HSI16), which only an index tells apart; start at the "
                                      "pack's first rate with init()");
        return init(hz);
    }

    // ---- the three situations ----------------------------------------------

    /// The situation a switch is in (util/clock.hpp's ClockState).
    static ClockState state() { return running_ ? ClockState::running : ClockState::boot; }
    /// The program's kernel runs from now on: the one switch is the keyed
    /// one, the power manager's. One store; main context,
    /// called once as run() begins.
    static void run_begins() { running_ = true; }

    // ---- the switch: ask, then tell -----------------------------------------

private:   // the switch is the power manager's: its key below, nothing else (util/clock.hpp)
    /// Ask every user whether the clock may move to the rate `hz` names
    /// (index_of(hz)) now, waiting for nothing: `ready` (the switch is prepared:
    /// commit() makes it), `busy` (a user has work in flight: nothing
    /// prepared, ask again), `cannot` (the pack has no such rate, a user
    /// cannot follow it, or the clock is `running` - see run_begins() - so
    /// the switch is not this caller's). Main context.
    static ClockReady prepare(uint32_t hz) { return prepare_index(index_of(hz)); }
    /// The same by position, for a program whose rates share an hz.
    static ClockReady prepare_index(uint8_t i) {
        if (running_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(i);
    }
    /// The keyed forms, the power manager's (util/clock.hpp's RateKey):
    /// the same question in `boot` or `running`.
    static ClockReady prepare(RateKey, uint32_t hz) { return prepare_rate(index_of(hz)); }
    static ClockReady prepare_index(RateKey, uint8_t i) { return prepare_rate(i); }

    /// Make the prepared switch: the clock-tick users' count held, the
    /// rate's sequence, then every user told the rate reached, in list
    /// order. `done`; `failed` (a bounded wait of the sequence ran out: the
    /// clock went back to the rate it left and told nobody but the tick,
    /// restarted there - or, if even that did not take, it landed on the
    /// pack's 16 MHz HSISYS rate (land()), and told every user that);
    /// `refused` when
    /// nothing is prepared (no ready prepare() since the last commit or
    /// abandon). Call it right after the prepare() that answered ready,
    /// in the same handler: the users' readiness is a fact of that
    /// moment. Main context; the sequence's own waits are bounded
    /// (Rcc::ready_spins) and nothing else waits.
    static RateChange commit() {
        static_assert(land_index() < rate_count,
                      "brio DynamicClock: a switch whose rate and whose way back both fail lands on "
                      "HSI16 undivided, and the Rates pack must name that rate - a Clock<ClockSource::"
                      "internal, 16'000'000> in either range - so that the record, delay_us() and "
                      "restore() name the rate the silicon runs and every user's serves() is checked "
                      "for it");
        if (pending_ >= rate_count) {
            return RateChange::refused;
        }
        const uint8_t i = pending_;
        const uint8_t from = idx_;
        pending_ = no_rate;
        const SwitchWindow window;   // unsettled to the return (rate_settled())
        users_hold_tick<Users...>();
        if (enter(i)) {
            users_commit<false, Users...>(hz_);
            return RateChange::done;
        }
        if (enter(from)) {
            users_commit_tick<Users...>(hz_);   // the held count restarted at the rate left
            return RateChange::failed;
        }
        land();
        users_commit<false, Users...>(hz_);
        return RateChange::failed;
    }
    /// Drop a prepared switch: nothing moves.
    static void abandon() { pending_ = no_rate; }

    /// Switch to a rate known at compile time (checked: a rate the pack
    /// does not name does not compile): prepare, then commit, the answers
    /// of set(hz).
    template <uint32_t hz>
    static RateChange set() {
        static_assert(can_run_at(hz), "brio DynamicClock: this frequency names no rate of the Rates "
                                      "pack - none runs at it, or two fed alike do (on this stratum, two "
                                      "on HSI16): set_index<i>()");
        return finish(prepare_index(index_of(hz)));
    }
    /// Switch to a rate chosen at run time: prepare, then commit, in one
    /// call. `done`; `busy` (a user had work in flight, nothing moved);
    /// `refused` (the pack has no such rate, a user cannot follow it, or
    /// the clock is `running`); `failed` (commit()'s). Main context.
    static RateChange set(uint32_t hz) { return finish(prepare(hz)); }
    /// The same by position, for a program whose rates share an hz.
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
    /// (two rates may share a hertz figure: 48 MHz from the HSI's PLL and
    /// from a crystal's) - the power manager's (util/power.hpp's
    /// RateIndexRequested).
    static RateChange set_index(RateKey key, uint8_t i) { return finish(prepare_index(key, i)); }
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

    /// Put the CURRENT rate back after a Stop dropped SYSCLK to HSISYS -
    /// telling nobody (the users hold the divisors for exactly this rate).
    /// True at once when SWS already reports the rate's root, and true
    /// with nothing done while a commit() is in progress in thread mode
    /// (this verb is legal from an ISR - the wake's own, if a program
    /// wants the rate back before the first AO runs - and a switch
    /// parks SYSCLK on HSISYS for a moment on its way to the PLL). The rate
    /// is settled again (rate_settled()) once it answers true from outside
    /// a switch; a false leaves it unsettled.
    static bool restore() {
        if (switching_) {
            return true;
        }
        if (Rcc::sysclk_status() == rate_source_[idx_] || enter(idx_)) {
            drop_stop_mark();
            return true;
        }
        return false;
    }
    /// A switch is in progress: commit() from its first store to its
    /// return, or restore()'s entry.
    static bool switching() { return switching_; }

private:
    static constexpr uint8_t no_rate = 0xFFu;
    static constexpr uint32_t rate_hz_[rate_count] = {Rs::hz...};
    static constexpr bool rate_crystal_[rate_count] = {Rs::from_crystal...};
    static constexpr PowerRegime rate_regime_[rate_count] = {Rs::power_regime...};
    static constexpr SysclkSource rate_source_[rate_count] = {Rs::sysclk_source...};


    /// Where a switch lands when neither the rate asked nor the rate left
    /// would take: the pack's HSISYS rate at 16 MHz (commit() refuses to
    /// compile without one), its Range 2 entry first: 16 MHz runs in
    /// either range, and a park leaves the range where a failed entry left
    /// it, so the regime mirror (power_regime()) then names Range 2, the
    /// stricter of the two, whichever the part is in. A pack that names
    /// the Range 1 entry alone can leave the mirror at Range 1 over a part
    /// in Range 2; the next switch reads the range off the silicon
    /// (Pwr::range()). HSI16 feeds every rate of this stratum, the
    /// PLL's included, so it runs whenever a switch does: HSISYS undivided
    /// waits for nothing that may be dead.
    static constexpr uint8_t land_index() {
        uint8_t found = rate_count;
        for (uint8_t i = 0; i < rate_count; ++i) {
            if (rate_source_[i] == SysclkSource::hsisys && rate_hz_[i] == hsi16_hz) {
                if (rate_regime_[i] == PowerRegime::range2) {
                    return i;
                }
                if (found == rate_count) {
                    found = i;
                }
            }
        }
        return found;
    }
    /// The landing: that rate entered whole; failing that, the core parked
    /// on HSISYS undivided under the same index (park()), so the index the
    /// clock keeps - what restore() puts back, what the way back of the
    /// next commit() enters and what delay_us() dispatches on - names the
    /// rate the silicon runs.
    static void land() {
        if (enter(land_index())) {
            return;
        }
        park();
    }
    /// The wait states a 16 MHz HSISYS needs in either range: table 13's
    /// Range 2 column, the stricter of the two (one; Range 1 wants none).
    static constexpr uint8_t park_wait_states = FlashWaitStates::for_hz_range2(hsi16_hz);
    /// HSISYS undivided as SYSCLK with the PLL off, the range left where it
    /// is: the state every switch passes through, reached by the steps that
    /// wait for nothing a failed entry could have left stuck - low-power
    /// run left first (4.3.2: 16 MHz wants the main regulator), the latency
    /// raised to park_wait_states if it is below (3.3.4: before the
    /// frequency rises; never lowered here), SYSCLK moved to HSISYS before
    /// the divider is cleared, so the core is never above 16 MHz on it.
    static void park() {
        const bool outer = switching_;   // commit()'s window, kept
        switching_ = true;
        if (Pwr::low_power_run()) {
            (void)Pwr::low_power_run(false);
        }
        if (FlashWaitStates::get() < park_wait_states) {
            (void)FlashWaitStates::set(park_wait_states);
        }
        Rcc::hsi_enable(true);
        (void)Rcc::hsi_wait_ready();
        Rcc::sysclk_select(SysclkSource::hsisys);
        (void)Rcc::sysclk_wait(SysclkSource::hsisys);
        Rcc::hsi_div(0);
        Rcc::pll_enable(false);
        hz_ = hsi16_hz;
        idx_ = land_index();
        changes_ = changes_ + 1u;
        switching_ = outer;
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

    /// The switch, for one rate of the pack, in the order the file
    /// header states. The mirror is written BEFORE the rate's apply() so
    /// that a delay_us dispatching on the index agrees from the first
    /// instruction after the switch, and the count moves with it; a failed
    /// apply() returns false and the mirror then names what was ASKED,
    /// which the caller corrects by the next entry (commit()'s way back,
    /// then its landing).
    template <typename R>
    static bool enter_rate(uint8_t i) {
        const bool outer = switching_;   // commit()'s window, kept
        switching_ = true;
        bool ok = true;
        if constexpr (R::power_regime == PowerRegime::range1) {
            // Rising into Range 1: the regulator before anything - LPR
            // off and REGLPF clear (4.3.2), then VOS 1 and VOSF clear
            // (4.1.4) - because R::apply() refuses a core in Range 2.
            if (Pwr::low_power_run()) {
                ok = Pwr::low_power_run(false);
            }
            if (Pwr::range() != 1u) {
                ok = Pwr::range(1) && ok;
            }
        }
        // (A Range 2 rate's apply() leaves LPR itself and lowers the
        // range last - nothing to do here in that direction.)
        hz_ = R::hz;
        idx_ = i;
        changes_ = changes_ + 1u;
        ok = R::apply() && ok;
        if constexpr (R::sysclk_source == SysclkSource::pllrclk) {
            // HSISYS IS NOT LEFT DIVIDED BEHIND A PLL RATE. A PLL rate
            // takes HSI16 undivided and its apply() has no reason to
            // touch HSIDIV, so a program that came up the ladder from
            // HSISYS/8 would keep the divider - harmless to the rate,
            // measured,
            // and NOT harmless to what a Stop lands on (HSISYS at 2 MHz
            // instead of 16, and ES0548 2.2.4's wake hazard along with
            // it). SYSCLK is on the PLL here, so the write is free.
            Rcc::hsi_div(0);
        }
        switching_ = outer;
        return ok;
    }

    /// Dispatch by position: a fold over the pack that stops at the
    /// i-th member (no table, no RAM).
    static bool enter(uint8_t i) {
        bool ok = false;
        uint8_t k = 0;
        ((k == i ? (ok = enter_rate<Rs>(k), true) : (++k, false)) || ...);
        return ok;
    }

    /// The rate record, hz() and rate_index(): written by every switch's
    /// entry, which under the preemptive kernel may be a clock round of a
    /// higher-priority dispatch landing inside a lower one, between any two
    /// of its instructions. Volatile, so that every read is a load of the
    /// word as it stands: a plain word lets the compiler keep a load made
    /// before the round wrote it. Each is one aligned access, so a load
    /// sees one side of a store; a reader that needs the two of one moment
    /// reads them between two reads of rate_changes(), as cortexm/delay.hpp's
    /// wait does.
    static inline volatile uint32_t hz_ = rate_hz_[0];
    static inline volatile uint8_t idx_ = 0;
    /// rate_changes(): moved with every write of hz_ and idx_. Volatile, so
    /// that a wait's poll loads it each turn; one word, so a load sees
    /// either side of a store. No context writes it while another's entry
    /// is open: every entry sets switching_ before its increment, and
    /// restore(), the one verb a handler calls, returns at once while
    /// switching_ stands. A wait compares the count with the value it read
    /// itself, and every context that moves the rate under a wait finishes
    /// its increment before the wait polls again.
    static inline volatile uint32_t changes_ = 0;
    static inline uint8_t pending_ = no_rate;
    static inline bool running_ = false;
    /// Main context's and restore()'s, which the switch's own flag keeps
    /// apart.
    static inline volatile bool switching_ = false;
    /// A Stop armed on a rate not on HSISYS and not yet disarmed: set by stop_armed() in main
    /// context (the site's arm()), dropped by a restore() made with no Stop
    /// armed (drop_stop_mark()) - plain stores on both sides, no
    /// read-modify-write.
    static inline volatile bool stopped_ = false;
    /// The rate is back; the Stop's mark goes with the Stop alone. While
    /// SLEEPDEEP still stands - a handler's restore() under an armed Stop,
    /// the site not yet disarmed - the kernel may idle into that Stop
    /// again, and its wake leaves SYSCLK off the record once more: the
    /// mark stays, and rate_settled() keeps judging the rate by SWS. The
    /// site's disarm() drops SLEEPDEEP before it restores, so its
    /// restore() ends the mark.
    static void drop_stop_mark() {
        if (!Pwr::deep_sleep()) {
            stopped_ = false;
        }
    }
    /// A commit()'s window: switching_ from its first store to whichever
    /// return it takes, so the record is never read as settled between a
    /// failed entry and the way back, or before the landing, or while the
    /// users are told.
    struct SwitchWindow {
        SwitchWindow() { switching_ = true; }
        ~SwitchWindow() { switching_ = false; }
        SwitchWindow(const SwitchWindow&) = delete;
        SwitchWindow& operator=(const SwitchWindow&) = delete;
    };
};

} // namespace brio
