/*
 * rtc.hpp
 *
 * The STM32G4's real-time clock and its tamper and backup block: a calendar,
 * two alarms and a periodic wake that survive a reset and run through every
 * sleep mode, and the backup registers that survive with them. All of it
 * lives in the RTC domain, a power domain a system reset does not reach.
 * Three types, each a monostate (static members only, nothing to
 * instantiate):
 *
 *  RtcDomain  this family's: the domain's gate (PWR_CR1.DBP), the bus clock
 *             (RCC_APB1ENR1.RTCAPBEN) and the RTC's fields of RCC_BDCR -
 *             RTCSEL, RTCEN and BDRST, the way back from the one-way choice.
 *             The LSE itself is stm32g4/clock.hpp's Rcc.
 *  Rtc        the driver of the clock, brio/st/rtc_v2.hpp, over this chip's
 *             table (Stm32g4Rtc below).
 *  Tamp       the driver of the tamper block, brio/st/tamp_g0.hpp, over the
 *             same table: the backup registers and the tampers.
 *
 * What Rtc and Tamp do, and which context may call them, is in those two
 * headers and in docs/st/rtc_v2.md; what is this chip's is here and in
 * docs/stm32g4/rtc.md. RtcDomain's verbs are read-modify-writes of shared
 * registers, for setup or an active object's handler; none waits and none
 * masks interrupts.
 *
 * Four facts of this silicon:
 *
 * 1. DBP (RM0440 6.4.1, 6.1.3) gates every write into the domain and is
 *    clear after a system reset.
 *
 * 2. RTCSEL is one-way (7.4.27: "it cannot be changed anymore unless the RTC
 *    domain is reset, or unless a failure is detected on LSE", a detection
 *    that no verb here arms), so select() answers false when another source
 *    stands, and reset() - BDRST - is a separately spelled verb: it wipes
 *    the calendar, the alarms, the prescalers, the backup registers, the
 *    clock choice, and stops the LSE.
 *
 * 3. Three vectors, and EXTI lines that latch (table 101): the alarms on
 *    line 17 and RTC_Alarm, the wake-up timer on line 20 and RTC_WKUP, the
 *    timestamp and the tampers on line 19 and RTC_TAMP_LSECSS, which the
 *    LSE's clock-security system shares. A line needs its rising edge
 *    selected and its mask opened, and its pending bit cleared in the
 *    handler. Since the timestamp and the tampers share a latched line they
 *    are served together, by Tamp::tamper_stamp_isr().
 *
 * 4. On the LSE or the LSI the RTC keeps running under system reset
 *    (7.2.12).
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/rtc_v2.hpp"
#include "st/tamp_g0.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/pwr.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// The domain: the gate, the clock and the one-way choice (6.1.3, 7.4.27)
// =============================================================================

/// RCC_BDCR.RTCSEL: what RTCCLK is. `none` is the domain-reset value: the
/// RTC has no clock and never ticks. The LSI and the HSE are the program's
/// to start.
enum class RtcClockSource : uint8_t { none = 0, lse = 1, lsi = 2, hse_div32 = 3 };

/**
 * The RTC domain's gate and the RTC's clock. The order is 6.1.3's: DBP, the
 * clock source, RTCEN; open() is all of it in one call. Every verb is a
 * read-modify-write from setup or an active object's handler.
 */
struct RtcDomain {
    RtcDomain() = delete;

    /// RCC_APB1ENR1.RTCAPBEN: the APB interface to the RTC and TAMP
    /// registers. Distinct from RTCEN, the RTC's own clock: the counter runs
    /// with this bit clear, but nothing can read or write it.
    static void apb_clock(bool on) { Rcc::apb1r1_clock(RCC_APB1ENR1_RTCAPBEN, on); }
    static bool apb_clock() { return Rcc::apb1r1_clock(RCC_APB1ENR1_RTCAPBEN); }

    /// PWR_CR1.DBP, read back so that the write is in force before the next
    /// access to the domain.
    static void unlock(bool on) {
        Pwr::backup_access(on);
        (void)unlocked();
    }
    static bool unlocked() { return (PWR->CR1 & PWR_CR1_DBP) != 0u; }

    static uint32_t bdcr() { return RCC->BDCR; }

    /// Reset the whole domain - BDRST, at the price of fact 2. The pulse is
    /// read back between its two stores. Needs DBP; returns at once. The
    /// LSE takes its start-up time again before the RTC can run on it.
    static void reset() {
        RCC->BDCR = RCC_BDCR_BDRST;
        (void)RCC->BDCR;
        RCC->BDCR = 0u;
        (void)RCC->BDCR;
    }

    static RtcClockSource selected() {
        return static_cast<RtcClockSource>((RCC->BDCR & RCC_BDCR_RTCSEL_Msk) >> RCC_BDCR_RTCSEL_Pos);
    }

    /// Choose RTCCLK. One-way: false when another source is already
    /// selected - the way out is reset(). Selecting what is in force is a
    /// no-op and true. Needs DBP; the answer is the register read back.
    static bool select(RtcClockSource s) {
        const RtcClockSource now = selected();
        if (now == s) {
            return true;
        }
        if (now != RtcClockSource::none) {
            return false;
        }
        RCC->BDCR = (RCC->BDCR & ~RCC_BDCR_RTCSEL_Msk) | (static_cast<uint32_t>(s) << RCC_BDCR_RTCSEL_Pos);
        return selected() == s;
    }

    /// RTCEN: the RTC's own clock, on or off; RTCSEL stands first.
    static void enable(bool on) {
        RCC->BDCR = on ? (RCC->BDCR | RCC_BDCR_RTCEN) : (RCC->BDCR & ~RCC_BDCR_RTCEN);
    }
    static bool enabled() { return (RCC->BDCR & RCC_BDCR_RTCEN) != 0u; }

    /**
     * DBP, the RTC's APB interface, RTCSEL, RTCEN. False when the source
     * could not be chosen because another one stands; `wipe` says "reset the
     * domain first if you must", at reset()'s price. Starts no oscillator:
     * that is Rcc::lse_enable(), which a program calls first and again after
     * a wipe.
     */
    static bool open(RtcClockSource s, bool wipe = false) {
        unlock(true);
        if (!unlocked()) {
            return false;
        }
        apb_clock(true);
        if (wipe && selected() != s && selected() != RtcClockSource::none) {
            reset();
        }
        if (!select(s)) {
            return false;
        }
        enable(true);
        return enabled();
    }
};

// =============================================================================
// The clock and the tamper block: this chip's table, and the drivers over it
// =============================================================================

/// What the STM32G4 answers to RtcV2Chip and TampG0Chip.
struct Stm32g4Rtc : Stm32g4Chip {
    using RtcRegs = RtcV3Regs;
    [[gnu::always_inline]] static RtcRegs::Block<Word>& rtc_regs() {
        return block_at<RtcRegs::Block<Word>>(RTC_BASE);
    }
    static constexpr Irq rtc_alarm_irq = RTC_Alarm_IRQn;
    static constexpr Irq rtc_wakeup_irq = RTC_WKUP_IRQn;
    static constexpr Irq rtc_stamp_irq = RTC_TAMP_LSECSS_IRQn;
    static constexpr uint8_t rtc_alarm_line = 17;
    static constexpr uint8_t rtc_wakeup_line = 20;
    static constexpr uint8_t rtc_stamp_line = 19;
    static constexpr bool rtc_line_latched = true;
    /// The rising edge and the mask of a line (15.5.1, 15.5.3), all three in
    /// the first bank.
    static void rtc_line_open(uint8_t line) {
        EXTI->RTSR1 = EXTI->RTSR1 | (1UL << line);
        EXTI->IMR1 = EXTI->IMR1 | (1UL << line);
    }
    static bool rtc_line_is_open(uint8_t line) {
        return ((EXTI->RTSR1 & EXTI->IMR1) & (1UL << line)) != 0u;
    }
    /// The pending bit, cleared by a 1 (15.5.6).
    [[gnu::always_inline]] static void rtc_line_clear(uint8_t line) { EXTI->PR1 = 1UL << line; }
    /// The errata sheet's items on the RTC were not read (docs/stm32g4/rtc.md),
    /// so the driver keeps to the running counters, right whether the copies
    /// are sound or not.
    static constexpr bool rtc_shadow_sound = false;
    static constexpr bool rtc_stamp_off_raises = false;
    /// DBGMCU_APB1FZR1 (47.16.2).
    static bool rtc_debug_freeze() { return (DBGMCU->APB1FZR1 & DBGMCU_APB1FZR1_DBG_RTC_STOP) != 0u; }
    static void rtc_debug_freeze(bool on) {
        DBGMCU->APB1FZR1 = on ? (DBGMCU->APB1FZR1 | DBGMCU_APB1FZR1_DBG_RTC_STOP)
                              : (DBGMCU->APB1FZR1 & ~DBGMCU_APB1FZR1_DBG_RTC_STOP);
    }

    using TampRegs = TampG0Regs;
    [[gnu::always_inline]] static TampRegs::Block<Word>& tamp_regs() {
        return block_at<TampRegs::Block<Word>>(TAMP_BASE);
    }
    static constexpr Irq tamp_irq = RTC_TAMP_LSECSS_IRQn;
    static constexpr uint8_t tamp_line = 19;
    /// TAMP_IN1 on PC13, TAMP_IN2 on PA0, TAMP_IN3 on PE6, which the
    /// packages of 48 pins do not bond (DS12288 table 12).
    static constexpr uint8_t tamp_inputs = 3;
    static constexpr uint32_t tamp_internal =
        TAMP_CR1_ITAMP3E | TAMP_CR1_ITAMP4E | TAMP_CR1_ITAMP5E | TAMP_CR1_ITAMP6E;
    /// 32 of them, 16 on the STM32G431 and the STM32G441: the header's own.
    static constexpr uint8_t tamp_backup_count = static_cast<uint8_t>(
        (sizeof(TAMP_TypeDef) - __builtin_offsetof(TAMP_TypeDef, BKP0R)) / sizeof(uint32_t));
};

using Rtc = RtcV2<Stm32g4Rtc>;
using Tamp = TampG0<Stm32g4Rtc>;
using RtcFlag = Rtc::Flag;
using TampFlag = Tamp::Flag;

/// The flag of input `index`, from 1, and of internal tamper `y`, by the
/// manual's number; 0 for one this chip has not.
constexpr uint32_t tamper_flag(uint8_t index) { return TampFlag::input(index); }
constexpr uint32_t internal_tamper_flag(uint8_t y) { return TampFlag::internal_source(y); }
constexpr bool tamper_input_valid(const TamperInput& t, TamperFilter f) { return Tamp::input_valid(t, f); }

} // namespace brio
