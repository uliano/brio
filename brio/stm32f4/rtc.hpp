/*
 * rtc.hpp
 *
 * The STM32F4's real-time clock and the backup domain it lives in: a BCD
 * calendar, two alarms, a periodic wake, a timestamp, one or two tamper
 * inputs and twenty words of memory that outlive every reset but the
 * domain's own.
 *
 *  RtcDomain  this family's: the gate and the clock - PWR_CR.DBP, the whole
 *             of RCC_BDCR (the LSE with its bypass and drive mode, RTCSEL,
 *             RTCEN, BDRST) and RCC_CFGR's RTCPRE, the HSE divider that only
 *             this chapter has a use for. The LSI it may select is
 *             stm32f4/clock.hpp's Rcc.
 *  Rtc        the driver, brio/st/rtc_v2.hpp, over this chip's table
 *             (Stm32f4Rtc below): the clock, and in this version the tampers
 *             and the backup registers too.
 *
 * The smallest use brings the domain up on the crystal and sets a calendar
 * only if none survived (docs/stm32f4/rtc.md explains it line by line):
 *
 *     brio::RtcDomain::pwr_bus_clock(true);
 *     brio::RtcDomain::unlock(true);
 *     if (brio::RtcDomain::selected() != brio::RtcClockSource::lse) {
 *         brio::RtcDomain::reset();     // RTCSEL is one-way; costs the backup words
 *     }
 *     brio::RtcDomain::lse_enable(true);
 *     if (!brio::RtcDomain::lse_wait_ready()) { ... no crystal ... }
 *     brio::RtcDomain::open(brio::RtcClockSource::lse);
 *     if (!brio::Rtc::calendar_set()) {
 *         brio::Rtc::init(brio::RtcPrescalers{}, brio::RtcDateTime{12, 0, 0, 1, 6, 24, 6});
 *     }
 *     brio::Rtc::wait_sync();
 *
 * What Rtc does, and which context may call it, is in its header and in
 * docs/st/rtc_v2.md; what is this chip's is here and in docs/stm32f4/rtc.md.
 * RtcDomain's verbs are read-modify-writes of shared registers for setup and
 * the main context; lse_wait_ready() alone waits, about 10 s at 100 MHz for
 * a crystal that never starts; none masks interrupts. A program that uses
 * stm32f4/sleep.hpp's timed sleep site hands the RTC to it whole.
 *
 * Four facts of this silicon:
 *
 * 1. The domain is locked at every reset: PWR_CR.DBP (RM0383 5.4.1) gates
 *    RCC_BDCR, every RTC register and every backup register, and is clear
 *    after a system reset. Writing it needs a read back before its effect
 *    can be relied on (5.4.1's note, and ES0206 2.2.9: the delay grows with
 *    the APB1 prescaler); unlock() does that read.
 *
 * 2. RTCSEL is one-way, and the way back is a domain reset. 6.2.8: "Once
 *    the RTCCLK clock source has been selected, the only possible way of
 *    modifying the selection is to reset the power domain." select()
 *    answers false rather than pretending, and reset() - BDRST - is a
 *    separately spelled verb: it wipes the calendar, the prescalers, the
 *    alarms, the wake-up timer, both calibrations, the timestamp, the
 *    tampers, the twenty backup registers and the clock choice.
 *
 * 3. The RTC keeps running under system reset (17.3.7): on the LSE or the
 *    LSI nothing but a domain reset stops the counter; a system reset clears
 *    the shadow registers and INIT, INITF and RSF. INITS says whether the
 *    calendar was ever set.
 *
 * 4. The interrupts are three, through configurable EXTI lines (17.5): the
 *    alarms on 17 and RTC_Alarm, the wake-up timer on 22 and RTC_WKUP, the
 *    tampers and the timestamp on 21 and TAMP_STAMP. Such a line needs its
 *    rising edge selected and its mask opened, and latches a pending bit the
 *    handler must clear; both go through stm32f4/exti.hpp's verbs.
 *
 * Why RCC_BDCR and RCC_CFGR's RTCPRE live here and not in clock.hpp:
 * RCC_BDCR is unreachable without PWR_CR.DBP, RTCSEL's consequences are
 * undone only by wiping a calendar, and its other bits are this chapter's;
 * RTCPRE divides the HSE for RTCSEL's third choice alone and "must be
 * configured before selecting the RTC clock source" (6.3.3). The LSI is the
 * watchdog's root too, outside the backup domain, and stays Rcc's.
 *
 * Errata, ES0287 Rev 6 (the STM32F411; every RTC item applies to all its
 * revisions), with the ES0206 and ES0298 twins where a verb answers one:
 *  - 2.8.2 (the lock of the calendar's copies may miss): the table says the
 *    copies are not sound, and the driver reads the running counters
 *    (BYPSHAD), the erratum's first workaround;
 *  - 2.8.3 (one interrupt of a shared line masked by another) and 2.8.4 (the
 *    calendar on consecutive INIT entries): the driver answers both;
 *  - 2.8.1 (a tamper detected as a falling-edge input is disabled with its
 *    pin high): no workaround; tamper_disarm() clears the flag it may have
 *    raised;
 *  - 2.8.5 (an alarm flag set again and again under a debugger's halt, with
 *    the sub-seconds compared): no workaround; the handlers' loop is
 *    bounded;
 *  - 2.2.10 (PC13 transitions disturb the LSE on the LQFP and UFQFPN
 *    packages): nothing to code. PC13 is RTC_AF1, the pad every tamper,
 *    timestamp and output of the clock reaches;
 *  - 2.2.12 (a missed backup-domain reset after a supply dip): reset(),
 *    called by a program that finds the power-on reset flag.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/rtc_v2.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/exti.hpp"
#include "stm32f4/pwr.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// The RTC domain: the gate, the clock and the one-way choices (RM0383 6.2.8)
// =============================================================================

/// RCC_BDCR.RTCSEL: what RTCCLK is. `none` is the reset value and means
/// the RTC has no clock at all - not an error, just a peripheral that
/// will never tick.
enum class RtcClockSource : uint8_t {
    none = 0,
    lse = 1,
    lsi = 2,
    hse_divided = 3,
};

/// RCC_BDCR.LSEMOD, where the part has it (rtc_has_lse_mode()): the
/// oscillator's drive. "Low power" is the reset value and what a watch
/// crystal on a clean board wants; "high drive" starts a reluctant one.
enum class LseMode : uint8_t { low_power = 0, high_drive = 1 };

/// The RTCPRE code that divides the HSE down to `want_hz` exactly, or 0
/// when no legal code does. The field is 5 bits and ITS VALUE IS THE
/// DIVIDER, with 0 and 1 both meaning "no clock" (6.3.3), so the search
/// is over 2..31. 6.2.8 wants 1 MHz at the RTC, which a 25 MHz crystal
/// reaches at /25 and an 8 MHz one at /8; an HSE above 31 MHz, or one
/// that is not a whole multiple of the wanted rate, reaches it at none.
constexpr uint8_t rtc_hse_divider_for(uint32_t hse_hz, uint32_t want_hz = 1'000'000u) {
    if (want_hz == 0u || hse_hz == 0u || hse_hz % want_hz != 0u) {
        return 0;
    }
    const uint32_t div = hse_hz / want_hz;
    return (div >= 2u && div <= 31u) ? static_cast<uint8_t>(div) : 0u;
}

/**
 * The RTC domain's gate and clock tree.
 *
 * ORDER, AND IT IS RM0383 5.1.2's: open the PWR bus clock, set DBP,
 * select RTCCLK, set RTCEN. `open()` is those four in one call; the
 * individual verbs exist because a boot that has to reset the domain
 * first does them in a different order, and because a suite has to be
 * able to prove each one.
 */
struct RtcDomain {
    RtcDomain() = delete;

    /// A bound for the ready and reset waits that are the silicon's own
    /// handful of cycles. At 100 MHz this is a few tens of milliseconds -
    /// long enough for anything but a crystal's start-up, and short
    /// enough that a dead oscillator is reported instead of hanging the
    /// program.
    static constexpr uint32_t ready_spins = 2'000'000UL;

    /// The bound for an LSE CRYSTAL, which is a different order of
    /// magnitude: the oscillator's start-up is specified in seconds, not
    /// cycles (DS10314 table 39 gives 2 s typical), and measured at
    /// 0.4 s on the bench board. 40 000 000 polls of a BDCR read and the
    /// watchdog's serve() (a call, about 25 cycles a poll in the release
    /// image) last about 10 s at 100 MHz, and at least 2 s at five cycles;
    /// lse_wait_ready() takes the bound as an argument for a board that
    /// wants to wait longer or give up sooner.
    static constexpr uint32_t lse_ready_spins = 40'000'000UL;

    // ---- the gate outside BDCR ----------------------------------------------

    /// RCC_APB1ENR.PWREN - the PWR block's bus clock, clear at reset. A
    /// peripheral without its bus clock does not answer register reads,
    /// so this comes first. It is stm32f4/pwr.hpp's verb, called here
    /// rather than duplicated.
    static void pwr_bus_clock(bool on) { Pwr::bus_clock(on); }
    static bool pwr_bus_clock() { return Pwr::bus_clock(); }

    /**
     * PWR_CR.DBP - "disable backup domain write protection" (5.4.1).
     * Needs pwr_bus_clock() first.
     *
     * THE READ BACK IS THE CHAPTER'S OWN: "depending on the APB1
     * prescaler, there is a delay between writing to DBP and the
     * effective disabling/enabling of the backup domain protection.
     * Therefore, a dummy read operation to the PWR_CR register is
     * required just after writing to the DBP bit." ES0206 2.2.9 says the
     * same as an erratum. One read is not a proof that the protection has
     * moved - unlocked() is - but it is what the manual asks for, and the
     * verb answers the readback so a caller can insist.
     */
    static bool unlock(bool on) {
        Pwr::bus_clock(true);
        PWR->CR = on ? (PWR->CR | PWR_CR_DBP) : (PWR->CR & ~PWR_CR_DBP);
        return unlocked() == on;
    }
    static bool unlocked() { return (PWR->CR & PWR_CR_DBP) != 0u; }

    // ---- RCC_BDCR -----------------------------------------------------------

    static uint32_t bdcr() { return RCC->BDCR; }

    /**
     * Reset the whole backup domain - BDRST, the way back from every
     * one-way bit in this register.
     *
     * WHAT IT COSTS: the calendar, the prescalers, both alarms, the
     * wake-up timer, both calibrations, the timestamp, TAFCR, THE TWENTY
     * BACKUP REGISTERS and the clock choice (17.3.7). Needs DBP.
     *
     * It is also ES0287 2.2.12's workaround: a supply dip can leave the
     * domain without the power-on reset it was owed, and the way out is
     * this verb, called by a program that finds a power-on reset flag.
     *
     * The pulse is written, read back so it is long enough, then
     * released - ES0206 2.2.9's second measure ("wait for the end of the
     * operation ... via a polling loop on targeted registers") applied to
     * the register the pulse is in.
     */
    static void reset() {
        RCC->BDCR = RCC_BDCR_BDRST;
        (void)RCC->BDCR;
        RCC->BDCR = 0u;
        (void)RCC->BDCR;
    }

    // ---- LSE ----------------------------------------------------------------

    static void lse_enable(bool on) {
        RCC->BDCR = on ? (RCC->BDCR | RCC_BDCR_LSEON) : (RCC->BDCR & ~RCC_BDCR_LSEON);
    }
    static bool lse_enabled() { return (RCC->BDCR & RCC_BDCR_LSEON) != 0u; }
    static bool lse_ready() { return (RCC->BDCR & RCC_BDCR_LSERDY) != 0u; }

    /// Bounded wait for LSERDY. False = the crystal did not start in
    /// `spins` turns, which is a FACT about the board (no crystal fitted,
    /// or a bad one) and not an error to be swallowed - or a windowed
    /// WWDG's half of its time ran out first. A running watchdog is served
    /// at every turn (stm32f4/watchdog_wait.hpp): the wait is seconds long.
    static bool lse_wait_ready(uint32_t spins = lse_ready_spins) {
        if (lse_ready()) {
            return true;
        }
        WatchdogDuringWait w;
        for (uint32_t i = 0; i < spins; ++i) {
            if (lse_ready()) {
                return true;
            }
            if (!w.serve()) {
                return false;
            }
        }
        return false;
    }

    /// LSEBYP - an external square wave on OSC32_IN instead of a crystal.
    /// "This bit can be written only when the LSE clock is disabled"
    /// (6.3.17), which is the refusal.
    static bool lse_bypass(bool on) {
        if (lse_enabled() || lse_ready()) {
            return false;
        }
        RCC->BDCR = on ? (RCC->BDCR | RCC_BDCR_LSEBYP) : (RCC->BDCR & ~RCC_BDCR_LSEBYP);
        return true;
    }
    static bool lse_bypass() { return (RCC->BDCR & RCC_BDCR_LSEBYP) != 0u; }

    /// Whether this part's RCC_BDCR carries LSEMOD at all.
    static constexpr bool has_lse_mode() { return rtc_has_lse_mode(); }

    /**
     * LSEMOD, the oscillator's drive (6.3.17). Written with the
     * oscillator STOPPED: the chapter attaches no rule of its own, but a
     * drive change under a running crystal is a change of the working
     * point of an oscillator whose start-up is already measured in
     * seconds, so this verb refuses it the way lse_bypass() refuses.
     * False on a part whose header has no LSEMOD, with nothing written.
     */
    static bool lse_mode(LseMode m) {
#if defined(RCC_BDCR_LSEMOD)
        if (lse_enabled() || lse_ready()) {
            return false;
        }
        RCC->BDCR = (m == LseMode::high_drive) ? (RCC->BDCR | RCC_BDCR_LSEMOD)
                                               : (RCC->BDCR & ~RCC_BDCR_LSEMOD);
        return true;
#else
        (void)m;
        return false;
#endif
    }
    static LseMode lse_mode() {
#if defined(RCC_BDCR_LSEMOD)
        return (RCC->BDCR & RCC_BDCR_LSEMOD) != 0u ? LseMode::high_drive : LseMode::low_power;
#else
        return LseMode::low_power;
#endif
    }

    // ---- the HSE divider (RCC_CFGR.RTCPRE) ----------------------------------

    /**
     * RTCPRE - the HSE division that feeds RTCSEL's third choice
     * (6.3.3). The value IS the divider: 2..31, with 0 and 1 meaning "no
     * clock". Refused outside that range, and refused once a source is
     * selected, because the chapter says these bits "must be configured
     * if needed before selecting the RTC clock source" and the selection
     * is one-way.
     */
    static bool hse_divider(uint8_t div) {
        if (div < 2u || div > 31u || selected() != RtcClockSource::none) {
            return false;
        }
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_RTCPRE_Msk) |
                    (static_cast<uint32_t>(div) << RCC_CFGR_RTCPRE_Pos);
        return true;
    }
    static uint8_t hse_divider() {
        return static_cast<uint8_t>((RCC->CFGR & RCC_CFGR_RTCPRE_Msk) >> RCC_CFGR_RTCPRE_Pos);
    }

    // ---- RTCSEL and RTCEN ---------------------------------------------------

    static RtcClockSource selected() {
        return static_cast<RtcClockSource>((RCC->BDCR & RCC_BDCR_RTCSEL_Msk) >>
                                           RCC_BDCR_RTCSEL_Pos);
    }

    /**
     * Choose RTCCLK. ONE-WAY (6.2.8): false when a DIFFERENT source is
     * already selected - the caller's way out is reset(), and saying so
     * is the whole reason this returns a bool. Re-selecting what is
     * already in force is a no-op and true.
     */
    static bool select(RtcClockSource s) {
        const RtcClockSource now = selected();
        if (now == s) {
            return true;
        }
        if (now != RtcClockSource::none) {
            return false;
        }
        RCC->BDCR = (RCC->BDCR & ~RCC_BDCR_RTCSEL_Msk) |
                    ((static_cast<uint32_t>(s) << RCC_BDCR_RTCSEL_Pos) & RCC_BDCR_RTCSEL_Msk);
        return selected() == s;
    }

    static void enable(bool on) {
        RCC->BDCR = on ? (RCC->BDCR | RCC_BDCR_RTCEN) : (RCC->BDCR & ~RCC_BDCR_RTCEN);
    }
    static bool enabled() { return (RCC->BDCR & RCC_BDCR_RTCEN) != 0u; }

    // ---- the composed boot verb ---------------------------------------------

    /**
     * The whole of 5.1.2's sequence: the PWR bus clock, DBP, RTCSEL,
     * RTCEN. False when the domain could not be unlocked, or when the
     * source could not be chosen because a different one already stands -
     * `wipe` is how a caller says "and reset the domain first if you
     * must", which is what a program wanting LSE has to do on a board
     * whose domain came up on something else (fact 2).
     *
     * Does NOT start LSE or LSI: which oscillator to run and how long to
     * wait for it is the application's, and the enable/wait pairs are
     * right there. A domain with no source chosen is not reset; after a
     * wipe that was made LSE is off and must be started again.
     */
    static bool open(RtcClockSource s, bool wipe = false) {
        if (!unlock(true)) {
            return false;
        }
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
// The clock: this chip's table, and the driver over it
// =============================================================================

/// What the STM32F4 answers to RtcV2Chip.
struct Stm32f4Rtc : Stm32f4Chip {
    using RtcRegs = RtcV2Regs;
    [[gnu::always_inline]] static RtcRegs::Block<Word>& rtc_regs() {
        return block_at<RtcRegs::Block<Word>>(RTC_BASE);
    }
    static constexpr Irq rtc_alarm_irq = brio::rtc_alarm_irq();
    static constexpr Irq rtc_wakeup_irq = brio::rtc_wakeup_irq();
    static constexpr Irq rtc_stamp_irq = brio::rtc_tamper_stamp_irq();
    static constexpr uint8_t rtc_alarm_line = rtc_alarm_exti_line;
    static constexpr uint8_t rtc_wakeup_line = rtc_wakeup_exti_line;
    static constexpr uint8_t rtc_stamp_line = rtc_tamper_stamp_exti_line;
    static constexpr bool rtc_line_latched = true;
    static void rtc_line_open(uint8_t line) {
        (void)Exti::sense(line, ExtiSense::rising);
        (void)Exti::interrupt(line, true);
    }
    static bool rtc_line_is_open(uint8_t line) {
        return Exti::interrupt(line) && Exti::sense(line) == ExtiSense::rising;
    }
    [[gnu::always_inline]] static void rtc_line_clear(uint8_t line) { (void)Exti::clear(line); }
    static constexpr bool rtc_shadow_sound = false;
    static constexpr bool rtc_stamp_off_raises = false;
    /// DBGMCU_APB1_FZ, which a system reset leaves as it is: what a debugger
    /// left there is what the next boot finds.
    static bool rtc_debug_freeze() { return (DBGMCU->APB1FZ & DBGMCU_APB1_FZ_DBG_RTC_STOP) != 0u; }
    static void rtc_debug_freeze(bool on) {
        DBGMCU->APB1FZ = on ? (DBGMCU->APB1FZ | DBGMCU_APB1_FZ_DBG_RTC_STOP)
                            : (DBGMCU->APB1FZ & ~DBGMCU_APB1_FZ_DBG_RTC_STOP);
    }
    /// The manuals', not the header's: one input on the STM32F411, two and a
    /// second pad where a manual that was read shows them (device_tables.hpp).
    static constexpr uint8_t rtc_tamper_inputs = rtc_pad_facts().tamper_inputs;
    static constexpr bool rtc_has_second_pad = rtc_pad_facts().has_af2;
    static constexpr uint8_t rtc_backup_count = rtc_backup_registers();
};

using Rtc = RtcV2<Stm32f4Rtc>;
using RtcFlag = Rtc::Flag;

constexpr bool tamper_input_valid(const TamperInput& t) { return Rtc::tamper_input_valid(t); }

} // namespace brio
