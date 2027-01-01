/*
 * rtc.hpp
 *
 * The STM32G0's real-time clock and its tamper and backup block: a calendar,
 * two alarms and a periodic wake that survive a reset and run through every
 * sleep mode, and five words of memory that survive with them. All of it
 * lives in the RTC domain, a power domain a system reset does not reach.
 * Three types, each a monostate (static members only, nothing to
 * instantiate):
 *
 *  RtcDomain  this family's: the domain's gate (PWR_CR1.DBP), the bus clock
 *             (RCC_APBENR1.RTCAPBEN) and the whole of RCC_BDCR - the LSE
 *             with its drive, bypass and clock-security system, RTCSEL,
 *             RTCEN, the low-speed clock output, and BDRST, the way back out
 *             of every one-way decision.
 *  Rtc        the driver of the clock, brio/st/rtc_v2.hpp, over this chip's
 *             table (Stm32g0Rtc below).
 *  Tamp       the driver of the tamper block, brio/st/tamp_g0.hpp, over the
 *             same table: the five backup registers and the tampers.
 *
 * What Rtc and Tamp do, and which context may call them, is in those two
 * headers and in docs/st/rtc_v2.md; what is this chip's is here and in
 * docs/stm32g0/rtc.md, whose first listing opens the domain on the crystal
 * and sets the calendar.
 *
 * RtcDomain's verbs are read-modify-writes of shared registers, for setup or
 * an active object's handler, never an interrupt handler; lse_wait_ready()
 * alone waits, up to a bound; none masks interrupts.
 *
 * Four facts of this silicon:
 *
 * 1. The domain is locked at every reset: PWR_CR1.DBP (4.1.2) gates
 *    RCC_BDCR, every RTC register and every backup register, and is clear
 *    after a system reset. RTC_WPR's keys are the RTC's own second lock, the
 *    driver's business.
 *
 * 2. RTCSEL is one-way, and the way back is a domain reset. 5.4.23: "Once
 *    the RTC clock source is selected, it cannot be changed anymore unless
 *    the RTC domain is reset, or unless a failure is detected on LSE
 *    (LSECSSD is set)". select() answers false rather than
 *    pretending, and reset() - BDRST - is a separately spelled verb: it
 *    stops the RTC and wipes the calendar, the alarms, the prescalers, the
 *    backup registers and the clock choice. A board may need it: measured
 *    (docs/stm32g0/reset.md), RCC_BDCR may come up reading 0x8200 - RTCEN
 *    set, RTCSEL = LSI - after a system reset, because the domain is not in
 *    its scope. reset() follows ES0548 2.2.11's spelling (write 0x0001_0000,
 *    read it back to make the pulse long enough, write 0).
 *
 * 3. The RTC keeps running under system reset (5.2.12, 30.3.10): on the LSE
 *    or the LSI nothing but a domain reset stops the counter; a system reset
 *    clears the shadow registers and INIT, INITF and RSF. INITS says whether
 *    the calendar was ever set, and the backup registers are a legitimate
 *    place to leave a note.
 *
 * 4. One vector, and the EXTI is open already. Table 61 gives RTC and TAMP
 *    one line (RTC_TAMP_IRQn), and table 65 makes EXTI 19 (RTC) and 21
 *    (TAMP) direct lines: no trigger selection, no pending bit, and
 *    unmasked in EXTI_IMR1's reset value (13.5.12). 4.3.10's "configure the
 *    EXTI Line 19 to be sensitive to rising edge" describes a register bit
 *    this device has not got.
 *
 * Why RCC_BDCR lives here and not in clock.hpp: it is unreachable without
 * PWR_CR1.DBP, RTCSEL's consequences are undone only by wiping a calendar,
 * and its other bits - RTCEN, the LSE, BDRST - are this chapter's.
 * clock.hpp's `Rcc` never names it.
 *
 * Errata, ES0548 Rev 3, revision Z:
 *  - 2.9.1 (the calendar on consecutive INIT entries): the driver answers it
 *    on every way out of the initialization (brio/st/rtc_v2.hpp);
 *  - 2.2.1 (unstable LSI when it clocks the RTC): not answered here, and a
 *    reason to prefer the LSE where a board has the crystal; its workaround
 *    is to reset the RTC domain on every VDD power-up (docs/stm32g0/rtc.md);
 *  - 2.2.11 (a missed domain reset after a supply dip): the same reset()
 *    from the same flag, PWRRSTF;
 *  - 2.2.6 (PC13 transitions disturb the LSE): nothing to code. PC13 is
 *    RTC_OUT1, RTC_TS and TAMP_IN1; a program on the LSE leaves it alone.
 *
 * RTCSEL's HSE/32 can be selected, and wants an HSE that the program keeps
 * running.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/rtc_v2.hpp"
#include "st/tamp_g0.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/watchdog_wait.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// The RTC domain: the gate, the clock and the one-way choices (5.4.23)
// =============================================================================

/// RCC_BDCR.RTCSEL: what RTCCLK is. `none` is the reset value and means
/// the RTC has no clock at all - not an error, just a peripheral that
/// will never tick.
enum class RtcClockSource : uint8_t {
    none = 0,
    lse = 1,
    lsi = 2,
    hse_div32 = 3,
};

/// RCC_BDCR.LSEDRV: how hard the oscillator drives the crystal (5.2.5).
/// It may be lowered under a running LSE and never raised, which is the
/// asymmetry `lse_drive()` refuses on.
enum class LseDrive : uint8_t {
    low = 0,
    medium_low = 1,
    medium_high = 2,
    high = 3,
};

/**
 * The RTC domain's gate and clock tree - the whole of RCC_BDCR, plus the
 * two enable bits outside it that a program must open first.
 *
 * The order is 4.1.2's: open the PWR bus clock, set DBP, choose
 * RTCSEL, set RTCEN. `open()` is those four in one call; the individual
 * verbs exist because a boot that has to reset the domain first does
 * them in a different order. Every verb here is a read-modify-write of
 * RCC_BDCR, PWR_CR1 or RCC_APBENR1, from setup or an active object's
 * handler; only lse_wait_ready() waits, and it says for how long.
 */
struct RtcDomain {
    RtcDomain() = delete;

    /// A bound for every ready/reset wait in this file. At 64 MHz this
    /// is a few tens of milliseconds - long enough for an LSE crystal's
    /// start-up (hundreds of milliseconds is the datasheet's worst case,
    /// so a caller wanting to wait that long calls lse_wait_ready() in a
    /// loop of its own) and short enough that a dead oscillator is
    /// reported instead of hanging the program.
    static constexpr uint32_t ready_spins = 2'000'000UL;

    // ---- the two gates outside BDCR -----------------------------------------

    /// RCC_APBENR1.PWREN - the PWR block's bus clock. Clear at reset,
    /// and a peripheral without its bus clock does not answer register
    /// reads (5.2.17), so this comes first. Left open afterwards: the
    /// sleep site wants it anyway.
    static void pwr_bus_clock(bool on) {
        RCC->APBENR1 = on ? (RCC->APBENR1 | RCC_APBENR1_PWREN)
                          : (RCC->APBENR1 & ~RCC_APBENR1_PWREN);
        (void)RCC->APBENR1;
    }
    static bool pwr_bus_clock() {
        return (RCC->APBENR1 & RCC_APBENR1_PWREN) != 0u;
    }

    /// RCC_APBENR1.RTCAPBEN - the APB interface to the RTC and TAMP
    /// register banks. Distinct from RTCEN, which is the RTC's own
    /// clock: the counter can run with this bit clear (that is the whole
    /// point of a domain that survives), but nothing can read it.
    static void apb_clock(bool on) {
        RCC->APBENR1 = on ? (RCC->APBENR1 | RCC_APBENR1_RTCAPBEN)
                          : (RCC->APBENR1 & ~RCC_APBENR1_RTCAPBEN);
        (void)RCC->APBENR1;
    }
    static bool apb_clock() {
        return (RCC->APBENR1 & RCC_APBENR1_RTCAPBEN) != 0u;
    }

    /// PWR_CR1.DBP - "disable RTC domain write protection" (4.4.1).
    /// Needs pwr_bus_clock() first.
    static void unlock(bool on) {
        PWR->CR1 = on ? (PWR->CR1 | PWR_CR1_DBP) : (PWR->CR1 & ~PWR_CR1_DBP);
    }
    static bool unlocked() { return (PWR->CR1 & PWR_CR1_DBP) != 0u; }

    // ---- RCC_BDCR -----------------------------------------------------------

    static uint32_t bdcr() { return RCC->BDCR; }

    /**
     * Reset the whole RTC domain - BDRST, the way back from every
     * one-way bit in this register.
     *
     * What it costs: the calendar, the prescalers, both alarms, the
     * wake-up timer, the calibration, the timestamp, the five backup
     * registers and the clock choice. Everything in the domain except
     * LSCOSEL, LSCOEN and BDRST itself, which only a domain power-on
     * reset clears (5.4.23).
     *
     * The sequence is ES0548 2.2.11's own: write the whole register with
     * BDRST alone (which also clears the bits "that might not be
     * reset"), read it back so the pulse is long enough, then write
     * zero. Needs DBP; returns at once.
     */
    static void reset() {
        RCC->BDCR = RCC_BDCR_BDRST;
        (void)RCC->BDCR;
        RCC->BDCR = 0u;
        (void)RCC->BDCR;
    }

    // ---- LSE ----------------------------------------------------------------

    /// LSEON: start or stop the 32 kHz oscillator. Returns at once;
    /// lse_ready() or lse_wait_ready() says when it runs.
    static void lse_enable(bool on) {
        RCC->BDCR = on ? (RCC->BDCR | RCC_BDCR_LSEON)
                       : (RCC->BDCR & ~RCC_BDCR_LSEON);
    }
    static bool lse_enabled() { return (RCC->BDCR & RCC_BDCR_LSEON) != 0u; }
    static bool lse_ready() { return (RCC->BDCR & RCC_BDCR_LSERDY) != 0u; }

    /// Bounded wait for LSERDY: the one verb of this type that blocks,
    /// polling with interrupts on. False = the crystal did not start in
    /// `spins` turns, which is a fact about the board (no crystal
    /// fitted, or a bad one) and not an error to be swallowed - or a
    /// running watchdog would not let it wait: one is served at every turn
    /// where a kick is always safe, and the wait cut or refused where it
    /// is not (stm32g0/watchdog_wait.hpp).
    static bool lse_wait_ready(uint32_t spins = ready_spins) {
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

    /**
     * LSEDRV. 5.2.5: the drive "can be decreased to the lower drive
     * capability when the LSE is ON", but "once LSEDRV is selected, the
     * drive capability can not be increased if LSEON=1" - so an increase
     * under a running oscillator is refused here rather than written
     * into a register that ignores it.
     */
    static bool lse_drive(LseDrive d) {
        const uint8_t want = static_cast<uint8_t>(d);
        if (lse_enabled() && want > static_cast<uint8_t>(lse_drive())) {
            return false;
        }
        RCC->BDCR = (RCC->BDCR & ~RCC_BDCR_LSEDRV_Msk) |
                    ((static_cast<uint32_t>(want) << RCC_BDCR_LSEDRV_Pos) &
                     RCC_BDCR_LSEDRV_Msk);
        return true;
    }
    static LseDrive lse_drive() {
        return static_cast<LseDrive>(
            (RCC->BDCR & RCC_BDCR_LSEDRV_Msk) >> RCC_BDCR_LSEDRV_Pos);
    }

    /// LSEBYP - an external square wave on OSC32_IN instead of a
    /// crystal. "This bit can be written only when the external 32 kHz
    /// oscillator is disabled (LSEON=0 and LSERDY=0)" (5.4.23), which is
    /// the refusal below.
    static bool lse_bypass(bool on) {
        if (lse_enabled() || lse_ready()) {
            return false;
        }
        RCC->BDCR = on ? (RCC->BDCR | RCC_BDCR_LSEBYP)
                       : (RCC->BDCR & ~RCC_BDCR_LSEBYP);
        return true;
    }
    static bool lse_bypass() { return (RCC->BDCR & RCC_BDCR_LSEBYP) != 0u; }

    /**
     * The clock security system on LSE. One-way: 5.4.23 says it "cannot
     * be disabled, except after a LSE failure detection", and its
     * detection flag holds the oscillator under reset until a domain
     * reset. Its own preconditions are the chapter's (5.2.10) and are
     * enforced: LSE on and ready, LSI on and ready (Rcc::lsi_enable()),
     * RTCSEL already chosen.
     *
     * After a failure the calendar can go on without the crystal (5.2.10):
     * lse_css(false), lse_enable(false), select(RtcClockSource::lsi).
     */
    static bool lse_css(bool on) {
        if (!on) {
            if (!lse_css_failed()) {
                return false;   // 5.4.23: only clearable after a failure
            }
            RCC->BDCR = RCC->BDCR & ~RCC_BDCR_LSECSSON;
            return true;
        }
        if (!lse_enabled() || !lse_ready() || !Rcc::lsi_enabled() || !Rcc::lsi_ready() ||
            selected() == RtcClockSource::none) {
            return false;
        }
        RCC->BDCR = RCC->BDCR | RCC_BDCR_LSECSSON;
        return true;
    }
    static bool lse_css() { return (RCC->BDCR & RCC_BDCR_LSECSSON) != 0u; }
    static bool lse_css_failed() {
        return (RCC->BDCR & RCC_BDCR_LSECSSD) != 0u;
    }

    /// The EXTI line the LSE clock-security system raises (table 65:
    /// line 31, direct). Published here per the stratum's rule that a
    /// peripheral owns its own line number.
    static constexpr uint8_t css_exti_line = 31;

    /// TIM16_TISEL's code for LSE on TI1 (25.6.18). Published here for
    /// the same reason: the timer driver owns the multiplexer and this
    /// block owns the signal, so an application measuring the crystal
    /// writes `Tim<16>::input_select(0, RtcDomain::lse_tim16_ti1_code)`
    /// and neither driver has to know the other's table.
    static constexpr uint8_t lse_tim16_ti1_code = 2;

    // ---- RTCSEL and RTCEN ---------------------------------------------------

    static RtcClockSource selected() {
        return static_cast<RtcClockSource>(
            (RCC->BDCR & RCC_BDCR_RTCSEL_Msk) >> RCC_BDCR_RTCSEL_Pos);
    }

    /**
     * Choose RTCCLK. One-way (5.4.23): false when a different source is
     * already selected - the caller's way out is reset(), and saying so
     * is the whole reason this returns a bool. Re-selecting what is
     * already in force is a no-op and true. After a failure of the LSE
     * (lse_css_failed()) any other source is taken, the calendar kept;
     * the LSE itself, held until a domain reset, is not.
     */
    static bool select(RtcClockSource s) {
        const RtcClockSource now = selected();
        if (now == s) {
            return true;
        }
        if (!selectable(s)) {
            return false;
        }
        RCC->BDCR = (RCC->BDCR & ~RCC_BDCR_RTCSEL_Msk) |
                    ((static_cast<uint32_t>(s) << RCC_BDCR_RTCSEL_Pos) &
                     RCC_BDCR_RTCSEL_Msk);
        return selected() == s;
    }

    /// RTCEN: the RTC's own clock, on or off; RTCSEL must stand first.
    static void enable(bool on) {
        RCC->BDCR = on ? (RCC->BDCR | RCC_BDCR_RTCEN)
                       : (RCC->BDCR & ~RCC_BDCR_RTCEN);
    }
    static bool enabled() { return (RCC->BDCR & RCC_BDCR_RTCEN) != 0u; }

    // ---- the low-speed clock output (LSCO) ----------------------------------
    //
    // 5.4.23's two survivors of a domain reset. The pad is PA2 on this
    // family - the console's TX on this board - so this is offered and
    // never used by anything here.

    /// LSCOEN and LSCOSEL in one store: LSI (the default) or LSE on the
    /// pad. Needs DBP like every write to this register.
    static void lsco(bool on, bool from_lse = false) {
        uint32_t v = RCC->BDCR & ~(RCC_BDCR_LSCOEN | RCC_BDCR_LSCOSEL);
        if (on) {
            v |= RCC_BDCR_LSCOEN;
        }
        if (from_lse) {
            v |= RCC_BDCR_LSCOSEL;
        }
        RCC->BDCR = v;
    }
    static bool lsco() { return (RCC->BDCR & RCC_BDCR_LSCOEN) != 0u; }

    // ---- the composed boot verb ---------------------------------------------

    /**
     * The whole of 4.1.2's sequence: PWR bus clock, DBP, the RTC's APB
     * interface, RTCSEL, RTCEN. False when the source could not be
     * chosen because a different one already stands - `wipe` is how a
     * caller says "and reset the domain first if you must", which is
     * what a program wanting LSE has to do on a board whose domain came
     * up on LSI (fact 2).
     *
     * Does not start LSE: which oscillator to run and how long to wait
     * for it is the application's, and lse_enable()/lse_wait_ready() are
     * right there. A domain with no source chosen is not reset; after a
     * wipe that was made the LSE is off and must be started again.
     */
    static bool open(RtcClockSource s, bool wipe = false) {
        pwr_bus_clock(true);
        unlock(true);
        if (!unlocked()) {
            return false;
        }
        apb_clock(true);
        if (wipe && !selectable(s)) {
            reset();
        }
        if (!select(s)) {
            return false;
        }
        enable(true);
        return enabled();
    }

private:
    /// Whether RTCSEL stands at `s` or would take it (5.4.23).
    static bool selectable(RtcClockSource s) {
        const RtcClockSource now = selected();
        return now == s || now == RtcClockSource::none || (s != RtcClockSource::lse && lse_css_failed());
    }
};

// =============================================================================
// The clock and the tamper block: this chip's table, and the drivers over it
// =============================================================================

/// What the STM32G0 answers to RtcV2Chip and TampG0Chip.
struct Stm32g0Rtc : Stm32g0Chip {
    using RtcRegs = RtcV3Regs;
    [[gnu::always_inline]] static RtcRegs::Block<Word>& rtc_regs() {
        return block_at<RtcRegs::Block<Word>>(RTC_BASE);
    }
    static constexpr Irq rtc_alarm_irq = rtc_irq();
    static constexpr Irq rtc_wakeup_irq = rtc_irq();
    static constexpr Irq rtc_stamp_irq = rtc_irq();
    static constexpr uint8_t rtc_alarm_line = rtc_exti_line;
    static constexpr uint8_t rtc_wakeup_line = rtc_exti_line;
    static constexpr uint8_t rtc_stamp_line = rtc_exti_line;
    static constexpr bool rtc_line_latched = false;
    static void rtc_line_open(uint8_t line) { Exti::interrupt(line, true); }
    static bool rtc_line_is_open(uint8_t line) { return Exti::interrupt(line); }
    [[gnu::always_inline]] static void rtc_line_clear(uint8_t) {}
    static constexpr bool rtc_shadow_sound = true;
    static constexpr bool rtc_stamp_off_raises = false;
    /// DBG_APB_FZ1 (40.10.3), reached with RCC_APBENR1.DBGEN set and kept
    /// through a system reset: what a debugger left there is what the next
    /// boot finds.
    static bool rtc_debug_freeze() { return (DBG->APBFZ1 & DBG_APB_FZ1_DBG_RTC_STOP) != 0u; }
    static void rtc_debug_freeze(bool on) {
        DBG->APBFZ1 = on ? (DBG->APBFZ1 | DBG_APB_FZ1_DBG_RTC_STOP) : (DBG->APBFZ1 & ~DBG_APB_FZ1_DBG_RTC_STOP);
    }

    using TampRegs = TampG0Regs;
    [[gnu::always_inline]] static TampRegs::Block<Word>& tamp_regs() {
        return block_at<TampRegs::Block<Word>>(TAMP_BASE);
    }
    static constexpr Irq tamp_irq = rtc_irq();
    static constexpr uint8_t tamp_line = tamp_exti_line;
    static constexpr uint8_t tamp_inputs = tamp_external_inputs();
    /// ITAMP3..ITAMP6, bits 18 to 21 of CR1 (31.6.1).
    static constexpr uint32_t tamp_internal =
        tamp_has_internal_tampers()
            ? ((2UL << (15u + tamp_internal_last)) - 1u) & ~((1UL << (15u + tamp_internal_first)) - 1u)
            : 0u;
    static constexpr uint8_t tamp_backup_count = tamp_backup_registers();
};

struct Rtc : RtcV2<Stm32g0Rtc> {
    /// TIM16_TISEL's code for the wake-up timer's interrupt on TI1
    /// (25.6.18): a timer that weighs the period without the core. The
    /// source needs the interrupt's enable (25.6.18's note), which
    /// set_wakeup() sets by default.
    static constexpr uint8_t wakeup_tim16_ti1_code = 3;
};
using Tamp = TampG0<Stm32g0Rtc>;
using RtcFlag = Rtc::Flag;
using TampFlag = Tamp::Flag;

/// The flag of input `index`, from 1, and of internal tamper `y`, by the
/// manual's number; 0 for one this chip has not.
constexpr uint32_t tamper_flag(uint8_t index) { return TampFlag::input(index); }
constexpr uint32_t internal_tamper_flag(uint8_t y) { return TampFlag::internal_source(y); }
constexpr bool tamper_input_valid(const TamperInput& t, TamperFilter f) { return Tamp::input_valid(t, f); }

} // namespace brio
