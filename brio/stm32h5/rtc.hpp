/*
 * rtc.hpp
 *
 * The STM32H5's real-time clock, its tamper and backup block and the
 * backup SRAM: a calendar, two alarms, a periodic wake and a sub-second
 * counter that survive a system reset and run through every sleep mode, and
 * 32 words and 2 or 4 Kbytes of memory that survive with them. All of it
 * lives in the backup domain, a power domain a system reset does not reach.
 * Four types, each a monostate (static members only, nothing to
 * instantiate):
 *
 *  RtcDomain   this family's: the domain's gate (PWR_DBPCR.DBP), the bus
 *              clock, and the RTC's fields of RCC_BDCR - RTCSEL, RTCEN, the
 *              LSE's clock-security system, the low-speed clock output and
 *              VSWRST, the way back from every one-way choice. The LSE
 *              itself (on, drive, bypass) is stm32h5/clock.hpp's Rcc.
 *  Rtc         the driver of the clock, brio/st/rtc_v2.hpp, over this
 *              chip's table (Stm32h5Rtc below).
 *  Tamp        the driver of the tamper block, brio/st/tamp_g0.hpp, over
 *              the same table: the 32 backup registers, the internal
 *              tampers and the counter.
 *  BackupSram  this family's: the backup SRAM's bus clock, its retention
 *              regulator and word access.
 *
 * What Rtc and Tamp do, and which context may call them, is in those two
 * headers and in docs/st/rtc_v2.md; what is this chip's is here and in
 * docs/stm32h5/rtc.md. RtcDomain's verbs are read-modify-writes of shared
 * registers, for setup or an active object's handler; reset(), open() with
 * `wipe`, the two ready waits and BackupSram::retention() wait, up to a
 * bound; none masks interrupts. A backup SRAM word is one access, from any
 * context once the domain is open.
 *
 * Four facts of this silicon:
 *
 * 1. DBP in PWR_DBPCR (RM0481 10.11.8) gates every write into the domain -
 *    RCC_BDCR but its bits 27:24 (11.8.45 exempts bit 16, VSWRST, too,
 *    which the bench contradicts: fact 2), the RTC and TAMP registers, the
 *    backup registers and the backup SRAM - and is clear after a system
 *    reset.
 *
 * 2. RTCSEL is one-way, and the way back is a domain reset (11.8.45:
 *    "These bits can be written only one time", but after a failure
 *    detected on the LSE, which frees them). select() answers false
 *    rather than pretending, and RtcDomain::reset() - VSWRST - is a
 *    separately spelled verb: it stops the RTC and the LSE and wipes the
 *    calendar, the alarms, the prescalers, the 32 backup registers, the
 *    backup SRAM (6.3.1 table 43) and the clock choice. VSWRST takes
 *    effect only with DBP set (measured: with DBP clear the store does
 *    nothing), and ES0565 2.2.14 says a domain reset taken while DBP is
 *    set ALSO ERASES SRAM2 - measured too. SRAM2 is part of the image's
 *    RAM region (stm32h5/ld/stm32h562rg.ld), holding something only when
 *    .data and .bss pass 256 Kbytes, so a program that keeps data there
 *    resets the domain first and waits for the erase to end, the
 *    erratum's own workaround - reset() does the waiting (RAMCFG's
 *    SRAMBUSY). reset_raw() is ES0565 2.2.20's literal sequence, the same
 *    erase and wait, and the LSI's enable cleared with it.
 *
 * 3. On the LSE or the LSI the RTC keeps running under system reset
 *    (51.3.13, 11.4.13; an HSE RTCCLK is lost at a pin reset): a system reset
 *    clears the calendar's shadow registers and INIT, INITF and RSF, and
 *    nothing else. INITS says whether the calendar was ever set, and the
 *    backup registers are a legitimate place to leave a note.
 *
 * 4. One vector each, and the EXTI lines are open out of reset: RTC_IRQn on
 *    line 17 and TAMP_IRQn on line 19, direct lines with no pending bit
 *    (table 157), unmasked in the reset value of EXTI_IMR1 (18.7.27). What
 *    a wake from Stop needs on top is the Stop entry itself
 *    (stm32h5/pwr.hpp, stm32h5/sleep.hpp).
 *
 * Errata, ES0565 Rev 9, revision X the bench chips':
 *  - 2.2.17 (the LSE's lowest drive does not work): LseDrive has no such
 *    member (stm32h5/clock.hpp) and Rcc::lse_enable() refuses a code
 *    outside 1..3 cast into it;
 *  - 2.2.25 (the LSE's analog bypass may not work): LseMode has only the
 *    crystal and the digital bypass (stm32h5/clock.hpp). RM0481 11.4.6 says
 *    the opposite for an RTC user ("the LSE bypass must not be configured in
 *    digital mode"); the erratum is the later document, docs/stm32h5/rtc.md
 *    states the contradiction;
 *  - 2.2.14 (a domain reset with DBP set erases SRAM2): reset() needs DBP
 *    and so erases SRAM2, and waits for the erase (the workaround's step
 *    3); fact 2 says what follows;
 *  - 2.2.20 (a missed domain reset after a VBAT dip): its workaround is the
 *    application's boot test (a known value in a backup register, then
 *    reset_raw() from a power-on), docs/stm32h5/rtc.md spells it;
 *  - 2.2.1 (PC13 toggling disturbs the LSE on LQFP packages): PC13 is
 *    RTC_OUT1, RTC_TS and TAMP_IN1 - the outputs are offered with RTC_OUT2
 *    on PB2 or PI8 as the alternative, and a measurement against the LSE
 *    leaves PC13 alone;
 *  - 2.2.2 (GPDMA1/2 and TIM16's trigger wired to the wake-up timer's
 *    interrupt, not its trigger): a peripheral triggered by the wake-up
 *    timer needs WUTIE set and WUTF cleared in the handler - nothing to code
 *    here, the DMA and timer chapters carry it;
 *  - 2.13.1 (an alarm flag set again and again while the core is halted in
 *    a debugger with the sub-second comparison on): no workaround exists;
 *    stated in the document;
 *  - 2.13.2 (tamper event 15 raised by a system reset): revision A only;
 *  - 2.13.3 (TSF raised by clearing TSE when the falling edge is selected
 *    and no edge came): timestamp_enable() answers whether the stray flag is
 *    due, and the caller clears it 7 ms later or in its handler.
 *
 * Errata, ES0621 Rev 3, the STM32H523's (revision A): 2.2.1, 2.2.2, 2.2.6,
 * 2.2.8, 2.2.9, 2.2.11, 2.12.1 and 2.12.3 are ES0565's 2.2.1, 2.2.2,
 * 2.2.14, 2.2.17, 2.2.20, 2.2.25, 2.13.1 and 2.13.3 above, met the same
 * way; 2.13.2 is not listed. 2.12.2 is new: with BYPSHAD = 0 a calendar
 * read "may seldom produce incorrect values", one RTCCLK cycle long, and
 * the workaround is BYPSHAD = 1 with the read twice and compared. The table
 * says so of that class (rtc_shadow_sound, from device_tables.hpp), and the
 * driver keeps BYPSHAD set there.
 *
 * Errata, ES0683 Rev 1, the STM32H543's and H553's: 2.10.1 and 2.10.4 are
 * ES0565's 2.13.1 and 2.13.3; 2.10.2 is ES0621's 2.12.2, met the same way.
 * 2.10.3 is new: a 1 stored in RTC_SCR, in TAMP_SCR or in TAMP_CR2.BKERASE
 * with DBP clear stops the chip until a system reset, with no workaround. A
 * program there opens the domain before it clears a flag, enables a handler
 * that does, or erases.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/rtc_v2.hpp"
#include "st/tamp_g0.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/exti.hpp"
#include "stm32h5/nvic.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// The domain: the gate, the clock and the one-way choices (11.4.13, 11.8.45)
// =============================================================================

/// RCC_BDCR.RTCSEL: what RTCCLK is. `none` is the domain-reset value: the
/// RTC has no clock and never ticks. `hse` is the HSE divided by RTCPRE
/// (Rcc::rtc_hse_divider(), written first), lost in Stop and across a pin
/// reset (11.8.45).
enum class RtcClockSource : uint8_t { none = 0, lse = 1, lsi = 2, hse = 3 };

/**
 * The backup domain's gate and the RTC's clock - DBP, the RTC's APB enable
 * and the RTC's fields of RCC_BDCR.
 *
 * The order is 11.4.13's: DBP, the bus interface clock, RTCSEL, RTCEN.
 * open() is those in one call; the individual verbs exist because a boot
 * that resets the domain first does them in another order. Every verb is
 * a read-modify-write from setup or an active object's handler; only the
 * two ready waits wait, and they say for how long.
 */
struct RtcDomain {
    RtcDomain() = delete;

    /// A bound for the ready waits below, in polls of RCC_BDCR: tens of
    /// milliseconds at 250 MHz - an LSI start (DS14258's tSU(LSI), well
    /// under a millisecond) fits, an LSE crystal's (about 2 s) does not, so
    /// a caller waiting for the crystal times its own wait.
    static constexpr uint32_t ready_spins = 2'000'000u;

    // ---- the two gates outside RCC_BDCR -------------------------------------

    /// RCC_APB3ENR.RTCAPBEN: the APB interface to the RTC and TAMP register
    /// banks. Distinct from RTCEN, the RTC's own clock: the counter runs with
    /// this bit clear, but nothing can read or write it.
    static void apb_clock(bool on) { Rcc::apb3_clock(RCC_APB3ENR_RTCAPBEN, on); }
    static bool apb_clock() { return Rcc::apb3_clock(RCC_APB3ENR_RTCAPBEN); }

    /// PWR_DBPCR.DBP, "disable Backup domain write protection" (10.11.8),
    /// read back so that the write is in force before the next access to
    /// the domain.
    static void unlock(bool on) {
        PWR->DBPCR = on ? (PWR->DBPCR | PWR_DBPCR_DBP) : (PWR->DBPCR & ~PWR_DBPCR_DBP);
        const uint32_t readback = PWR->DBPCR;
        (void)readback;
    }
    static bool unlocked() { return (PWR->DBPCR & PWR_DBPCR_DBP) != 0u; }

    // ---- RCC_BDCR -----------------------------------------------------------

    static uint32_t bdcr() { return RCC->BDCR; }

    /**
     * Reset the whole backup domain - VSWRST, the way back from RTCSEL.
     *
     * What it costs: the calendar, the prescalers, both alarms, the wake-up
     * timer, the calibration, the timestamp, the 32 backup registers, the
     * backup SRAM, the LSE (stopped, its drive and mode cleared), PWR_BDCR's
     * retention and monitoring bits, the TAMP configuration and the clock
     * choice. RCC_BDCR's bits 27:24 (the LSI and the LSCO) are outside the
     * domain and are kept (11.8.45).
     *
     * DBP is SET for the pulse and put back as it was after: with DBP clear
     * the VSWRST store does nothing at all (measured: RCC_BDCR, the backup
     * registers and the backup SRAM all unchanged), whatever 11.8.45's
     * access note suggests. And so ES0565 2.2.14 applies: a domain reset
     * made this way ALSO ERASES SRAM2, and the erratum's workaround is to
     * reset the domain before anything is kept in SRAM2 and to wait for the
     * erase to end (its step 3). This verb waits: RAMCFG_M2ISR.SRAMBUSY is
     * set while an SRAM erase runs (RM0481 6.3.4, and the bit's note: the
     * erase may come from a tamper or a reset too), the erase lasts one AHB
     * clock per 32-bit word of SRAM2 (6.3.4) - 16384 on the H562/563/573 -
     * and the bench saw SRAMBUSY set at the first poll after the pulse and
     * clear 16340 cycles later (docs/stm32h5/rtc.md). The wait is bounded
     * by sram2_erase_spins and the answer is false when the flag never
     * fell. A store into SRAM2 made during the erase is lost to it (reads
     * return zero while it runs, measured), so nothing may be put there
     * before this returns. The RAMCFG bus clock (RCC_AHB1ENR.RAMCFGEN,
     * clear at reset) is opened for the poll and put back as it was.
     *
     * On this stratum's images SRAM2 (0x2004_0000..0x2004_FFFF on the
     * H562) holds nothing unless .data and .bss pass 256 Kbytes; the stack
     * sits at the top of SRAM3 (stm32h5/ld/stm32h562rg.ld). The pulse is a
     * read-modify-write keeping bits 27:24 (the LSI, the LSCO), read back
     * so that it is long enough (ES0565 2.2.20's read). The LSE takes its
     * start-up time again before the RTC can run on it. Main context or an
     * active object's handler; masks nothing; waits about 65 us at 250 MHz
     * (0.5 ms at the reset clock's 32 MHz).
     */
    static bool reset() {
        const bool was = unlocked();
        const Sram2Gate gate;
        unlock(true);
        RCC->BDCR = RCC->BDCR | RCC_BDCR_VSWRST;
        const uint32_t pulse = RCC->BDCR;
        (void)pulse;
        RCC->BDCR = RCC->BDCR & ~RCC_BDCR_VSWRST;
        const uint32_t settled = RCC->BDCR;
        (void)settled;
        const bool erased = sram2_erase_wait();
        if (!was) {
            unlock(false);
        }
        return erased;
    }

    /**
     * ES0565 2.2.20's literal sequence - DBP set, 0x00010000 written whole,
     * read back, 0 written - which erases SRAM2 as reset() does, waits for
     * that erase the same way, and also clears the LSI's enable and the
     * LSCO, outside the domain. Use it at boot for the erratum's case (a
     * domain whose power-on reset was missed, docs/stm32h5/rtc.md): bits
     * 27:24 are the ones a missed reset could leave set and reset() keeps.
     * Anything else calls reset(). Leaves DBP set; the answer is reset()'s.
     */
    static bool reset_raw() {
        const Sram2Gate gate;
        unlock(true);
        RCC->BDCR = RCC_BDCR_VSWRST;
        const uint32_t pulse = RCC->BDCR;
        (void)pulse;
        RCC->BDCR = 0u;
        const uint32_t settled = RCC->BDCR;
        (void)settled;
        return sram2_erase_wait();
    }

    /// The bound on reset()'s wait for the SRAM2 erase, in polls of
    /// RAMCFG_M2ISR: two per 32-bit word of the part's SRAM2 (SRAM2_SIZE
    /// from the device header). A poll costs more than one AHB clock and
    /// the erase one AHB clock a word (RM0481 6.3.4), so the bound is at
    /// least twice the erase.
    static constexpr uint32_t sram2_erase_spins = static_cast<uint32_t>(SRAM2_SIZE / 2u);

    /// RAMCFG_M2ISR.SRAMBUSY: an erase of SRAM2 is running (RM0481 6.3.4).
    /// The flag reads zero while the RAMCFG bus clock is closed, so the
    /// clock is opened for the look and put back: a read-modify-write of
    /// RCC_AHB1ENR, like every verb here not for an interrupt handler.
    static bool sram2_erasing() {
        const Sram2Gate gate;
        return sram2_busy();
    }

    /// Bounded waits for the LSE and the LSI to report ready, polling with
    /// interrupts on (the oscillators are started by Rcc::lse_enable() and
    /// Rcc::lsi_enable()). False after `spins` polls: no crystal fitted, a
    /// bad one, or one that needs more time than the bound - a crystal's
    /// start-up is about 2 s, so a caller waiting for one from cold loops
    /// on Rcc::lse_ready() under its own time-out.
    /// A running watchdog is served at every turn of the LSE's wait where
    /// a kick is always safe, and the wait cut or refused where it is not
    /// (stm32h5/watchdog_wait.hpp).
    static bool lse_wait_ready(uint32_t spins = ready_spins) {
        if (Rcc::lse_ready()) {
            return true;
        }
        WatchdogDuringWait w;
        for (uint32_t i = 0; i < spins; ++i) {
            if (Rcc::lse_ready()) {
                return true;
            }
            if (!w.serve()) {
                return false;
            }
        }
        return false;
    }
    static bool lsi_wait_ready(uint32_t spins = ready_spins) {
        for (uint32_t i = 0; i < spins; ++i) {
            if (Rcc::lsi_ready()) {
                return true;
            }
        }
        return false;
    }

    /**
     * The clock-security system on the LSE (11.4.10, 11.8.45). One-way: it
     * "cannot be disabled, except after a LSE failure detection", and the
     * chapter's preconditions are enforced - the LSE on and ready and RTCSEL
     * already chosen. A failure stops the LSE's clock to the RTC and raises
     * internal tamper 3 (Tamp::internal_tamper(3, ...)), which erases the
     * backup registers unless that tamper is in potential mode. The calendar
     * can then go on without the crystal (11.4.10): lse_css(false),
     * Rcc::lse_disable(), select(RtcClockSource::lsi).
     */
    static bool lse_css(bool on) {
        if (!on) {
            if (!lse_css_failed()) {
                return false;
            }
            RCC->BDCR = RCC->BDCR & ~RCC_BDCR_LSECSSON;
            return true;
        }
        if (!Rcc::lse_enabled() || !Rcc::lse_ready() || selected() == RtcClockSource::none) {
            return false;
        }
        RCC->BDCR = RCC->BDCR | RCC_BDCR_LSECSSON;
        return true;
    }
    static bool lse_css() { return (RCC->BDCR & RCC_BDCR_LSECSSON) != 0u; }
    static bool lse_css_failed() { return (RCC->BDCR & RCC_BDCR_LSECSSD) != 0u; }

    // ---- RTCSEL and RTCEN ---------------------------------------------------

    static RtcClockSource selected() {
        return static_cast<RtcClockSource>((RCC->BDCR & RCC_BDCR_RTCSEL_Msk) >> RCC_BDCR_RTCSEL_Pos);
    }

    /**
     * Choose RTCCLK. One-way (11.8.45): false when another source is
     * already selected - the way out is reset(). Re-selecting what is in
     * force is a no-op and true. After a failure of the LSE
     * (lse_css_failed()) any source but the LSE is taken, the calendar kept.
     * The HSE is refused while RTCPRE is still "no clock" (11.8.5: RTCPRE is
     * written before RTCSEL). Needs DBP; the answer is the register read
     * back.
     */
    static bool select(RtcClockSource s) {
        const RtcClockSource now = selected();
        if (now == s) {
            return true;
        }
        if (!selectable(s)) {
            return false;
        }
        if (s == RtcClockSource::hse && Rcc::rtc_hse_divider() < 2u) {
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

    // ---- the low-speed clock output (LSCO, 11.4.11) -------------------------

    /// LSCOEN and LSCOSEL in one store: the LSI (the default) or the LSE on
    /// the LSCO pad, which 11.4.11 says "must be left in default POR state"
    /// (the output takes it whatever its GPIO configuration). Bits outside
    /// the domain: written with DBP clear too, and kept by reset().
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
     * 11.4.13's sequence: DBP, the RTC's APB interface, RTCSEL, RTCEN. False
     * when the source could not be chosen because another one stands -
     * `wipe` says "reset the domain first if you must", at reset()'s price
     * (SRAM2 erased and waited for), and false too if that wait ran out.
     * Does not start an oscillator: which one, and how long to wait for it,
     * is the application's (Rcc::lse_enable(), Rcc::lsi_enable()); after a
     * wipe the LSE is off and must be started again.
     */
    static bool open(RtcClockSource s, bool wipe = false) {
        unlock(true);
        if (!unlocked()) {
            return false;
        }
        apb_clock(true);
        if (wipe && !selectable(s) && !reset()) {
            return false;
        }
        if (!select(s)) {
            return false;
        }
        enable(true);
        return enabled();
    }

private:
    /// Whether RTCSEL stands at `s` or would take it (11.8.45).
    static bool selectable(RtcClockSource s) {
        const RtcClockSource now = selected();
        return now == s || now == RtcClockSource::none || (s != RtcClockSource::lse && lse_css_failed());
    }

    /// RCC_AHB1ENR.RAMCFGEN opened for a scope and put back as it was.
    struct Sram2Gate {
        bool was = Rcc::ahb1_clock(RCC_AHB1ENR_RAMCFGEN);
        Sram2Gate() { Rcc::ahb1_clock(RCC_AHB1ENR_RAMCFGEN, true); }
        ~Sram2Gate() {
            if (!was) {
                Rcc::ahb1_clock(RCC_AHB1ENR_RAMCFGEN, false);
            }
        }
        Sram2Gate(const Sram2Gate&) = delete;
        Sram2Gate& operator=(const Sram2Gate&) = delete;
    };

    /// SRAMBUSY itself, under a Sram2Gate that the caller holds.
    static bool sram2_busy() { return (RAMCFG_SRAM2->ISR & RAMCFG_ISR_SRAMBUSY) != 0u; }
    static bool sram2_erase_wait() {
        for (uint32_t i = 0; i < sram2_erase_spins; ++i) {
            if (!sram2_busy()) {
                return true;
            }
        }
        return !sram2_busy();
    }
};

/// The smallest RTCPRE that brings an HSE of `hse_hz` under 1 MHz with an
/// exact result (11.8.5's caution, and an integer RTCCLK the prescalers can
/// divide to a whole second); 0 when none of 2..63 does.
constexpr uint8_t rtc_hse_divider_for(uint32_t hse_hz) {
    for (uint32_t d = 2; d <= 63u; ++d) {
        if (hse_hz / d < 1'000'000u && hse_hz % d == 0u) {
            return static_cast<uint8_t>(d);
        }
    }
    return 0;
}

// =============================================================================
// The clock and the tamper block: this chip's table, and the drivers over it
// =============================================================================

/// What the STM32H5 answers to RtcV2Chip and TampG0Chip.
struct Stm32h5Rtc : Stm32h5Chip {
    using RtcRegs = RtcV3H5Regs;
    [[gnu::always_inline]] static RtcRegs::Block<Word>& rtc_regs() {
        return block_at<RtcRegs::Block<Word>>(RTC_BASE);
    }
    static constexpr Irq rtc_alarm_irq = RTC_IRQn;
    static constexpr Irq rtc_wakeup_irq = RTC_IRQn;
    static constexpr Irq rtc_stamp_irq = RTC_IRQn;
    static constexpr uint8_t rtc_alarm_line = 17;
    static constexpr uint8_t rtc_wakeup_line = 17;
    static constexpr uint8_t rtc_stamp_line = 17;
    static constexpr bool rtc_line_latched = false;
    static void rtc_line_open(uint8_t line) { Exti::interrupt(line, true); }
    static bool rtc_line_is_open(uint8_t line) { return Exti::interrupt(line); }
    [[gnu::always_inline]] static void rtc_line_clear(uint8_t) {}
    static constexpr bool rtc_shadow_sound = rtc_shadow_read_sound;
    static constexpr bool rtc_stamp_off_raises = true;
    /// DBGMCU_APB3FZR (66.12.4), which the core reaches on an open part.
    static bool rtc_debug_freeze() { return (DBGMCU->APB3FZR & DBGMCU_APB3FZR_DBG_RTC_STOP) != 0u; }
    static void rtc_debug_freeze(bool on) {
        DBGMCU->APB3FZR = on ? (DBGMCU->APB3FZR | DBGMCU_APB3FZR_DBG_RTC_STOP)
                             : (DBGMCU->APB3FZR & ~DBGMCU_APB3FZR_DBG_RTC_STOP);
    }
    /// RTC_OUT2 is PB2, as an ordinary alternate function (AF0, DS14258
    /// table 15), or PI8, the RTC's whatever its GPIO says.
    static constexpr bool rtc_out2_on_pb2 = rtc_out2_remap_bit != 0u;
    static constexpr bool rtc_out2_first_pad = pad_bonded('I', 8);

    using TampRegs = TampH5Regs;
    [[gnu::always_inline]] static TampRegs::Block<Word>& tamp_regs() {
        return block_at<TampRegs::Block<Word>>(TAMP_BASE);
    }
    static constexpr Irq tamp_irq = TAMP_IRQn;
    static constexpr uint8_t tamp_line = 19;
    /// The inputs are not offered: docs/stm32h5/rtc.md, "Not covered yet".
    static constexpr uint8_t tamp_inputs = 0;
    static constexpr uint32_t tamp_internal = tamp_internal_tampers();
    static constexpr uint8_t tamp_backup_count = tamp_backup_registers();
};

using Rtc = RtcV2<Stm32h5Rtc>;
using Tamp = TampG0<Stm32h5Rtc>;
using RtcFlag = Rtc::Flag;
using TampFlag = Tamp::Flag;

/// The flag of internal tamper `y`, by the manual's number, 0 for one this
/// chip has not.
constexpr uint32_t internal_tamper_flag(uint8_t y) { return TampFlag::internal_source(y); }

// =============================================================================
// The backup SRAM (RM0481 6.3.1, 10.11.7, 11.8.24)
// =============================================================================

/**
 * The backup SRAM: 4 Kbytes on the STM32H562 (2 on the classes whose header
 * says so, bkpsram_bytes), in the backup domain, kept through a system
 * reset and Stop always, through Standby and on a battery only with its
 * retention regulator on (PWR_BDCR.BREN), lost to a domain reset (6.3.1
 * table 43) and, when Tamp::backup_sram_protected() is set, to a confirmed
 * tamper. Plain memory at BKPSRAM_BASE once its bus clock is on; writes
 * need DBP (10.11.8), and a write without it is a bus error, which is why
 * word() refuses rather than storing.
 *
 * ECC: the BKPRAM_ECC user option bit enables a 7-bit code per word
 * (6.3.2), and then a byte or half-word write is a read-modify-write by the
 * interface, which detects a double error on the word it reads. The word
 * verbs below write whole words; a program that keeps bytes there under ECC
 * writes each word once whole first.
 *
 * The verbs are single accesses or read-modify-writes from setup;
 * retention() waits, bounded, for the regulator.
 */
struct BackupSram {
    BackupSram() = delete;

    static constexpr uint32_t bytes = bkpsram_bytes;
    static constexpr uint32_t words = bkpsram_bytes / 4u;
    static constexpr uint32_t ready_spins = 1'000'000u;

    static volatile uint32_t* data() { return reinterpret_cast<volatile uint32_t*>(BKPSRAM_BASE); }

    /// RCC_AHB1ENR.BKPRAMEN, read back (11.4.16's two cycles).
    static void clock(bool on) { Rcc::ahb1_clock(RCC_AHB1ENR_BKPRAMEN, on); }
    static bool clock() { return Rcc::ahb1_clock(RCC_AHB1ENR_BKPRAMEN); }

    /**
     * BREN: the backup regulator that keeps the SRAM through Standby and on
     * a battery (10.11.7). Switching it on waits up to ready_spins for BRRDY
     * ("the application must wait till the backup regulator ready flag is
     * set"); false when it never came, or when DBP is clear and the write did
     * not land. Off, the SRAM still works in Run and Stop.
     */
    static bool retention(bool on) {
        PWR->BDCR = on ? (PWR->BDCR | PWR_BDCR_BREN) : (PWR->BDCR & ~PWR_BDCR_BREN);
        if (!on) {
            return (PWR->BDCR & PWR_BDCR_BREN) == 0u;
        }
        for (uint32_t i = 0; i < ready_spins; ++i) {
            if ((PWR->BDSR & PWR_BDSR_BRRDY) != 0u) {
                return true;
            }
        }
        return false;
    }
    static bool retained() {
        return (PWR->BDCR & PWR_BDCR_BREN) != 0u && (PWR->BDSR & PWR_BDSR_BRRDY) != 0u;
    }

    /// Word `i`; 0 past the end.
    static uint32_t word(uint32_t i) { return i < words ? data()[i] : 0u; }
    /// Write word `i`: false past the end, and false - nothing written -
    /// while PWR_DBPCR.DBP is clear: the backup SRAM answers a store made
    /// without DBP with a BUS ERROR, a precise BusFault escalated to
    /// HardFault (measured: CFSR 0x8200, BFAR the word's address), where
    /// the backup registers merely drop it. The test is one load of DBPCR.
    static bool word(uint32_t i, uint32_t v) {
        if (i >= words || (PWR->DBPCR & PWR_DBPCR_DBP) == 0u) {
            return false;
        }
        data()[i] = v;
        return true;
    }
};

} // namespace brio
