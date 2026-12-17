/*
 * rtc.hpp
 *
 * The STM32H5's real-time clock, its tamper and backup block and the
 * backup SRAM (RM0481 ch. 51, ch. 52, 6.3.1 and 10.11.7): what a program
 * uses for a calendar, an alarm, a periodic wake or a free-running
 * sub-second counter that survives a system reset and keeps running
 * through every sleep mode, and for 32 words and 2 or 4 Kbytes of memory
 * that survive with them. All of it lives in the backup domain, a power
 * domain a system reset does not reach. Four types, each a monostate (a
 * type with static members only, nothing to instantiate: there is one RTC
 * and one domain on every part of the family):
 *
 *  RtcDomain   the gate and the clock: PWR_DBPCR.DBP, RCC_APB3ENR.RTCAPBEN,
 *              and the RTC's fields of RCC_BDCR - RTCSEL, RTCEN, the LSE's
 *              clock-security system, the low-speed clock output and
 *              VSWRST, the one way back out of every one-way choice. The
 *              LSE oscillator itself (on, drive, bypass) is
 *              stm32h5/clock.hpp's Rcc, its one owner.
 *  Rtc         the peripheral: the write-protection keys, initialization
 *              mode, the prescalers, the three counting modes (the BCD
 *              calendar, the 32-bit binary counter, the two together), the
 *              two alarms, the wake-up timer, smooth calibration, the
 *              shift, the timestamp, the outputs, the flags and the
 *              interrupt body isr().
 *  Tamp        ch. 52's backup registers, the internal tampers, the block
 *              and erase of the backup registers, the monotonic counter
 *              and its interrupt body.
 *  BackupSram  the backup SRAM: its bus clock, its retention regulator and
 *              word access.
 *
 * The smallest use - the calendar on the board's crystal - is
 * docs/stm32h5/rtc.md's first listing: start the LSE with
 * Rcc::lse_enable() and wait for it, RtcDomain::open(RtcClockSource::lse),
 * then Rtc::init(setup, time) and Rtc::read(reading).
 *
 * Which context may call what. Every configuring verb is a read-modify-
 * write of a shared register (RCC_BDCR, PWR_DBPCR, RTC_CR, RTC_ICSR,
 * TAMP_CR1..3) and several wait on a flag of the silicon up to a bound
 * (sync_spins, ready_spins) and answer false when it never came:
 * enter_init(), exit_init(), wait_sync(), set_wakeup() and calibrate()
 * (up to three ck_apre periods when a recalibration is pending), and
 * BackupSram::retention(). So they are called from setup in main() or
 * from an active object's handler (an active object is an object the
 * kernel serves one event at a time, so its handlers never overlap), never
 * from an interrupt handler. None of them masks interrupts and none keeps
 * a buffer. What an interrupt handler may call: isr() of Rtc and of Tamp,
 * flag(), clear_flags(), subsecond(), read() (loads only, no wait: an
 * incoherent reading is a false answer) and timestamp(); a backup register
 * or a backup SRAM word is one access, legal from any context once the
 * domain is open.
 *
 * Seven facts of this silicon shape everything below.
 *
 * 1. Two locks, and the second is narrower than on older STM32s. DBP in
 *    PWR_DBPCR (10.11.8) gates every write into the backup domain -
 *    RCC_BDCR but its bits 27:24 (11.8.45 exempts bit 16, VSWRST, too,
 *    which the bench contradicts: fact 2), every RTC and TAMP register, the
 *    backup registers and the backup SRAM - and is clear after a system
 *    reset. The RTC's own key, 0xCA then 0x53 into RTC_WPR, opens only
 *    what 51.3.11 lists: the INITIALIZATION registers (RTC_TR, RTC_DR,
 *    RTC_PRER, INIT, BIN and BCDU in RTC_ICSR, FMT in RTC_CR) and the
 *    CALIBRATION ones (RTC_CALR, RTC_SHIFTR, ADD1H, SUB1H and REFCKON in
 *    RTC_CR). The alarms, the wake-up timer, the timestamp and the
 *    outputs are behind DBP alone. So the verbs of those two groups
 *    bracket themselves with unlock()/lock() and the others do not. DBP
 *    clear drops a store under the key too: the alarm, wake-up and
 *    calibration verbs read their register back and answer false when it
 *    did not land; the shift, the shadow bypass, the daylight flag, the
 *    timestamp and the output verbs do not read back. unlock() and lock()
 *    are public because a bench suite has to be able to prove the lock;
 *    an application never calls them.
 *
 * 2. RTCSEL is one-way, and the way back is a domain reset (11.8.45:
 *    "These bits can be written only one time"). select() answers false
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
 * 4. Three counting modes (51.3.6, 51.3.11, 51.6.4 BIN). In BCD mode the
 *    15-bit synchronous prescaler counts ck_apre down from PREDIV_S and
 *    its reload is the calendar's second. In BINARY mode RTC_SSR becomes
 *    a 32-bit free-running down-counter of ck_apre, starting from
 *    0xFFFFFFFF at the end of initialization, and the calendar is not
 *    functional. In MIXED mode the 32-bit counter runs and the calendar
 *    counts too, its second being every 2^(8 + BCDU) ck_apre ticks (BCDU
 *    0..7). RtcSetup names the mode, the prescalers and BCDU together, and
 *    the alarms, the shift and the wake-up timer's one-second clock all
 *    read it.
 *
 * 5. The calendar is read through shadows, or twice. With BYPSHAD = 0 the
 *    three readable registers are copies refreshed every RTCCLK cycle, RSF
 *    says a copy has landed, and reading RTC_SSR or RTC_TR locks the
 *    higher-order copies until RTC_DR is read (51.3.12) - so a coherent
 *    reading is three reads ending in RTC_DR, and subsecond() reads RTC_DR
 *    after RTC_SSR to release the lock it took. The copies need the APB
 *    clock at least seven times RTCCLK (rtc_shadow_read_allowed()) and are
 *    not refreshed while the APB clock is stopped: after a Stop, RSF is
 *    cleared and awaited again. With BYPSHAD = 1 there is no copy and no
 *    wait, and the chapter's discipline is to read twice and compare,
 *    which read() and subsecond() do.
 *
 * 6. A change of RTC_CR takes effect about two RTCCLK cycles after the
 *    write (51.3.11's note), and the wake-up timer's reload and clock may
 *    be written only with WUTE clear and WUTWF set, which follows "1 ck_wut
 *    + 1 RTCCLK" after the clear. RM0481 gives the alarms no such flag: an
 *    alarm's registers may be written as soon as its ALRxE bit is clear,
 *    and the chapter's sequence is clear, write, set (51.3.11). The device
 *    header declares RTC_ICSR_ALRAWF and ALRBWF where the manual shows
 *    bits 1:0 reserved, and the bench reads them set with both alarms
 *    off; this driver follows the manual's sequence, which set_alarm()'s
 *    readback confirms on every run.
 *
 * 7. One vector each, and the EXTI lines are open out of reset. RTC_IRQn
 *    (2) and TAMP_IRQn (4) are separate lines; table 157 makes EXTI 17 (the
 *    RTC) and 19 (TAMP) direct lines with no pending bit, and EXTI_IMR1
 *    comes out of reset at 0xFFFE0000 with both unmasked (18.7.27). So an
 *    RTC interrupt reaches the NVIC with no EXTI write, and what a wake
 *    from Stop needs on top is the Stop entry itself (stm32h5/pwr.hpp,
 *    stm32h5/sleep.hpp; the RTC wakes a Stop at every regulator scale,
 *    docs/stm32h5/pwr.md).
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
 *    and no edge came): timestamp_enable(false) answers whether the stray
 *    flag is due, and the caller clears it 7 ms later or in its handler.
 *
 * Errata, ES0621 Rev 3, the STM32H523's (revision A): 2.2.1, 2.2.2, 2.2.6,
 * 2.2.8, 2.2.9, 2.2.11, 2.12.1 and 2.12.3 are ES0565's 2.2.1, 2.2.2,
 * 2.2.14, 2.2.17, 2.2.20, 2.2.25, 2.13.1 and 2.13.3 above, met the same
 * way; 2.13.2 is not listed. 2.12.2 is new: with BYPSHAD = 0 a calendar
 * read "may seldom produce incorrect values", one RTCCLK cycle long, and
 * the workaround is BYPSHAD = 1 with the read twice and compared - the
 * bypassed path of read() and subsecond() (fact 5). Enforced on that class
 * (device_tables.hpp's rtc_shadow_read_sound, false there): init() sets
 * BYPSHAD before anything else, bypass_shadow(false) is refused, read()
 * answers false while BYPSHAD is clear (a domain reset clears it: init()
 * again), and subsecond() and shift() take the double read whatever
 * BYPSHAD says.
 *
 * Not built (docs/stm32h5/rtc.md carries the list with its reasons): the
 * tamper PINS and the active tampers (security, out of this stratum's
 * scope), the secure and privileged protection (RTC_SECCFGR, RTC_PRIVCFGR,
 * TAMP_SECCFGR, TAMP_PRIVCFGR, the backup register zones, the boot hardware
 * key: TrustZone is off on the bench parts and every access is the
 * non-secure privileged core's), the 12-hour format, the DMA and timer
 * triggers of the alarms and the wake-up timer (the GPDMA chapter and
 * the timers' trigger inputs), and the H503's and the H5Ex/H5Fx's own
 * sequences (their manuals were not read). The wake from Stop and Standby is this
 * peripheral's interrupt and stm32h5/pwr.hpp's entry, measured in
 * docs/stm32h5/pwr.md.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/nvic.hpp"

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
    /// Reads zero while the RAMCFG bus clock is closed.
    static bool sram2_erasing() { return (RAMCFG_SRAM2->ISR & RAMCFG_ISR_SRAMBUSY) != 0u; }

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
     * backup registers unless that tamper is in potential mode.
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
     * force is a no-op and true. The HSE is refused while RTCPRE is still
     * "no clock" (11.8.5: RTCPRE is written before RTCSEL). Needs DBP; the
     * answer is the register read back.
     */
    static bool select(RtcClockSource s) {
        const RtcClockSource now = selected();
        if (now == s) {
            return true;
        }
        if (now != RtcClockSource::none) {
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
        if (wipe && selected() != s && selected() != RtcClockSource::none && !reset()) {
            return false;
        }
        if (!select(s)) {
            return false;
        }
        enable(true);
        return enabled();
    }

private:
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

    static bool sram2_erase_wait() {
        for (uint32_t i = 0; i < sram2_erase_spins; ++i) {
            if (!sram2_erasing()) {
                return true;
            }
        }
        return !sram2_erasing();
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
// The counting modes and the prescalers (51.3.6, 51.3.11, 51.6.4, 51.6.5)
// =============================================================================

/// RTC_ICSR.BIN (51.6.4): the BCD calendar alone, the 32-bit binary counter
/// alone, or both. The enumerator is the register's code (11 is mixed too).
enum class RtcMode : uint8_t { bcd = 0, binary = 1, mixed = 2 };

/// The two register fields, not the divisors: PREDIV_A and PREDIV_S, each
/// one less than the ratio it makes. PREDIV_S matters in BCD mode only.
struct RtcPrescalers {
    uint8_t async = 127;    ///< PREDIV_A, 7 bits: ck_apre = RTCCLK / (async + 1)
    uint16_t sync = 255;    ///< PREDIV_S, 15 bits: the BCD second = sync + 1 ck_apre
};

constexpr bool rtc_prescalers_valid(const RtcPrescalers& p) {
    return p.async <= 0x7Fu && p.sync <= 0x7FFFu;
}

/// Everything initialization mode writes besides the calendar: the mode,
/// the prescalers and BCDU (51.6.4: in binary and mixed modes the second -
/// the calendar's and the wake-up timer's one-second clock - is every
/// 2^(8 + bcdu) ck_apre ticks).
struct RtcSetup {
    RtcMode mode = RtcMode::bcd;
    RtcPrescalers prescalers{};
    uint8_t bcdu = 0;       ///< BCDU, 0..7 (binary and mixed modes)
};

constexpr bool rtc_setup_valid(const RtcSetup& s) {
    return static_cast<uint8_t>(s.mode) <= 2u && rtc_prescalers_valid(s.prescalers) && s.bcdu <= 7u;
}

/// ck_apre in hertz for a stated RTCCLK: what RTC_SSR counts, the
/// resolution of every sub-second reading and match. The rate is the
/// caller's argument: the LSE is 32768 Hz by construction, the LSI an RC
/// and the HSE a board's choice.
constexpr uint32_t rtc_ck_apre_hz(const RtcPrescalers& p, uint32_t rtcclk_hz) {
    return rtcclk_hz / (static_cast<uint32_t>(p.async) + 1u);
}

/// ck_apre ticks in one second of the setup: PREDIV_S + 1 in BCD mode,
/// 2^(8 + BCDU) in binary and mixed modes.
constexpr uint32_t rtc_ticks_per_second(const RtcSetup& s) {
    return s.mode == RtcMode::bcd ? static_cast<uint32_t>(s.prescalers.sync) + 1u : (1u << (8u + s.bcdu));
}

/// The setup's second in hertz (ck_spre, 1 for a correct setup): the
/// calendar's tick and the wake-up timer's slow clock.
constexpr uint32_t rtc_ck_spre_hz(const RtcSetup& s, uint32_t rtcclk_hz) {
    return rtc_ck_apre_hz(s.prescalers, rtcclk_hz) / rtc_ticks_per_second(s);
}
constexpr uint32_t rtc_ck_spre_hz(const RtcPrescalers& p, uint32_t rtcclk_hz) {
    return rtc_ck_spre_hz(RtcSetup{RtcMode::bcd, p, 0}, rtcclk_hz);
}

/// Whether RTCCLK makes a whole second exactly under the setup.
constexpr bool rtc_setup_exact(const RtcSetup& s, uint32_t rtcclk_hz) {
    const uint32_t div = (static_cast<uint32_t>(s.prescalers.async) + 1u) * rtc_ticks_per_second(s);
    return rtc_setup_valid(s) && rtcclk_hz % div == 0u && rtcclk_hz / div == 1u;
}

/// The exact BCD pair that makes 1 Hz from `rtcclk_hz` with the
/// asynchronous factor as high as possible (51.3.6's note: "configure the
/// asynchronous prescaler to a high value to minimize consumption"); `async`
/// comes back 0xFF, a value the field cannot hold, when no pair exists.
/// 32768 gives 127 / 255, the reset value.
constexpr RtcPrescalers rtc_prescalers_for(uint32_t rtcclk_hz) {
    for (uint32_t a = 128; a >= 1u; --a) {
        if (rtcclk_hz % a != 0u) {
            continue;
        }
        const uint32_t s = rtcclk_hz / a;
        if (s >= 1u && s <= 32768u) {
            return RtcPrescalers{static_cast<uint8_t>(a - 1u), static_cast<uint16_t>(s - 1u)};
        }
    }
    return RtcPrescalers{0xFFu, 0u};
}

/// The exact BCD pair with the SMALLEST asynchronous factor - the largest
/// PREDIV_S, the finest sub-second (51.3.11: "the resolution can be improved
/// by increasing the synchronous prescaler value"), at the ck_apre current
/// the note above warns of. 32768 gives 0 / 32767, 30.5 us.
constexpr RtcPrescalers rtc_prescalers_for_resolution(uint32_t rtcclk_hz) {
    for (uint32_t a = 1; a <= 128u; ++a) {
        if (rtcclk_hz % a != 0u) {
            continue;
        }
        const uint32_t s = rtcclk_hz / a;
        if (s >= 1u && s <= 32768u) {
            return RtcPrescalers{static_cast<uint8_t>(a - 1u), static_cast<uint16_t>(s - 1u)};
        }
    }
    return RtcPrescalers{0xFFu, 0u};
}

/// A binary or mixed setup whose second is exact: PREDIV_A such that ck_apre
/// is 2^(8 + BCDU) Hz. By default the largest PREDIV_A (the lowest power,
/// 51.3.6's note, and LPCAL's condition: PREDIV_A + 1 a power of two),
/// with `resolution` the smallest. 32768 gives PREDIV_A 127 and BCDU 0
/// (256 Hz), or PREDIV_A 0 and BCDU 7 (32768 Hz). `prescalers.async` comes
/// back 0xFF when no factor works.
constexpr RtcSetup rtc_binary_setup_for(uint32_t rtcclk_hz, RtcMode mode = RtcMode::mixed,
                                        bool resolution = false) {
    for (uint32_t i = 0; i < 128u; ++i) {
        const uint32_t a = resolution ? i + 1u : 128u - i;
        if (rtcclk_hz % a != 0u) {
            continue;
        }
        const uint32_t ck = rtcclk_hz / a;
        for (uint8_t b = 0; b <= 7u; ++b) {
            if (ck == (1u << (8u + b))) {
                return RtcSetup{mode, RtcPrescalers{static_cast<uint8_t>(a - 1u), 0x00FFu}, b};
            }
        }
    }
    return RtcSetup{mode, RtcPrescalers{0xFFu, 0u}, 0};
}

/// 51.3.7 and 51.3.12: a shadow read (BYPSHAD = 0) needs the APB clock at
/// least seven times RTCCLK, and the RTC needs it at least twice (51.3.6).
constexpr bool rtc_shadow_read_allowed(uint32_t pclk_hz, uint32_t rtcclk_hz) {
    return static_cast<uint64_t>(pclk_hz) >= 7ull * rtcclk_hz;
}

/// The fraction of a second a BCD sub-second reading means, in
/// milliseconds: 51.6.3's (PREDIV_S - SS) / (PREDIV_S + 1). SS above PREDIV_S
/// (after a shift, "one second less") clamps to zero.
constexpr uint16_t rtc_subsecond_ms(uint32_t ss, uint16_t prediv_s) {
    if (ss > prediv_s) {
        return 0;
    }
    return static_cast<uint16_t>((static_cast<uint32_t>(prediv_s - ss) * 1000u) /
                                 (static_cast<uint32_t>(prediv_s) + 1u));
}

// =============================================================================
// The calendar (51.3.7, 51.6.1, 51.6.2)
// =============================================================================

/// A whole calendar reading or setting, in ordinary numbers, in the 24-hour
/// format. The registers are BCD and this struct is not: the conversion is
/// constexpr and checked both ways by the family fixture.
struct RtcDateTime {
    uint8_t hour = 0;      ///< 0..23
    uint8_t minute = 0;    ///< 0..59
    uint8_t second = 0;    ///< 0..59
    uint8_t day = 1;       ///< 1..31
    uint8_t month = 1;     ///< 1..12
    uint8_t year = 0;      ///< 0..99, the century the caller's business
    uint8_t weekday = 1;   ///< 1 = Monday .. 7 = Sunday; 0 is "forbidden" (51.6.2)
};

constexpr uint8_t rtc_to_bcd(uint8_t v) {
    return static_cast<uint8_t>(((v / 10u) << 4) | (v % 10u));
}
constexpr uint8_t rtc_from_bcd(uint8_t v) {
    return static_cast<uint8_t>(((v >> 4) & 0x0Fu) * 10u + (v & 0x0Fu));
}

/// Days in a month for a two-digit year. The calendar spans one century,
/// so its leap rule is "divisible by four" and nothing else (51.2: "28, 29
/// (leap year), 30, and 31 days").
constexpr uint8_t rtc_days_in_month(uint8_t month, uint8_t year) {
    switch (month) {
        case 1: case 3: case 5: case 7: case 8: case 10: case 12: return 31;
        case 4: case 6: case 9: case 11: return 30;
        case 2: return (year % 4u == 0u) ? 29 : 28;
        default: return 0;
    }
}

/// 51.3.11's note: "There is no hardware protection against incorrect
/// calendar value initialization" - so this is the protection.
constexpr bool rtc_datetime_valid(const RtcDateTime& d) {
    if (d.hour > 23u || d.minute > 59u || d.second > 59u) {
        return false;
    }
    if (d.month < 1u || d.month > 12u || d.year > 99u) {
        return false;
    }
    if (d.weekday < 1u || d.weekday > 7u) {
        return false;
    }
    return d.day >= 1u && d.day <= rtc_days_in_month(d.month, d.year);
}

/// RTC_TR for a setting (24-hour format, so PM is 0).
constexpr uint32_t rtc_time_register(const RtcDateTime& d) {
    return (static_cast<uint32_t>(rtc_to_bcd(d.hour)) << RTC_TR_HU_Pos) |
           (static_cast<uint32_t>(rtc_to_bcd(d.minute)) << RTC_TR_MNU_Pos) |
           (static_cast<uint32_t>(rtc_to_bcd(d.second)) << RTC_TR_SU_Pos);
}

/// RTC_DR for a setting.
constexpr uint32_t rtc_date_register(const RtcDateTime& d) {
    return (static_cast<uint32_t>(rtc_to_bcd(d.year)) << RTC_DR_YU_Pos) |
           (static_cast<uint32_t>(d.weekday) << RTC_DR_WDU_Pos) |
           (static_cast<uint32_t>(rtc_to_bcd(d.month)) << RTC_DR_MU_Pos) |
           (static_cast<uint32_t>(rtc_to_bcd(d.day)) << RTC_DR_DU_Pos);
}

constexpr RtcDateTime rtc_decode(uint32_t tr, uint32_t dr) {
    RtcDateTime d{};
    d.hour = rtc_from_bcd(static_cast<uint8_t>((tr & (RTC_TR_HT_Msk | RTC_TR_HU_Msk)) >> RTC_TR_HU_Pos));
    d.minute = rtc_from_bcd(static_cast<uint8_t>((tr & (RTC_TR_MNT_Msk | RTC_TR_MNU_Msk)) >> RTC_TR_MNU_Pos));
    d.second = rtc_from_bcd(static_cast<uint8_t>((tr & (RTC_TR_ST_Msk | RTC_TR_SU_Msk)) >> RTC_TR_SU_Pos));
    d.year = rtc_from_bcd(static_cast<uint8_t>((dr & (RTC_DR_YT_Msk | RTC_DR_YU_Msk)) >> RTC_DR_YU_Pos));
    d.weekday = static_cast<uint8_t>((dr & RTC_DR_WDU_Msk) >> RTC_DR_WDU_Pos);
    d.month = rtc_from_bcd(static_cast<uint8_t>((dr & (RTC_DR_MT_Msk | RTC_DR_MU_Msk)) >> RTC_DR_MU_Pos));
    d.day = rtc_from_bcd(static_cast<uint8_t>((dr & (RTC_DR_DT_Msk | RTC_DR_DU_Msk)) >> RTC_DR_DU_Pos));
    return d;
}

/// One coherent look at the calendar: the three registers as one value.
/// `subsecond` is RTC_SSR whole - the synchronous prescaler's count (down
/// from PREDIV_S) in BCD mode, the 32-bit counter in binary and mixed
/// modes. `time` means nothing in binary mode.
struct RtcReading {
    RtcDateTime time{};
    uint32_t subsecond = 0;
};

// =============================================================================
// The alarms (51.3.9, 51.6.16 .. 51.6.19, 51.6.25, 51.6.26)
// =============================================================================

enum class RtcAlarmId : uint8_t { a = 0, b = 1 };

/**
 * One alarm. Every calendar field is compared unless its mask says
 * otherwise, so the default - every calendar field masked, no sub-second
 * comparison - is "every second", and a caller builds up from there.
 *
 * `subsecond_mask` is MASKSS (6 bits): 0 compares no sub-second bit (the
 * alarm lands when the seconds unit increments), k compares SS[k-1:0], 32
 * to 63 compare all 32 bits. In BCD mode `subsecond` is the 15-bit
 * synchronous count (the overflow bits are never compared); in binary and
 * mixed modes it is the 32-bit counter's value, written through
 * RTC_ALRxBINR. In binary mode the calendar is not functional and every
 * calendar field must stay masked.
 */
struct RtcAlarm {
    uint8_t hour = 0;
    uint8_t minute = 0;
    uint8_t second = 0;
    uint8_t day = 1;                 ///< date 1..31, or weekday 1..7
    bool weekday_select = false;     ///< WDSEL: `day` is a weekday
    bool mask_date = true;           ///< MSK4
    bool mask_hours = true;          ///< MSK3
    bool mask_minutes = true;        ///< MSK2
    bool mask_seconds = true;        ///< MSK1
    uint8_t subsecond_mask = 0;      ///< MASKSS, 0..63
    uint32_t subsecond = 0;          ///< SS: 15 bits in BCD mode, 32 otherwise
    /// SSCLR (binary mode only): the counter runs from 0xFFFFFFFF down to
    /// `subsecond` and reloads one ck_apre later - a programmable period.
    bool reload_counter = false;
    /// ALRxFCLR: the flag clears itself one ck_apre after the event, for an
    /// alarm used only as another peripheral's trigger (51.3.9).
    bool auto_clear = false;
};

/// The checks every mode shares: MASKSS's six bits, and each unmasked
/// calendar field a legal value.
constexpr bool rtc_alarm_valid(const RtcAlarm& a) {
    if (a.subsecond_mask > 63u) {
        return false;
    }
    if (!a.mask_hours && a.hour > 23u) {
        return false;
    }
    if (!a.mask_minutes && a.minute > 59u) {
        return false;
    }
    if (!a.mask_seconds && a.second > 59u) {
        return false;
    }
    if (!a.mask_date) {
        if (a.weekday_select) {
            return a.day >= 1u && a.day <= 7u;
        }
        return a.day >= 1u && a.day <= 31u;
    }
    return true;
}

/// The checks that depend on the mode: SS 15 bits and no SSCLR in BCD mode
/// (51.6.17: "SSCLR must be kept to 0 when BCD or mixed mode is used"), no
/// SSCLR in mixed mode, every calendar field masked in binary mode.
constexpr bool rtc_alarm_valid(const RtcAlarm& a, RtcMode m) {
    if (!rtc_alarm_valid(a)) {
        return false;
    }
    if (m == RtcMode::bcd) {
        return a.subsecond <= 0x7FFFu && !a.reload_counter;
    }
    if (m == RtcMode::mixed) {
        return !a.reload_counter;
    }
    return a.mask_date && a.mask_hours && a.mask_minutes && a.mask_seconds;
}

constexpr uint32_t rtc_alarm_register(const RtcAlarm& a) {
    uint32_t v = (static_cast<uint32_t>(rtc_to_bcd(a.hour)) << RTC_ALRMAR_HU_Pos) |
                 (static_cast<uint32_t>(rtc_to_bcd(a.minute)) << RTC_ALRMAR_MNU_Pos) |
                 (static_cast<uint32_t>(rtc_to_bcd(a.second)) << RTC_ALRMAR_SU_Pos);
    v |= a.weekday_select ? (RTC_ALRMAR_WDSEL | (static_cast<uint32_t>(a.day) << RTC_ALRMAR_DU_Pos))
                          : (static_cast<uint32_t>(rtc_to_bcd(a.day)) << RTC_ALRMAR_DU_Pos);
    if (a.mask_date) {
        v |= RTC_ALRMAR_MSK4;
    }
    if (a.mask_hours) {
        v |= RTC_ALRMAR_MSK3;
    }
    if (a.mask_minutes) {
        v |= RTC_ALRMAR_MSK2;
    }
    if (a.mask_seconds) {
        v |= RTC_ALRMAR_MSK1;
    }
    return v;
}

/// RTC_ALRMxSSR: SSCLR, MASKSS and SS[14:0] (the low half of RTC_ALRxBINR,
/// which mirrors it).
constexpr uint32_t rtc_alarm_subsecond_register(const RtcAlarm& a) {
    return (a.reload_counter ? RTC_ALRMASSR_SSCLR : 0u) |
           (static_cast<uint32_t>(a.subsecond_mask) << RTC_ALRMASSR_MASKSS_Pos) |
           (a.subsecond & RTC_ALRMASSR_SS_Msk);
}

// =============================================================================
// The wake-up timer (51.3.10, 51.6.6)
// =============================================================================

/// WUCKSEL. The four divided-RTCCLK codes give a short, fine timer; the two
/// one-second codes give a long one, the second of them adding 2^16 to the
/// reload (17 bits, about 36 hours at 1 Hz). In binary and mixed modes the
/// "second" is the setup's 2^(8 + BCDU) ck_apre ticks.
enum class RtcWakeupClock : uint8_t {
    div16 = 0,
    div8 = 1,
    div4 = 2,
    div2 = 3,
    ck_spre = 4,
    ck_spre_high = 6,   ///< the one-second clock with 2^16 added to the counter
};

/// The divider a code means; 0 for the two one-second codes.
constexpr uint8_t rtc_wakeup_divider(RtcWakeupClock c) {
    switch (c) {
        case RtcWakeupClock::div16: return 16;
        case RtcWakeupClock::div8: return 8;
        case RtcWakeupClock::div4: return 4;
        case RtcWakeupClock::div2: return 2;
        default: return 0;
    }
}

/// 51.6.6: the reload is 16 bits, "setting WUT[15:0] to 0x0000 with
/// WUCKSEL[2:0] = 011 (RTCCLK/2) is forbidden", and WUTOCLR - the count at
/// which the hardware clears WUTF by itself, 0 for "software clears it" - is
/// at most WUT.
constexpr bool rtc_wakeup_valid(RtcWakeupClock c, uint32_t reload, uint32_t auto_clear = 0) {
    if (reload > 0xFFFFu || auto_clear > reload) {
        return false;
    }
    if (c == RtcWakeupClock::div2 && reload == 0u) {
        return false;
    }
    switch (c) {
        case RtcWakeupClock::div16:
        case RtcWakeupClock::div8:
        case RtcWakeupClock::div4:
        case RtcWakeupClock::div2:
        case RtcWakeupClock::ck_spre:
        case RtcWakeupClock::ck_spre_high:
            return true;
    }
    return false;
}

/// ck_wut in hertz for a stated RTCCLK and setup.
constexpr uint32_t rtc_wakeup_clock_hz(RtcWakeupClock c, uint32_t rtcclk_hz, const RtcSetup& s) {
    const uint8_t div = rtc_wakeup_divider(c);
    return div != 0u ? rtcclk_hz / div : rtc_ck_spre_hz(s, rtcclk_hz);
}

/// The flag's period in ck_wut cycles: WUT + 1, plus 2^16 for the high code.
constexpr uint32_t rtc_wakeup_period(RtcWakeupClock c, uint32_t reload) {
    return reload + 1u + (c == RtcWakeupClock::ck_spre_high ? 0x10000u : 0u);
}

// =============================================================================
// Smooth calibration (51.3.16, 51.6.11)
// =============================================================================

/// The calibration cycle, in seconds at 32768 Hz: 2^20, 2^19 or 2^18 ck_cal
/// pulses. The shorter ones cost resolution: CALM[0] is stuck at 0 at 16 s
/// and CALM[1:0] at 00 at 8 s (51.6.11).
enum class RtcCalibrationWindow : uint8_t { seconds32 = 0, seconds16 = 1, seconds8 = 2 };

/**
 * A calibration setting. CALM masks out pulses (slowing the RTC, 0.9537 ppm
 * a step) and CALP inserts one every 2^11 (+488.5 ppm), so the two reach
 * -487.1 .. +488.5 ppm. `low_power` is LPCAL: the calibration then acts on
 * ck_apre instead of RTCCLK and its cycle is PREDIV_A + 1 times longer
 * (51.3.16), ignored unless PREDIV_A + 1 is a power of two (51.3.8).
 */
struct RtcCalibration {
    bool plus = false;                                        ///< CALP
    uint16_t minus = 0;                                       ///< CALM, 9 bits
    RtcCalibrationWindow window = RtcCalibrationWindow::seconds32;
    bool low_power = false;                                   ///< LPCAL
};

constexpr bool rtc_calibration_valid(const RtcCalibration& c) {
    if (c.minus > 0x1FFu || static_cast<uint8_t>(c.window) > 2u) {
        return false;
    }
    // 51.6.11's stuck-bit notes as refusals: a value the hardware would
    // round is a value the caller did not ask for.
    if (c.window == RtcCalibrationWindow::seconds8 && (c.minus & 0x3u) != 0u) {
        return false;
    }
    if (c.window == RtcCalibrationWindow::seconds16 && (c.minus & 0x1u) != 0u) {
        return false;
    }
    return true;
}

/// The correction a setting applies, in parts per billion, signed, from
/// 51.3.16's formula FCAL = F x [1 + (512 CALP - CALM) / (2^20 + CALM - 512
/// CALP)]. Positive speeds the RTC up.
constexpr int32_t rtc_calibration_ppb(const RtcCalibration& c) {
    const int64_t pulses = (c.plus ? 512 : 0) - static_cast<int64_t>(c.minus);
    return static_cast<int32_t>((pulses * 1'000'000'000LL) / ((1LL << 20) - pulses));
}

// =============================================================================
// The outputs (51.3.18, 51.3.19, 51.6.7, 51.6.24)
// =============================================================================

/// OSEL: which flag the TAMPALRM output shows.
enum class RtcAlarmOutput : uint8_t { off = 0, alarm_a = 1, alarm_b = 2, wakeup = 3 };

/// The calibration output's frequency for a stated RTCCLK and setup: with
/// `one_hz` clear the sixth stage of the asynchronous prescaler (RTCCLK /
/// 64, 512 Hz from 32768), with it set the eighth stage of the synchronous
/// one (RTCCLK / (256 x (PREDIV_A + 1)), 1 Hz under the reset prescalers)
/// - 51.3.18.
constexpr uint32_t rtc_calibration_output_hz(bool one_hz, const RtcPrescalers& p, uint32_t rtcclk_hz) {
    return one_hz ? rtcclk_hz / (256u * (static_cast<uint32_t>(p.async) + 1u)) : rtcclk_hz / 64u;
}

// =============================================================================
// Flags (51.6.20 .. 51.6.23)
// =============================================================================

/// One bit per event, the shape RTC_SR, RTC_MISR and RTC_SCR all share.
struct RtcFlag {
    static constexpr uint32_t alarm_a = RTC_SR_ALRAF;
    static constexpr uint32_t alarm_b = RTC_SR_ALRBF;
    static constexpr uint32_t wakeup = RTC_SR_WUTF;
    static constexpr uint32_t timestamp = RTC_SR_TSF;
    static constexpr uint32_t timestamp_overflow = RTC_SR_TSOVF;
    static constexpr uint32_t internal_timestamp = RTC_SR_ITSF;
    static constexpr uint32_t ssr_underflow = RTC_SR_SSRUF;
    static constexpr uint32_t all = alarm_a | alarm_b | wakeup | timestamp | timestamp_overflow |
                                    internal_timestamp | ssr_underflow;
};

// =============================================================================
// The peripheral
// =============================================================================

/**
 * The RTC.
 *
 * A monostate, like every single-instance driver of this stratum. A verb
 * that writes an initialization or calibration register brackets the
 * write with the WPR keys (fact 1); a verb returns false, writing
 * nothing, when a precondition it checks is not met (each verb's comment
 * names them), and the alarm, wake-up and calibration verbs read their
 * register back and answer false when the store did not land; the waits are
 * bounded by sync_spins. It never writes RCC_BDCR (RtcDomain's) and never
 * enables the NVIC line (the application's, Nvic::enable(Rtc::irq())).
 */
struct Rtc {
    Rtc() = delete;

    static constexpr uint32_t key_unlock1 = 0xCAu;
    static constexpr uint32_t key_unlock2 = 0x53u;
    static constexpr uint32_t key_lock = 0xFFu;   ///< any wrong key re-locks

    /// A bound on every synchronization wait, in polls of an RTC register.
    /// The slowest wait here is WUTWF with the one-second clock, "1 ck_apre
    /// + 1 RTCCLK" (3.9 ms at the reset prescalers), and INITF with LPCAL
    /// set, two ck_apre; a million polls is tens of milliseconds at 250 MHz
    /// and a second at 4 MHz - a stopped RTCCLK is reported, not hung on.
    static constexpr uint32_t sync_spins = 1'000'000u;

    static constexpr IRQn_Type irq() { return RTC_IRQn; }
    /// The RTC's EXTI line (table 157: 17, the non-secure one, direct).
    static constexpr uint8_t exti_line = 17;

    // ---- write protection (51.3.11) -----------------------------------------

    /// The key sequence into RTC_WPR, and any wrong key to re-lock. The
    /// initialization and calibration verbs do both around their stores; a
    /// program calls them itself only to prove the lock.
    static void unlock() {
        RTC->WPR = key_unlock1;
        RTC->WPR = key_unlock2;
    }
    static void lock() { RTC->WPR = key_lock; }

    // ---- raw register readbacks ---------------------------------------------

    static uint32_t cr() { return RTC->CR; }
    static uint32_t icsr() { return RTC->ICSR; }
    static uint32_t prer() { return RTC->PRER; }
    static uint32_t wutr() { return RTC->WUTR; }
    static uint32_t calr() { return RTC->CALR; }
    static uint32_t status() { return RTC->SR; }
    static uint32_t masked_status() { return RTC->MISR; }
    static uint32_t alarm_register(RtcAlarmId id) { return id == RtcAlarmId::a ? RTC->ALRMAR : RTC->ALRMBR; }
    static uint32_t alarm_subsecond_register(RtcAlarmId id) {
        return id == RtcAlarmId::a ? RTC->ALRMASSR : RTC->ALRMBSSR;
    }
    static uint32_t alarm_binary_register(RtcAlarmId id) {
        return id == RtcAlarmId::a ? RTC->ALRABINR : RTC->ALRBBINR;
    }

    /// INITS - the calendar's year is not the domain reset's 00 (51.6.4): the
    /// one thing that tells a fresh boot whether the calendar it inherited
    /// was ever set.
    static bool calendar_set() { return (RTC->ICSR & RTC_ICSR_INITS) != 0u; }
    static bool in_init() { return (RTC->ICSR & RTC_ICSR_INITF) != 0u; }
    static bool synchronized() { return (RTC->ICSR & RTC_ICSR_RSF) != 0u; }
    static bool shift_pending() { return (RTC->ICSR & RTC_ICSR_SHPF) != 0u; }
    static bool recalibration_pending() { return (RTC->ICSR & RTC_ICSR_RECALPF) != 0u; }
    static bool bypass_shadow() { return (RTC->CR & RTC_CR_BYPSHAD) != 0u; }

    /// The mode in force (BIN's 11 reads as mixed) and BCDU.
    static RtcMode mode() {
        const uint32_t bin = (RTC->ICSR & RTC_ICSR_BIN_Msk) >> RTC_ICSR_BIN_Pos;
        return bin == 0u ? RtcMode::bcd : (bin == 1u ? RtcMode::binary : RtcMode::mixed);
    }
    static uint8_t bcdu() { return static_cast<uint8_t>((RTC->ICSR & RTC_ICSR_BCDU_Msk) >> RTC_ICSR_BCDU_Pos); }

    // ---- initialization mode (51.3.11) --------------------------------------

    /**
     * Enter initialization mode: the counters stop and RTC_TR, RTC_DR,
     * RTC_PRER, BIN and BCDU become writable. INITF follows "around 2
     * RTCCLK cycles" after INIT (two ck_apre with LPCAL set); waits up to
     * sync_spins. False when INITF never rose (a stopped RTCCLK), and,
     * writing nothing, while TAMPTS is set (51.6.7: "TAMPTS must be cleared
     * before entering RTC initialization mode").
     */
    static bool enter_init() {
        if ((RTC->CR & RTC_CR_TAMPTS) != 0u) {
            return false;
        }
        unlock();
        RTC->ICSR = RTC->ICSR | RTC_ICSR_INIT;
        lock();
        for (uint32_t i = 0; i < sync_spins; ++i) {
            if (in_init()) {
                return true;
            }
        }
        return false;
    }

    /**
     * Leave initialization mode: the counters restart "after 4 RTCCLK clock
     * cycles" (51.3.11) from the values written, RTC_SSR from PREDIV_S in
     * BCD mode and from 0xFFFFFFFF otherwise. With the shadows in use it
     * then waits up to sync_spins for RSF - 51.3.12 forbids a read before
     * it - and answers false when RSF never rose (the RTC is not counting).
     * RSF is cleared by software in the same store that clears INIT (it is
     * cleared by writing 0, 51.6.4), as the vendor's library clears it
     * right after the exit: the hardware holds it clear in initialization
     * mode, but the bench once read the calendar from before the
     * initialization after an exit that relied on that alone
     * (docs/stm32h5/rtc.md), so only a copy made after this store ends
     * the wait. With BYPSHAD set there is nothing to
     * wait for (RSF is held clear).
     */
    static bool exit_init() {
        unlock();
        RTC->ICSR = RTC->ICSR & ~(RTC_ICSR_INIT | RTC_ICSR_RSF);
        lock();
        if (bypass_shadow()) {
            return true;
        }
        for (uint32_t i = 0; i < sync_spins; ++i) {
            if (synchronized()) {
                return true;
            }
        }
        return false;
    }

    /// Clear RSF and wait for the next shadow copy - what 51.3.12 asks for
    /// after a system reset, a shift and every wake from a mode without
    /// the APB clock. Waits up to sync_spins; a no-op that answers true when
    /// the shadows are bypassed.
    static bool wait_sync() {
        if (bypass_shadow()) {
            return true;
        }
        unlock();
        RTC->ICSR = RTC->ICSR & ~RTC_ICSR_RSF;
        lock();
        for (uint32_t i = 0; i < sync_spins; ++i) {
            if (synchronized()) {
                return true;
            }
        }
        return false;
    }

    // ---- configuration in initialization mode -------------------------------

    /// Write both prescalers: 51.6.5 asks for "two separate write accesses",
    /// the synchronous factor first. Initialization mode only.
    static bool set_prescalers(const RtcPrescalers& p) {
        if (!rtc_prescalers_valid(p) || !in_init()) {
            return false;
        }
        unlock();
        RTC->PRER = static_cast<uint32_t>(p.sync) << RTC_PRER_PREDIV_S_Pos;
        RTC->PRER = (static_cast<uint32_t>(p.sync) << RTC_PRER_PREDIV_S_Pos) |
                    (static_cast<uint32_t>(p.async) << RTC_PRER_PREDIV_A_Pos);
        lock();
        return true;
    }

    static RtcPrescalers prescalers() {
        const uint32_t v = RTC->PRER;
        return RtcPrescalers{static_cast<uint8_t>((v & RTC_PRER_PREDIV_A_Msk) >> RTC_PRER_PREDIV_A_Pos),
                             static_cast<uint16_t>((v & RTC_PRER_PREDIV_S_Msk) >> RTC_PRER_PREDIV_S_Pos)};
    }

    /// BIN and BCDU (51.6.4). Initialization mode only; refused, writing
    /// nothing, while REFCKON is set in any mode but BCD (51.3.15).
    static bool set_mode(RtcMode m, uint8_t bcdu_code = 0) {
        if (static_cast<uint8_t>(m) > 2u || bcdu_code > 7u || !in_init()) {
            return false;
        }
        if (m != RtcMode::bcd && reference_clock()) {
            return false;
        }
        unlock();
        RTC->ICSR = (RTC->ICSR & ~(RTC_ICSR_BIN_Msk | RTC_ICSR_BCDU_Msk | RTC_ICSR_RSF)) |
                    (static_cast<uint32_t>(m) << RTC_ICSR_BIN_Pos) |
                    (static_cast<uint32_t>(bcdu_code) << RTC_ICSR_BCDU_Pos) | RTC_ICSR_RSF;
        lock();
        return true;
    }

    /// The setup in force, read back.
    static RtcSetup setup() { return RtcSetup{mode(), prescalers(), bcdu()}; }

    /**
     * Write the calendar - RTC_TR and RTC_DR - and pin the 24-hour format.
     * Initialization mode only (51.6.1, 51.6.2), and refused in binary mode,
     * where the calendar registers "are not functional" (51.3.6).
     */
    static bool set_calendar(const RtcDateTime& d) {
        if (!rtc_datetime_valid(d) || !in_init() || mode() == RtcMode::binary) {
            return false;
        }
        unlock();
        RTC->TR = rtc_time_register(d);
        RTC->DR = rtc_date_register(d);
        RTC->CR = RTC->CR & ~RTC_CR_FMT;   // the 24-hour format, always
        lock();
        return true;
    }

    /**
     * 51.3.11's whole sequence: enter initialization mode, the prescalers,
     * the mode and BCDU, the calendar (unless the mode is binary), leave.
     * A caller keeping a calendar that survived a reset passes the one it
     * just read: the prescalers cannot be set without stopping the counter.
     * Waits twice, bounded (INITF, then RSF). False when a value is out of
     * range or a flag never came, the setup then not in force.
     */
    static bool init(const RtcSetup& s, const RtcDateTime& time = {}) {
        if (!rtc_setup_valid(s) || (s.mode != RtcMode::binary && !rtc_datetime_valid(time))) {
            return false;
        }
        if constexpr (!rtc_shadow_read_sound) {
            // ES0621 2.12.2 (the class's errata): the shadows are never used.
            RTC->CR = RTC->CR | RTC_CR_BYPSHAD;
        }
        if (!enter_init()) {
            return false;
        }
        bool ok = set_prescalers(s.prescalers) && set_mode(s.mode, s.bcdu);
        if (ok && s.mode != RtcMode::binary) {
            ok = set_calendar(time);
        }
        const bool out = exit_init();
        return ok && out;
    }

    /// The same from a CONSTEXPR setup (and time), refused at compile time:
    /// a configuration a program knows when it is built is not discovered
    /// wrong on a bench.
    template <RtcSetup s>
    static bool init(const RtcDateTime& time = {}) {
        static_assert(rtc_setup_valid(s),
                      "brio Rtc: PREDIV_A is 7 bits, PREDIV_S 15, BCDU 0..7 and the mode bcd, binary "
                      "or mixed (RM0481 51.6.4, 51.6.5)");
        return init(s, time);
    }
    template <RtcSetup s, RtcDateTime t>
    static bool init() {
        static_assert(rtc_setup_valid(s),
                      "brio Rtc: PREDIV_A is 7 bits, PREDIV_S 15, BCDU 0..7 and the mode bcd, binary "
                      "or mixed (RM0481 51.6.4, 51.6.5)");
        static_assert(s.mode == RtcMode::binary || rtc_datetime_valid(t),
                      "brio Rtc: not a date - 24-hour time, weekday 1..7, and a day the month has "
                      "(one century: a year divisible by four is a leap year)");
        return init(s, t);
    }

    // ---- reading (51.3.12) --------------------------------------------------

    /**
     * One coherent look at the sub-second count, the time and the date,
     * copied into `out`.
     *  - With the shadows (BYPSHAD = 0): RSF checked, then RTC_SSR, RTC_TR,
     *    RTC_DR - the first read locks the higher-order copies and the last
     *    releases them, so the three belong to one instant by construction.
     *  - Bypassed (BYPSHAD = 1): the counters read live, twice, compared,
     *    and again if an RTCCLK edge fell between (51.3.12's discipline).
     * False, `out` untouched, when the reading could not be made coherent:
     * an unsynchronized shadow, or a bypassed reading that never settled.
     */
    static bool read(RtcReading& out) {
        if (!bypass_shadow()) {
            if constexpr (!rtc_shadow_read_sound) {
                return false;   // ES0621 2.12.2: no reading through the shadows
            }
            if (!synchronized()) {
                return false;
            }
            const uint32_t ss = RTC->SSR;
            const uint32_t tr = RTC->TR;
            const uint32_t dr = RTC->DR;
            out.subsecond = ss;
            out.time = rtc_decode(tr, dr);
            return true;
        }
        uint32_t ss0 = RTC->SSR;
        uint32_t tr0 = RTC->TR;
        uint32_t dr0 = RTC->DR;
        for (uint8_t attempt = 0; attempt < 4u; ++attempt) {
            const uint32_t ss1 = RTC->SSR;
            const uint32_t tr1 = RTC->TR;
            const uint32_t dr1 = RTC->DR;
            if (ss0 == ss1 && tr0 == tr1 && dr0 == dr1) {
                out.subsecond = ss1;
                out.time = rtc_decode(tr1, dr1);
                return true;
            }
            ss0 = ss1;
            tr0 = tr1;
            dr0 = dr1;
        }
        return false;
    }

    /**
     * RTC_SSR alone: the sub-second count in BCD mode, the 32-bit counter in
     * binary and mixed modes - the phase, and the binary mode's whole time.
     * With the shadows it reads RTC_DR after RTC_SSR, to release the lock
     * the RTC_SSR read takes on the higher-order copies (51.3.12), so that a
     * read() after it is not served stale ones; the caller owes wait_sync()
     * after a Stop. Bypassed, it reads until two reads agree (an RTCCLK edge
     * during a read may corrupt one, 51.3.12), at most four times, and
     * answers the last.
     */
    static uint32_t subsecond() {
        if (rtc_shadow_read_sound && !bypass_shadow()) {
            const uint32_t ss = RTC->SSR;
            const uint32_t release = RTC->DR;
            (void)release;
            return ss;
        }
        uint32_t ss0 = RTC->SSR;
        for (uint8_t attempt = 0; attempt < 4u; ++attempt) {
            const uint32_t ss1 = RTC->SSR;
            if (ss1 == ss0) {
                return ss1;
            }
            ss0 = ss1;
        }
        return ss0;
    }

    /// BYPSHAD (fact 5). Behind DBP alone (51.3.11's key lists do not name
    /// it), writable outside initialization mode. On a class whose shadow
    /// reads are unsound (ES0621 2.12.2, device_tables.hpp's
    /// rtc_shadow_read_sound) a clear is refused: it writes nothing, and
    /// bypass_shadow() still reads true.
    static void bypass_shadow(bool on) {
        if constexpr (!rtc_shadow_read_sound) {
            if (!on) {
                return;
            }
        }
        RTC->CR = on ? (RTC->CR | RTC_CR_BYPSHAD) : (RTC->CR & ~RTC_CR_BYPSHAD);
    }

    // ---- reference clock detection (51.3.15) --------------------------------

    static bool reference_clock() { return (RTC->CR & RTC_CR_REFCKON) != 0u; }

    /**
     * REFCKON: the 1 Hz edge pulled onto RTC_REFIN's (50 or 60 Hz, on PB15's
     * AF0), by reloading the asynchronous prescaler inside a 7- or 3-ck_apre
     * window around each second. Refused, writing nothing, outside
     * initialization mode (RTC_CR's bit 4 note), in any mode but BCD, and
     * under any prescalers but the reset pair 0x7F / 0xFF (51.3.15, 51.6.7).
     * A calibration-group bit: keyed.
     */
    static bool reference_clock(bool on) {
        if (!in_init()) {
            return false;
        }
        if (on) {
            const RtcPrescalers p = prescalers();
            if (mode() != RtcMode::bcd || p.async != 0x7Fu || p.sync != 0xFFu) {
                return false;
            }
        }
        unlock();
        RTC->CR = on ? (RTC->CR | RTC_CR_REFCKON) : (RTC->CR & ~RTC_CR_REFCKON);
        lock();
        return true;
    }

    // ---- daylight saving (51.3.11) ------------------------------------------

    /// ADD1H / SUB1H: one hour in one operation, without stopping the
    /// calendar, "effective in the next second" (51.6.7). SUB1H has no
    /// effect when the hour is 0, which the register enforces. Keyed.
    static void shift_hour(bool add) {
        unlock();
        RTC->CR = RTC->CR | (add ? RTC_CR_ADD1H : RTC_CR_SUB1H);
        lock();
    }

    /// The BKP bit of RTC_CR: one bit of memory for "the summer-time change
    /// is done", and nothing else. Behind DBP alone.
    static void daylight_flag(bool on) { RTC->CR = on ? (RTC->CR | RTC_CR_BKP) : (RTC->CR & ~RTC_CR_BKP); }
    static bool daylight_flag() { return (RTC->CR & RTC_CR_BKP) != 0u; }

    // ---- the shift (51.3.14, 51.6.12) ---------------------------------------

    /**
     * Shift the clock by a fraction of a second - RTC_SHIFTR.
     *
     * `subfs` is added to the synchronous counter, which counts down, so it
     * delays the clock by subfs ck_apre periods; with `add1s` a whole second
     * is added at the same time, which advances it by one second less subfs
     * periods. Refused, writing nothing:
     *  - `subfs` past 15 bits, or a shift already pending (SHPF: the write
     *    "has no effect", 51.6.12) or REFCKON set (51.3.14's caution);
     *  - in BCD mode, SS[15] set (the caution's overflow guard);
     *  - in mixed mode, SS[BCDU + 8] set, or `subfs` with a bit at BCDU + 8
     *    or above (51.6.12: "must be written with 0");
     *  - in binary mode, `add1s` ("ADD1S has no effect in binary mode").
     * It starts the operation and returns: shift_pending() is the
     * completion, and the write clears RSF (51.6.12's note), so a shadow
     * reader waits for synchronized() before believing a reading. Keyed.
     */
    static bool shift(bool add1s, uint16_t subfs) {
        if (subfs > 0x7FFFu || shift_pending() || reference_clock()) {
            return false;
        }
        const RtcMode m = mode();
        uint32_t ss;
        if constexpr (rtc_shadow_read_sound) {
            ss = RTC->SSR;
        } else {
            ss = subsecond();   // ES0621 2.12.2: the double read
        }
        if (m == RtcMode::bcd && (ss & 0x8000u) != 0u) {
            return false;
        }
        if (m == RtcMode::mixed) {
            const uint32_t top = 8u + bcdu();
            if (((ss >> top) & 1u) != 0u || (static_cast<uint32_t>(subfs) >> top) != 0u) {
                return false;
            }
        }
        if (m == RtcMode::binary && add1s) {
            return false;
        }
        unlock();
        RTC->SHIFTR = (add1s ? RTC_SHIFTR_ADD1S : 0u) | (static_cast<uint32_t>(subfs) << RTC_SHIFTR_SUBFS_Pos);
        lock();
        return true;
    }

    // ---- the alarms ---------------------------------------------------------

    static constexpr uint32_t alarm_enable_bit(RtcAlarmId id) {
        return id == RtcAlarmId::a ? RTC_CR_ALRAE : RTC_CR_ALRBE;
    }
    static constexpr uint32_t alarm_interrupt_bit(RtcAlarmId id) {
        return id == RtcAlarmId::a ? RTC_CR_ALRAIE : RTC_CR_ALRBIE;
    }
    static constexpr uint32_t alarm_auto_clear_bit(RtcAlarmId id) {
        return id == RtcAlarmId::a ? RTC_CR_ALRAFCLR : RTC_CR_ALRBFCLR;
    }
    static constexpr uint32_t alarm_flag(RtcAlarmId id) {
        return id == RtcAlarmId::a ? RtcFlag::alarm_a : RtcFlag::alarm_b;
    }

    static bool alarm_enabled(RtcAlarmId id) { return (RTC->CR & alarm_enable_bit(id)) != 0u; }

    /**
     * Program an alarm: 51.3.11's three steps - ALRxE clear, the registers
     * written, ALRxE set - with the flag cleared before the enable and the
     * interrupt and the flag's automatic clear set as asked. RTC_ALRxBINR
     * carries the 32-bit value in binary and mixed modes. Behind DBP alone:
     * no key. Never waits.
     *
     * Refused, writing nothing: an alarm rtc_alarm_valid() refuses for the
     * mode in force, and in BCD mode an alarm comparing the seconds under a
     * PREDIV_S below 2 (51.3.9's caution: the synchronous division factor
     * "must be at least 3"). False after the write when the registers do not
     * read back what was written (DBP clear, or a protection this driver
     * does not set), the alarm then left off.
     */
    static bool set_alarm(RtcAlarmId id, const RtcAlarm& a, bool interrupt = true) {
        const RtcMode m = mode();
        if (!rtc_alarm_valid(a, m)) {
            return false;
        }
        if (m == RtcMode::bcd && !a.mask_seconds && prescalers().sync < 2u) {
            return false;
        }
        const uint32_t off = alarm_enable_bit(id) | alarm_interrupt_bit(id) | alarm_auto_clear_bit(id);
        RTC->CR = RTC->CR & ~off;
        const uint32_t ar = rtc_alarm_register(a);
        const uint32_t ssr = rtc_alarm_subsecond_register(a);
        volatile uint32_t& reg = id == RtcAlarmId::a ? RTC->ALRMAR : RTC->ALRMBR;
        volatile uint32_t& sreg = id == RtcAlarmId::a ? RTC->ALRMASSR : RTC->ALRMBSSR;
        reg = ar;
        sreg = ssr;
        bool landed = reg == ar && sreg == ssr;
        if (m != RtcMode::bcd) {
            volatile uint32_t& breg = id == RtcAlarmId::a ? RTC->ALRABINR : RTC->ALRBBINR;
            breg = a.subsecond;
            landed = landed && breg == a.subsecond;
        }
        if (!landed) {
            return false;
        }
        RTC->SCR = alarm_flag(id);
        RTC->CR = RTC->CR | alarm_enable_bit(id) | (interrupt ? alarm_interrupt_bit(id) : 0u) |
                  (a.auto_clear ? alarm_auto_clear_bit(id) : 0u);
        return alarm_enabled(id);
    }

    /// The same from a CONSTEXPR alarm, refused at compile time where the
    /// mode-independent rules refuse it (the mode is a run-time fact).
    template <RtcAlarm a>
    static bool set_alarm(RtcAlarmId id, bool interrupt = true) {
        static_assert(rtc_alarm_valid(a),
                      "brio Rtc: MASKSS is 0..63, and an unmasked calendar field must hold a legal "
                      "time or date (RM0481 51.6.16, 51.6.17)");
        return set_alarm(id, a, interrupt);
    }

    /// Turn an alarm off - enable, interrupt and automatic clear - clear its
    /// SSCLR (51.6.17 makes no exception for a disabled alarm, and the bit
    /// "must be kept to 0" outside binary mode) and its flag.
    static void clear_alarm(RtcAlarmId id) {
        RTC->CR = RTC->CR & ~(alarm_enable_bit(id) | alarm_interrupt_bit(id) | alarm_auto_clear_bit(id));
        volatile uint32_t& sreg = id == RtcAlarmId::a ? RTC->ALRMASSR : RTC->ALRMBSSR;
        sreg = sreg & ~RTC_ALRMASSR_SSCLR;
        RTC->SCR = alarm_flag(id);
    }

    /// SSRUIE: an interrupt when the 32-bit counter reloads from 0 (binary
    /// and mixed modes; SSRUF is "not set when SSCLR = 1", 51.6.20). Behind
    /// DBP alone.
    static void ssr_underflow_interrupt(bool on) {
        RTC->CR = on ? (RTC->CR | RTC_CR_SSRUIE) : (RTC->CR & ~RTC_CR_SSRUIE);
    }

    // ---- the wake-up timer --------------------------------------------------

    static bool wakeup_enabled() { return (RTC->CR & RTC_CR_WUTE) != 0u; }
    static bool wakeup_write_allowed() { return (RTC->ICSR & RTC_ICSR_WUTWF) != 0u; }

    /**
     * Program the periodic wake-up timer: 51.3.11's sequence - WUTE clear,
     * WUTWF polled (bounded by sync_spins), WUT, WUTOCLR and WUCKSEL
     * written, the flag cleared, WUTE set. Behind DBP alone: no key.
     *
     * `reload` is WUT: the flag comes every reload + 1 ticks of ck_wut
     * (rtc_wakeup_period()), the first one "between WUT and (WUT + 2)
     * ck_wut cycles after WUTE is set" (51.6.6) - measured up to half a
     * ck_wut past that, so a first wake is timed to WUT + 3
     * (docs/stm32h5/rtc.md). `auto_clear` is WUTOCLR: 0,
     * the flag is the software's to clear (isr() does), or the count at
     * which the hardware clears it by itself. False when the setting is
     * impossible, when WUTWF never rose (a stopped RTCCLK), or when RTC_WUTR
     * does not read back what was written.
     *
     * The flag "must be cleared by software at least 1.5 RTCCLK periods
     * before WUTF is set to 1 again" (51.6.20): isr() clears it at entry.
     */
    static bool set_wakeup(RtcWakeupClock c, uint32_t reload, bool interrupt = true, uint32_t auto_clear = 0) {
        if (!rtc_wakeup_valid(c, reload, auto_clear)) {
            return false;
        }
        RTC->CR = RTC->CR & ~(RTC_CR_WUTE | RTC_CR_WUTIE);
        bool ready = in_init();
        for (uint32_t i = 0; !ready && i < sync_spins; ++i) {
            ready = wakeup_write_allowed();
        }
        if (!ready) {
            return false;
        }
        const uint32_t v = (auto_clear << RTC_WUTR_WUTOCLR_Pos) | (reload & RTC_WUTR_WUT_Msk);
        RTC->WUTR = v;
        if (RTC->WUTR != v) {
            return false;
        }
        RTC->CR = (RTC->CR & ~RTC_CR_WUCKSEL_Msk) | (static_cast<uint32_t>(c) << RTC_CR_WUCKSEL_Pos);
        RTC->SCR = RtcFlag::wakeup;
        RTC->CR = RTC->CR | RTC_CR_WUTE | (interrupt ? RTC_CR_WUTIE : 0u);
        return wakeup_enabled();
    }

    /// The same from CONSTEXPR values, refused at compile time.
    template <RtcWakeupClock c, uint32_t reload, uint32_t auto_clear = 0>
    static bool set_wakeup(bool interrupt = true) {
        static_assert(rtc_wakeup_valid(c, reload, auto_clear),
                      "brio Rtc: WUT is 16 bits, WUTOCLR at most WUT, and a reload of 0 on RTCCLK/2 is "
                      "forbidden (RM0481 51.6.6)");
        return set_wakeup(c, reload, interrupt, auto_clear);
    }

    /// Stop the wake-up timer and clear its flag. WUTWF follows about one
    /// ck_wut later, which the next set_wakeup() waits for.
    static void clear_wakeup() {
        RTC->CR = RTC->CR & ~(RTC_CR_WUTE | RTC_CR_WUTIE);
        RTC->SCR = RtcFlag::wakeup;
    }

    // ---- smooth calibration -------------------------------------------------

    /**
     * Write RTC_CALR, on the fly (51.3.16's "Re-calibration on-the-fly"):
     * RECALPF is waited out first (the register "is blocked" while it
     * stands, three ck_apre at most), then the keyed write; the new setting
     * takes effect within three ck_apre. Refused, writing nothing, for a
     * setting rtc_calibration_valid() refuses, and for CALP under a PREDIV_A
     * below 3 (51.3.16: CALP "can not be set to 1" then - the chapter's way
     * round is a shorter PREDIV_S, the caller's to choose). The register is
     * read back: false when the store did not land, as with DBP clear,
     * which drops it under the key too (fact 1).
     */
    static bool calibrate(const RtcCalibration& c) {
        if (!rtc_calibration_valid(c)) {
            return false;
        }
        if (c.plus && prescalers().async < 3u) {
            return false;
        }
        for (uint32_t i = 0; i < sync_spins && recalibration_pending(); ++i) {
        }
        if (recalibration_pending()) {
            return false;
        }
        uint32_t v = static_cast<uint32_t>(c.minus) & RTC_CALR_CALM_Msk;
        if (c.plus) {
            v |= RTC_CALR_CALP;
        }
        if (c.window == RtcCalibrationWindow::seconds8) {
            v |= RTC_CALR_CALW8;
        } else if (c.window == RtcCalibrationWindow::seconds16) {
            v |= RTC_CALR_CALW16;
        }
        if (c.low_power) {
            v |= RTC_CALR_LPCAL;
        }
        unlock();
        RTC->CALR = v;
        lock();
        return RTC->CALR == v;   // DBP clear drops the store (fact 1)
    }

    /// The same from a CONSTEXPR setting, refused at compile time -
    /// including 51.6.11's stuck bits.
    template <RtcCalibration c>
    static bool calibrate() {
        static_assert(rtc_calibration_valid(c),
                      "brio Rtc: CALM is 9 bits, and its low bits are stuck at zero in the 16- and "
                      "8-second windows (RM0481 51.6.11)");
        return calibrate(c);
    }

    /**
     * Store into RTC_CALR without the keys - the one verb that deliberately
     * does not bracket itself. A lock is evidenced only by a store that does
     * not land, and an application may not reach a register itself; CALR is
     * chosen because the worst a wrong value there does is move the clock by
     * a few hundred parts per million. Nothing but a bench suite calls this.
     */
    static void calr_unprotected(uint32_t v) { RTC->CALR = v; }

    static RtcCalibration calibration() {
        const uint32_t v = RTC->CALR;
        RtcCalibration c{};
        c.plus = (v & RTC_CALR_CALP) != 0u;
        c.minus = static_cast<uint16_t>(v & RTC_CALR_CALM_Msk);
        c.window = (v & RTC_CALR_CALW8)    ? RtcCalibrationWindow::seconds8
                   : (v & RTC_CALR_CALW16) ? RtcCalibrationWindow::seconds16
                                           : RtcCalibrationWindow::seconds32;
        c.low_power = (v & RTC_CALR_LPCAL) != 0u;
        return c;
    }

    // ---- the timestamp (51.3.17) --------------------------------------------

    /**
     * TSE and TSEDGE: time-stamp the chosen edge of the RTC_TS pad (PC13)
     * into RTC_TSTR/TSDR/TSSSR, TSF announcing it. TSE is cleared before the
     * edge changes, as 51.6.7 requires. Behind DBP alone.
     *
     * Returns true when ES0565 2.13.3 applies to this call: TSE cleared -
     * which every change does first - with the falling edge selected and no
     * timestamp standing. TSF will then rise by itself, and the erratum's
     * workaround is to clear it 7 ms later (clear_flags(RtcFlag::timestamp))
     * or in the handler as soon as it is set. Asking for the setting already
     * in force changes nothing and answers false. PC13 toggling disturbs the
     * LSE (ES0565 2.2.1).
     */
    static bool timestamp_enable(bool on, bool falling_edge = false) {
        const uint32_t before = RTC->CR;
        const bool was_on = (before & RTC_CR_TSE) != 0u;
        const bool was_falling = (before & RTC_CR_TSEDGE) != 0u;
        if (was_on == on && (!on || was_falling == falling_edge)) {
            return false;
        }
        const bool stray = was_on && was_falling && (RTC->SR & RtcFlag::timestamp) == 0u;
        uint32_t v = before & ~(RTC_CR_TSE | RTC_CR_TSEDGE);
        RTC->CR = v;
        if (falling_edge) {
            v |= RTC_CR_TSEDGE;
            RTC->CR = v;
        }
        if (on) {
            RTC->CR = v | RTC_CR_TSE;
        }
        return stray;
    }
    static bool timestamp_enabled() { return (RTC->CR & RTC_CR_TSE) != 0u; }

    /// TSIE: the timestamp's interrupt (TSF; ITSF rides with it).
    static void timestamp_interrupt(bool on) {
        RTC->CR = on ? (RTC->CR | RTC_CR_TSIE) : (RTC->CR & ~RTC_CR_TSIE);
    }

    /**
     * TAMPTS: an internal or external tamper event fills the timestamp
     * registers, TSF set "up to 3 ck_apre cycles after the tamper flags" -
     * and NOT set if the tamper flag is cleared, or read (51.6.20's TSF
     * note), in those three periods: a caller waiting for the timestamp
     * polls TSF, not the tamper flag. It is the timestamp source that needs
     * no pad. Must be clear before enter_init(), which refuses otherwise.
     */
    static void timestamp_on_tamper(bool on) {
        RTC->CR = on ? (RTC->CR | RTC_CR_TAMPTS) : (RTC->CR & ~RTC_CR_TAMPTS);
    }
    static bool timestamp_on_tamper() { return (RTC->CR & RTC_CR_TAMPTS) != 0u; }

    /// ITSE: the internal timestamp, whose one event is the switch to the
    /// VBAT supply (51.3.17); ITSF tells it from the others.
    static void timestamp_internal(bool on) {
        RTC->CR = on ? (RTC->CR | RTC_CR_ITSE) : (RTC->CR & ~RTC_CR_ITSE);
    }
    static bool timestamp_internal() { return (RTC->CR & RTC_CR_ITSE) != 0u; }

    /// RTC_TSTR/TSDR/TSSSR as one reading, valid while TSF stands (the
    /// registers are cleared with it, 51.6.13).
    static RtcReading timestamp() {
        RtcReading r{};
        r.subsecond = RTC->TSSSR;
        r.time = rtc_decode(RTC->TSTR, RTC->TSDR);
        return r;
    }

    // ---- the outputs (51.3.3, 51.3.18, 51.3.19) -----------------------------

    /**
     * TAMPALRM: OSEL picks the alarm A, alarm B or wake-up flag, `tamper`
     * (TAMPOE) ORs every tamper flag in, `active_low` (POL) inverts it, and
     * the pad is push-pull or open-drain with an optional pull-up
     * (TAMPALRM_TYPE, TAMPALRM_PU). It drives RTC_OUT1 (PC13) unless
     * output2() moves it (table 560); on PC13 a toggling output disturbs the
     * LSE (ES0565 2.2.1). The pad is the RTC's whatever its GPIO setting,
     * which in open-drain mode must be input (table 558's note). Behind DBP.
     */
    static void alarm_output(RtcAlarmOutput sel, bool tamper = false, bool active_low = false,
                             bool open_drain = false, bool pull_up = false) {
        uint32_t v = RTC->CR & ~(RTC_CR_OSEL_Msk | RTC_CR_TAMPOE | RTC_CR_POL | RTC_CR_TAMPALRM_TYPE |
                                 RTC_CR_TAMPALRM_PU);
        v |= static_cast<uint32_t>(sel) << RTC_CR_OSEL_Pos;
        v |= (tamper ? RTC_CR_TAMPOE : 0u) | (active_low ? RTC_CR_POL : 0u) |
             (open_drain ? RTC_CR_TAMPALRM_TYPE : 0u) | (pull_up ? RTC_CR_TAMPALRM_PU : 0u);
        RTC->CR = v;
    }

    /**
     * CALIB: COE and COSEL (51.3.18). `one_hz` clear gives RTCCLK / 64,
     * which needs PREDIV_A at 0x20 or more unless LPCAL is set ("no output
     * is present if PREDIV_A is < 0x20"); `one_hz` set gives RTCCLK / (256 x
     * (PREDIV_A + 1)), which needs PREDIV_S[7:0] = 0xFF. Refused, writing
     * nothing, where those do not hold. The 512 Hz duty cycle is irregular
     * ("light jitter on falling edges"): measure rising edges. On RTC_OUT1
     * unless output2() moves it. On PB2 the first change to 1 Hz after a
     * reset leaves the pad undriven until the output's first rising edge, up
     * to a second (measured, docs/stm32h5/rtc.md): a reader discards it.
     * Behind DBP.
     */
    static bool calibration_output(bool on, bool one_hz = false) {
        if (on) {
            const RtcPrescalers p = prescalers();
            if (!one_hz && p.async < 0x20u && (RTC->CALR & RTC_CALR_LPCAL) == 0u) {
                return false;
            }
            if (one_hz && (p.sync & 0xFFu) != 0xFFu) {
                return false;
            }
        }
        uint32_t v = RTC->CR & ~(RTC_CR_COE | RTC_CR_COSEL);
        if (on) {
            v |= RTC_CR_COE | (one_hz ? RTC_CR_COSEL : 0u);
        }
        RTC->CR = v;
        return true;
    }
    static bool calibration_output() { return (RTC->CR & RTC_CR_COE) != 0u; }

    /**
     * OUT2EN and RTC_OR.OUT2_RMP: route the outputs to RTC_OUT2 (table 560 -
     * CALIB alone goes to OUT2; TAMPALRM goes to OUT2 unless CALIB is on too,
     * which then takes OUT2 and leaves TAMPALRM on OUT1), on PI8 or, with
     * `on_pb2`, on PB2. PB2 is an ordinary pad and takes RTC_OUT2 as its AF0
     * (DS14258 table 15), which the application selects; PI8 is the RTC's
     * whatever its GPIO setting. False, writing nothing, for `on_pb2` where
     * the header declares no OUT2_RMP (the H503), and for PI8 where the
     * build's package does not bond it (the LQFP64 and the LQFP100 among
     * others: pad_bonded()). Behind DBP.
     */
    static bool output2(bool on, bool on_pb2 = false) {
        if (on_pb2 && rtc_out2_remap_bit == 0u) {
            return false;
        }
        if (on && !on_pb2 && !pad_bonded('I', 8)) {
            return false;
        }
        if constexpr (rtc_out2_remap_bit != 0u) {
            RTC->OR = on_pb2 ? (RTC->OR | rtc_out2_remap_bit) : (RTC->OR & ~rtc_out2_remap_bit);
        }
        RTC->CR = on ? (RTC->CR | RTC_CR_OUT2EN) : (RTC->CR & ~RTC_CR_OUT2EN);
        return true;
    }

    // ---- flags and the interrupt --------------------------------------------

    /// RTC_SR read and RTC_SCR written: one access each, from any context.
    /// clear_flags() clears ITSF with TSF (51.6.20: "If ITSF flag is set, TSF
    /// must be cleared together with ITSF"); a cleared flag reads as standing
    /// for a few APB cycles (51.6.20's note), which isr() waits out and this
    /// verb does not.
    static bool flag(uint32_t mask) { return (RTC->SR & mask) != 0u; }
    static void clear_flags(uint32_t mask) {
        if ((mask & RtcFlag::timestamp) != 0u) {
            mask |= RtcFlag::internal_timestamp;
        }
        RTC->SCR = mask & RtcFlag::all;
    }

    /**
     * The ISR body an application's RTC_IRQHandler calls, in interrupt
     * context, nothing masked, no key. Returns the masked flags that were
     * standing (RTC_MISR, the non-secure ones) and clears exactly those;
     * then reads RTC_SR until they read clear, as 51.6.20's note asks ("read
     * it until it is read at 0 before leaving the interrupt routine"), at
     * most 64 times. Nothing to clear in the EXTI: line 17 is direct.
     */
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t masked = RTC->MISR & RtcFlag::all;
        if (masked == 0u) {
            return 0u;
        }
        RTC->SCR = masked;
        for (uint32_t i = 0; i < 64u && (RTC->SR & masked) != 0u; ++i) {
        }
        return masked;
    }

    // ---- debug --------------------------------------------------------------

    /// DBGMCU_APB3FZR.DBG_RTC_STOP: the RTC frozen while a debugger halts the
    /// core (66.12.4's register, which the CPU reaches once the debug
    /// authentication has passed - an open part). ES0565 2.13.1: even frozen,
    /// an alarm with a sub-second comparison may set its flag again and again
    /// during the halt.
    static bool debug_freeze() { return (DBGMCU->APB3FZR & DBGMCU_APB3FZR_DBG_RTC_STOP) != 0u; }
    static void debug_freeze(bool on) {
        DBGMCU->APB3FZR = on ? (DBGMCU->APB3FZR | DBGMCU_APB3FZR_DBG_RTC_STOP)
                             : (DBGMCU->APB3FZR & ~DBGMCU_APB3FZR_DBG_RTC_STOP);
    }
};

// =============================================================================
// TAMP (RM0481 ch. 52) - the backup registers and the internal tampers
// =============================================================================

/// One bit per TAMP event - the shape TAMP_SR, TAMP_MISR and TAMP_SCR share.
/// The external flags are named for reading a state another program left
/// (this driver arms no tamper pin); the internal ones are the header's.
struct TampFlag {
    static constexpr uint32_t external = 0x000000FFu;   ///< TAMP1F..TAMP8F (52.7.12)
    static constexpr uint32_t internal = tamp_internal_tampers();
    static constexpr uint32_t all = external | internal;
};

/// The flag (and enable, and interrupt-enable) bit of internal tamper `y`
/// (ITAMPy, the manual's 1-based numbering: bit 15 + y), 0 where the
/// header declares none.
constexpr uint32_t internal_tamper_flag(uint8_t y) {
    if (y < 1u || y > 16u) {
        return 0u;
    }
    const uint32_t bit = 1u << (15u + y);
    return (tamp_internal_tampers() & bit) != 0u ? bit : 0u;
}

/**
 * The tamper and backup block.
 *
 * What is built: the 32 backup registers - 32-bit words in the backup
 * domain that survive every system reset, Stop, Standby and, with a
 * battery, the loss of VDD, lost to a domain reset, a confirmed tamper, the
 * erase command and a product-state regression (52.4.10) - and the rest of
 * ch. 52 that needs no pin: the internal tampers (table 569's thirteen
 * sources, the calendar overflow among them), each in confirmed mode (the
 * backup registers, SRAM2 and other secrets erased by the hardware) or
 * potential mode (access to them blocked until the flag is cleared, the
 * erase left to software); the software block and erase of those secrets;
 * the monotonic counter; whether the backup SRAM counts as a secret; the
 * interrupt.
 *
 * WHILE ANY TAMPER FLAG STANDS the backup registers read 0 and ignore
 * writes (52.7.19: "forced to reset value as long as there is at least one
 * internal or external tamper flag being set"), in either mode; in
 * potential mode they come back when the flag is cleared.
 *
 * The gate is RtcDomain's: DBP for writes (52.4.4), RTCAPBEN for the bank.
 * The RTC's key does not cover this block. No verb here waits or masks
 * interrupts; the arming verbs are read-modify-writes of TAMP_CR1/CR3 and
 * TAMP_IER (setup or an active object's handler), the backup accesses
 * single words.
 */
struct Tamp {
    Tamp() = delete;

    static constexpr uint8_t backup_count = tamp_backup_registers();
    static constexpr IRQn_Type irq() { return TAMP_IRQn; }
    /// TAMP's EXTI line (table 157: 19, the non-secure one, direct).
    static constexpr uint8_t exti_line = 19;

    /// Backup register `n`; 0 for an index past the end - and for every
    /// index while a tamper flag stands or the block is set (block()).
    static uint32_t backup(uint8_t n) {
        if (n >= backup_count) {
            return 0u;
        }
        return (&TAMP->BKP0R)[n];
    }

    /// Write one. False for an index past the end, the only failure this
    /// verb sees: a write with DBP clear, or under a standing tamper flag,
    /// is dropped by the silicon, and the readback is how a caller learns it.
    static bool backup(uint8_t n, uint32_t value) {
        if (n >= backup_count) {
            return false;
        }
        (&TAMP->BKP0R)[n] = value;
        return true;
    }

    /// The same with a CONSTEXPR index, refused at compile time past the end.
    template <uint8_t n>
    static uint32_t backup() {
        static_assert(n < backup_count, "brio Tamp: TAMP has 32 backup registers, BKP0R..BKP31R "
                                        "(RM0481 52.7.19)");
        return (&TAMP->BKP0R)[n];
    }
    template <uint8_t n>
    static void backup(uint32_t value) {
        static_assert(n < backup_count, "brio Tamp: TAMP has 32 backup registers, BKP0R..BKP31R "
                                        "(RM0481 52.7.19)");
        (&TAMP->BKP0R)[n] = value;
    }

    // ---- the read-only half -------------------------------------------------

    static uint32_t config1() { return TAMP->CR1; }
    static uint32_t config2() { return TAMP->CR2; }
    static uint32_t config3() { return TAMP->CR3; }
    static uint32_t interrupts() { return TAMP->IER; }
    static uint32_t status() { return TAMP->SR; }
    static uint32_t masked_status() { return TAMP->MISR; }

    /// Is any tamper PIN armed (TAMP_CR1's low byte)? This driver arms none;
    /// another program may have.
    static bool any_armed() { return (TAMP->CR1 & TampFlag::external) != 0u; }
    /// Is any internal tamper armed? TAMP_CR1 resets to zero on this family
    /// (52.7.1), so a domain nobody configured has none.
    static bool any_internal_armed() { return (TAMP->CR1 & TampFlag::internal) != 0u; }
    /// The question a program keeping something in the backup registers
    /// needs answered: is anything armed that would erase or block them?
    static bool erase_source_armed() { return any_armed() || any_internal_armed(); }

    /// Clear tamper flags (TAMP_SCR): what releases the backup registers
    /// after a potential-mode event, and what lets an edge tamper fire again.
    static void clear_flags(uint32_t mask) { TAMP->SCR = mask & TampFlag::all; }
    static bool flag(uint32_t mask) { return (TAMP->SR & mask) != 0u; }

    // ---- the internal tampers (52.4.9, 52.4.10, table 569) ------------------

    static constexpr uint32_t internal_present = tamp_internal_tampers();

    static bool internal_armed(uint8_t y) {
        const uint32_t bit = internal_tamper_flag(y);
        return bit != 0u && (TAMP->CR1 & bit) != 0u;
    }

    /**
     * Arm or disarm internal tamper `y` (ITAMPy, 1-based): its potential
     * mode (ITAMPyPOM in TAMP_CR3; the device header calls the bit
     * ITAMPyNOER) and its interrupt are written before its enable. In
     * confirmed mode (`potential` false) an event erases the backup
     * registers, SRAM2 and the other secrets table 569 lists, the backup
     * SRAM too when backup_sram_protected() is set; in potential mode it
     * blocks them until the flag is cleared and the erase is the software's
     * (erase()). Some sources need their monitor on elsewhere: ITAMP1 and 2
     * PWR_BDCR.MONEN, ITAMP3 the LSE's clock-security system
     * (RtcDomain::lse_css()). False where the header declares no such
     * tamper; disarming takes the interrupt off too.
     */
    static bool internal_tamper(uint8_t y, bool on, bool interrupt = false, bool potential = false) {
        const uint32_t bit = internal_tamper_flag(y);
        if (bit == 0u) {
            return false;
        }
        if (!on) {
            TAMP->CR1 = TAMP->CR1 & ~bit;
            TAMP->IER = TAMP->IER & ~bit;
            return true;
        }
        const uint32_t pom = 1u << (y - 1u);
        TAMP->CR3 = potential ? (TAMP->CR3 | pom) : (TAMP->CR3 & ~pom);
        TAMP->IER = interrupt ? (TAMP->IER | bit) : (TAMP->IER & ~bit);
        TAMP->CR1 = TAMP->CR1 | bit;
        return true;
    }

    /// The same with a CONSTEXPR index, refused at compile time where the
    /// header declares no such tamper.
    template <uint8_t y>
    static bool internal_tamper(bool on, bool interrupt = false, bool potential = false) {
        static_assert(internal_tamper_flag(y) != 0u,
                      "brio Tamp: the internal tampers are ITAMP1..9, 11, 12, 13 and 15 (RM0481 "
                      "52.7.1, table 569)");
        return internal_tamper(y, on, interrupt, potential);
    }

    // ---- the secrets: block, erase, the backup SRAM (52.4.10) ---------------

    /// BKBLOCK: the backup registers refused to software (read as 0,
    /// writes ignored) until cleared. Not the backup SRAM: it stays
    /// readable under BKBLOCK whether RPCFG0 is set before or after
    /// (measured) - RPCFG0 makes it a secret a tamper erases.
    static void block(bool on) {
        TAMP->CR2 = on ? (TAMP->CR2 | TAMP_CR2_BKBLOCK) : (TAMP->CR2 & ~TAMP_CR2_BKBLOCK);
    }
    static bool blocked() { return (TAMP->CR2 & TAMP_CR2_BKBLOCK) != 0u; }

    /**
     * BKERASE: erase the backup registers AND every other secret table 569
     * lists for a confirmed tamper - SRAM2, the instruction cache's content,
     * the CRC registers, the AES, SAES, HASH and PKA state, and the backup
     * SRAM when backup_sram_protected() is set. SRAM2 is part of the image's
     * RAM region (stm32h5/ld/stm32h562rg.ld): a program that keeps data
     * there loses it. Needs DBP; returns at once.
     */
    static void erase() { TAMP->CR2 = TAMP->CR2 | TAMP_CR2_BKERASE; }

    /// RPCFG0 (52.7.18; the device header's TAMP_ERCFGR.ERCFG0): whether the
    /// backup SRAM is one of the secrets a confirmed tamper erases. It
    /// does not bring the backup SRAM under BKBLOCK (measured).
    static void backup_sram_protected(bool on) {
        TAMP->ERCFGR = on ? (TAMP->ERCFGR | TAMP_ERCFGR_ERCFG0) : (TAMP->ERCFGR & ~TAMP_ERCFGR_ERCFG0);
    }
    static bool backup_sram_protected() { return (TAMP->ERCFGR & TAMP_ERCFGR_ERCFG0) != 0u; }

    // ---- the monotonic counter (52.7.16) ------------------------------------

    /// TAMP_COUNT1R: a 32-bit counter that a write increments by one,
    /// whatever is written, and that freezes at its maximum. Its overflow is
    /// internal tamper 8. Not reset by a system reset.
    static uint32_t counter() { return TAMP->COUNT1R; }
    static void counter_increment() { TAMP->COUNT1R = 0u; }

    // ---- the interrupt ------------------------------------------------------

    /**
     * The ISR body an application's TAMP_IRQHandler calls, in interrupt
     * context: one load and one store. Returns the masked flags it served
     * (TAMP_MISR, the non-secure ones) and clears exactly those - which
     * releases the backup registers of a potential-mode event, and which,
     * with RTC_CR.TAMPTS set, keeps the timestamp from being taken if it
     * runs within three ck_apre of the event (Rtc::timestamp_on_tamper()).
     */
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t served = TAMP->MISR & TampFlag::all;
        if (served != 0u) {
            TAMP->SCR = served;
        }
        return served;
    }
};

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
