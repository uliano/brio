/*
 * sleep.hpp
 *
 * The STM32G0's sleep sites: what lets a brio program sleep deeper than
 * the kernel's own idle, which is a plain WFI. util/power.hpp's power
 * manager (an active object - a task the kernel serves one event at a
 * time - that collects the program's votes on how deep it may sleep)
 * drives a sleep site, the target's half: `arm(depth)` before the
 * kernel idles, `disarm()` on the first event after the wake, `armed()`
 * to read back what the machine will really do. Three sites are here:
 *
 *  Stm32g0SleepSite           arms one of this family's modes and puts
 *                             the clock back after a Stop;
 *  Stm32g0TimedSleepSite      the same, and keeps kernel time (the tick
 *                             count the kernel's time events are
 *                             measured in) honest across a Stop: it
 *                             places the RTC's wake-up timer on the
 *                             nearest deadline and hands the frozen span
 *                             back to the SysTick ticker afterwards;
 *  Stm32g0LptimTimedSleepSite the same lift with a low-power timer as
 *                             both alarm and witness, leaving the RTC to
 *                             the application.
 *
 *     using Site = brio::Stm32g0TimedSleepSite<Platform, SysClock>;
 *     using Manager = brio::PowerManager<Platform, Site, brio::PowerConfig{},
 *                                        Blinker>;
 *     extern "C" void RTC_TAMP_IRQHandler() { Site::isr(); }
 *     Site::init();                                   // owns the RTC, whole
 *
 * A program on the tickless timebase needs no timed site at all - see
 * "Under a tickless platform" below. docs/stm32g0/pwr.md carries the
 * whole program and the findings.
 *
 * Which context calls what. `init()` is setup's, once, after the clock
 * task and before the manager's first round; it waits, bounded, for the
 * oscillator it turns on and for the RTC's or LPTIM's own
 * synchronizations, and false means the site works as the plain one,
 * minus every timed property - the caller must look at the answer.
 * `arm()`, `disarm()` and `armed()` are the manager's, called from its
 * handler; arm() spins, bounded, in either timed site's place_alarm()
 * (the LPTIM site for its compare write to land, the RTC site for the
 * wake-up timer's write synchronization inside Rtc::set_wakeup())
 * before it lets the loop reach its WFI. `isr()` is the body the app
 * binds to the RTC's or the LPTIM's vector, and it runs as the wake
 * itself. Between a Stop's wake and disarm() code runs on HSISYS - the
 * interrupt handler that woke the chip among it - and, under a dynamic
 * clock on a rate not on HSISYS, a delay_us() asked there is refused
 * (every site's arm() for the two Stop rungs calls the clock's
 * stop_armed(), and until disarm() the rate reads unsettled whenever
 * SYSCLK is off the record's root - every wake under the arm). `resync()` is shared
 * by isr() and disarm(), whichever gets there first, and takes the
 * platform's critical section (interrupts masked) for the few
 * instructions that consume the baseline; nothing else here masks. A
 * timed site owns its instrument whole (the RTC, or one LPTIM and the
 * oscillator it runs on) for the life of the program.
 *
 * The mechanism - which modes exist, what they gate, what wakes them -
 * is stm32g0/pwr.hpp's. The policy - when a program may stop - is
 * util/power.hpp's. What is here is the mapping between them, and the
 * mapping is this target's own decision.
 *
 * ## The ladder, and why it is not the identity
 *
 *   none    -> Sleep      SLEEPDEEP = 0: the CPU clock stops, HCLK,
 *                         SysTick and every peripheral keep running
 *   light   -> Sleep      THE SAME MODE (see below)
 *   standby -> Stop 0     SLEEPDEEP = 1, LPMS = 000: every VCORE clock
 *                         stops, SRAM and registers are retained, the
 *                         main regulator stays on for the fastest wake
 *   deep    -> Stop 1     SLEEPDEEP = 1, LPMS = 001: the same, on the
 *                         low-power regulator - deeper and slower to
 *                         leave
 *
 * Four things to read before using it.
 *
 * 1. `light` and `none` are one code, and that is the honest answer
 *    rather than a shortcut. util/power.hpp's rule is that a target
 *    "maps what it does not have to the nearest SHALLOWER mode - never
 *    deeper than asked". Between Sleep and Stop 0 this family has
 *    exactly one thing, Low-power sleep, and it is not a rung a sleep
 *    site may take: 4.3.5 reaches it only from Low-power run, which
 *    means the regulator in low-power mode and the system clock at or
 *    below 2 MHz - a whole-program decision that an application makes,
 *    not something to do behind its back for the duration of one idle.
 *    So `light` maps to Sleep, and `armed()` - which is a pure read of
 *    the silicon - answers `none` for it,
 *    because that is what the machine will really do. The manager's
 *    armed depth (and the Resume that ends the round)
 *    then reads `none`, which is the truth.
 *
 * 2. Standby and Shutdown are off the ladder on purpose: a mode the
 *    silicon has, deliberately not a rung.
 *    util/power.hpp's model is built on the program resuming:
 *    "the manager's next dispatch - of ANY event - first disarms the
 *    site and releases the voters". After this family's Standby or
 *    Shutdown there is no next dispatch - 4.3.8: "program execution
 *    restarts in the same way as after a reset (boot pin sampling,
 *    option bytes loading, reset vector is fetched)". A site that armed
 *    one would leave a manager waiting for a wake that arrives as a
 *    reboot, so no rung maps there. The two modes are reachable, as
 *    they should be, through `Pwr::enter(PwrMode::standby)` - a
 *    deliberate one-shot, whose resumption is the application's boot
 *    path reading PWR_SR1.SBF and the TAMP backup registers.
 *
 * 3. A Stop entered with the kernel's tick armed lasts - on a board no
 *    debugger has touched. 4.3.3: entering a low-power mode through WFI
 *    "is executed only if no interrupt is pending", and a 1 kHz SysTick
 *    raises one every millisecond; but once the WFI is taken HCLK stops
 *    and SysTick with it, so that window is one instruction wide and
 *    not a coin toss. Measured: a 250 ms Stop 1 asked for with the tick
 *    armed lasts 250 ms to the RTC's own tick - unless
 *    DBGMCU_CR.DBG_STOP is set, in which case the debug
 *    logic keeps HCLK and SysTick running inside the Stop and the same
 *    sleep lasts 1 ms (measured both ways, the bit written and cleared
 *    over SWD under one image). That bit survives every reset but a
 *    power-on, and OpenOCD's own stm32g0x.cfg sets it at every
 *    connection whose examine finds RCC_APBENR1.DBGEN open, so a Stop
 *    that looks like it lasts a millisecond is a debugged board and
 *    not a silicon fact. `arm()` pauses the ticker for the deep rungs
 *    and `disarm()` resumes it all the same: it costs nothing (a Stop
 *    stops SysTick anyway and kernel time was going to stand still for
 *    the whole sleep either way), it closes
 *    4.3.3's pending-tick window by construction, and it makes a Stop
 *    last whatever a probe left in DBGMCU_CR. `Pwr::debug_in_stop()`
 *    reads that bit; bin/brio clears it after every flash. On a
 *    tickless program (below) there is no tick to pause: SysTick carries
 *    no interrupt there, and the site touches it only where the
 *    timebase has the verbs.
 *
 * 4. What comes back from a Stop is not what went in. 4.3.6 and 5.3:
 *    the system clock on exit is HSISYS and the PLL is off, so a
 *    program running at 64 MHz resumes at 16 MHz with a SysTick reload
 *    and a USART divisor meant for four times that. The site is
 *    therefore templated on the clock task and restores it - and the
 *    place it does so is the model's own hook, not a new one: arm() is
 *    called before the machine stops and disarm() on the first event
 *    after the wake, which is exactly "put the clock back". A program
 *    on `ClockSource::internal` pays nothing at all: HSIDIV survives a
 *    Stop, so SWS already reads what the task asked for and
 *    `resume_clock()` finds nothing to do.
 *
 * ## The timed site
 *
 * The plain site keeps an honest restriction: with kernel time frozen
 * for the whole Stop, a program with armed time events must not take
 * one. `Stm32g0TimedSleepSite` lifts it, inside arm() and disarm()
 * alone, with the RTC in both roles:
 *
 *  - the alarm is the periodic wake-up timer (30.3.7), placed on
 *    TimeEvents<P>::ticks_to_next() rounded up. 4.3.10 calls this the
 *    device's auto-wake-up and it is the one counter on this family
 *    that runs with every VCORE clock stopped;
 *  - the witness is the calendar plus the sub-second counter, read
 *    through `Rtc::time_of_hour_ms()`; the difference between the
 *    reading at arm() and the reading at disarm() is how long the world
 *    moved, and subtracting what SysTick itself counted leaves the
 *    frozen span, which goes to `Ticker::advance()`.
 *
 * The rate rule is directional, and on this target both halves want the
 * same direction: state an RTCCLK rate not below the true one.
 * Over-estimating it makes the prescalers divide too hard, so ck_spre
 * runs slow, so the witness under-reports the span and the resync
 * under-advances; and it makes the alarm arithmetic ask for more
 * counts than needed, so the wake lands late. Both errors land on the
 * side the kernel's time contract allows: at least, never early. The
 * default over-estimates LSI, which this family specifies at 32 kHz
 * nominal and DS13560 bounds at 29.5..34 kHz; a board that has measured
 * its own says so in the config, and gets the slack back.
 *
 * The ISR has four acts, and every one of them is load-bearing:
 *   0. restore the clock - fact 4 above. First, so that everything
 *      after it (and every handler that runs later) is at full speed
 *      and the console's divisor is right again.
 *   1. acknowledge - the wake-up flag, or the interrupt re-enters.
 *   2. resync - hand the frozen span to the ticker.
 *   3. hand the machine back to a ticking sleep. The never-early bias
 *      guarantees that kernel time is still a shade short of the
 *      deadline when the alarm lands, and an RTC wake posts nothing to
 *      any queue, so a loop that idled again into the still-armed Stop
 *      with the alarm now spent would never come back. Downgrading to
 *      Sleep here is the escape: the residual ticks mature on SysTick
 *      within milliseconds and TimeEvents::process() posts the deadline
 *      on its own clock.
 *
 * A foreign wake - any other interrupt - does not run this body. Its
 * progress is its own event, the resync happens in disarm() instead,
 * and the Stop stays armed with the alarm still standing. That is why
 * util/power.hpp's convention (a wake path with nothing to say sends
 * SleepRequested{none}) is load-bearing with this site.
 *
 * ## The third site: the same lift, without the RTC
 *
 * `Stm32g0LptimTimedSleepSite` is the timed site again with a different
 * counter under it, and it exists because the one above owns the whole
 * RTC (see "What the site owns"). Its own instrument is an LPTIM on LSE
 * or LSI, which 26.5 says keeps counting through Stop 0 and Stop 1 and
 * which wakes through its own EXTI line - so one peripheral is both the
 * alarm and the witness, and the calendar, its prescaler split and both
 * its alarms stay the application's. Its header comment, below, is where
 * the differences live.
 *
 * ## Under a tickless platform
 *
 * `Stm32g0Platform<LptimTicker<>>` (stm32g0/platform.hpp, stm32g0/
 * lptim_ticker.hpp) counts kernel time on an LPTIM that runs through a
 * Stop, and places the loop's next deadline in that LPTIM's compare
 * from the platform's own idle_until(). Nothing stands still, nothing
 * needs repairing, and no site may own a second alarm: the plain
 * `Stm32g0SleepSite` is the only site such a program takes - it still
 * arms the depth and still puts the clock back (fact 4), and it pauses
 * nothing - while both timed sites refuse a tickless platform at
 * compile time (their static_assert names the reason). The restriction
 * the plain site carries on the SysTick timebase - no Stop with an
 * armed time event - is simply gone there, and gone for every program,
 * not lifted per site.
 *
 * ## What the site owns
 *
 * The RTC, whole: the domain gate, the clock select, the prescalers,
 * the calendar and the wake-up timer. An application using this site
 * must not drive stm32g0/rtc.hpp elsewhere, and must bind the vector:
 *
 *     extern "C" void RTC_TAMP_IRQHandler() { Site::isr(); }
 *
 * ## Errata
 *
 * ES0548 2.2.4 (revision Z, no workaround): with RCC_CR.HSIDIV nonzero,
 * peripherals with clock-REQUEST capability cannot wake the device from
 * Stop. The RTC is not one of them - it wakes through the internal
 * wake-up line and EXTI 19, neither of which asks for HSI16 - so this
 * site is not refused on a divided clock; `Pwr::stop_hsidiv_hazard()`
 * is the predicate for an application whose wake is a USART or an I2C,
 * and docs/stm32g0/pwr.md says which is which.
 */

#pragma once

#include <stdint.h>

#include <optional>

#include "kernel/platform.hpp"
#include "kernel/time_event.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/lptim.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/pwr.hpp"
#include "stm32g0/rtc.hpp"
#include "stm32g0/ticker.hpp"
#include "util/power.hpp"

namespace brio {

/// The SysclkSource a STATIC Clock task's root ends up in RCC_CFGR.SWS
/// as - what `resume_clock()` compares against to decide whether a Stop
/// really happened. (A DynamicClock answers the same question itself,
/// for the rate in force: its restore().)
template <class C>
constexpr SysclkSource sysclk_source_of() {
    return C::sysclk_source;
}

/**
 * The plain site: arm a mode, say what is armed, put it back.
 *
 * `C` is the application's Clock task (stm32g0/clock.hpp) - not for the
 * rate, but because a Stop drops SYSCLK to HSISYS and something has to
 * put it back (fact 4 in this file's header). `TB` is the program's
 * kernel timebase - the platform's template argument, `Ticker` by
 * default - and the one thing the site asks of it is whether it has a
 * periodic interrupt to pause across a Stop (fact 3): the SysTick
 * BasicTicker has, the LptimTicker of a tickless program has not, and
 * on the latter SysTick carries no interrupt at all, so a `resume()`
 * here would arm a vector nobody bound. An `if constexpr` on the verbs'
 * presence is what makes one site serve both programs.
 */
template <class C, class TB = Ticker, class OnClockFault = SleepClockPanic<Stm32g0Platform<TB>>>
struct Stm32g0SleepSite {
    Stm32g0SleepSite() = delete;

    /// True when the timebase runs a periodic interrupt the deep rungs
    /// pause - what `arm()` and `disarm()` decide on.
    static constexpr bool pauses_tick = requires {
        TB::pause();
        TB::resume();
    };

    /**
     * Re-establish the clock the task promised, if a Stop took it away.
     *
     * The test is the silicon's own: RCC_CFGR.SWS says what SYSCLK is
     * NOW, and a Stop leaves it on HSISYS. For a PLL-based clock that
     * is a mismatch and the task's rate is re-applied; for an
     * HSISYS-based one there is nothing to detect and nothing to do,
     * because HSIDIV survives a Stop - so a program on `internal` pays
     * zero for this call, every time. Under a DynamicClock the same
     * test and the same re-run are the clock's own restore(), for the
     * rate IN FORCE - the one the users were committed to - and never the
     * boot one. Either way the re-run is the rate's apply() and not
     * init(): a Stop keeps FLASH_ACR, and the prefetch is the program's
     * standing choice, set at boot.
     *
     * Returns true when the clock is the one `C` promises.
     */
    static bool resume_clock() {
        if constexpr (C::is_static) {
            if (Rcc::sysclk_status() == sysclk_source_of<C>()) {
                return true;
            }
            return C::apply();
        } else {
            return C::restore();
        }
    }

    /**
     * Arm a rung. For the two deep ones this also pauses the kernel's
     * tick where there is one - fact 3 in this file's header: it closes
     * 4.3.3's pending-interrupt window by construction and makes the
     * Stop last even under a debugger's DBG_STOP, and it costs nothing
     * because a Stop stops SysTick anyway. `disarm()` puts it back. A
     * tickless timebase has nothing to pause, and its wake is placed by
     * the platform's idle_until(), not here. Called by the manager from
     * its handler; writes the two mode registers and returns at once,
     * false only for a mode Pwr refuses.
     */
    static bool arm(SleepDepth d) {
        switch (d) {
            case SleepDepth::none:
            case SleepDepth::light:
                if constexpr (pauses_tick) {
                    TB::resume();
                }
                return Pwr::arm(PwrMode::sleep);
            case SleepDepth::standby:
                if (!Pwr::arm(PwrMode::stop0)) {
                    return false;
                }
                stop_armed();
                if constexpr (pauses_tick) {
                    TB::pause();
                }
                return true;
            case SleepDepth::deep:
                if (!Pwr::arm(PwrMode::stop1)) {
                    return false;
                }
                stop_armed();
                if constexpr (pauses_tick) {
                    TB::pause();
                }
                return true;
        }
        return false;
    }

    /// A Stop 0 or Stop 1 armed: under a dynamic clock the wake leaves
    /// SYSCLK on HSISYS with the clock's record unchanged (fact 4), and
    /// handlers - the one that woke the chip among them - run before
    /// disarm() puts the rate back, so the clock is told: on a rate not on
    /// HSISYS its record reads unsettled whenever SYSCLK is off its root,
    /// until disarm() (stm32g0/clock.hpp, stop_armed() and
    /// rate_settled()), and a delay_us() asked meanwhile refuses. A static
    /// clock has no record to unsettle.
    static void stop_armed() {
        if constexpr (!C::is_static) {
            C::stop_armed();
        }
    }

    /// Back to the kernel's own idle behaviour: the tick running again
    /// (where there is one), the shallow mode armed, and the clock the
    /// program was promised - because the first thing that reaches the
    /// manager after a Stop is the first thing that can put any of the
    /// three back.
    static void disarm() {
        (void)Pwr::arm(PwrMode::sleep);
        if (!resume_clock()) {
            OnClockFault::fault();   // the clock did not come back (util/power.hpp, SleepClockPanic)
        }
        if constexpr (pauses_tick) {
            TB::resume();
        }
    }

    /// A pure read of SLEEPDEEP and LPMS. `light` is never reported: it
    /// maps to Sleep, and Sleep is `none` (fact 1).
    static SleepDepth armed() {
        switch (Pwr::mode()) {
            case PwrMode::sleep:
                return SleepDepth::none;
            case PwrMode::stop0:
                return SleepDepth::standby;
            case PwrMode::stop1:
                return SleepDepth::deep;
            case PwrMode::standby:
            case PwrMode::shutdown:
                // Not this site's doing - somebody armed one by hand
                // through Pwr. Report the deepest rung: whatever else it
                // is, it is not shallower than `deep`.
                return SleepDepth::deep;
        }
        return SleepDepth::none;
    }
};

// ---- the timed site ---------------------------------------------------------

/**
 * Stm32g0TimedSleepSite's knobs.
 *
 * `rtcclk_hz` is the rate of the clock the RTC counts AND THE RULE IS
 * DIRECTIONAL: give a value NOT BELOW the true rate (see the file
 * header). The default over-estimates LSI on purpose. `source` is what
 * RTCSEL is asked for; `wipe_domain` says whether init() may reset the
 * RTC domain to get there - which it must on a board whose domain came
 * up on a different source, and which COSTS THE BACKUP REGISTERS.
 */
struct TimedSleepConfig {
    uint32_t rtcclk_hz = 33'000;
    RtcClockSource source = RtcClockSource::lsi;
    bool wipe_domain = false;
    /// The wake-up timer's fast clock. div16 gives the widest span at
    /// this family's 32 kHz-ish rates (about 31 s) with half-millisecond
    /// resolution; a deadline past that is placed on ck_spre instead,
    /// automatically.
    RtcWakeupClock fast_clock = RtcWakeupClock::div16;
};

constexpr bool timed_sleep_config_valid(const TimedSleepConfig& c) {
    // Below 1 kHz the resync granularity is coarser than a kernel tick.
    if (c.rtcclk_hz < 1024u) {
        return false;
    }
    // The prescaler pair has to exist, or ck_spre is not 1 Hz and every
    // conversion in this file is wrong...
    const RtcPrescalers p = rtc_prescalers_for_resolution(c.rtcclk_hz);
    if (p.async == 0xFFu) {
        return false;
    }
    // ...and it has to divide a second at least a thousand ways, or the
    // resync's own granularity is coarser than the tick it repairs and
    // an event can mature early.
    if (static_cast<uint32_t>(p.sync) + 1u < 1000u) {
        return false;
    }
    // ck_spre is the long alarm's clock; the short one must be a real
    // divider.
    return rtc_wakeup_divider(c.fast_clock) != 0u;
}

/**
 * The sleep site that LIFTS the Stop restriction: kernel time no longer
 * stands still on the wall across a Stop, and a program with ARMED TIME
 * EVENTS may stop its clocks and still meet them.
 *
 * The power MODEL is untouched - no new concept member, no new manager
 * hook, no change to util/power.hpp - because everything the lift needs
 * fits inside the two verbs the SleepSite concept has;
 * docs/design/power.md records that.
 */
template <Platform P, class C, TimedSleepConfig cfg = TimedSleepConfig{}, class OnClockFault = SleepClockPanic<P>>
struct Stm32g0TimedSleepSite {
    static_assert(timed_sleep_config_valid(cfg),
                  "brio Stm32g0TimedSleepSite: the RTC rate must be at least "
                  "1024 Hz; it must admit an exact prescaler pair for a 1 Hz "
                  "ck_spre whose SYNCHRONOUS factor divides the second at "
                  "least a thousand ways (the resync's granularity must be "
                  "finer than the kernel tick it repairs); and the fast "
                  "wake-up clock must be one of the divided-RTCCLK codes");

    static_assert(!Tickless<typename P::Timebase> &&
                      requires {
                          P::Timebase::advance(0u);
                          P::Timebase::pause();
                          P::Timebase::resume();
                      },
                  "brio Stm32g0TimedSleepSite: a timed site repairs a timebase that "
                  "STOPS in Stop (the SysTick ticker, paused, resynchronized through "
                  "advance()); the platform's timebase is tickless and keeps counting "
                  "- take the plain Stm32g0SleepSite, the platform's idle_until() "
                  "places the wake");

    Stm32g0TimedSleepSite() = delete;

    using Plain = Stm32g0SleepSite<C, typename P::Timebase, OnClockFault>;

    /// The other prescaler split, and the choice is the site's whole
    /// resolution. 30.3.4's advice - a high asynchronous factor, to save
    /// current - is right for a calendar and wrong here: PREDIV_S is how
    /// finely the sub-second counter divides a second, and that counter
    /// is this site's only way of measuring a span the kernel's tick did
    /// not count. Taking the chapter's default at 32.8 kHz would give
    /// 328 steps a second - three milliseconds a step, three times the
    /// kernel tick - and a resync quantized that coarsely can advance a
    /// tick too many and mature an event early, which is the one thing
    /// brio's time contract forbids. (Measured, and it did: a 150 ms
    /// deadline came back at 149 before this line was what it is.)
    static constexpr RtcPrescalers prescalers =
        rtc_prescalers_for_resolution(cfg.rtcclk_hz);

    /// ck_wut for the fast code, rounded UP - the direction that makes a
    /// placed alarm land late rather than early.
    static constexpr uint32_t fast_hz =
        (cfg.rtcclk_hz + rtc_wakeup_divider(cfg.fast_clock) - 1u) /
        rtc_wakeup_divider(cfg.fast_clock);

    /// The longest deadline the fast clock can hold, in kernel ticks.
    static constexpr uint32_t fast_span_ticks =
        static_cast<uint32_t>((static_cast<uint64_t>(0xFFFFu) *
                               P::ticks_per_second) /
                              fast_hz);

    /**
     * Route the RTC, start the counter, set the calendar going, bypass
     * the shadow registers and enable the NVIC line. Call once, from
     * setup, after the clock init, before the manager's first round;
     * it waits, bounded, for the oscillator and for the RTC's own
     * synchronizations, interrupts enabled.
     *
     * False = the domain or the RTC refused (a clock select already
     * taken by something else and `wipe_domain` not given, an oscillator
     * that never reported ready, a synchronization that never settled).
     * The site still works as a plain Stm32g0SleepSite in that case, minus
     * every timed property - which is why the caller must look at the
     * answer.
     *
     * Why BYPSHAD: after a Stop the shadow registers are not updated and
     * RSF has to be cleared and awaited before a shadow read means
     * anything (30.3.5). Reading the counters directly deletes that step
     * from the wake path, at the price of the double-read this driver's
     * read() already performs.
     */
    static bool init() {
        Pwr::bus_clock(true);
        if (!RtcDomain::open(cfg.source, cfg.wipe_domain)) {
            return false;
        }
        if (cfg.source == RtcClockSource::lse) {
            RtcDomain::lse_enable(true);
            if (!RtcDomain::lse_wait_ready()) {
                return false;
            }
        } else if (cfg.source == RtcClockSource::lsi) {
            Rcc::lsi_enable(true);
            if (!Rcc::lsi_wait_ready()) {
                return false;
            }
        }
        Rtc::bypass_shadow(true);
        // A calendar that already runs is left alone: its epoch is
        // nobody's business here (only DIFFERENCES are read), and
        // stopping it would cost the very thing a surviving RTC is for.
        if (!Rtc::calendar_set() || Rtc::prescalers().sync != prescalers.sync ||
            Rtc::prescalers().async != prescalers.async) {
            if (!Rtc::init(prescalers, RtcDateTime{.hour = 0,
                                                   .minute = 0,
                                                   .second = 0,
                                                   .day = 1,
                                                   .month = 1,
                                                   .year = 1,
                                                   .weekday = 1})) {
                return false;
            }
        }
        Rtc::clear_wakeup();
        (void)Rtc::wake_line_open();
        Nvic::enable(Rtc::irq());
        ready_ = true;
        return true;
    }

    static bool ready() { return ready_; }
    static bool alarm_armed() { return alarm_armed_; }
    /// Ticks the last resync handed to Ticker::advance() (0 when the
    /// round never slept, or slept less than it stayed awake).
    static uint32_t last_advance() { return last_advance_; }
    /// The reload the last placed alarm was given, and on which clock -
    /// diagnostics, and what a suite checks the arithmetic against.
    static uint32_t last_reload() { return last_reload_; }
    static bool last_alarm_was_fast() { return last_fast_; }

    /**
     * Place the alarm for a deadline `ticks` kernel ticks away. Public
     * because the arithmetic is worth being able to check without
     * arming a sleep; arm() calls it.
     *
     * The fast clock is used while the deadline fits its 16-bit reload,
     * and ck_spre (one second per count) beyond that. Both conversions
     * round up. False = the RTC refused the programming. Waits for the
     * wake-up timer's own write synchronization inside Rtc::set_wakeup(),
     * bounded there.
     */
    static bool place_alarm(uint32_t ticks) {
        if (ticks <= fast_span_ticks) {
            const uint32_t counts = static_cast<uint32_t>(
                (static_cast<uint64_t>(ticks) * fast_hz + P::ticks_per_second -
                 1u) /
                P::ticks_per_second);
            last_reload_ = counts;
            last_fast_ = true;
            return Rtc::set_wakeup(cfg.fast_clock, counts);
        }
        const uint32_t seconds =
            (ticks + P::ticks_per_second - 1u) / P::ticks_per_second;
        last_reload_ = seconds > 0xFFFFu ? 0xFFFFu : seconds;
        last_fast_ = false;
        return Rtc::set_wakeup(RtcWakeupClock::ck_spre, last_reload_);
    }

    /// The plain arm, then - for a deep rung on a site whose init()
    /// succeeded - the witness stamped and the alarm placed on the
    /// nearest time event, if any. The manager's, from its handler.
    static bool arm(SleepDepth d) {
        if (!Plain::arm(d)) {
            return false;
        }
        if (!ready_ || !is_deep_mode(Plain::armed())) {
            return true;   // Sleep keeps SysTick: nothing to compensate
        }
        rtc_at_arm_ = Rtc::time_of_hour_ms();
        tick_at_arm_ = P::Timebase::ticks();
        resync_armed_ = rtc_at_arm_ != 0xFFFFFFFFu;
        const std::optional<uint32_t> next = TimeEvents<P>::ticks_to_next();
        if (next.has_value()) {
            // The flag before place_alarm() enables the interrupt that
            // clears it: an alarm due at once runs isr() before the next
            // store. Dropped again when the placement is refused.
            alarm_armed_ = true;
            if (!place_alarm(*next)) {
                alarm_armed_ = false;
            }
        }
        return true;
    }

    /// The plain disarm, the alarm withdrawn, and the resync if isr()
    /// has not already made it. The manager's, on the first event after
    /// the wake.
    static void disarm() {
        Plain::disarm();
        if (alarm_armed_) {
            Rtc::clear_wakeup();
            alarm_armed_ = false;
        }
        resync();
    }

    static SleepDepth armed() { return Plain::armed(); }

    /**
     * Catch kernel time up by the frozen span: the RTC's own elapsed
     * milliseconds minus what SysTick itself counted since arm(). The
     * subtraction is what makes several naps inside one armed round, and
     * rounds that never slept at all, come out right with no special
     * case. The baseline is consumed exactly once, under the platform's
     * critical section (interrupts masked for these few instructions),
     * whichever of isr() and disarm() gets there first.
     */
    static void resync() {
        typename P::CriticalSection cs;
        if (!resync_armed_) {
            return;
        }
        resync_armed_ = false;
        const uint32_t now = Rtc::time_of_hour_ms();
        if (now == 0xFFFFFFFFu) {
            last_advance_ = 0;
            return;
        }
        const uint32_t wall_ms = Rtc::elapsed_ms(rtc_at_arm_, now);
        const uint32_t span = static_cast<uint32_t>(
            (static_cast<uint64_t>(wall_ms) * P::ticks_per_second) / 1000u);
        const uint32_t awake = P::Timebase::ticks() - tick_at_arm_;   // wrap-safe
        last_advance_ = span > awake ? span - awake : 0u;
        if (last_advance_ != 0u) {
            P::Timebase::advance(last_advance_);
        }
    }

    /// The four-act ISR body an app's RTC_TAMP_IRQHandler binds. See the
    /// file header for why each act is there.
    [[gnu::always_inline]] static void isr() {
        if (!Plain::resume_clock()) {   // act 0
            OnClockFault::fault();   // the clock did not come back (util/power.hpp, SleepClockPanic)
        }
        (void)Rtc::isr();              // act 1
        Rtc::clear_wakeup();
        alarm_armed_ = false;
        resync();                      // act 2
        (void)Pwr::arm(PwrMode::sleep);  // act 3
        P::Timebase::resume();              // ...and the tick fact 3 paused
    }

private:
    static inline bool ready_ = false;
    /// Cleared by isr() and stored by arm() before the alarm is placed:
    /// volatile, so the compiler keeps that store ahead of the register
    /// writes that let the vector run.
    static inline volatile bool alarm_armed_ = false;
    static inline bool resync_armed_ = false;
    static inline bool last_fast_ = true;
    static inline uint32_t rtc_at_arm_ = 0;
    static inline uint32_t tick_at_arm_ = 0;
    static inline uint32_t last_advance_ = 0;
    static inline uint32_t last_reload_ = 0;
};


// ---- the third site: the same lift, on an LPTIM ------------------------------
//
// Compiled only where the device header declares an LPTIM (lptim.hpp's
// own gate): the x0 value line has none, and its programs have the two
// sites above.

#if defined(LPTIM1_BASE)

/**
 * Stm32g0LptimTimedSleepSite's knobs.
 *
 * `source` is the LPTIM's kernel clock and it must be one that runs in
 * Stop: 26.5's table 145 says "no effect when LPTIM is clocked by LSE or
 * LSI", and PCLK stops with the VCORE domain while HSI16 is a clock
 * request that ES0548 2.2.4 breaks on a divided HSI. Both are refused at
 * compile time.
 *
 * `rate_hz` states what that clock is worth and the rule is directional,
 * exactly as for the RTC site: give a value not below the true rate. It
 * enters twice and both errors land late:
 *   - the alarm asks for `ticks * counter_hz / tps` counts, so an
 *     over-estimated rate asks for more counts than needed and the wake
 *     is late;
 *   - the resync converts elapsed counts back with the same number, so
 *     an over-estimated rate under-reports the span, kernel time lags,
 *     and the event matures late again.
 * Zero means "take the source's own safe default", which is the
 * crystal's exact 32768 for LSE and DS13560's upper bound for LSI - a
 * board that has measured its own LSI says so here and gets the slack
 * back.
 *
 * `prescaler` is the resolution. The counter must tick finer than the
 * kernel's tick or a resync quantized more coarsely than a millisecond
 * can advance a tick too many and mature an event early, which is the
 * one thing brio's time contract forbids - so the static_assert below
 * demands counter_hz >= P::ticks_per_second. The default /32 puts a
 * 32768 Hz crystal at 1024 counts a second: just over a kernel tick, and
 * a lap of 64 seconds.
 */
struct LptimTimedSleepConfig {
    uint8_t instance = 1;
    LptimClock source = LptimClock::lse;
    uint32_t rate_hz = 0;
    LptimPrescaler prescaler = LptimPrescaler::div32;
};

/// The stated rate, with the source's own default filled in (above).
constexpr uint32_t lptim_sleep_rate_hz(const LptimTimedSleepConfig& c) {
    if (c.rate_hz != 0u) {
        return c.rate_hz;
    }
    return c.source == LptimClock::lse ? 32'768u : 34'000u;
}

/// What the 16-bit counter advances at, on the stated rate.
constexpr uint32_t lptim_sleep_counter_hz(const LptimTimedSleepConfig& c) {
    return lptim_counter_hz(lptim_sleep_rate_hz(c), c.prescaler);
}

/// The three rules, with `tps` the platform's tick rate (which a
/// constexpr predicate cannot reach on its own).
constexpr bool lptim_timed_sleep_config_valid(const LptimTimedSleepConfig& c,
                                              uint32_t tps) {
    if (!lptim_present(c.instance)) {
        return false;
    }
    if (!lptim_clock_runs_in_stop(c.source)) {
        return false;
    }
    return lptim_sleep_counter_hz(c) >= tps;
}

/**
 * The third sleep site: kernel time honest across a Stop, and the RTC
 * left alone. Same verbs, same callers and same contexts as the RTC
 * site (the file header's "Which context calls what"), with one more
 * wait: arm() spins, bounded, for the compare write to land.
 *
 * ## Why it exists
 *
 * `Stm32g0TimedSleepSite` owns the whole RTC and cannot share it: its
 * resolution is the prescaler split (PREDIV_S at least 1000, against the
 * chapter's own low-power advice of PREDIV_A 127), its wake path is
 * BYPSHAD, and its alarm is the wake-up timer. An application that wants
 * a real calendar at the chapter's split, or either RTC alarm for
 * itself, or the wake-up timer for a periodic of its own, cannot use it
 * at all.
 *
 * The LPTIM lifts the same restriction with a peripheral almost nothing
 * else wants. 26.5: an LPTIM on LSE or LSI is unaffected by Stop 0 and
 * Stop 1 and its interrupts bring the device out of them - so one block
 * is both the alarm and the witness, and the price is one LPTIM instead
 * of one RTC.
 *
 * It is a sibling of the RTC site and not a replacement: same two verbs,
 * same four ISR acts, same directional rate rule, and nothing in
 * util/power.hpp, in kernel/, or in the two sites above is different
 * for it. That is the third site over the same unchanged model.
 *
 * ## The mechanism
 *
 *  - the counter is free-running at ARR = 0xFFFF with ARRM armed
 *    (`LptimCounter`), so a 32-bit count is available whatever the sleep
 *    did to the CPU. `arm()` stamps it, `resync()` differences it;
 *  - the alarm is the compare register, placed at `now + counts` modulo
 *    the lap - a match after the wrap is fine, because the counter is
 *    monotonic modulo 65536 and CMPM fires once per lap at equality;
 *  - the completion of that compare write is observed through the ISR:
 *    26.4.11 makes a second write before CMPOK "unpredictable", and
 *    ES0548 2.8.2 forbids clearing the flag outside the handler once an
 *    interrupt is enabled - so CMPOKIE is armed, `isr()` clears CMPOK
 *    and bumps a counter, and `arm()` waits (bounded) for that counter
 *    to move before it lets the loop reach its WFI. The alarm is in
 *    place before the machine stops, or arm() says the round is
 *    untimed.
 *
 * ## Four consequences a reader must know
 *
 * 1. The alarm is never cleared, because nothing here may clear
 *    CR.ENABLE (ES0548 2.8.1) and LPTIM_IER is a disabled-only register
 *    (26.7.3) - so CMPMIE stands for the life of the site and the last
 *    compare value stays where it was. A round that places NO alarm (no
 *    deadline) can therefore be woken once per counter lap by an earlier
 *    round's compare, and so can the window between a new compare's
 *    write and its CMPOK. Such a match is not this round's alarm, and
 *    `isr()` tells it by `alarm_armed()`, raised by `isr()` itself at
 *    the CMPOK that lands the round's own compare and lowered by disarm()
 *    and by the alarm's own service: a match with it down is served as
 *    a lap is (consequence 2) - acknowledged, the clock restored, the
 *    armed mode and the round's baseline left alone - so the loop idles
 *    straight back into the same Stop. It costs one wake every 64
 *    seconds at the default rate, and it is stated rather than hidden
 *    because there is no register in this block that would remove it.
 *
 * 2. An ARRM is a legal early wake too. The lap interrupt is what keeps
 *    the high word, so it must be armed; during a Stop it wakes the
 *    core. `isr()` then accumulates, restores the clock and returns
 *    WITHOUT downgrading the armed mode, so the kernel's loop idles
 *    straight back into the same Stop with the alarm still standing.
 *
 * 3. A minimum distance is enforced. A compare write takes a few kernel
 *    clocks to cross into the counter's domain, and a compare placed
 *    behind a counter that has already passed it would not match until
 *    the next lap. `min_alarm_counts` is that floor; a deadline nearer
 *    than it is placed at it, which can only make the wake LATE, which
 *    the model allows. (The write's real cost is measured, not guessed:
 *    a compare write reaches CMPOK in about
 *    72 us on an LSE kernel clock, which is a fourteenth of one count at
 *    the default /32 - so the floor is generous by an order of
 *    magnitude and exists for the deadline that is nearer than the write
 *    itself, not for the ordinary one.)
 *
 * 4. The count is a whole number and time is not, and that one count is
 *    where an early maturity would come from. `count32()` is read at an
 *    unknown phase inside a counter period, so the integer difference
 *    between two readings over-states the real interval by up to one
 *    count - and one count at the default 1024 Hz is very nearly one
 *    kernel tick. Handed to Ticker::advance() unmodified it would push
 *    kernel time PAST the wall by that much and mature an event EARLY,
 *    which kernel/time.hpp forbids. So both halves of the arithmetic
 *    spend one count on the safe side:
 *      - `resync()` converts `elapsed - 1` counts, never `elapsed`, so
 *        the span handed back is never longer than the real one;
 *      - `place_alarm()` asks for ONE COUNT MORE than the deadline
 *        needs, so the match still lands at or after the deadline's own
 *        tick instead of up to one count before it.
 *    The two together are what makes "never early" a property of the
 *    arithmetic rather than of the phase the counter happened to be in.
 *    (Measured: without them a 500 ms deadline matured anywhere in
 *    499..501 ms of wall - a knife edge either side of its own
 *    deadline; with them, 500..501 and never below.)
 *
 * ## What the site owns
 *
 * One LPTIM, whole - its configuration, its counter, its compare and its
 * EXTI wake line - plus LSEON or LSION in the RCC (which it turns on and
 * never off). The RTC, both its alarms, its wake-up timer and its
 * prescaler split are not touched. The application binds the instance's
 * vector:
 *
 *     extern "C" void TIM6_DAC_LPTIM1_IRQHandler() { Site::isr(); }
 *
 * (that being LPTIM1's line on the G0B1/G0C1 and G071 classes; on the
 * G031 class it is LPTIM1_IRQHandler - `Lptim<n>::irq()` names it).
 *
 * ## Errata
 *
 * ES0548 2.8.1 and 2.8.2 are answered by the driver under it: no verb
 * clears ENABLE, and every flag this site clears is cleared inside
 * `isr()`, in the erratum's own order. 2.2.4 does not reach this site on
 * LSE or LSI - neither asks the RCC for HSI16 - but it WOULD on HSI16,
 * which is one more reason that source is refused.
 */
template <Platform P, class C, LptimTimedSleepConfig cfg = LptimTimedSleepConfig{},
          class OnClockFault = SleepClockPanic<P>>
struct Stm32g0LptimTimedSleepSite {
    static_assert(lptim_timed_sleep_config_valid(cfg, P::ticks_per_second),
                  "brio Stm32g0LptimTimedSleepSite: the instance must exist; the "
                  "kernel clock must be one that runs in Stop (LSE or LSI - PCLK "
                  "stops with the VCORE domain and HSI16 is a clock request "
                  "ES0548 2.2.4 breaks on a divided HSI); and the counter rate "
                  "after the prescaler must be at least the kernel's tick rate, "
                  "or a resync quantized coarser than a tick can mature an event "
                  "EARLY");

    static_assert(!Tickless<typename P::Timebase> &&
                      requires {
                          P::Timebase::advance(0u);
                          P::Timebase::pause();
                          P::Timebase::resume();
                      },
                  "brio Stm32g0LptimTimedSleepSite: a timed site repairs a timebase "
                  "that STOPS in Stop; the platform's timebase is tickless and keeps "
                  "counting - take the plain Stm32g0SleepSite (and if the LPTIM is "
                  "what it counts on, it IS this site's counter, promoted)");

    Stm32g0LptimTimedSleepSite() = delete;

    using Plain = Stm32g0SleepSite<C, typename P::Timebase, OnClockFault>;
    using L = Lptim<cfg.instance>;
    using Counter = LptimCounter<L>;

    /// The stated rate and what the counter does with it.
    static constexpr uint32_t rate_hz = lptim_sleep_rate_hz(cfg);
    static constexpr uint32_t counter_hz = lptim_sleep_counter_hz(cfg);

    /// How far ahead an alarm may be placed. One lap less a margin: a
    /// compare exactly at the current count would match a whole lap
    /// later, and an alarm clamped short is an EARLY wake, which the
    /// manager answers by re-arming.
    static constexpr uint32_t lap_counts = 0x10000UL;
    static constexpr uint32_t max_alarm_counts = lap_counts - 64u;

    /// The floor of consequence 3. Sized from the counter's own rate: at
    /// most a handful of counts, and never zero. The real compare-write
    /// latency is measured on the bench and docs/stm32g0/lptim.md states
    /// it against this number.
    static constexpr uint32_t min_alarm_counts = 4;

    /// The longest deadline this site can place, in kernel ticks.
    static constexpr uint32_t span_ticks = static_cast<uint32_t>(
        (static_cast<uint64_t>(max_alarm_counts) * P::ticks_per_second) /
        counter_hz);

    /**
     * Bring the LPTIM up as the free-running counter, open its wake line
     * and its NVIC line. Call once, from setup, after the clock init,
     * before the manager's first round; it waits, bounded, for the
     * oscillator and for each of the LPTIM's own write completions,
     * interrupts enabled.
     *
     * False = the oscillator never reported ready, or a step of the
     * chapter's own order was refused. The site still works as a plain
     * Stm32g0SleepSite in that case, minus every timed property - which is
     * why the caller must look at the answer.
     */
    static bool init() {
        if (cfg.source == LptimClock::lse) {
            // LSEON lives in RCC_BDCR, which needs PWR's bus clock and
            // DBP - and NOTHING ELSE of the RTC domain: RTCSEL, the
            // calendar and the backup registers are not touched, which
            // is this site's whole point.
            RtcDomain::pwr_bus_clock(true);
            RtcDomain::unlock(true);
            RtcDomain::lse_enable(true);
            if (!RtcDomain::lse_wait_ready()) {
                return false;
            }
        } else {
            Rcc::lsi_enable(true);
            if (!Rcc::lsi_wait_ready()) {
                return false;
            }
        }
        L::init();
        L::kernel_clock(cfg.source);
        cmp_completions_ = 0;
        if (!L::configure({.prescaler = cfg.prescaler,
                           .interrupts = LptimFlag::arrm | LptimFlag::cmpm |
                                         LptimFlag::cmpok})) {
            return false;
        }
        L::enable();
        if (!L::set_arr(0xFFFFu) || !L::wait_arr_ok()) {
            return false;
        }
        // THE COMPARE IS PARKED BEFORE THE COUNTER STARTS. CMP comes out
        // of reset at ZERO, so a counter started first matches it on its
        // very first tick and spends a CMPM nobody asked for. Parking it
        // half a lap away pushes the first unrequested match as far from
        // now as the register allows - and arm() replaces it long before
        // then. (Measured: with the counter started first, that spurious
        // match at count zero lands inside the very next wake.)
        if (!L::set_cmp(0x8000u) || !L::wait_cmp_ok()) {
            return false;
        }
        if (!L::wake_line(true)) {
            return false;
        }
        Nvic::enable(L::irq());
        if (!L::start_continuous()) {
            return false;
        }
        ready_ = true;
        return true;
    }

    static bool ready() { return ready_; }
    static bool alarm_armed() { return alarm_armed_; }
    /// Ticks the last resync handed to Ticker::advance() (0 when the
    /// round never slept, or slept less than it stayed awake).
    static uint32_t last_advance() { return last_advance_; }
    /// The compare value the last placed alarm was given, and how many
    /// counts ahead it was - diagnostics, and what a suite checks the
    /// arithmetic against.
    static uint32_t last_cmp() { return last_cmp_; }
    static uint32_t last_counts() { return last_counts_; }
    /// How many CMPOK completions the ISR has seen. arm() waits on this.
    static uint32_t cmp_completions() { return cmp_completions_; }
    /// Laps the counter has made since init() - the ARRM accumulation.
    static uint32_t laps() { return Counter::laps(); }
    /// The counter, 32 bits, for a caller that wants to see it.
    static std::optional<uint32_t> count32() { return Counter::count32(); }

    /**
     * Place the alarm for a deadline `ticks` kernel ticks away. Public
     * because the arithmetic is worth being able to check without arming
     * a sleep; arm() calls it.
     *
     * The conversion rounds up, gains one count (consequence 4 of the
     * header: `now` is read at an unknown phase inside a counter period,
     * so a match `counts` readings away happens between counts - 1 and
     * counts periods from now, and the extra one is what keeps the wake
     * from landing before the deadline's own tick), is clamped to
     * `max_alarm_counts` above and to `min_alarm_counts` below, and the
     * compare is placed at `count + counts` modulo the lap. False = the
     * counter could not be read coherently, the store was refused, or
     * the write never completed inside the bound - the one wait of this
     * site's arm path, a bounded spin with interrupts enabled (the
     * completion arrives through isr()).
     */
    static bool place_alarm(uint32_t ticks) {
        const std::optional<uint16_t> now = L::count();
        if (!now.has_value()) {
            return false;
        }
        uint32_t counts = static_cast<uint32_t>(
            (static_cast<uint64_t>(ticks) * counter_hz + P::ticks_per_second - 1u) /
            P::ticks_per_second);
        counts += 1u;   // the phase of `now` - consequence 4
        if (counts > max_alarm_counts) {
            counts = max_alarm_counts;
        }
        if (counts < min_alarm_counts) {
            counts = min_alarm_counts;
        }
        const uint16_t compare =
            static_cast<uint16_t>((static_cast<uint32_t>(*now) + counts) & 0xFFFFu);
        const uint32_t seen = cmp_completions_;
        // THE ALARM FLAG RISES IN isr(), AT THE CMPOK THAT LANDS THIS
        // WRITE - never here. With CMPOKIE armed, ES0548 2.8.2 forbids
        // clearing CMPOK anywhere else, so the handler serving one is the
        // only honest witness that the write landed. A compare match the
        // handler serves before that CMPOK is the earlier round's
        // compare (consequence 1) and is served as a lap; one served with
        // the CMPOK or after it is this round's alarm. Raising the flag in
        // main context after the wait instead would leave a window -
        // between the CMPOK's service and the store - in which this
        // round's own match, served first, would be taken for a lap and
        // the machine stopped until the next lap: a time event a lap
        // late. Raising it before the write would take the earlier
        // compare's match in the write's window for the alarm: an early
        // wake, legal but avoidable.
        placing_ = true;
        if (!L::set_cmp(compare)) {
            placing_ = false;
            return false;
        }
        last_cmp_ = compare;
        last_counts_ = counts;
        for (uint32_t i = 0; i < L::write_spins; ++i) {
            if (cmp_completions_ != seen) {
                return true;
            }
        }
        // The write did not complete inside the bound. The placement is
        // withdrawn under the mask, so a CMPOK served later raises no
        // flag; one served before the withdrawal has raised it, and its
        // compare is then a real alarm of this round - the answer says
        // which.
        typename P::CriticalSection cs;
        placing_ = false;
        return alarm_armed_;
    }

    /// The plain arm, then - for a deep rung on a site whose init()
    /// succeeded - the counter stamped and the alarm placed on the
    /// nearest time event, if any. The manager's, from its handler.
    static bool arm(SleepDepth d) {
        if (!Plain::arm(d)) {
            return false;
        }
        if (!ready_ || !is_deep_mode(Plain::armed())) {
            return true;   // Sleep keeps SysTick: nothing to compensate
        }
        const std::optional<uint32_t> at_arm = Counter::count32();
        count_at_arm_ = at_arm.value_or(0);
        resync_armed_ = at_arm.has_value();
        tick_at_arm_ = P::Timebase::ticks();
        alarm_armed_ = false;   // until isr() serves this round's compare write landing
        const std::optional<uint32_t> next = TimeEvents<P>::ticks_to_next();
        if (next.has_value()) {
            (void)place_alarm(*next);   // an untimed round when it fails: alarm_armed() stays down
        }
        return true;
    }

    static void disarm() {
        Plain::disarm();
        // The alarm is NOT cleared - consequence 1 of the header. All
        // that is dropped here is this site's belief that one is
        // standing (and any placement still in flight, so its CMPOK
        // raises nothing), which is what makes isr() serve a later match
        // of it as a lap.
        placing_ = false;
        alarm_armed_ = false;
        resync();
    }

    static SleepDepth armed() { return Plain::armed(); }

    /**
     * Catch kernel time up by the frozen span: the counts the LPTIM made
     * since arm(), converted with the stated rate, minus what SysTick
     * itself counted. The subtraction is what makes several naps inside
     * one armed round, and rounds that never slept at all, come out
     * right with no special case. The baseline is consumed exactly once,
     * under the platform's critical section (interrupts masked for these
     * few instructions), whichever of isr() and disarm() gets there
     * first.
     *
     * The conversion rounds down and spends one count before it rounds
     * (consequence 4 of the header): the integer difference of two
     * readings taken at unknown phases over-states the real interval by
     * up to one count, and one count is nearly one kernel tick at the
     * default rate - so `elapsed - 1` is converted, never `elapsed`.
     * With that and a rate stated NOT BELOW the true one, every error
     * lands on the late side, which is the kernel's own promise.
     */
    static void resync() {
        typename P::CriticalSection cs;
        if (!resync_armed_) {
            return;
        }
        resync_armed_ = false;
        const std::optional<uint32_t> now = Counter::count32();
        if (!now.has_value()) {
            last_advance_ = 0;
            return;
        }
        const uint32_t elapsed = *now - count_at_arm_;   // wrap-safe
        const uint32_t whole = elapsed == 0u ? 0u : elapsed - 1u;
        const uint32_t span = static_cast<uint32_t>(
            (static_cast<uint64_t>(whole) * P::ticks_per_second) / counter_hz);
        const uint32_t awake = P::Timebase::ticks() - tick_at_arm_;   // wrap-safe
        last_advance_ = span > awake ? span - awake : 0u;
        if (last_advance_ != 0u) {
            P::Timebase::advance(last_advance_);
        }
    }

    /**
     * The four-act ISR body an app binds to the LPTIM's vector. The acts
     * are the RTC site's, for the same reasons (read its header) - with
     * acts 2 and 3 conditional on the ALARM having fired, because on
     * this site a lap interrupt is a wake of its own and must leave the
     * machine exactly as it found it.
     */
    [[gnu::always_inline]] static void isr() {
        if (!Plain::resume_clock()) {   // act 0: full speed again
            OnClockFault::fault();   // the clock did not come back (util/power.hpp, SleepClockPanic)
        }
        const uint32_t served = Counter::isr();   // act 1: ack, in 2.8.2's order
        if ((served & LptimFlag::cmpok) != 0u) {
            cmp_completions_ = cmp_completions_ + 1u;
            if (placing_) {   // this round's compare has landed: it is the alarm
                placing_ = false;
                alarm_armed_ = true;
            }
        }
        if ((served & LptimFlag::cmpm) == 0u || !alarm_armed_) {
            // A lap, a write completion, or a match of a compare that is
            // no alarm of this round's (consequence 1), and nothing more:
            // the deadline - if any - is still ahead, so the loop idles
            // back into the Stop that is still armed and the tick stays
            // paused.
            return;
        }
        alarm_armed_ = false;
        resync();                              // act 2
        (void)Pwr::arm(PwrMode::sleep);        // act 3
        P::Timebase::resume();
    }

private:
    static inline bool ready_ = false;
    /// Raised by isr() at the CMPOK that lands the round's own compare
    /// write, lowered by arm(), disarm() and by isr() at the alarm's
    /// match: volatile, the program and the vector both write it.
    static inline volatile bool alarm_armed_ = false;
    /// A compare write of place_alarm()'s is in flight: the next CMPOK
    /// isr() serves raises alarm_armed_. Set by place_alarm() before the
    /// store, consumed by isr(), withdrawn by place_alarm() on a refusal
    /// or a time-out and by disarm().
    static inline volatile bool placing_ = false;
    static inline bool resync_armed_ = false;
    static inline uint32_t count_at_arm_ = 0;
    static inline uint32_t tick_at_arm_ = 0;
    static inline uint32_t last_advance_ = 0;
    static inline uint32_t last_cmp_ = 0;
    static inline uint32_t last_counts_ = 0;
    static inline volatile uint32_t cmp_completions_ = 0;
};

#endif // LPTIM1_BASE

} // namespace brio
