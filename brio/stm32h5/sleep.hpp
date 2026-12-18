/*
 * sleep.hpp
 *
 * The STM32H5's sleep sites: what lets a brio program sleep deeper than
 * the kernel's own idle, which is a plain WFI. util/power.hpp's power
 * manager (an active object - a task the kernel serves one event at a
 * time - that collects the program's votes on how deep it may sleep)
 * drives a sleep site, the target's half: `arm(depth)` before the kernel
 * idles, `disarm()` on the first event after the wake, `armed()` to read
 * back what the machine will really do. Two sites are here:
 *
 *  Stm32h5SleepSite        arms Sleep or one of two Stop prices and puts
 *                          the clock back after a Stop;
 *  Stm32h5TimedSleepSite   the same, and keeps kernel time (the tick count
 *                          the kernel's time events are measured in) honest
 *                          across a Stop on the SysTick timebase: it places
 *                          the RTC's wake-up timer on the nearest deadline
 *                          and hands the frozen span back to the ticker,
 *                          read off the RTC's 32-bit binary counter.
 *
 *     using Site = brio::Stm32h5TimedSleepSite<P, SysClock>;
 *     using Manager = brio::PowerManager<P, Site, brio::PowerConfig{}, Blinker>;
 *     extern "C" void RTC_IRQHandler() { Site::isr(); }
 *     const bool timed = Site::init();             // owns the RTC, whole
 *
 * A program on the tickless timebase (stm32h5/lptim_ticker.hpp) takes the
 * plain site - its kernel time counts through a Stop by itself, "Under a
 * tickless platform" below. docs/stm32h5/pwr.md carries the program and
 * the findings.
 *
 * Which context calls what. `init()` is setup's, once, after the clock
 * task and before the manager's first round; it waits, bounded, for the
 * LSE and for the RTC's own synchronizations, and false means the site
 * works as the plain one minus every timed property - the caller must
 * look at the answer. `arm()`, `disarm()` and `armed()` are the manager's,
 * called from its handler in main context; the timed site's arm() waits,
 * bounded, for the wake-up timer's write flag inside Rtc::set_wakeup()
 * (one ck_wut, half a millisecond). `disarm()` and `resume_clock()` put the
 * clock task's tree back after a Stop (its restore()), which waits for the
 * crystal and every PLL the type runs to start (bounded by
 * Rcc::ready_spins) and masks interrupts for the change of voltage scale
 * (stm32h5/pwr.hpp); when the tree does not come back within those bounds
 * disarm() and isr() hand it to the site's OnClockFault, which by default
 * panics (SleepClockPanic), and resume_clock() called by hand answers
 * false. `isr()` is the body the program binds
 * to the RTC's vector and it runs as the wake itself. `resync()` is shared
 * by isr() and disarm(), whichever gets there first, and holds the
 * platform's critical section (interrupts masked) for the counter read and
 * the arithmetic that consume the baseline. A timed site owns the RTC
 * whole for the life of the program.
 *
 * The mechanism - which modes exist, what they gate, what wakes them - is
 * stm32h5/pwr.hpp's. The policy - when a program may stop - is
 * util/power.hpp's. What is here is the mapping between them.
 *
 * ## The ladder
 *
 *   none    -> Sleep   SLEEPDEEP = 0: the CPU's clock stops, HCLK, SysTick
 *                      and every peripheral keep running
 *   light   -> Sleep   THE SAME MODE: this family has nothing between Sleep
 *                      and Stop (RM0481 10.8, table 107)
 *   standby -> Stop    at the site's first StopConfig - by default SVOS3
 *                      with the flash in normal mode, the fastest wake and
 *                      the one every wake source works from
 *   deep    -> Stop    at the second - by default SVOS5 with the flash in
 *                      low-power mode on the SysTick timebase, SVOS3 with
 *                      the flash in low-power mode on the tickless one
 *
 * Five things to read before using it.
 *
 * 1. `light` and `none` are one code, and `armed()` - a pure read of the
 *    silicon - answers `none` for it, because that is what the machine
 *    will do. util/power.hpp's rule is to map what a target lacks to the
 *    nearest SHALLOWER rung, never deeper.
 *
 * 2. The two deep rungs are one mode with two prices: the Stop's regulator
 *    scale, its flash mode and its SRAM shut-offs (stm32h5/pwr.hpp, fact
 *    3). They are the site's template arguments. `armed()` reads PWR_PMCR
 *    back and answers `standby` when it holds the first config and `deep`
 *    otherwise - including a Stop or a Standby somebody armed by hand,
 *    which whatever else it is is not shallower.
 *
 * 3. Standby is off the ladder and enforced off it: util/power.hpp's model
 *    is built on the program resuming - the manager's next dispatch
 *    disarms the site - and after a Standby there is no next dispatch, the
 *    wake is a reset (10.8.3). Every arm() writes LPMS through Pwr::arm(),
 *    so no rung reaches Standby and an LPMS left standing by anything else
 *    is taken down at the next round. Standby stays reachable, as it
 *    should be, through `Pwr::enter(PwrMode::standby)`, a deliberate
 *    one-shot whose resumption is the application's boot path reading
 *    Pwr::standby_flag() and the backup registers.
 *
 * 4. A Stop entered with the SysTick tick armed lasts - on a board no
 *    debugger has touched since its flash. 10.8.3: a WFI with an interrupt
 *    pending does not enter the low-power mode, and a 1 kHz SysTick raises
 *    one every millisecond; but once the Stop is taken HCLK stops and
 *    SysTick with it. With DBGMCU_CR.DBG_STOP set the debug logic keeps a
 *    clock through the Stop (stm32h5/pwr.hpp, fact 8). `arm()` pauses the
 *    ticker for the deep rungs and `disarm()` resumes it: it costs nothing
 *    - kernel time stands still through a Stop either way - and it makes
 *    the Stop last whatever a probe left in DBGMCU_CR. A tickless timebase
 *    has no tick to pause, and the site touches it nowhere.
 *
 * 5. What comes back from a Stop is not what went in (stm32h5/pwr.hpp,
 *    fact 4): the HSI at the rate HSIDIV gave it (32 MHz under every clock
 *    task but an `hsi` one) or the CSI, the three PLLs, the HSE, the CSI
 *    (unless it is the wake's) and the HSI48 off, the regulator at VOS3. The
 *    site is templated on the clock task and puts its tree back, from the
 *    model's own hook: disarm() is the first thing that executes for the
 *    manager after a wake. A program on the `hsi` root with no kernel PLL
 *    pays a scale and a switch check, the HSI and HSIDIV surviving, and the
 *    CSI's start where it had the CSI on. One with a kernel PLL
 *    (PllOutputs, stm32h5/clock.hpp) pays the whole way back, the crystal's
 *    start included where the PLL runs from it. Until that disarm(), code
 *    runs on the wake clock with dividers computed for the task's rate, and
 *    a peripheral on a PLL output has no kernel clock at all - the handler
 *    that woke the chip among it - and a wake path that needs either at
 *    once calls `resume_clock()` first thing. Under a dynamic clock a
 *    delay_us() asked there is refused: the deep rungs' arm() calls the
 *    clock's stop_armed(), and until disarm() the rate reads unsettled
 *    whenever SYSCLK is off the record's root - every wake under the arm,
 *    a handler's restore() between two of them notwithstanding. The
 *    HSI48 is not the clock task's and stays off: the RNG and the USB on
 *    it are set up again by the program (docs/stm32h5/pwr.md says what
 *    each needs).
 *
 * ## The timed site
 *
 * The plain site on the SysTick timebase keeps an honest restriction:
 * kernel time is frozen for the whole Stop, so armed time events mature
 * late by the Stop's length (nothing refuses it). The timed site lifts it
 * inside arm() and disarm() alone, with the RTC in both roles:
 *
 *  - the alarm is the periodic wake-up timer (51.3.10), placed on
 *    TimeEvents<P>::ticks_to_next() rounded up: RTCCLK / 16 while the
 *    deadline fits its 16-bit reload (half a millisecond a count, 32 s),
 *    the one-second clock beyond. The RTC wakes from a Stop at every
 *    regulator scale (table 108), so `deep` may be SVOS5 here;
 *  - the witness is the RTC's BINARY mode (51.3.6, 51.6.4 BIN): RTC_SSR is
 *    a 32-bit free-running down-counter of ck_apre, which this site runs at
 *    RTCCLK undivided (PREDIV_A = 0), 30.5 us a count on the LSE, a lap of
 *    36 hours. The difference of two readings is how long the world moved
 *    - no calendar, no shadow (BYPSHAD), no sub-second arithmetic - and
 *    subtracting what SysTick itself counted leaves the frozen span, which
 *    goes to `Ticker::advance()`. The price is ck_apre's current at the
 *    undivided rate (51.3.6's note; no meter on the desk, docs/stm32h5/
 *    pwr.md).
 *
 * The rate rule is directional, and both halves want the same direction:
 * state an RTCCLK rate NOT BELOW the true one. An over-stated rate asks
 * the wake-up timer for more counts than needed, so the wake lands late,
 * and converts the witness's counts into fewer ticks, so the resync
 * under-advances and the event matures late again: at least, never
 * early, the kernel's time contract. The LSE is 32768 by construction; a
 * board on the LSI states a rate (the default is DS14258 table 47's
 * ceiling, 33600 Hz). And the witness's own quantization: two readings,
 * each up to a count off, can over-state a span by one count, so the
 * resync converts one count less than it read (docs/design/power.md's
 * rule for a witness near the tick; here the count is 30.5 us against a
 * 1 ms tick, and the rule costs that much at most).
 *
 * The ISR has four acts, each load-bearing:
 *   0. restore the clock - fact 5. First, so that everything after it, and
 *      every handler that runs later, runs at the rate the dividers assume;
 *   1. acknowledge - the wake-up flag (Rtc::isr(); line 17 is a direct EXTI
 *      line with no pending bit, stm32h5/rtc.hpp) - and stop the timer;
 *   2. resync - hand the frozen span to the ticker;
 *   3. hand the machine back to a ticking sleep: the never-early bias
 *      leaves kernel time a shade short of the deadline when the alarm
 *      lands, and an RTC wake posts nothing to any queue, so a loop that
 *      idled again into the still-armed Stop with the alarm spent would
 *      never come back. Sleep armed and the tick resumed, the residual
 *      ticks mature on SysTick and TimeEvents::process() posts the event.
 *
 * A foreign wake - any other interrupt - does not run this body: its
 * progress is its own event, the resync happens in disarm() instead, and
 * the Stop stays armed with the alarm still standing. That is why
 * util/power.hpp's convention (a wake path with nothing to say sends
 * SleepRequested{none}) is load-bearing with this site.
 *
 * ## Under a tickless platform
 *
 * `Stm32h5Platform<LptimTicker<>>` counts kernel time on an LPTIM that runs
 * through a Stop and places the loop's next deadline in that LPTIM's
 * compare from the platform's own idle_until(). Nothing stands still and
 * no site may own a second alarm: the plain site is the only site such a
 * program takes (it still arms the depth and still puts the clock back,
 * and pauses nothing), and the timed site refuses a tickless platform at
 * compile time. One rule follows from table 108, whose LPTIM row has a
 * wake column at SVOS3 alone (10.8.5's note: a wake by a peripheral needs
 * SVOS3): on a tickless timebase both of the site's Stop prices keep
 * SVOS3, enforced at compile time - the deadline's wake IS a peripheral's
 * - and the deep rung defaults to the flash in low-power mode instead.
 * The bench parts do better than the table: LPTIM1 on the LSE ends a Stop
 * at SVOS4 and SVOS5 too, at its count (docs/stm32h5/pwr.md). The site
 * keeps to what the manual promises, not to what one lot showed.
 *
 * ## What the timed site owns
 *
 * The RTC, whole: the domain gate, the clock select, the prescalers, the
 * mode and the wake-up timer. A program using it must not drive
 * stm32h5/rtc.hpp's Rtc elsewhere (the TAMP backup registers and the
 * backup SRAM stay the program's), and binds the vector:
 *
 *     extern "C" void RTC_IRQHandler() { Site::isr(); }
 *
 * Errata (ES0565 Rev 9, revision X): 2.2.2 (the GPDMA's and TIM16's
 * trigger wired to the wake-up timer's interrupt) concerns a triggered
 * peripheral, not this site, which keeps WUTIE set and clears WUTF in its
 * handler - the erratum's own workaround, as it happens; 2.13.1 (an alarm
 * flag repeated while a debugger halts the core) concerns the alarms,
 * which this site does not use.
 */

#pragma once

#include <stdint.h>

#include <optional>

#include "kernel/platform.hpp"
#include "kernel/time_event.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/rtc.hpp"
#include "stm32h5/ticker.hpp"
#include "util/power.hpp"

namespace brio {

/// The standby rung's default price: SVOS3, the flash in normal mode, every
/// SRAM kept - the fastest wake, and every wake source's.
inline constexpr StopConfig stop_fast{};
/// The deep rung's default on the SysTick timebase: SVOS5, the flash in
/// low-power mode (forced at SVOS5).
inline constexpr StopConfig stop_low_power{StopScale::svos5, true, 0u};
/// The deep rung's default on a tickless timebase: SVOS3 kept for the
/// LPTIM's wake, the flash in low-power mode.
inline constexpr StopConfig stop_low_power_svos3{StopScale::svos3, true, 0u};

/// The deep default for a timebase: SVOS5 unless it is tickless.
template <class TB>
constexpr StopConfig stop_deep_default() {
    return Tickless<TB> ? stop_low_power_svos3 : stop_low_power;
}

/**
 * The plain site: arm a mode, say what is armed, put the clock back.
 *
 * `C` is the program's Clock task (stm32h5/clock.hpp) - not for the rate,
 * but because a Stop drops SYSCLK to the wake clock and something has to
 * put it back (fact 5). `TB` is the program's kernel timebase (the
 * platform's template argument, `Ticker` by default): the site pauses its
 * periodic interrupt across a Stop where it has one (fact 4), and on a
 * tickless one keeps both Stop prices at SVOS3. `standby_cfg` and
 * `deep_cfg` are the two Stop prices. `OnClockFault` is what disarm() does
 * when the clock does not come back (util/power.hpp's SleepClockPanic: a
 * panic on the platform over TB).
 */
template <class C, class TB = Ticker, StopConfig standby_cfg = stop_fast,
          StopConfig deep_cfg = stop_deep_default<TB>(), class OnClockFault = SleepClockPanic<Stm32h5Platform<TB>>>
struct Stm32h5SleepSite {
    static_assert(rm0481_class, "brio Stm32h5SleepSite: the low-power modes are RM0481's, and this part's "
                                "reference manual was not read (the H503's RM0492, the H5Ex/H5Fx classes')");
    static_assert(stop_config_valid(standby_cfg) && stop_config_valid(deep_cfg),
                  "brio Stm32h5SleepSite: a Stop price names a scale code that exists, says SVOS5 forces "
                  "the flash into low-power mode, and shuts off only SRAM blocks this class has (RM0481 "
                  "10.11.1, table 110)");
    static_assert(!Tickless<TB> || (standby_cfg.scale == StopScale::svos3 && deep_cfg.scale == StopScale::svos3),
                  "brio Stm32h5SleepSite: on a tickless timebase the deadline's wake is the LPTIM's, and "
                  "RM0481 table 108 lets a peripheral wake a Stop at SVOS3 only (10.8.5's note) - keep "
                  "both Stop prices at SVOS3");

    Stm32h5SleepSite() = delete;

    static constexpr StopConfig standby_price = standby_cfg;
    static constexpr StopConfig deep_price = deep_cfg;

    /// True when the timebase runs a periodic interrupt the deep rungs
    /// pause (fact 4).
    static constexpr bool pauses_tick = requires {
        TB::pause();
        TB::resume();
    };

    /**
     * Re-establish the clock the task promised, if a Stop took it away.
     * The test is the silicon's own: RCC_CFGR1.SWS names the system clock
     * now, and RCC_CR's PLL1ON, PLL2ON, PLL3ON and HSEON are cleared by a
     * Stop (11.4.9). When SWS already reads the task's source, the
     * regulator sits at the task's scale and every kernel PLL the task runs
     * still reads locked (the lock flags, not the dividers, which a Stop
     * keeps), nothing happened (a Sleep, or an `hsi` task with no kernel
     * PLL, whose clock survives a Stop) and what is left is the CSI, started
     * again if the program had it on and the Stop cleared CSION: two register
     * loads (RCC_CFGR1, PWR_VOSSR) and a byte of RAM, a third register with a
     * kernel PLL or where the byte says so (RCC_CR). Otherwise the task's
     * restore() runs from the state the Stop left - it parks on the HSI it
     * already runs on, raises the scale, restarts the crystal and the PLLs
     * and switches - starts the CSI again if a driver had it on, and leaves
     * the instruction cache as it was. Under STOPWUCK or STOPKERWUCK the
     * hardware itself sets CSION at the wake (11.8.1) and the CSI stays on:
     * a program that wants it off then calls Rcc::csi_enable(false). Main
     * context or the wake's interrupt body; waits for the oscillators and
     * masks for the scale change (the file header). Returns true when the
     * clock is the one `C` promises.
     */
    static bool resume_clock() {
        if constexpr (C::is_static) {
            if (Rcc::sysclk_status() == C::sysclk_source && Pwr::active_scale() == C::regime.scale &&
                C::kernel_plls_running()) {
                return Rcc::csi_restore();
            }
            return C::restore();
        } else {
            return C::restore();   // the same test, against the rate in force (stm32h5/clock.hpp)
        }
    }

    /**
     * Arm a rung (the ladder in the file header). For the deep ones this
     * also pauses the kernel's tick where there is one (fact 4). Called by
     * the manager from its handler; writes the mode registers and returns
     * at once, false only for a Stop price Pwr refuses (an SRAM block the
     * program lives in).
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
            case SleepDepth::deep:
                if (!Pwr::arm(PwrMode::stop, d == SleepDepth::standby ? standby_cfg : deep_cfg)) {
                    return false;
                }
                if constexpr (!C::is_static) {
                    // The wake leaves SYSCLK on the HSI (the CSI under
                    // STOPWUCK) with the clock's record unchanged, and
                    // handlers run before disarm() puts the rate back: the
                    // record reads unsettled at every wake under this arm
                    // until SYSCLK runs its source again, the mark standing
                    // until disarm() (stm32h5/clock.hpp, rate_settled()),
                    // and a delay_us() asked meanwhile refuses.
                    C::stop_armed();
                }
                if constexpr (pauses_tick) {
                    TB::pause();
                }
                return true;
        }
        return false;
    }

    /// Back to the kernel's own idle: Sleep armed, the clock the program
    /// was promised, the tick running again where there is one. A clock
    /// that does not come back is OnClockFault's (the default panics).
    static void disarm() {
        (void)Pwr::arm(PwrMode::sleep);
        if (!resume_clock()) {
            OnClockFault::fault();
        }
        if constexpr (pauses_tick) {
            TB::resume();
        }
    }

    /// A pure read of SLEEPDEEP, LPMS and PWR_PMCR's price (fact 2).
    static SleepDepth armed() {
        switch (Pwr::mode()) {
            case PwrMode::sleep:
                return SleepDepth::none;
            case PwrMode::stop:
                return same(Pwr::stop_config(), standby_cfg) ? SleepDepth::standby : SleepDepth::deep;
            case PwrMode::standby:
                return SleepDepth::deep;
        }
        return SleepDepth::none;
    }

private:
    static bool same(const StopConfig& a, const StopConfig& b) {
        return a.scale == b.scale && a.flash_low_power == b.flash_low_power && a.sram_off == b.sram_off;
    }
};

// ---- the timed site -----------------------------------------------------------

/**
 * Stm32h5TimedSleepSite's knobs.
 *
 * `source` is the RTC's clock, the LSE crystal or the LSI. `rtcclk_hz` is
 * what that clock is worth and THE RULE IS DIRECTIONAL: state a value not
 * below the true rate (the file header). 0 takes the source's own: the
 * LSE's 32768, the LSI's DS14258 table 47 ceiling, 33600. `wipe_domain`
 * lets init() reset the backup domain when the RTC already runs on another
 * clock - RTCSEL is written once per domain reset - which COSTS THE
 * BACKUP REGISTERS AND THE BACKUP SRAM (and SRAM2, ES0565 2.2.14,
 * stm32h5/rtc.hpp).
 */
struct TimedSleepConfig {
    RtcClockSource source = RtcClockSource::lse;
    uint32_t rtcclk_hz = 0;
    bool wipe_domain = false;
};

constexpr uint32_t timed_sleep_rate_hz(const TimedSleepConfig& c) {
    if (c.rtcclk_hz != 0u) {
        return c.rtcclk_hz;
    }
    return c.source == RtcClockSource::lse ? 32'768u : 33'600u;
}

/// The LSE or the LSI (the HSE through RTCPRE stops in Stop, 11.8.45), and
/// a rate whose count resolves a millisecond tick ten times over.
constexpr bool timed_sleep_config_valid(const TimedSleepConfig& c) {
    if (c.source != RtcClockSource::lse && c.source != RtcClockSource::lsi) {
        return false;
    }
    const uint32_t r = timed_sleep_rate_hz(c);
    if (c.source == RtcClockSource::lse && r < 32'768u) {
        return false;   // the crystal's rate is known: not below it
    }
    return r >= 10'000u && r <= 1'000'000u;
}

/**
 * The sleep site that LIFTS the Stop restriction on the SysTick timebase:
 * kernel time no longer stands still across a Stop, and a program with
 * ARMED TIME EVENTS may stop its clocks and still meet them. Same verbs,
 * callers and contexts as the plain site, plus init() and isr().
 *
 * The power MODEL is untouched - no new concept member, no new manager
 * hook - because the lift fits inside the two verbs the SleepSite concept
 * has (docs/design/power.md records that).
 */
template <Platform P, class C, TimedSleepConfig cfg = TimedSleepConfig{}, StopConfig standby_cfg = stop_fast,
          StopConfig deep_cfg = stop_low_power, class OnClockFault = SleepClockPanic<P>>
struct Stm32h5TimedSleepSite {
    static_assert(timed_sleep_config_valid(cfg),
                  "brio Stm32h5TimedSleepSite: the RTC runs on the LSE (stated at 32768 Hz or above) or the "
                  "LSI (the HSE stops in Stop), at a stated rate of 10 kHz or more so that a count "
                  "resolves the tick");
    static_assert(!Tickless<typename P::Timebase> &&
                      requires {
                          P::Timebase::advance(0u);
                          P::Timebase::pause();
                          P::Timebase::resume();
                      },
                  "brio Stm32h5TimedSleepSite: a timed site repairs a timebase that STOPS in Stop (the SysTick "
                  "ticker, paused, resynchronized through advance()); the platform's timebase is tickless "
                  "and keeps counting - take the plain Stm32h5SleepSite, the platform's idle_until() "
                  "places the wake");

    Stm32h5TimedSleepSite() = delete;

    using Plain = Stm32h5SleepSite<C, typename P::Timebase, standby_cfg, deep_cfg, OnClockFault>;

    static constexpr uint32_t rate_hz = timed_sleep_rate_hz(cfg);
    /// The binary setup: PREDIV_A = 0, so the 32-bit counter counts RTCCLK
    /// itself, and BCDU 7, so the wake-up timer's slow clock is 2^15 counts
    /// (one second on the LSE).
    static constexpr RtcSetup setup{RtcMode::binary, RtcPrescalers{0u, 0x00FFu}, 7u};
    static constexpr uint32_t slow_counts = 1u << 15;
    static constexpr uint32_t fast_divider = 16u;
    /// The longest deadline the fast clock (RTCCLK / 16) holds, in counts.
    static constexpr uint32_t fast_span_counts = 0xFFFFu * fast_divider;

    /**
     * Route the RTC, start the clock, run the binary counter, bypass the
     * shadows and enable the NVIC line. Once, from setup, after the clock
     * init and before the manager's first round; waits, bounded, for the
     * oscillator (3 s on the core clock for the crystal) and for the RTC's
     * own synchronizations. False = the domain or the RTC refused (a clock
     * select already taken and `wipe_domain` not given, an oscillator that
     * never reported ready, a synchronization that never settled): the site
     * then works as the plain one, minus every timed property.
     *
     * A counter already running in binary mode at this setup is left alone
     * - only differences are read, and stopping it would cost the time a
     * surviving RTC carries.
     */
    static bool init() {
        ready_ = false;
        if (cfg.source == RtcClockSource::lse) {
            (void)Rcc::lse_enable(LseDrive::medium_high);
            if (!wait_oscillator([] { return Rcc::lse_ready(); })) {
                return false;
            }
        } else {
            Rcc::lsi_enable(true);
            if (!wait_oscillator([] { return Rcc::lsi_ready(); })) {
                return false;
            }
        }
        if (!RtcDomain::open(cfg.source, cfg.wipe_domain)) {
            return false;
        }
        if (cfg.wipe_domain && cfg.source == RtcClockSource::lse && !Rcc::lse_ready()) {
            // A wipe stops the LSE (stm32h5/rtc.hpp): start it again.
            (void)Rcc::lse_enable(LseDrive::medium_high);
            if (!wait_oscillator([] { return Rcc::lse_ready(); })) {
                return false;
            }
        }
        const RtcSetup now = Rtc::setup();
        if (now.mode != setup.mode || now.prescalers.async != setup.prescalers.async || now.bcdu != setup.bcdu) {
            if (!Rtc::init(setup)) {
                return false;
            }
        }
        Rtc::bypass_shadow(true);
        Rtc::clear_wakeup();
        Nvic::clear_pending(Rtc::irq());
        Nvic::enable(Rtc::irq());
        ready_ = true;
        return true;
    }

    static bool ready() { return ready_; }
    static bool alarm_armed() { return alarm_armed_; }
    /// Ticks the last resync handed to advance() (0 when the round never
    /// slept, or slept less than it stayed awake).
    static uint32_t last_advance() { return last_advance_; }
    /// The reload the last alarm was given and on which clock - what a
    /// suite checks the arithmetic against.
    static uint32_t last_reload() { return last_reload_; }
    static bool last_alarm_was_fast() { return last_fast_; }

    /// The witness: RTC_SSR read until two reads agree. A down-counter.
    static uint32_t witness() { return Rtc::subsecond(); }

    /**
     * Place the alarm for a deadline `ticks` kernel ticks away. Public
     * because the arithmetic is worth checking without a sleep; arm()
     * calls it. The counts are rounded up, and the reload is the whole
     * count because 51.6.6 puts the first flag "between WUT and (WUT + 2)
     * ck_wut cycles" after the enable: WUT cycles at least. False = the RTC
     * refused the programming. Waits for WUTWF inside Rtc::set_wakeup().
     */
    static bool place_alarm(uint32_t ticks) {
        const uint64_t counts =
            (static_cast<uint64_t>(ticks) * rate_hz + P::ticks_per_second - 1u) / P::ticks_per_second;
        if (counts <= fast_span_counts) {
            uint32_t reload = static_cast<uint32_t>((counts + fast_divider - 1u) / fast_divider);
            if (reload == 0u) {
                reload = 1u;
            }
            last_reload_ = reload;
            last_fast_ = true;
            return Rtc::set_wakeup(RtcWakeupClock::div16, reload);
        }
        uint64_t seconds = (counts + slow_counts - 1u) / slow_counts;
        if (seconds > 0xFFFFu) {
            seconds = 0xFFFFu;
        }
        last_reload_ = static_cast<uint32_t>(seconds);
        last_fast_ = false;
        return Rtc::set_wakeup(RtcWakeupClock::ck_spre, last_reload_);
    }

    /// The plain arm, then - for a deep rung on a site whose init()
    /// succeeded - the witness stamped and the alarm placed on the nearest
    /// time event, if any. The manager's, from its handler.
    static bool arm(SleepDepth d) {
        if (!Plain::arm(d)) {
            return false;
        }
        if (!ready_ || !is_deep_mode(d)) {
            return true;   // Sleep keeps SysTick: nothing to repair
        }
        {
            typename P::CriticalSection cs;
            witness_at_arm_ = witness();
            tick_at_arm_ = P::Timebase::ticks();
            resync_armed_ = true;
        }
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

    /// The plain disarm, the alarm withdrawn, and the resync if isr() has
    /// not already made it. The manager's, on the first event after the
    /// wake.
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
     * Catch kernel time up by the frozen span: the counter's elapsed
     * counts, one less (the file header), converted down, minus what
     * SysTick itself counted since arm(). The subtraction makes several
     * naps inside one armed round, and rounds that never slept, come out
     * right with no special case. The baseline is consumed exactly once,
     * under the platform's critical section, by isr() or disarm().
     */
    static void resync() {
        typename P::CriticalSection cs;
        if (!resync_armed_) {
            return;
        }
        resync_armed_ = false;
        const uint32_t elapsed = witness_at_arm_ - witness();   // a down-counter, wrap-safe
        const uint32_t counts = elapsed == 0u ? 0u : elapsed - 1u;
        const uint32_t span =
            static_cast<uint32_t>((static_cast<uint64_t>(counts) * P::ticks_per_second) / rate_hz);
        const uint32_t awake = P::Timebase::ticks() - tick_at_arm_;
        const uint32_t advance = span > awake ? span - awake : 0u;
        last_advance_ = advance;
        if (advance != 0u) {
            P::Timebase::advance(advance);
        }
    }

    /// The four-act body a program's RTC_IRQHandler binds (the file header).
    [[gnu::always_inline]] static void isr() {
        if (!Plain::resume_clock()) {     // act 0
            OnClockFault::fault();
        }
        (void)Rtc::isr();                 // act 1
        Rtc::clear_wakeup();
        alarm_armed_ = false;
        resync();                         // act 2
        (void)Pwr::arm(PwrMode::sleep);   // act 3
        P::Timebase::resume();
    }

private:
    template <typename F>
    static bool wait_oscillator(F ok) {
        // 3 s on the core clock, a few cycles a turn: hz / 4 turns are at
        // least a second at rate hz, and longer at any slower one - so a
        // DynamicClock's count is its fastest rate's.
        for (uint32_t s = 0; s < 3u; ++s) {
            for (uint32_t i = 0; i < clock_fastest_hz<C>() / 4u; ++i) {
                if (ok()) {
                    return true;
                }
            }
        }
        return ok();
    }

    static inline bool ready_ = false;
    // alarm_armed_ is cleared by the RTC's vector and tested by the
    // program; last_advance_ is written by resync() in either and read
    // back: both volatile, so a readback is a load.
    static inline volatile bool alarm_armed_ = false;
    static inline bool resync_armed_ = false;
    static inline bool last_fast_ = true;
    static inline uint32_t witness_at_arm_ = 0;
    static inline uint32_t tick_at_arm_ = 0;
    static inline volatile uint32_t last_advance_ = 0;
    static inline uint32_t last_reload_ = 0;
};

} // namespace brio
