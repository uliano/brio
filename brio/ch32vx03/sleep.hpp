/*
 * sleep.hpp
 *
 * The sleep sites of util/power.hpp's model on the CH32V203 and the
 * CH32V303. In that model a program asks a power manager
 * (`PowerManager`, an active object: a component of a brio program with
 * its own event queue, served one event at a time by the kernel) to
 * sleep; the manager asks its voters, and on a unanimous yes has the
 * site arm one rung of the depth ladder (`none`, `light`, `standby`,
 * `deep`). The site only writes the mode into the registers: the
 * kernel's idle path takes it when the queues next run dry
 * (ch32vx03/platform.hpp). `Ch32vx03SleepSite` arms one of this
 * family's modes for a rung and puts the clock tree back afterwards;
 * `Ch32vx03TimedSleepSite` additionally keeps kernel time honest across
 * a Stop, placing the RTC's alarm where the next deadline is and handing
 * the frozen span back to the STK ticker, the RTC's counter serving as
 * the witness of how long the core slept. The smallest use, as
 * docs/ch32vx03/sleep.md's "How to use it" spells it:
 *
 *     using Site = brio::Ch32vx03SleepSite<Clock>;
 *     using Power = brio::PowerManager<P, Site, brio::PowerConfig{}, Voters...>;
 *
 * and the timed site, with the vector the program binds to its body:
 *
 *     using Site = brio::Ch32vx03TimedSleepSite<P, Clock>;   // the crystal, a 1024 Hz tick
 *     if (!Site::init()) { ... a plain site is what is left ... }
 *     BRIO_CH32_VECTOR(rtc_alarm_handler) { Site::isr(); }
 *
 * `Clock` is the program's clock task type, the one whose init() it ran
 * (a site named over another type puts the tree back at that type's
 * rate, and nothing checks it); `Power` goes into the program's Tenuto
 * list like any other active object.
 *
 * Which context calls what.
 *  - `arm()`, `disarm()` and `armed()` are the manager's, called from
 *    its handler, and the plain site's disarm() is also called by the
 *    timed site's isr(), from the RTC alarm's interrupt; `armed()` reads
 *    two registers and a mirror. The plain site's arm() does not wait
 *    for a real rung, and arm(none) is disarm(). disarm() re-runs the
 *    clock task when a Stop left SYSCLK on the HSI (resume_clock(), with
 *    that task's own bounded waits: the crystal's start-up where the
 *    rate runs on the HSE, and the PLL's lock where it runs on the PLL -
 *    together about 2 ms on the CH32V203C8T6 and 1344 to 1389 us on the
 *    CH32V303VCT6 on the board's crystal, docs/ch32vx03/sleep.md); a
 *    tree that does not come back goes to the site's OnClockFault, whose
 *    default panics (util/power.hpp's SleepClockPanic).
 *  - The timed site's arm() also places the alarm, and `Rtc::alarm()`
 *    spins, bounded, for the RTC's write window (36 to 56 us measured on
 *    the two parts); a placement that fails or lands in the past makes
 *    arm() fall back to the plain Sleep and still answer true. Its
 *    disarm() and isr() resynchronize (`resync()`): up to one RTCCLK
 *    period, thirty microseconds on the crystal, spinning bounded for
 *    RSF, and a bound that runs out advances nothing. arm(), place_alarm(),
 *    disarm() and isr() open and close the alarm's EXTI line (below, "The
 *    alarm's line"): read-modify-writes of EXTI_INTENR and EXTI_EVENR,
 *    which every line shares, each masked inside the Exti verb for its
 *    load and store (ch32vx03/exti.hpp), so another context configuring
 *    another line meanwhile - a handler, or an active object a preemptive
 *    kernel runs over the manager - loses no bit and takes none.
 *  - `init()` runs once, in main() after the clock task's init() and
 *    before the manager's first round; it spins, bounded, for the LSE
 *    crystal (`RtcDomain::lse_ready_spins` polls) or the LSI's ready
 *    flag, for RSF and for the configuration window, and answers false
 *    when any of them does not come or the domain refuses its clock
 *    select (then the site is the plain one, minus every timed
 *    property).
 *  - `isr()` is the body the program binds to the RTC alarm's vector
 *    (`rtc_alarm_handler`, the crt's name) and runs nowhere else. Its
 *    first act is the clock restore above, so with a PLL clock the
 *    handler spends the PLL's lock inside the interrupt (and the
 *    crystal's start-up first, when the PLL runs on the HSE), and a false
 *    answer goes to OnClockFault there too; its last act is the plain
 *    site's disarm().
 *  - What masks interrupts: `resync()`'s test-and-clear of its baseline,
 *    under the platform's critical section, `Ticker::advance()`'s own
 *    guard around the counters it adds to, and the Exti verbs' guards
 *    around each of the line's two enables (a few instructions each);
 *    nothing else here masks.
 *  - `enter_standby()` is the program's own one-shot, from main() or a
 *    handler; it does not ask the bus-master count (`Pwr::enter()` does
 *    not refuse), and what follows it is normally the boot path.
 *  - `ready()`, `alarm_armed()`, `last_advance()` and `last_counts()` are
 *    plain loads; `counts_for()` and `ticks_for()` are arithmetic, legal
 *    anywhere.
 *
 * The mechanism - which modes exist, what they gate, what wakes them -
 * is ch32vx03/pwr.hpp's. The policy - when a program may stop - is
 * util/power.hpp's. What is here is the mapping between them, and the
 * mapping is this target's own decision.
 *
 * ## The ladder
 *
 *   none    -> Sleep      SLEEPDEEP = 0: the core clock stops and
 *                         nothing else does
 *   light   -> Sleep      the same mode (fact 2)
 *   standby -> Stop       SLEEPDEEP = 1, PDDS = 0, the main regulator:
 *                         HSE, HSI, PLL and every peripheral clock
 *                         stop, SRAM and registers are kept, and the
 *                         wake is an EXTI line
 *   deep    -> Stop       the same mode with the low-power regulator:
 *                         cheaper to hold, and the price is in the wake
 *
 * ## Six things to read before using it
 *
 * 1. A sleep of any depth is legal here only while the core owns the
 *    bus, and `arm()` refuses every rung but `none` while it does not.
 *    On this family no bus master but the core gets a cycle in a sleep
 *    (measured: ch32vx03/bus_activity.hpp), so a DMA channel or the USB
 *    controller that is working is not slowed by a sleep, it is broken
 *    by it. The refusal is what the vote round sees - a vote already
 *    lost, without a voter having to be written - and the kernel's idle
 *    path makes the same test on its own (ch32vx03/platform.hpp), so a
 *    program that never runs a manager is covered by the same fact.
 *
 * 2. `light` and `none` are one code, and that is the honest answer
 *    rather than a shortcut. util/power.hpp's rule is that a target maps
 *    what it has not got to the nearest shallower mode. Between Sleep
 *    and Stop this family has nothing - 2.3 lists three modes and no
 *    low-power run - so `light` maps to Sleep, and `armed()`, which is a
 *    pure read of the silicon, answers `none` for it, because that is
 *    what the machine will really do.
 *
 * 3. The two deep rungs are one mode with two prices. This family's
 *    Stop is a single mode (SLEEPDEEP with PDDS clear) whose cost is set
 *    by LPDS and RAMLV - so the ladder's two deep rungs are two
 *    `StopConfig`s and not two modes, and `armed()` cannot tell them
 *    apart from the registers alone. It reports the depth this site last
 *    armed for a Stop, and `deep` for a Stop somebody else armed through
 *    `Pwr`. The two configurations are the site's template argument.
 *
 * 4. Standby is off the ladder on purpose, and the site enforces it:
 *    every `arm()` here goes through `Pwr::arm()`, which clears PDDS
 *    whichever rung is asked for, so no rung can reach Standby and a
 *    PDDS left standing by anything else is taken down at the next
 *    round.
 *    util/power.hpp's model is built on the program resuming - "the
 *    manager's next dispatch, of ANY event, first disarms the site and
 *    releases the voters" - and Standby's documented exits are a
 *    power reset (2.3.4): a site that armed one would leave a manager
 *    waiting for a wake that arrives as a reboot. Standby stays
 *    reachable, as it should be, through `enter_standby()` - a
 *    deliberate one-shot whose resumption is the application's boot path
 *    reading PWR_CSR.SBF and whatever it left in the backup registers.
 *
 * 5. The kernel's tick is paused across a Stop, and the platform does
 *    it. The STK counts HCLK, which a Stop stops, so kernel time stands
 *    still for the whole sleep whatever anyone does; and with the WFE
 *    idiom this core's idle path uses, a tick merely pending would end
 *    the sleep before it began. Both are answered in one place - the
 *    idle hook pauses the timebase, clears the counter's flag and the
 *    line's pending bit immediately before the instruction and resumes
 *    after it (ch32vx03/platform.hpp) - because that is the only place
 *    where no tick can slip in between. The site therefore does not
 *    touch the ticker; it only says how far kernel time fell behind
 *    (the timed site below).
 *
 * 6. What comes back from a Stop is not what went in. 2.3.3: the HSI is
 *    the system clock after the wake, with the PLL and the HSE off - so
 *    a program running at 144 MHz resumes at 8 with a USART divisor
 *    meant for eighteen times that. The site is templated on the clock
 *    task and puts it back, and the place it does so is the model's own
 *    hook and not a new one: arm() is called before the machine stops
 *    and disarm() on the manager's first event after the wake, which is
 *    exactly "put the clock back". A program on `ClockSource::internal`
 *    pays one register read, because SWS already reads what the task
 *    asked for.
 *
 * ## The timed site
 *
 * The plain site keeps an honest restriction: with kernel time frozen
 * for the whole Stop, a program with armed time events must not take
 * one. It is stated and not checked: the manager's deadline guard
 * refuses a deep round only when the next deadline is nearer than
 * `PowerConfig::min_deep_ticks`, so a deadline further out is slept
 * over and matures late by the whole span of the Stop.
 * `Ch32vx03TimedSleepSite` lifts the restriction, inside arm() and
 * disarm() alone, with the RTC in both roles:
 *
 *  - the alarm is the RTC's own, reached through EXTI line 17 - the
 *    path that survives a Stop because an EXTI line is asynchronous and
 *    needs no clock (2.3.5, and ch32vx03/rtc.hpp's `arm_wake()`). It is
 *    placed at the current count plus the deadline, rounded up;
 *  - the witness is the same counter: the difference between the
 *    reading at arm() and the reading at the wake is how far the world
 *    moved, and subtracting what the STK itself counted leaves the
 *    frozen span, which goes to `Ticker::advance()`.
 *
 * The rate rule is directional, and both halves want the same
 * direction: state a TR_CLK rate not below the true one. Over-stating
 * it makes the alarm arithmetic ask for more counts than it needs, so
 * the wake lands late; and it makes the witness under-state the span,
 * so the resync under-advances. Both errors land on the side the
 * kernel's time contract allows: at least, never early. With the LSE
 * the rate is exact; on the LSI a program states the datasheet's upper
 * bound (device::lsi_max_hz) and pays for it in lateness.
 *
 * The tick the counter counts is the ruler, and it must not be coarser
 * than the kernel's own: the config asks for a TR_CLK and the site
 * refuses one below `P::ticks_per_second`, because a deadline placed on
 * a coarser ruler lands up to one of its periods late while the model's
 * deadline guard is counted in kernel ticks. The default is 1024 Hz
 * from the 32.768 kHz crystal - a prescaler of 32, one count every
 * 976 us, and a counter that wraps in 48 days.
 *
 * The prescaler cannot be read back (6.3.3: RTC_PSCR is write-only), so
 * init() always writes it. The cost is the phase of the tick in
 * progress, once, at the boot, before anything has been measured.
 *
 * A count read after a wake is synchronized first. 6.2.3: after a wake
 * from Stop or Standby the values the bus reads are stale until an
 * RTCCLK edge has passed, so the resync clears RSF and waits for it -
 * up to one RTCCLK period, thirty microseconds on the crystal - before
 * it believes a count. A resync that cannot synchronize advances
 * nothing, because an unknown span is not a span to guess at.
 *
 * The ISR has four acts, and every one of them is load-bearing:
 *   0. Restore the clock - fact 6. First, so that everything after it
 *      (and every handler that runs later) is at full speed.
 *   1. Acknowledge - the EXTI line's flag and the RTC's own ALRF, or
 *      the vector re-enters for ever (`Rtc::alarm_isr()` does both).
 *   2. Resync - hand the frozen span to the ticker.
 *   3. Hand the machine back to a ticking sleep. The never-early bias
 *      guarantees that kernel time is still a shade short of the
 *      deadline when the alarm lands, and an RTC wake posts nothing to
 *      any queue, so a loop that idled again into the still-armed Stop
 *      with the alarm now spent would never come back. Disarming here
 *      is the escape: the residual ticks mature on the STK within
 *      milliseconds and TimeEvents::process() posts the deadline on its
 *      own clock.
 *
 * A foreign wake - any other interrupt - does not run this body. Its
 * progress is its own event, the resync happens in disarm() instead,
 * and the Stop stays armed with the alarm still standing. That is why
 * util/power.hpp's convention (a wake path with nothing to say sends
 * SleepRequested{none}) is load-bearing with this site.
 *
 * ## The alarm's line
 *
 * An alarm the site placed and a disarm() left behind would still be in
 * the RTC: RTC_ALRM is write-only and has no enable (6.3.9, 6.3.10), the
 * counter raises the alarm event whenever it reaches the value (6.2.1),
 * and that event reaches EXTI line 17 with the RTC's own ALRIE clear, as
 * this site runs it (docs/ch32vx03/sleep.md).
 * Left open, the line would let such an alarm - a foreign wake's, or
 * one written before this boot, since the alarm register keeps its value
 * through every reset but the backup domain's (6.2.2) - end a later Stop
 * that placed none, and its vector would consume that round's baseline
 * and put the machine back on Sleep: the next Stop demoted to a Sleep,
 * for no deadline. So the site keeps line 17 OPEN ONLY WHILE AN ALARM
 * OF ITS OWN STANDS. init() points the line at the alarm's rising edge
 * and leaves its interrupt and its event disabled; place_alarm() takes
 * down an alarm of its own still standing, then opens both after the
 * write and the flags cleared; disarm(), and a deep arm() (a Stop)
 * that places no alarm because no time event waits, close them and
 * clear what stood - an arm() into Sleep leaves the line as it was. A line enabled
 * nowhere raises no flag (ch32vx03/exti.hpp, fact 5), so a match while
 * it is closed wakes nothing and leaves only ALRF, which the next
 * placement clears before it opens the line. isr() closes it too, the
 * alarm it served being spent.
 *
 * ## What the site owns
 *
 * The RTC, whole: the domain gate, the clock select, the prescaler and
 * the alarm. An application using the timed site must not drive
 * ch32vx03/rtc.hpp's counter elsewhere, and must bind the vector:
 *
 *     BRIO_CH32_VECTOR(rtc_alarm_handler) { Site::isr(); }
 *
 * A vector left unbound is the crt's weak default_handler, a spin loop
 * (the crt is the startup code that runs before main(),
 * ch32vx03/src/glue/startup_ch32vx03.S), and init() has enabled the
 * vector's line at the PFIC, so the first alarm the site places stops
 * the program there with no fault and no message. On the CH32V303's
 * images (the F extension, the project's CH32VX03_HPE option on) the
 * macro makes a naked trampoline whose body
 * must do no floating-point work; a body that adds float work binds
 * with BRIO_CH32_VECTOR_FLOAT (ch32vx03/pfic.hpp).
 *
 * What the silicon said of all this is in docs/ch32vx03/sleep.md, with
 * the numbers for both parts: a Stop woken by the alarm some sixty
 * microseconds past the count the block raises its event at - which is
 * the count after the one written on the CH32V203 and, in a Stop, on the
 * CH32V303 too - the clock tree back at the program's rate in about two
 * milliseconds on the CH32V203C8T6 and 1344 to 1389 us on the
 * CH32V303VCT6, and a five-hundred-millisecond deadline met on the wall
 * to two milliseconds through the timed site.
 */

#pragma once

#include <stdint.h>

#include <optional>

#include "ch32vx03/bus_activity.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/exti.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/pwr.hpp"
#include "ch32vx03/rtc.hpp"
#include "ch32vx03/ticker.hpp"
#include "kernel/platform.hpp"
#include "kernel/time_event.hpp"
#include "util/power.hpp"
#include "util/vector_need.hpp"

namespace brio {

/**
 * The two Stop flavours the ladder's deep rungs take (fact 3).
 *
 * The defaults are the two the chapter prices without a footnote:
 * `standby` is the main regulator - the fastest wake this silicon has -
 * and `deep` is the low-power one. RAMLV is NOT on in either, although
 * 2.3.3 offers it as "the lowest power consumption": nothing in the
 * chapter says what the RAM's low-voltage mode does to the retention a
 * Stop is chosen for, and no meter on this desk has priced it, so a
 * program that wants it says so where it names the site.
 */
struct SleepSiteConfig {
    StopConfig standby{};
    StopConfig deep{StopRegulator::low_power, false};
};

constexpr bool sleep_site_config_valid(const SleepSiteConfig& c) {
    return stop_config_valid(c.standby) && stop_config_valid(c.deep);
}

/**
 * The plain site: arm a rung, say what is armed, put the clock back.
 *
 *   using Site = brio::Ch32vx03SleepSite<Clock>;
 *   using Power = brio::PowerManager<P, Site, brio::PowerConfig{}, Voters...>;
 *
 * `C` is the application's Clock task or DynamicClock (ch32vx03/
 * clock.hpp) - not for the rate, but because a Stop drops SYSCLK to the
 * HSI and something has to put it back (fact 6).
 */
template <class C, SleepSiteConfig cfg = SleepSiteConfig{}, class OnClockFault = SleepClockPanic<Ch32vx03Platform<>>>
struct Ch32vx03SleepSite {
    static_assert(sleep_site_config_valid(cfg),
                  "brio Ch32vx03SleepSite: RAMLV is valid only with the low-power regulator "
                  "(RM 2.4.1's own note on the bit), so a Stop configuration that asks for "
                  "the RAM's low-voltage mode on the main regulator is not a mode this "
                  "silicon has");

    Ch32vx03SleepSite() = delete;

    /// The two Stop flavours, for a caller that wants to print them.
    static constexpr SleepSiteConfig config = cfg;

    /**
     * Re-establish the clock the task promised, if a Stop took it away.
     *
     * The test is the silicon's own: RCC_CFGR0.SWS says what SYSCLK is
     * now, and a Stop leaves it on the HSI. For a PLL-based clock that
     * is a mismatch and the task is re-run - which parks on the HSI,
     * restarts the HSE where the rate needs it, reconfigures and starts
     * the PLL, and switches. Under a DynamicClock the same test and the
     * same re-run are the clock's own restore(), for the rate in force
     * and never the boot one.
     *
     * The re-run spins, bounded, in the clock task's own waits (about
     * 2 ms on the CH32V203C8T6 and 1344 to 1389 us on the CH32V303VCT6
     * on the board's crystal, docs/ch32vx03/sleep.md). Answers what the
     * task answered: false means the tree is not at the task's rate,
     * which disarm() and isr() hand to OnClockFault.
     */
    static bool resume_clock() {
        if constexpr (C::is_static) {
            if (Rcc::sysclk_status() == C::sysclk_source) {
                return true;
            }
            return C::init();
        } else {
            return C::restore();
        }
    }

    /**
     * Arm a rung. False while any bus master but the core is working
     * (fact 1) - which is a refusal of the silicon's and not of the
     * model's, and the one thing this site says no to. `none` always
     * takes: disarming must never be refused, because the manager
     * disarms on the first event after a wake and a transfer started
     * meanwhile must not leave a deep mode standing.
     *
     * The manager's, from its handler: a few register stores, no wait
     * for a real rung, and `none` is disarm() with its clock restore.
     */
    static bool arm(SleepDepth d) {
        if (d == SleepDepth::none) {
            disarm();
            return true;
        }
        if (BusActivity::active() != 0u) {
            return false;
        }
        switch (d) {
            case SleepDepth::light:
                armed_ = SleepDepth::none;
                return Pwr::arm(PwrMode::sleep);
            case SleepDepth::standby:
            case SleepDepth::deep: {
                const StopConfig& sc = d == SleepDepth::deep ? cfg.deep : cfg.standby;
                if (!Pwr::arm(PwrMode::stop, sc)) {
                    return false;
                }
                armed_ = d;
                if constexpr (!C::is_static) {
                    // Every wake under this arm leaves SYSCLK on the HSI
                    // with the clock's record unchanged, and handlers run
                    // before disarm() puts the rate back: the clock's
                    // record reads unsettled there and a delay_us() asked
                    // meanwhile is refused (ch32vx03/clock.hpp,
                    // rate_settled()).
                    C::stop_armed();
                }
                return true;
            }
            default:
                return false;
        }
    }

    /// Back to the kernel's own idle behaviour: the shallow mode armed
    /// and the clock the program was promised - because the first thing
    /// that reaches the manager after a Stop is the first thing that can
    /// put either back. The manager's, from its handler, and the timed
    /// site's isr()'s, from the RTC alarm's interrupt; it waits in
    /// resume_clock() when a Stop left the HSI running, and hands a tree
    /// that did not come back to OnClockFault (the default panics).
    static void disarm() {
        (void)Pwr::arm(PwrMode::sleep);
        armed_ = SleepDepth::none;
        if (!resume_clock()) {
            OnClockFault::fault();   // the clock did not come back (util/power.hpp, SleepClockPanic)
        }
    }

    /**
     * What a following idle path would take. SLEEPDEEP and PDDS are read
     * from the silicon; which of the two deep rungs a Stop is cannot be
     * (fact 3), so the mirror this site wrote at arm() answers that half
     * - and a Stop this site did not arm reports `deep`, the rung that
     * promises least.
     */
    static SleepDepth armed() {
        switch (Pwr::mode()) {
            case PwrMode::sleep:
                return SleepDepth::none;
            case PwrMode::stop:
                return is_deep_mode(armed_) ? armed_ : SleepDepth::deep;
            case PwrMode::standby:
                // Not this site's doing - somebody armed one by hand
                // through Pwr, and the next arm() will take PDDS down.
                return SleepDepth::deep;
        }
        return SleepDepth::none;
    }

    /**
     * The door the ladder has not (fact 4): Standby, entered here and
     * now. The documented exits - the WKUP pad's rising edge, the RTC
     * alarm, the NRST pad, an IWDG reset - all come back through a power
     * reset, so what follows this call is the program's boot path
     * reading `Pwr::standby_flag()`; but table 2-1's own note says an
     * EXTI event exits without the reset, so this is not [[noreturn]]
     * and a caller that means to end here spins after it.
     *
     * The caller arms its own wake first (the pad through
     * `Pwr::wakeup_pin(true)`, the alarm through ch32vx03/rtc.hpp) and
     * leaves whatever it wants to survive in the backup registers: SRAM
     * is kept only as far as the retention bits say (`Pwr::retain_ram`).
     *
     * The program's own verb, from main() or a handler; it does not ask
     * the bus-master count (fact 1's refusal is arm()'s, and Pwr::enter()
     * has none), so a DMA channel or a USB controller still working is
     * the caller's to stop first.
     */
    static void enter_standby() {
        armed_ = SleepDepth::none;
        Pwr::enter(PwrMode::standby);
    }

private:
    static inline volatile SleepDepth armed_ = SleepDepth::none;   // the vector disarms, the program reads it back
};

static_assert(SleepSite<Ch32vx03SleepSite<Clock<ClockSource::internal, 8'000'000>>>);

// ---- the timed site ---------------------------------------------------------

/**
 * Ch32vx03TimedSleepSite's knobs.
 *
 * `rtcclk_hz` is the rate of the clock the RTC counts AND THE RULE IS
 * DIRECTIONAL: give a value NOT BELOW the true rate (the file header).
 * `tick_hz` is the TR_CLK wanted out of it - the ruler the alarm and the
 * witness both speak, and the one the prescaler is computed for.
 * `source` is what RTCSEL is asked for; `wipe_domain` says whether
 * init() may reset the backup domain to get there - which it must on a
 * board whose domain came up on a different source, RTCSEL being
 * one-way, AND WHICH COSTS THE BACKUP REGISTERS.
 */
struct TimedSleepConfig {
    uint32_t rtcclk_hz = 32'768;
    uint32_t tick_hz = 1024;
    RtcClockSource source = RtcClockSource::lse;
    bool wipe_domain = false;
};

/// The prescaler divider a config asks for: floor, so that the tick it
/// makes is never SLOWER than the one asked for.
constexpr uint32_t timed_sleep_divider(const TimedSleepConfig& c) {
    return (c.rtcclk_hz == 0u || c.tick_hz == 0u || c.rtcclk_hz < c.tick_hz)
               ? 0u
               : c.rtcclk_hz / c.tick_hz;
}

/// The TR_CLK that divider makes, ROUNDED UP - an upper bound on the
/// true rate, which is the direction both halves of the site want.
constexpr uint32_t timed_sleep_tr_hz(const TimedSleepConfig& c) {
    const uint32_t div = timed_sleep_divider(c);
    return div == 0u ? 0u : (c.rtcclk_hz + div - 1u) / div;
}

constexpr bool timed_sleep_config_valid(const TimedSleepConfig& c) {
    const uint32_t div = timed_sleep_divider(c);
    return div != 0u && c.source != RtcClockSource::none && rtc_prescaler_valid(div - 1u);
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
template <Platform P, class C, TimedSleepConfig cfg = TimedSleepConfig{},
          SleepSiteConfig site_cfg = SleepSiteConfig{}, class OnClockFault = SleepClockPanic<P>>
struct Ch32vx03TimedSleepSite {
    static_assert(timed_sleep_config_valid(cfg),
                  "brio Ch32vx03TimedSleepSite: the RTC's prescaler is twenty bits and its "
                  "source must be named (RM 6.3.4, 3.4.9) - rtcclk_hz / tick_hz must be a "
                  "divider this block can hold, and RtcClockSource::none is not a clock");

    static_assert(timed_sleep_tr_hz(cfg) >= P::ticks_per_second,
                  "brio Ch32vx03TimedSleepSite: the RTC tick is the ruler this site places "
                  "deadlines on and measures spans with, and a ruler coarser than the "
                  "kernel's own tick cannot do either - ask for a tick_hz at least the "
                  "platform's ticks_per_second (1024 Hz out of the crystal is the default)");

    static_assert(requires {
                      P::Timebase::advance(0u);
                  },
                  "brio Ch32vx03TimedSleepSite: a timed site repairs a timebase that STOPS "
                  "in a Stop (the STK ticker, resynchronized through advance()); this "
                  "platform's timebase has no such verb");

    Ch32vx03TimedSleepSite() = delete;

    using Plain = Ch32vx03SleepSite<C, site_cfg, OnClockFault>;

    /// The prescaler reload this config asks for, and the TR_CLK it
    /// makes - an upper bound on the true rate (the file header).
    static constexpr uint32_t prescaler = timed_sleep_divider(cfg) - 1u;
    static constexpr uint32_t tr_hz = timed_sleep_tr_hz(cfg);

    /**
     * THE FLOOR ON A PLACED ALARM, in counts. The alarm register is
     * written through the chapter's configuration window, which crosses
     * into RTCCLK and takes a few of ITS cycles to land; an alarm placed
     * one count ahead could be passed by the counter while the write is
     * still in flight, and an alarm equal to a count that has gone by
     * never fires at all. Four counts of RTCCLK's own division is a
     * margin of an order of magnitude over the window's cost, and
     * anything nearer than that is a deadline the manager's guard should
     * have refused.
     */
    static constexpr uint32_t alarm_floor_counts = 4;

    /**
     * Route the RTC, start its oscillator, set the prescaler, point EXTI
     * line 17 at the alarm with the line closed (the file header, "The
     * alarm's line") and enable the vector's line at the PFIC. Call once,
     * after the clock init, before the manager's first round.
     *
     * False = the domain or the RTC refused: a clock select already
     * taken by something else with `wipe_domain` not given, an
     * oscillator that never reported ready, a synchronization that never
     * settled. The site still works as a plain Ch32vx03SleepSite in that
     * case, minus every timed property - which is why the caller must
     * look at the answer.
     */
    static bool init() {
        Pwr::bus_clock(true);
        if (!RtcDomain::open(cfg.source, cfg.wipe_domain)) {
            return false;
        }
        // open() routes the clock and does not START it: which
        // oscillator runs is the application's, and here the config says
        // which. The HSE is the clock task's and is already running if
        // the program is on it.
        if (cfg.source == RtcClockSource::lse) {
            RtcDomain::lse_enable(true);
            if (!RtcDomain::lse_wait_ready()) {
                return false;
            }
        } else if (cfg.source == RtcClockSource::lsi) {
            if (!Rcc::lsi_start()) {
                return false;
            }
        }
        if (!Rtc::synchronize()) {
            return false;
        }
        if (!Rtc::configure(RtcConfig{.prescaler = prescaler})) {
            return false;
        }
        // The RTC's own vector carries the second and the overflow as
        // well as the alarm, and this site wants none of them: the wake
        // is the alarm ALONE, on the line that survives a Stop - and that
        // line pointed at it here and left CLOSED, because whatever the
        // alarm register holds from before this boot is no alarm of this
        // site's (the file header, "The alarm's line").
        (void)Rtc::interrupts(0);
        if (!Exti::sense(Rtc::wake_line, ExtiSense::rising)) {
            return false;
        }
        close_line();
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(Irq::rtc_alarm)>
            vector_need{};   // util/vector_need.hpp
        Pfic::enable(Irq::rtc_alarm);
        ready_ = true;
        return true;
    }

    static bool ready() { return ready_; }
    static bool alarm_armed() { return alarm_armed_; }
    /// Ticks the last resync handed to Timebase::advance() (0 when the
    /// round never slept, or slept less than it stayed awake).
    static uint32_t last_advance() { return last_advance_; }
    /// The counts the last placed alarm was given - diagnostics, and
    /// what a suite checks the arithmetic against.
    static uint32_t last_counts() { return last_counts_; }

    /// Counts for a deadline `ticks` kernel ticks away, rounded UP and
    /// floored: the conversion, public because it is worth being able to
    /// check without arming a sleep.
    static constexpr uint32_t counts_for(uint32_t ticks) {
        const uint32_t n = static_cast<uint32_t>(
            (static_cast<uint64_t>(ticks) * tr_hz + P::ticks_per_second - 1u) /
            P::ticks_per_second);
        return n < alarm_floor_counts ? alarm_floor_counts : n;
    }

    /// The kernel ticks a span of `counts` is worth, rounded DOWN: the
    /// witness's half, and the direction that never advances too far.
    static constexpr uint32_t ticks_for(uint32_t counts) {
        return static_cast<uint32_t>((static_cast<uint64_t>(counts) * P::ticks_per_second) /
                                     tr_hz);
    }

    /**
     * Place the alarm for a deadline `ticks` kernel ticks away and open
     * its line (the file header, "The alarm's line"): an alarm of the
     * site's still standing taken down first, `alarm_armed()` raised, the
     * write, then ALRF, the line's flag and the PFIC's pending bit cleared
     * - whatever an earlier value matched while the line was closed - and
     * the line's interrupt and event enabled. False = the RTC refused the
     * write (the line closed, `alarm_armed()` lowered), or the counter had
     * already passed the value by the time the line opened - which is
     * checked, because an alarm in the past is a wake that never comes -
     * and then the line is closed again and `alarm_armed()` lowered. The
     * program's verb, as arm() is; it spins in the write window
     * (`Rtc::alarm()`).
     */
    static bool place_alarm(uint32_t ticks) {
        // An alarm of this site's still standing (a placement with no
        // disarm() since) comes down first: with its line closed no vector
        // runs until open_line() below, so none can lower the mirror over
        // the new alarm.
        if (alarm_armed_) {
            take_down();
        }
        const uint32_t counts = counts_for(ticks);
        const uint32_t at = Rtc::count() + counts;
        // Raised before the write and lowered again on a refusal: the line
        // is closed until open_line(), and it is the vector that lowers it.
        alarm_armed_ = true;
        if (!Rtc::alarm(at)) {
            alarm_armed_ = false;
            return false;
        }
        last_counts_ = counts;
        open_line();
        // Wrap-safe: the difference is what matters, not the order. Two
        // reads, either one at or past the value taking the alarm down: a
        // read of the counter now and then lags it by up to three counts
        // (ch32vx03/rtc.hpp), and the second read catches a lagging first
        // one - unless both lag, which this does not cover.
        if (static_cast<int32_t>(at - Rtc::count()) <= 0 || static_cast<int32_t>(at - Rtc::count()) <= 0) {
            take_down();
            return false;
        }
        return true;
    }

    /**
     * Arm a rung, and with it the alarm and the witness. A deep rung
     * with a deadline whose alarm could not be placed is DOWNGRADED to
     * the plain Sleep rather than taken blind: kernel time keeps running
     * there, so a missed alarm costs current and never a deadline.
     *
     * The manager's, from its handler. False only where the plain site
     * refuses (a bus master working); the alarm's write spins, bounded,
     * in `Rtc::alarm()` for the configuration window (36 to 56 us
     * measured, docs/ch32vx03/sleep.md), and a write that fails or
     * lands too late is the downgrade above, answered true.
     */
    static bool arm(SleepDepth d) {
        if (!Plain::arm(d)) {
            return false;
        }
        if (!ready_ || !is_deep_mode(Plain::armed())) {
            return true;   // Sleep keeps the STK: nothing to compensate
        }
        count_at_arm_ = Rtc::count();
        tick_at_arm_ = P::Timebase::ticks();
        resync_armed_ = true;
        const std::optional<uint32_t> next = TimeEvents<P>::ticks_to_next();
        if (!next.has_value()) {
            // Nothing waiting: the sleep may last, and no alarm of an
            // earlier round may end it (the file header, "The alarm's
            // line").
            take_down();
            return true;
        }
        if (!place_alarm(*next)) {
            // Shallower rather than blind, and through disarm() rather
            // than through arm(light): the plain site's arm() may refuse
            // (a master that started meanwhile), and a refusal here
            // would leave SLEEPDEEP standing over a deadline with no
            // alarm behind it. disarm() cannot refuse.
            resync_armed_ = false;
            Plain::disarm();
            return true;
        }
        return true;
    }

    /// The manager's, from its handler, on its first event after a wake:
    /// the plain site's disarm() (the clock put back, its answer
    /// discarded), the alarm taken down - its line closed and its flags
    /// cleared, whether it still stood (a foreign wake) or was spent (the
    /// file header, "The alarm's line") - and the resync, which waits up
    /// to one RTCCLK period.
    static void disarm() {
        Plain::disarm();
        if (ready_) {
            take_down();
        }
        resync();
    }

    static SleepDepth armed() { return Plain::armed(); }

    /**
     * Catch kernel time up by the FROZEN span: the RTC's own elapsed
     * counts minus what the STK itself counted since arm(). The
     * subtraction is what makes several naps inside one armed round, and
     * rounds that never slept at all, come out right with no special
     * case. The baseline is consumed EXACTLY ONCE, under the platform's
     * critical section, whichever of isr() and disarm() gets there
     * first.
     */
    static void resync() {
        {
            // The BASELINE is what the two paths race for, and it is
            // consumed here and nowhere else. Only this short decision
            // is guarded: the synchronization that follows costs up to
            // an RTCCLK period, which is not a critical section anyone
            // should pay for.
            typename P::CriticalSection cs;
            if (!resync_armed_) {
                return;
            }
            resync_armed_ = false;
        }
        if (!Rtc::synchronize()) {
            last_advance_ = 0;
            return;   // an unknown span is not a span to guess at
        }
        // The count can step back by up to three ticks (rtc.hpp, a read
        // crossing out of the RTC's clock domain), so a sleep shorter
        // than that can read below the arm-time count: a difference
        // past half the counter's range is such a step back, and is no
        // span at all rather than four billion counts; a real sleep
        // would have to last half the counter's wrap, 24 days at the
        // default 1024 Hz (the file header), to be mistaken for one.
        const uint32_t raw = Rtc::count() - count_at_arm_;             // wrap-safe
        const uint32_t counts = raw >= 0x8000'0000UL ? 0u : raw;
        const uint32_t span = ticks_for(counts);
        const uint32_t awake = P::Timebase::ticks() - tick_at_arm_;    // wrap-safe
        last_advance_ = span > awake ? span - awake : 0u;
        if (last_advance_ != 0u) {
            P::Timebase::advance(last_advance_);
        }
    }

    /// The four-act ISR body an app's RTC alarm handler binds. See the
    /// file header for why each act is there. Called from the bound
    /// vector and nowhere else; with a PLL clock act 0 spends the
    /// clock task's start-up inside the handler; a clock that does not
    /// come back is OnClockFault's (the default panics), and act 1's
    /// answer is discarded. Act 1 also closes the alarm's line, the alarm
    /// it served being spent (the file header, "The alarm's line").
    [[gnu::always_inline]] static void isr() {
        if (!Plain::resume_clock()) {   // act 0
            OnClockFault::fault();   // the clock did not come back (util/power.hpp, SleepClockPanic)
        }
        (void)Rtc::alarm_isr();        // act 1: the EXTI line's flag and ALRF
        take_down();                   // ... and the line closed
        resync();                      // act 2
        Plain::disarm();               // act 3: SLEEPDEEP down again
    }

private:
    /// The alarm's line opened (the file header, "The alarm's line"):
    /// what a match raised while it was closed - ALRF, the line's flag,
    /// the PFIC's pending bit - cleared first, then its interrupt and its
    /// event enabled: three stores and two masked read-modify-writes.
    static void open_line() {
        Rtc::clear(rtc_alrf);
        (void)Exti::clear(Rtc::wake_line);
        Pfic::clear_pending(Irq::rtc_alarm);
        (void)Exti::interrupt(Rtc::wake_line, true);
        (void)Exti::event(Rtc::wake_line, true);
    }

    /// The line closed - its interrupt and its event disabled first, so
    /// nothing raises a flag after the clears - and what stood cleared.
    static void close_line() {
        (void)Exti::interrupt(Rtc::wake_line, false);
        (void)Exti::event(Rtc::wake_line, false);
        Rtc::clear(rtc_alrf);
        (void)Exti::clear(Rtc::wake_line);
        Pfic::clear_pending(Irq::rtc_alarm);
    }

    /// No alarm of this site's stands any more: the line closed, then the
    /// mirror lowered.
    static void take_down() {
        close_line();
        alarm_armed_ = false;
    }

    static inline bool ready_ = false;
    static inline volatile bool alarm_armed_ = false;   // the alarm's vector clears it, the program tests it
    static inline bool resync_armed_ = false;
    static inline uint32_t count_at_arm_ = 0;
    static inline uint32_t tick_at_arm_ = 0;
    static inline volatile uint32_t last_advance_ = 0;   // written by resync() in the vector, read back
    static inline uint32_t last_counts_ = 0;
};

} // namespace brio
