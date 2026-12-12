/*
 * sleep.hpp
 *
 * How deep a brio program on the SAM C21 sleeps: PM, the Power Manager
 * (DS60001479M ch. 19) - the whole of it, which is two registers - plus
 * `SamSleepSite`, the adapter that puts `util/power.hpp`'s depth ladder
 * on this silicon, and `SamTimedSleepSite`, the site that keeps kernel
 * time across a standby. A program that never sleeps deeper than the
 * default needs none of it: the kernel's idle WFI takes IDLE0, the
 * reset mode. A program that wants standby lists util/power.hpp's
 * manager over a site in its Tenuto (docs/samc21/platform.md, "How to
 * use it"):
 *
 *     using Pm = brio::PowerManager<P, brio::SamSleepSite, brio::PowerConfig{},
 *                                   Voters...>;
 *     using K = brio::Tenuto<P, AOs..., Pm>;
 *
 * (Voters... and AOs... standing for the program's own lists) and asks the manager for a depth with a SleepRequested event; the
 * manager arms the site, and the kernel loop's next idle() is the sleep.
 *
 * Who calls what. A site's arm(), disarm() and armed() are the
 * manager's, called from its handler; arm() spins on the SLEEPCFG
 * readback, bounded (0xFFFF reads), and answers false when the mode did
 * not land. Pm::sleep() and Pm::enter() are for a caller that sleeps
 * outside the kernel loop, in main context. SamTimedSleepSite::init() is
 * a setup call in main(), after the clock task's init() and before the
 * manager's first round; its isr() is the body the program's RTC_Handler
 * calls and nothing else does; its resync() takes the platform's
 * critical section (interrupts masked) for the few instructions that
 * consume the baseline, and nothing else here masks. The rule the plain
 * site leaves to the caller: kernel time stops in standby, so a program
 * on SamSleepSite asks for standby only when no time event is armed
 * (below).
 *
 * The mechanism only: which sleep mode the next WFI will take, what the
 * regulator and the RAM do while the CPU is stopped, and the one
 * erratum that makes standby entry a hazard. The policy - when a program
 * may stop its clocks - is util/power.hpp's, and the design note at the
 * end of this comment says why the two are separate files.
 *
 * ## Three modes, and one of them is not a rung
 *
 * SLEEPCFG.SLEEPMODE has three implemented codes (19.8.1); 0x1, 0x3 and
 * 0x5..0x7 are Reserved and `sleep_mode_valid()` refuses them.
 *
 * IDLE0 (0x0) - the reset value, so it is also what a machine that has
 * never touched this register takes on a bare WFI. The CPU stops; MCLK,
 * GCLK generator 0 and the clock source feeding it stay alive; every
 * AHB/APB clock a peripheral asks for keeps running; the CAN is clocked
 * and can wake the system. The regulator and the RAM stay in normal
 * mode. Waking costs a handful of cycles.
 *
 * IDLE2 (0x2) - IDLE0 except that the CAN is not clocked and therefore
 * cannot wake the system (19.6.3.3.1). That single difference is the
 * whole of it: there is no IDLE1 on this family.
 *
 * STANDBY (0x4) - the CPU and the peripherals stop. What survives is
 * exactly what asks to: a peripheral with RUNSTDBY set requests its
 * clock, that request wakes the GCLK generator behind it, and the
 * generator's request wakes the clock source (the chapter calls the
 * whole arrangement SleepWalking, table 19-2). Nothing else runs. The
 * RAM is back-biased and the low-power regulator supplies VDDCORE
 * unless something below says otherwise. Wake-up sources are the
 * asynchronous interrupts - anything raised on a generic clock, an
 * external clock or an external event - plus the synchronous interrupts
 * of the peripherals configured to run in standby (table 19-1).
 *
 * ## The tick stands still in standby
 *
 * This is the fact that shapes how a brio program on this target may
 * sleep. The timebase is SysTick, SysTick is clocked from the CPU clock
 * (samc21/ticker.hpp), and in standby the CPU clock stops. So:
 *
 *   kernel time stops for exactly as long as the standby lasts, and
 *   every armed time event matures late by that amount.
 *
 * Two sites answer it, and the choice is the application's:
 *
 *  - `SamSleepSite` keeps the honest restriction: standby is
 *    legitimate when the kernel has no armed time event
 *    (`TimeEvents<P>::ticks_to_next()` empty - nothing waiting,
 *    nothing late), and a deadline-less standby still under-reports
 *    millis() by the slept span.
 *  - `SamTimedSleepSite` (end of this file) lifts it: the RTC on an
 *    always-on 32 kHz clock is the alarm and the witness - a COMP0
 *    wake placed on the next deadline, and the frozen span handed to
 *    `Ticker::advance()` at the first event after the wake - so a
 *    program with armed periodics sleeps deep and still meets them,
 *    and millis() stays honest whether or not anything was due. It
 *    asks nothing of the power model beyond arm()/disarm().
 *
 * IDLE is not affected: MCLK and GCLK0 keep running, so SysTick keeps
 * counting and time events mature on time.
 *
 * ## The erratum that makes standby entry a hazard: 1.8.13
 *
 * "When the systick interrupt is enabled and the standby back-bias
 * option is set (STDBYCFG.BBIAS = 1), a hard fault can occur upon
 * standby entry in the rare occasion when the systick interrupt
 * coincides exactly with the standby entry." Live on every silicon
 * revision of the E/G/J family, this one included, and its two
 * preconditions are the default state of a brio program: BBIASHS reads
 * 1 out of reset (19.8.2, reset value 0x0400) and the SysTick interrupt
 * is the kernel tick.
 *
 * The workaround the errata gives is "disable the systick interrupt
 * before entering standby and re-enable it after", and it costs
 * nothing here because of the paragraph above: kernel time stands still
 * across a standby, and the guard is what holds it there whatever the
 * SysTick counter does (measured running through a standby with the
 * debug probe attached: samc21/ticker.hpp). So the discipline is
 * applied at the WFI, in two places and nowhere else:
 *
 *   - `SamPlatform::idle()` (samc21/platform.hpp), which is where the
 *     kernel loop sleeps - it reads SLEEPCFG and holds a
 *     `SysTickInterruptGuard` when the armed mode is STANDBY;
 *   - `Pm::sleep()` / `Pm::enter()` below, for a caller that sleeps
 *     outside the kernel loop.
 *
 * A caller that writes its own WFI owes itself the same guard, and
 * `SysTickInterruptGuard` (samc21/ticker.hpp - the file that owns the
 * register) is it.
 *
 * ## The regulator and the RAM
 *
 * STDBYCFG carries the only two knobs standby has.
 *
 * VREGSMOD (19.6.4.2, table 19-4) picks which regulator supplies
 * VDDCORE while the device is in standby: AUTO leaves it to the
 * hardware (low-power when nothing sleepwalks, main when something
 * does), PERFORMANCE asks for the main regulator always, LP asks for
 * the low-power one always and 19-4's note limits it to a sleepwalking
 * task on a 32 kHz GCLK. 0x3 is Reserved.
 *
 * Erratum 1.8.14, live on this silicon: entering standby with
 * VREGSMOD = PERFORMANCE wrongly switches to the low-power regulator
 * and keeps requesting GCLK0 - i.e. the setting achieves the opposite
 * of its name and costs the main clock's current on top. The workaround
 * is SUPC.VREG.RUNSTDBY = 1 (`Vreg::run_standby(true)`, samc21/supc.hpp),
 * which forces the main regulator from the other end. This header does
 * not set that bit for the caller: it belongs to the supply controller,
 * an application may want it with VREGSMOD = AUTO as well, and a driver
 * that silently wrote another driver's register would be the kind of
 * hidden coupling this codebase refuses. `standby_config_valid()`
 * therefore accepts performance mode and the comment on the enumerator
 * carries the obligation.
 *
 * BBIASHS (19.6.4.1, table 19-3) back-biases the RAM in standby, which
 * is the low-power state and the reset default. Two consequences worth
 * knowing before clearing or keeping it: with the RAM back-biased the
 * DMAC cannot access it (19.6.4.1's own note - a sleepwalking DMA
 * transfer into SRAM needs BBIASHS = 0), and with it set erratum 1.8.13
 * above applies.
 *
 * ## The readback rule
 *
 * 19.6.3.3: "A small latency happens between the store instruction and
 * actual writing of the SLEEPCFG register due to bridges. Software must
 * ensure that the SLEEPCFG register reads the desired value before
 * issuing a WFI instruction." That is not a SYNCBUSY flag and not a
 * synchronized register in the usual sense - it is a plain write posted
 * across a bridge - so `set_sleep_mode()` reads the register back until
 * it agrees, and returns false if it never does. Every verb here that
 * can sleep goes through it.
 *
 * ## The rest of the chapter's own answers
 *
 * The PM has no interrupt, no event, no DMA connection and no software
 * reset (19.5.4 is about the interrupt controller, 19.6.6 and 19.6.7 say
 * "Not applicable", 19.6.3.2 says "always enabled and can not be reset").
 * Its registers are optionally PAC write-protected (19.5.7);
 * samc21/pac.hpp exists (mechanism only) and nothing here writes it - the
 * protection is left as reset leaves it, off.
 *
 * Its bus clock is one-way. 19.5.2: "If this clock is disabled, it can
 * only be re-enabled by a system reset." `bus_clock(false)` is
 * therefore a verb that leaves the device unable to sleep until the
 * next reset; it is exposed, with this sentence, rather than hidden.
 *
 * Debug changes what standby is. 19.5.6: with the CPU halted in debug
 * mode the PM keeps operating, and a standby requested while a debugger
 * is attached does not turn the power domains off. A sleep measured with
 * a debugger attached is not the sleep the silicon does on its own, and
 * bin/brio clears DHCSR.C_DEBUGEN at the end of every flash for
 * this reason among others.
 *
 * ## Errata that touch this chapter, at silicon revision F
 *
 * Live: 1.8.13 (above, coded), 1.8.14 (above, the obligation stated),
 * 1.8.7 (a DMA write performed while sleepwalking may not land on some
 * peripheral registers - RTC.COUNT, TC/TCC control and count registers,
 * ADC/SDADC SWTRIG - with "use Idle instead of Standby" as the only
 * workaround; unreachable in this stratum, whose one DMA channel writes
 * a SERCOM's DATA and is never configured to run in standby,
 * samc21/dmac.hpp), 1.8.5 (increased power consumption in standby, no
 * workaround - a number, not a behaviour).
 *
 * Not this silicon (revision B only - the read-the-row trap the whole
 * samc21 stratum has been bitten by): 1.8.1 (Idle does not stop the
 * AHB/APB clocks while the FDPLL runs as a GCLK source), 1.8.11
 * (VREGSMOD has no effect at all), 1.8.6 (the SysTick calibration
 * value, which the ticker never reads anyway).
 *
 * ## Design position
 *
 * The kernel sleeps by itself on a bare WFI, and with SLEEPCFG at its
 * reset value that is IDLE0 - the mode whose wake-up list is complete,
 * so "no events queued" is the whole of what the idle hook must know.
 * Standby gates clock domains and shortens that list, so entering it is
 * a decision about the whole application: which peripherals must
 * survive, which oscillator must stay up for them, what is allowed to
 * wake the program, and - here - whether anything is waiting on a
 * timebase that will stop. That decision belongs to a power-manager
 * active object (util/power.hpp); this header is the mechanism it is
 * built on. `SamSleepSite` at the end is the two-way adapter between
 * them, and it maps the ladder onto SLEEPMODE and nothing more.
 */

#pragma once

#include <stdint.h>

#include "sam.h"

#include "samc21/clock.hpp"
#include "samc21/osc32kctrl.hpp"
#include "samc21/rtc.hpp"
#include "samc21/ticker.hpp"
#include "kernel/time_event.hpp"
#include "util/power.hpp"

namespace brio {

/// SLEEPCFG.SLEEPMODE (19.8.1). The values ARE the register codes.
/// IDLE0 is the reset value, so it is also "no mode armed".
enum class SleepMode : uint8_t {
    idle0 = PM_SLEEPCFG_SLEEPMODE_IDLE0_Val,
    idle2 = PM_SLEEPCFG_SLEEPMODE_IDLE2_Val,
    standby = PM_SLEEPCFG_SLEEPMODE_STANDBY_Val,
};

/// The three implemented codes; 0x1, 0x3 and 0x5..0x7 are Reserved.
constexpr bool sleep_mode_valid(SleepMode m) {
    return m == SleepMode::idle0 || m == SleepMode::idle2 || m == SleepMode::standby;
}

/// STDBYCFG.VREGSMOD (19.8.2, table 19-4): which regulator supplies
/// VDDCORE in standby.
enum class VregStandbyMode : uint8_t {
    /// Hardware decides: the low-power regulator when nothing
    /// sleepwalks, the main one when something does.
    automatic = PM_STDBYCFG_VREGSMOD_AUTO_Val,

    /// Ask for the main regulator always. ERRATUM 1.8.14, LIVE ON THIS
    /// SILICON: on its own this does the opposite - the system switches
    /// to the low-power regulator AND keeps requesting GCLK0. Set
    /// SUPC.VREG.RUNSTDBY (samc21/supc.hpp's `Vreg::run_standby(true)`)
    /// alongside it, or use `automatic`.
    performance = PM_STDBYCFG_VREGSMOD_PERFORMANCE_Val,

    /// Ask for the low-power regulator always. Table 19-4's note 2:
    /// "must only be used when SleepWalking is running on GCLK with
    /// 32 kHz source" - the low-power regulator cannot carry a faster
    /// one.
    low_power = PM_STDBYCFG_VREGSMOD_LP_Val,
};

/// STDBYCFG, the whole of the standby configuration.
struct StandbyConfig {
    VregStandbyMode regulator = VregStandbyMode::automatic;

    /// BBIASHS: back-bias the RAM in standby. TRUE IS THE RESET VALUE
    /// (19.8.2, reset 0x0400) and the low-power state, and it carries
    /// two consequences: the DMAC cannot access a back-biased RAM
    /// (19.6.4.1), and erratum 1.8.13 makes a SysTick interrupt
    /// coinciding with standby entry a potential hard fault (which is
    /// why every WFI in this stratum masks that interrupt first - see
    /// the file header).
    bool back_bias = true;
};

/// VREGSMOD 0x3 is Reserved; nothing else in this register can be wrong.
constexpr bool standby_config_valid(const StandbyConfig& c) {
    return c.regulator == VregStandbyMode::automatic ||
           c.regulator == VregStandbyMode::performance ||
           c.regulator == VregStandbyMode::low_power;
}

// =============================================================================
// The block
// =============================================================================

/**
 * The power manager: which mode the next WFI takes, and what standby
 * does to the regulator and the RAM.
 *
 * A monostate struct and not a template - there is one PM.
 */
struct Pm {
    Pm() = delete;

    static pm_registers_t& regs() { return *PM_REGS; }

    /// CLK_PM_APB. ON out of reset. **Turning it off is one-way**: 19.5.2
    /// says it "can only be re-enabled by a system reset", so a device
    /// whose PM bus clock is off cannot be told to sleep again until it
    /// reboots.
    static void bus_clock(bool on) { Mclk::apb_a(MCLK_APBAMASK_PM_Msk, on); }
    static bool bus_clock() {
        return (MCLK_REGS->MCLK_APBAMASK & MCLK_APBAMASK_PM_Msk) != 0u;
    }

    // ---- SLEEPCFG (19.8.1) ------------------------------------------------

    static uint8_t sleepcfg() { return regs().PM_SLEEPCFG; }

    /// What the next WFI would take. IDLE0 is the reset value, so this
    /// reads `idle0` on a machine that has never armed anything.
    static SleepMode sleep_mode() {
        return static_cast<SleepMode>(sleepcfg() & PM_SLEEPCFG_SLEEPMODE_Msk);
    }

    /**
     * Arm `m`, and do not return until the register says so.
     *
     * 19.6.3.3: the store crosses a bridge and lands late, and software
     * "must ensure that the SLEEPCFG register reads the desired value
     * before issuing a WFI instruction" - so this reads it back. False
     * for a Reserved code (nothing written) or for a readback that
     * never agreed within `spins`; a caller that sleeps on a false
     * return sleeps in a mode it did not choose.
     */
    static bool set_sleep_mode(SleepMode m, uint32_t spins = 0xFFFFu) {
        if (!sleep_mode_valid(m)) {
            return false;
        }
        const uint8_t want = static_cast<uint8_t>(m);
        regs().PM_SLEEPCFG = want;
        while (sleepcfg() != want && spins-- != 0u) {
        }
        return sleepcfg() == want;
    }

    /// The compile-time twin, so a Reserved SLEEPMODE code is a compile
    /// error rather than a false at run time.
    template <SleepMode m>
    static bool set_sleep_mode(uint32_t spins = 0xFFFFu) {
        static_assert(sleep_mode_valid(m),
                      "brio Pm: SLEEPCFG.SLEEPMODE has three implemented codes "
                      "(19.8.1) - IDLE0 0x0, IDLE2 0x2 and STANDBY 0x4; 0x1, 0x3 "
                      "and 0x5..0x7 are Reserved");
        return set_sleep_mode(m, spins);
    }

    // ---- STDBYCFG (19.8.2) ------------------------------------------------

    static uint16_t stdbycfg() { return regs().PM_STDBYCFG; }

    static VregStandbyMode regulator_mode() {
        return static_cast<VregStandbyMode>((stdbycfg() & PM_STDBYCFG_VREGSMOD_Msk) >>
                                            PM_STDBYCFG_VREGSMOD_Pos);
    }
    static bool back_bias() { return (stdbycfg() & PM_STDBYCFG_BBIASHS_Msk) != 0u; }

    static constexpr uint16_t word(const StandbyConfig& c) {
        return static_cast<uint16_t>(
            PM_STDBYCFG_VREGSMOD(static_cast<uint32_t>(c.regulator)) |
            (c.back_bias ? PM_STDBYCFG_BBIASHS_Msk : 0u));
    }

    /// One store; STDBYCFG has no synchronization of its own. False and
    /// nothing written for the Reserved VREGSMOD code.
    static bool configure_standby(const StandbyConfig& c) {
        if (!standby_config_valid(c)) {
            return false;
        }
        regs().PM_STDBYCFG = word(c);
        return true;
    }

    /// The compile-time twin, so a Reserved regulator code is a compile
    /// error rather than a false at run time.
    template <StandbyConfig cfg>
    static bool configure_standby() {
        static_assert(standby_config_valid(cfg),
                      "brio Pm: STDBYCFG.VREGSMOD 0x3 is Reserved (19.8.2); the "
                      "three modes are AUTO, PERFORMANCE and LP");
        return configure_standby(cfg);
    }

    // ---- the sleep itself -------------------------------------------------

    /**
     * WFI at whatever SLEEPCFG currently holds.
     *
     * The `SysTickInterruptGuard` is erratum 1.8.13's workaround and is
     * taken only when the armed mode is STANDBY - see the file header
     * for why it costs nothing (kernel time stands still across a
     * standby either way) and why it is at the WFI rather than at the
     * arming.
     *
     * Warning (19.6.3.3): the wake-up source must be configured,
     * enabled, and reachable in the armed mode before this runs.
     * Standby's wake-up list is short - the asynchronous interrupts,
     * plus the synchronous ones of peripherals with RUNSTDBY - and
     * arming a mode nothing on that list can leave is how a program
     * stops for good. This verb does not touch PRIMASK: on this core a
     * pending interrupt wakes WFI even while masked, so there is no
     * lost-wakeup window to close and no sei-then-sleep pairing to get
     * right.
     */
    [[gnu::always_inline]] static void sleep() {
        if (sleep_mode() == SleepMode::standby) {
            SysTickInterruptGuard guard;
            __DSB();
            __WFI();
        } else {
            __DSB();
            __WFI();
        }
    }

    /// Arm and sleep: the bounded verb, for a caller that has already
    /// established its wake condition. False - and no sleep - when the
    /// mode could not be armed (see set_sleep_mode()). The mode is left
    /// as it was armed; `set_sleep_mode(SleepMode::idle0)` puts the
    /// register back where reset left it.
    static bool enter(SleepMode m, uint32_t spins = 0xFFFFu) {
        if (!set_sleep_mode(m, spins)) {
            return false;
        }
        sleep();
        return true;
    }
};

// =============================================================================
// The SleepSite
// =============================================================================

/**
 * The SleepSite of this target: util/power.hpp's depth ladder expressed
 * in SLEEPCFG.SLEEPMODE.
 *
 *   none    -> IDLE0     the reset mode; the kernel's idle hook as ever
 *   light   -> IDLE2     the deepest IDLE this family has
 *   standby -> STANDBY
 *   deep    -> STANDBY   there is nothing deeper on this family
 *
 * Two things to read before using it.
 *
 * The never-deeper rule earns its keep here, because the ladder's rungs
 * do not match this family's modes one for one. Its deepest
 * stop is STANDBY, so `deep` maps to it and `armed()` reports
 * `standby` - what the target really took, which is what the manager
 * records. An application asking for `deep` gets the deepest stop this
 * silicon offers and never one that loses more than it agreed to lose.
 *
 * The register is the state, and that is why `light` is IDLE2 rather
 * than IDLE0. There is no SEN bit here: IDLE0 is both a sleep mode and
 * the reset value, so a site that armed `light` as IDLE0 could not tell
 * "armed at light" from "nothing armed" without a variable shadowing
 * the register. Mapping `light` to IDLE2 makes the three rungs three
 * distinct codes, keeps `armed()` a pure read of the silicon, and costs
 * exactly one thing: the CAN cannot wake the device from `light`
 * (19.6.3.3.1 - IDLE2's only difference from IDLE0). brio has no CAN
 * driver; an application that grows one and wants a CAN wake from a
 * light sleep should arm IDLE0 through `Pm::enter()` directly.
 *
 * It only arms. The WFI is still the kernel loop's: SamPlatform::idle()
 * takes whatever SLEEPCFG holds instead of imposing its own, which is
 * what makes a power manager possible with no new kernel hook. So
 * everything chapter 19 warns about still applies to the caller - above
 * all that the wake-up source must be reachable in the armed mode, and
 * (this target's own addition) that kernel time stops across a standby,
 * so no armed time event may be waiting on it. See the file header.
 */
struct SamSleepSite {
    SamSleepSite() = delete;

    static bool arm(SleepDepth d) {
        switch (d) {
        case SleepDepth::none:
            return Pm::set_sleep_mode(SleepMode::idle0);
        case SleepDepth::light:
            return Pm::set_sleep_mode(SleepMode::idle2);
        case SleepDepth::standby:
        case SleepDepth::deep:
            return Pm::set_sleep_mode(SleepMode::standby);
        }
        return false;
    }

    static void disarm() { (void)Pm::set_sleep_mode(SleepMode::idle0); }

    static SleepDepth armed() {
        switch (Pm::sleep_mode()) {
        case SleepMode::idle0:
            return SleepDepth::none;
        case SleepMode::idle2:
            return SleepDepth::light;
        case SleepMode::standby:
            return SleepDepth::standby;
        }
        return SleepDepth::none;
    }
};

static_assert(SleepSite<SamSleepSite>);

// ---- the timed site: standby without stopping the clock on the wall ---------

/**
 * SamTimedSleepSite's knobs.
 *
 * `rtc_hz` is the rate of the clock the RTC counts, AND THE RULE IS
 * DIRECTIONAL: give a value NOT BELOW the true rate. Both conversions
 * lean on it the same safe way - the alarm is placed by rounding UP
 * (waking a shade late is the contract's "at least"; waking early would
 * only burn a vote round) and the resync span is computed by rounding
 * DOWN against this rate, so an over-estimated rate UNDER-advances and
 * a time event can never mature early. The default is a deliberate
 * over-estimate of OSCULP32K, which this bench has measured between
 * 32907 and 33074 Hz depending on scale and trim; an application that
 * wants the slack back measures its own board (samc21/freqm.hpp is the
 * instrument) and states what it found.
 */
struct TimedSleepConfig {
    uint32_t rtc_hz = 33500;
    RtcClock clock = RtcClock::ulp_32k;
};

constexpr bool timed_sleep_config_valid(const TimedSleepConfig& c) {
    // Slower than 1 kHz makes the resync granularity coarser than the
    // kernel tick itself; the four 32 kHz-ish selects all pass.
    return c.rtc_hz >= 1024u;
}

/**
 * The sleep site that LIFTS the standby restriction: kernel time no
 * longer stands still on the wall across a standby, and a program with
 * ARMED TIME EVENTS may sleep deep and still meet them.
 *
 * THE DESIGN POSITION (docs/design/power.md): the power MODEL did not
 * change - no new concept member, no new manager hook. Everything the
 * lift needs fits inside the two verbs the SleepSite concept always
 * had, because the manager already does the right things at the right
 * moments: arm() is called exactly once per round, before the machine
 * stops, and disarm() is called on the FIRST EVENT AFTER THE WAKE -
 * which are precisely "set the alarm" and "catch the clock up".
 *
 *  - arm(deep): after handing the depth to SamSleepSite, records the
 *    RTC count and the tick count. If the kernel has an armed time
 *    event (TimeEvents<P>::ticks_to_next()), a COMP0 alarm is placed on
 *    the deadline - rounded UP in RTC counts - and its interrupt armed:
 *    the CPU wakes WHEN NEEDED, not every tick: a periodic tick left
 *    running through a standby would pay one wake per millisecond,
 *    where this pays one per
 *    deadline. No deadline, no alarm - the resync below still runs, so
 *    even a deadline-less standby keeps millis() honest.
 *  - disarm(): returns the alarm, then advances the ticker by the
 *    FROZEN span only: RTC-elapsed converted DOWN, minus what SysTick
 *    itself counted between arm and now (the CPU is awake before the
 *    WFI and after the wake, and that time was already ticked - handing
 *    it to advance() twice would mature events early). The subtraction
 *    is what makes multiple naps inside one armed round, and rounds
 *    that never slept at all, come out right with no special case.
 *
 * WHAT IT OWNS: the RTC, whole. Mode 0, COUNT32, prescaler off, on the
 * always-on clock the config names, COMP0 as the alarm. An application
 * using this site must not drive samc21/rtc.hpp elsewhere, and the app
 * binds the vector: `extern "C" void RTC_Handler() { Site::isr(); }`.
 *
 * HONESTY OF THE RESYNC, stated once: the wall error of a slept span is
 * bounded by the rate over-estimate (under-advance, so LATE maturation
 * - allowed) plus one RTC count of quantization per round. With the
 * default over-estimate that is about 1.5% of the slept time; a
 * measured rate takes it to the oscillator's own wander (100..300 ppm
 * between windows, this bench's number). The promise is the kernel's
 * own: AT LEAST, never early.
 */
template <Platform P, TimedSleepConfig cfg = TimedSleepConfig{}>
struct SamTimedSleepSite {
    static_assert(timed_sleep_config_valid(cfg),
                  "brio SamTimedSleepSite: the RTC rate must be at least 1024 Hz, "
                  "or the resync granularity is coarser than the kernel tick");

    SamTimedSleepSite() = delete;

    /**
     * Route the RTC's clock, reset and start the counter, enable the
     * NVIC line. Call once, after the clock init, before the manager's
     * first round. False = the RTC refused (a synchronization that never
     * settled); nothing is armed in that case and the site still works
     * as a plain SamSleepSite - minus every timed property, which is
     * why the caller must look at the answer.
     */
    static bool init() {
        (void)Rtc::enable(false);
        Osc32kctrl::rtc_clock(cfg.clock);
        if (!Rtc::init()) {
            return false;
        }
        const RtcConfig rc{.mode = RtcMode::count32,
                           .prescaler = RtcPrescaler::div1};
        if (!Rtc::configure(rc) || !Rtc::enable(true)) {
            return false;
        }
        Nvic::enable(Rtc::irq());
        ready_ = true;
        return true;
    }

    static bool arm(SleepDepth d) {
        if (!SamSleepSite::arm(d)) {
            return false;
        }
        if (!ready_ || !is_deep_mode(SamSleepSite::armed())) {
            return true;   // shallow modes tick on their own
        }
        rtc_at_arm_ = Rtc::count32();
        tick_at_arm_ = Ticker::ticks();
        resync_armed_ = true;
        const std::optional<uint32_t> next = TimeEvents<P>::ticks_to_next();
        if (next.has_value()) {
            // ticks -> RTC counts, rounded UP: a shade late is "at
            // least", a shade early is a wasted vote round.
            const uint64_t counts =
                (static_cast<uint64_t>(*next) * cfg.rtc_hz +
                 P::ticks_per_second - 1u) /
                P::ticks_per_second;
            Rtc::clear_flags(RtcFlag::compare0);
            if (Rtc::set_comp32(rtc_at_arm_ + static_cast<uint32_t>(counts))) {
                // The flag before the interrupt that clears it is enabled:
                // an alarm due at once runs isr() before the next store.
                alarm_armed_ = true;
                Rtc::arm(RtcFlag::compare0);
            }
        }
        return true;
    }

    static void disarm() {
        SamSleepSite::disarm();
        if (alarm_armed_) {
            Rtc::disarm(RtcFlag::compare0);
            Rtc::clear_flags(RtcFlag::compare0);
            alarm_armed_ = false;
        }
        resync();
    }

    static SleepDepth armed() { return SamSleepSite::armed(); }

    /// Catch kernel time up by the FROZEN span: RTC-elapsed converted
    /// DOWN, minus what SysTick itself counted since arm(). Consumes the
    /// baseline exactly once - isr() and disarm() both call it, and a
    /// round that never slept advances by zero because the two rulers
    /// agree. The critical section is what makes the once-ness true
    /// against an alarm landing inside a disarm().
    static void resync() {
        typename P::CriticalSection cs;
        if (!resync_armed_) {
            return;
        }
        resync_armed_ = false;
        const uint32_t counts = Rtc::count32() - rtc_at_arm_;   // wrap-safe
        const uint32_t span = static_cast<uint32_t>(
            static_cast<uint64_t>(counts) * P::ticks_per_second /
            cfg.rtc_hz);                                         // floor
        const uint32_t awake = Ticker::ticks() - tick_at_arm_;   // wrap-safe
        if (span > awake) {
            const uint32_t advance = span - awake;
            last_advance_ = advance;
            Ticker::advance(advance);
        } else {
            last_advance_ = 0;
        }
    }

    /**
     * The ISR body the app's RTC_Handler binds: acknowledge the alarm,
     * RESYNC, and HAND THE MACHINE BACK TO A TICKING SLEEP. All three
     * are load-bearing, and the third was learned at the bench: the
     * resync alone is NOT enough, because the never-early bias
     * GUARANTEES that kernel time is still short of the deadline at the
     * alarm (measured: one tick short, deterministically - advance 490
     * against a deadline 491 ticks out). An RTC compare posts nothing
     * to any queue, so with the standby still armed and the alarm now
     * spent the loop would re-enter a sleep nothing ends. Downgrading
     * SLEEPCFG to IDLE0 here is the escape: the residual ticks the bias
     * left mature on SysTick within milliseconds, at idle current, and
     * TimeEvents::process() posts the deadline on its own clock.
     *
     * A FOREIGN wake (an EIC edge, a watchdog warning - any interrupt
     * that posts to its own AO) does not run this body; its progress is
     * its own event, the resync happens at disarm() instead, and the
     * standby stays armed WITH the alarm still standing - a program
     * that ignores the convention below and idles again is still woken
     * by its deadline. The baseline is consumed ONCE, under the guard,
     * whichever side gets there first.
     *
     * AND THE MODEL'S CONVENTION BECOMES LOAD-BEARING with this site:
     * util/power.hpp's file header says a wake path with nothing to say
     * sends SleepRequested{none}. Where a periodic tick runs through the
     * sleep, ignoring that is benign - the tick keeps waking the machine.
     * Here a woken program that idles again WITHOUT speaking to the
     * manager re-enters the still-armed standby with no alarm behind it:
     * after any wake, request again or send none. The suites demonstrate
     * both.
     */
    [[gnu::always_inline]] static void isr() {
        (void)Rtc::isr();
        Rtc::disarm(RtcFlag::compare0);
        alarm_armed_ = false;
        resync();
        // The third act (see above): a spent alarm must not guard a
        // still-armed standby. Back to the sleep that ticks.
        SamSleepSite::disarm();
    }

    // ---- readbacks the suites and a status console want --------------------
    static bool ready() { return ready_; }
    static bool alarm_armed() { return alarm_armed_; }
    /// Ticks the last disarm() handed to Ticker::advance() (0 when the
    /// round never slept, or slept less than it stayed awake).
    static uint32_t last_advance() { return last_advance_; }

private:
    static inline bool ready_ = false;
    /// Cleared by isr() and read by the thread (disarm(), alarm_armed()):
    /// volatile. resync_armed_ and the two baselines are read under the
    /// critical section only, whose barrier reloads them.
    static inline volatile bool alarm_armed_ = false;
    static inline bool resync_armed_ = false;
    static inline uint32_t rtc_at_arm_ = 0;
    static inline uint32_t tick_at_arm_ = 0;
    /// Written by resync() - from isr() too - and read by last_advance()
    /// in the thread: volatile.
    static inline volatile uint32_t last_advance_ = 0;
};

} // namespace brio
