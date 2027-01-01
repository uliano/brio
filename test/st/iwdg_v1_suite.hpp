/*
 * iwdg_v1_suite.hpp
 *
 * The suite of ST's independent watchdog, versions 1, 2 and 3: one source
 * for every chip that carries one and for its model on a PC. Its verdicts
 * hold the driver (brio/st/iwdg_v1.hpp) and the peripheral against the
 * description of the version and the rules of the manual; no verdict
 * depends on the core that runs it. No wire is needed.
 *
 *     using Suite = brio::IwdgV1Suite<Desk>;
 *     extern "C" void IWDG_IRQHandler() { Suite::isr(); }     // version 3
 *     Desk::begin(...);
 *     Suite::letters();
 *     Suite::resume();                                        // a letter that a reset interrupted
 *     Desk::serve();
 *
 * TWO KINDS OF LETTER. Those of `z` never start the watchdog, for nothing
 * but a reset would stop it: the registers, the key, the refusals, what
 * configuring a stopped watchdog answers. The others are run by name, and
 * reset the board once or more; each goes on by itself after its resets
 * (test/st/reboot.hpp).
 *
 *   t   the time-out, as the reset leaves it and as the driver sets it
 *   f   force_reset(), of a stopped watchdog and of a running one
 *   w   the window: a refresh on either side of its edge (versions 2, 3)
 *   e   the early interrupt, polled and taken (version 3)
 *
 * TIME. The watchdog counts an oscillator of its own that no two chips have
 * at one rate, so the letters that time it weigh it first: their leg 0
 * starts the watchdog and touches nothing else, and the reset must come
 * 4096 steps of 4 periods later. That time gives the rate, which must lie
 * in the data sheet's range, and the later legs are judged in periods of it.
 * It needs the registers as a reset leaves them, so after letter c, which
 * writes them, such a letter skips: run it before c, or reset the board. The
 * reset a letter ends in leaves them fresh for the next.
 *
 * The DESK, beside what SuiteTools and Reboot ask:
 *
 *   Chip           the chip's table of the watchdog (IwdgV1Chip)
 *   lsi_low_hz, lsi_high_hz   the data sheet's range of the oscillator
 *   lsi_on()       version 3: the oscillator switched on, for the letter
 *                  that configures a stopped watchdog
 *   probe(fn)      runs `fn`, an access the manual forbids, made to see the
 *                  peripheral refuse it; a model drops the breach
 *   enable(line)   an interrupt line enabled in the interrupt controller
 *
 * and two a desk may add:
 *
 *   lsi_start_us   the longest the oscillator may take to start, 200 where the
 *                  desk is silent
 *   oscillator_on()   version 1: the oscillator started and ready for another
 *                  reason than the watchdog, on a chip where an update then
 *                  crosses on a stopped watchdog; letter c goes on with it
 */

#pragma once

#include <stdint.h>

#include "st/iwdg_v1.hpp"
#include "util/print.hpp"

#include "reboot.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class IwdgV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say, Tools::wait, Tools::pause, Tools::us;
    using Legs = Reboot<Desk>;

    using Chip = typename Desk::Chip;
    using Wdg = IwdgV1<Chip>;
    using Regs = typename Wdg::Regs;
    using Config = typename Wdg::Config;
    using Prescaler = typename Wdg::Prescaler;
    static constexpr bool window = Wdg::has_window;
    static constexpr bool early = Wdg::has_early_wakeup;

    /// The table's word that the watchdog's clock runs before the start, and
    /// that nothing says whether an update crosses then, or how fast.
    static constexpr bool clocked = [] {
        if constexpr (requires { Chip::clocked_unstarted; }) {
            return Chip::clocked_unstarted;
        } else {
            return false;
        }
    }();
    static constexpr uint32_t start_us = [] {
        if constexpr (requires { Desk::lsi_start_us; }) {
            return Desk::lsi_start_us;
        } else {
            return uint32_t{200};
        }
    }();

    static auto& bench() { return Desk::bench; }

public:
    static void letters() {
        bench().letter('a', "the registers as a reset leaves them", &registers);
        bench().letter('b', "settings refused, and nothing touched", &refusals);
        bench().letter('c', clocked ? "the key, and a setting written to a stopped watchdog"
                                          : "the key, and a stopped watchdog that takes no setting", &stopped);
        bench().letter('d', "the time-out's arithmetic", &arithmetic);
        bench().letter('g', "the debugger's freeze bit", &freeze);
        bench().letter('t', "RESETS TWICE: the time-out, in the watchdog's own clock", &time_out, false);
        bench().letter('f', "RESETS THREE TIMES: a reset asked for", &forced, false);
        if constexpr (window) {
            bench().letter('w', "RESETS TWICE: a refresh on either side of the window's edge", &windowed, false);
        }
        if constexpr (early) {
            bench().letter('e', "RESETS THREE TIMES: the early interrupt", &early_interrupt, false);
        }
    }

    /// Once at every boot: the part of a letter that a reset interrupted, and
    /// nothing more when none did.
    static void resume() {
        written_ = false;
        if (Legs::resumed('t')) {
            time_out_boot();
        } else if (Legs::resumed('f')) {
            forced_boot();
        } else if (window && Legs::resumed('w')) {
            if constexpr (window) {
                windowed_boot();
            }
        } else if (early && Legs::resumed('e')) {
            if constexpr (early) {
                early_boot();
            }
        }
    }

    /// The early interrupt's vector, version 3.
    static void isr() {
        if constexpr (early) {
            const uint32_t now = Desk::cycles();
            const bool ours = Wdg::isr();
            const uint32_t n = Legs::note(4);
            if (n == 0u) {
                Legs::note(2, now - mark_);
                Wdg::refresh();             // the program recovers
                mark_ = Desk::cycles();
            } else if (n == 1u) {
                Legs::note(3, now - mark_);
                mark_ = now;                // and lets the second one be
            }
            Legs::note(4, n + 1u);
            Legs::note(5, Legs::note(5) + (ours && !Wdg::flag() ? 1u : 0u));
        }
    }

private:
    // =========================================================================
    // The letters of z: the watchdog stays stopped
    // =========================================================================

    /// Whether an earlier letter of this boot wrote the registers: what a
    /// stopped watchdog was told stands until a reset.
    static inline bool written_ = false;
    static constexpr const char* not_fresh =
        "the registers were written since the last reset: reset the board and run this again";

    static void registers() {
        if (written_) {
            bench().skip(not_fresh);
            return;
        }
        auto& r = Chip::regs();
        bench().equals("KR reads as zero", static_cast<uint32_t>(r.KR), Regs::Kr::reg.reset);
        bench().equals("PR", static_cast<uint32_t>(r.PR), Regs::Pr::reg.reset);
        bench().equals("RLR", static_cast<uint32_t>(r.RLR), Regs::Rlr::reg.reset);
        bench().equals("SR, with no update on its way", static_cast<uint32_t>(r.SR), Regs::Sr::reg.reset);
        if constexpr (window) {
            bench().equals("WINR", static_cast<uint32_t>(r.WINR), Regs::Winr::reg.reset);
        }
        if constexpr (early) {
            bench().equals("EWCR", static_cast<uint32_t>(r.EWCR), Regs::Ewcr::reg.reset);
        }
        bench().verdict("the driver reads them as the default setting", in_force(Config{}));
        if constexpr (Wdg::has_running) {
            bench().verdict("the watchdog does not run", !Wdg::running());
        }
    }

    static bool in_force(const Config& c) {
        bool same = Wdg::prescaler() == c.prescaler && Wdg::prescaler_bits() == static_cast<uint8_t>(c.prescaler) &&
                    Wdg::reload() == c.reload;
        if constexpr (window) {
            same = same && Wdg::window() == c.window;
        }
        if constexpr (early) {
            same = same && Wdg::early_wakeup() == c.early_wakeup;
        }
        return same;
    }

    static void refusals() {
        const uint32_t before = Wdg::status();
        Config bad{};
        bad.reload = 0x1000;
        refused("a reload of thirteen bits", bad);
        if constexpr (window) {
            bad = {};
            bad.window = 0x1000;
            refused("a window of thirteen bits", bad);
            bad.window = early ? 1u : 0u;
            refused("a window no refresh is legal in", bad);
        }
        if constexpr (early) {
            bad = {};
            bad.reload = 1;
            refused("a reload below 2", bad);
            bad = {};
            bad.early_wakeup = 1;
            refused("an early interrupt at 1", bad);
            bad.reload = 0x100;
            bad.early_wakeup = 0x101;
            refused("an early interrupt above the reload", bad);
        }
        bench().equals("SR: no register was written", Wdg::status(), before);
        if constexpr (Wdg::has_running) {
            bench().verdict("arm() refused starts nothing", !Wdg::running());
        }
    }
    static void refused(const char* what, const Config& c) {
        bench().verdict(what, !iwdg_config_valid(c) && !Wdg::configure(c) && !Wdg::arm(c));
    }

    /// Whatever a store began is over. Where the watchdog's clock runs before
    /// the start an update may be over before its bit can be read, or take
    /// periods of the counter's clock (CH32X035RM 5.3.4 says "HSI cycles", 5.2.1
    /// divides the HSI by 1024), so no bit is trusted to say that one began:
    /// ten periods at the lowest rate of the desk pass first, twice the longest.
    static bool landed() {
        if constexpr (clocked) {
            pause(us(10'000'000UL / Desk::lsi_low_hz + 1u));
        }
        return Wdg::sync();
    }
    /// The store just made to RLR, locked, was lost: elsewhere by the update bit
    /// that stays down, and where the clock runs by its effect.
    static bool no_update() {
        if constexpr (clocked) {
            return landed() && Wdg::reload() == 0x0FFFu;
        } else {
            return !Wdg::busy();
        }
    }

    static void stopped() {
        if (written_) {
            bench().skip(not_fresh);
            return;
        }
        written_ = true;
        auto& r = Chip::regs();
        if constexpr (early) {
            // This version's prescaler and reload cross on a stopped
            // watchdog, if the oscillator runs.
            bench().verdict("the oscillator runs", Desk::lsi_on());
        }

        Wdg::lock();
        Desk::probe([&r] { r.RLR = 0x0123; });
        bench().verdict("RLR written with the registers locked: no update", no_update());
        Wdg::unlock();
        Wdg::refresh();
        Desk::probe([&r] { r.RLR = 0x0123; });
        bench().verdict("a refresh locks them", no_update());
        if constexpr (early) {
            Wdg::acknowledge();
            bench().verdict("the early interrupt's acknowledgement needs no key and updates nothing", !Wdg::busy());
        }
        Wdg::unlock();
        Wdg::lock();
        Desk::probe([&r] { r.RLR = 0x0123; });
        bench().verdict("so does lock()", no_update());

        Wdg::unlock();
        r.RLR = 0x0ABC;
        const uint32_t at_once = Wdg::status();
        if constexpr (clocked) {
            say("with the key RVU ", (at_once & Regs::Sr::rvu.mask) != 0u ? "stands" : "is down again", " in the very next read");
        } else {
            bench().equals("with the key RVU stands in the very next read", at_once, Regs::Sr::rvu.mask, "SR");
        }
        const uint32_t t0 = Desk::cycles();
        const bool crossed = Wdg::sync(Regs::Sr::rvu);
        say(crossed ? "crossed after " : "still standing after ", (Desk::cycles() - t0) / us(1), " us");
        if constexpr (!clocked) {
            bench().verdict(early ? "and falls, the oscillator running" : "and does not fall on a stopped watchdog",
                            crossed == early);
        }
        uint32_t read = 0;
        Desk::probe([&read] { read = Wdg::reload(); });
        bench().equals(crossed ? "RLR reads the new value" : "RLR reads the old value", read,
                       crossed ? 0x0ABCu : 0x0FFFu);
        Wdg::lock();

        Config c{};
        c.prescaler = Prescaler::div8;
        c.reload = 0x0ABD;
        const uint32_t t1 = Desk::cycles();
        const bool taken = Wdg::configure(c);
        const uint32_t spent = Desk::cycles() - t1;
        if (clocked && crossed) {
            bench().verdict("configure() answers true, and its setting is in force", taken && in_force(c));
        } else {
            bench().verdict("configure() on a stopped watchdog answers false", !taken);
        }
        say("after ", spent / us(1), " us");
        if constexpr (early) {
            bench().verdict("its prescaler and its reload did cross",
                            Wdg::prescaler() == c.prescaler && Wdg::reload() == c.reload);
            bench().equals("the early interrupt's update stands", Wdg::status() & Regs::Sr::updating,
                           Regs::Sr::ewu.mask, "SR");
        }
        const uint32_t standing = Wdg::status();
        Desk::probe([&r] { r.PR = 0x3; });
        if (clocked && crossed) {
            bench().verdict("it leaves the registers locked",
                            landed() && Wdg::prescaler_bits() == static_cast<uint8_t>(c.prescaler));
        } else {
            bench().equals("it leaves the registers locked", Wdg::status(), standing, "SR");
        }
        if constexpr (!early && requires { Desk::oscillator_on(); }) {
            bench().verdict("the oscillator started for something else", Desk::oscillator_on());
            bench().verdict("the updates cross on the stopped watchdog", Wdg::sync());
            c.reload = 0x0ABE;
            bench().verdict("and configure() answers true, its setting in force", Wdg::configure(c) && in_force(c));
        }
        if constexpr (Wdg::has_running) {
            bench().verdict("it started nothing", !Wdg::running());
        }
    }

    static void arithmetic() {
        bench().equals("the least divider", iwdg_divider(Prescaler::div4), 4u);
        bench().equals("the greatest", iwdg_divider(slowest()), early ? 1024u : 256u);
        // 4 x 4096 / 32 kHz, 8 x 3823 / 32 kHz = 955.75 ms rounded down, 4 / 32 kHz = 0.125 ms.
        bench().equals("the reset setting at 32 kHz", iwdg_nominal_ms(Prescaler::div4, 0x0FFF), 512u, "ms");
        bench().equals("/8 and 0xEEE", iwdg_nominal_ms(Prescaler::div8, 0x0EEE), 955u, "ms");
        bench().equals("the shortest", iwdg_nominal_ms(Prescaler::div4, 0), 0u, "ms");
        bench().equals("the reset setting at 16'384 Hz", iwdg_nominal_ms(Prescaler::div4, 0x0FFF, 16'384), 1000u, "ms");
        // The widest product, which must not wrap: 1024 x 4096 x 1000 / 32'000 on version 3.
        bench().equals("the longest", iwdg_nominal_ms(slowest(), 0x0FFF), early ? 131'072u : 32'768u, "ms");

        Config c{};
        bench().verdict("the default setting is legal", iwdg_config_valid(c));
        c.reload = early ? 2 : 0;
        bench().verdict("and so is the shortest reload", iwdg_config_valid(c));
        if constexpr (window) {
            c.window = early ? 2 : 1;
            bench().verdict("with the lowest window", iwdg_config_valid(c));
        }
        if constexpr (early) {
            c.early_wakeup = 2;
            bench().verdict("and the early interrupt at the reload", iwdg_config_valid(c));
        }
    }

    static void freeze() {
        const bool found = Wdg::debug_freeze();
        say("the counter ", found ? "stops" : "runs on", " while a debugger halts the core");
        bench().verdict("debug_frozen() reads the same bit", Wdg::debug_frozen() == found);
        if constexpr (requires { Wdg::debug_freeze(true); }) {
            Wdg::debug_freeze(!found);
            bench().verdict("the bit takes a store", Wdg::debug_freeze() == !found);
            Wdg::debug_freeze(found);
            bench().verdict("and takes it back", Wdg::debug_freeze() == found);
        }
    }

    // =========================================================================
    // Time, in periods of the oscillator
    // =========================================================================

    static constexpr Prescaler slowest() {
        if constexpr (early) {
            return Prescaler::div1024;
        } else {
            return Prescaler::div256;
        }
    }

    /// The oscillator's rate as leg 0 weighed it, in Hz (note 0).
    static uint32_t rate() { return Legs::note(0); }
    /// Periods of it in cycles of the desk's counter.
    static uint32_t cycles_of(uint32_t periods) {
        return static_cast<uint32_t>(static_cast<uint64_t>(periods) * Desk::Clock::hz / rate());
    }
    static uint32_t us_of(uint32_t cycles) { return cycles / us(1); }

    /// How far the oscillator may wander between the leg that weighed it and
    /// the one judged by it, a second or two apart on one chip at one
    /// temperature: 2 per cent. It was seen to move by 0.2.
    static constexpr uint32_t wander = 50;   // one part in

    /// The longest a refresh takes to reach the counter, in steps of it:
    /// version 2 the most, four (docs/st/iwdg_v1.md); version 1 and 3 two or
    /// three periods and then the next step.
    static constexpr uint32_t landing_steps = 5;

    /// The part of leg 0 that may have been the oscillator's start and not its
    /// periods: by so much a time reckoned from the weighed rate may be long.
    static uint32_t start_share(uint32_t cycles) {
        return static_cast<uint32_t>(static_cast<uint64_t>(cycles) * start_us * rate() / (16'384ull * 1'000'000u));
    }

    /// A time that must be `periods` long and may be up to `late` longer.
    static bool lasted(const char* what, uint32_t cycles, uint32_t periods, uint32_t late) {
        const uint32_t least = cycles_of(periods);
        const uint32_t most = cycles_of(periods + late);
        return bench().within(what, us_of(cycles), us_of(least - least / wander - start_share(least)), us_of(most + most / wander) + 1u, "us");
    }

    /// Leg 0 of every letter that times the watchdog: start() and no more,
    /// so that the reset values alone say when the reset comes. Written since
    /// the last reset they would not: a prescaler or a reload that crossed,
    /// or that waits for the start to cross, sets another time-out.
    static void weigh(char key) {
        if (written_) {
            bench().skip(not_fresh);
            return;
        }
        Legs::begin(key, 0, "the watchdog started with its reset setting");
        const uint32_t t0 = Desk::cycles();
        Wdg::start();
        // 16'384 periods at the slowest oscillator, and as much again.
        Legs::wait_for_reset(t0, 2u * (16'384u * (Desk::Clock::hz / Desk::lsi_low_hz)));
    }
    /// Its judgement at the boot after. False when there is no rate to go on
    /// with, and the letter is closed.
    static bool weighed() {
        bench().verdict("the independent watchdog reset the board", Desk::ended_by() == StReset::independent);
        // 16'384 periods, the oscillator's start-up (0.2 ms at most, or what
        // the desk says) and up to 8 periods for the start to reach the
        // counter: the rate reads low by as much, and the range's floor with it.
        constexpr uint32_t floor_hz = static_cast<uint32_t>(
            16'384ull * Desk::lsi_low_hz / (16'384u + 8u + 1u + start_us * uint64_t{Desk::lsi_low_hz} / 1'000'000u));
        const uint32_t hz = static_cast<uint32_t>(16'384ull * Desk::Clock::hz / (Legs::elapsed() + 1u));
        Legs::note(0, hz);
        const bool ok = bench().within("its oscillator, by 4096 steps of 4 periods", hz,
                                       floor_hz, Desk::lsi_high_hz, "Hz");
        if (!ok) {
            Legs::end();
        }
        return ok;
    }

    /// What every boot after a watchdog's reset finds.
    static void put_away() {
        bench().verdict("the independent watchdog reset the board", Desk::ended_by() == StReset::independent);
        bench().verdict("the reset put its setting away", in_force(Config{}) && !Wdg::busy());
        if constexpr (Wdg::has_running) {
            bench().verdict("and stopped it", !Wdg::running());
        }
    }

    // =========================================================================
    // t: the time-out
    // =========================================================================

    static constexpr uint16_t t_reload = 0x05DB;   // 1500 steps of /8: 12'000 periods
    static Config t_config() {
        Config c{};
        c.prescaler = Prescaler::div8;
        c.reload = t_reload;
        return c;
    }

    static void time_out() { weigh('t'); }

    static void time_out_boot() {
        if (Legs::leg() == 0u) {
            if (!weighed()) {
                return;
            }
            const Config c = t_config();
            const uint32_t half = cycles_of(8u * (t_reload + 1u) / 2u);
            Legs::begin('t', 1, "a time-out of 12'000 periods, refreshed twice, then left");
            Legs::stage(Wdg::arm(c) && in_force(c) ? 1u : 0u);
            if constexpr (Wdg::has_running) {
                Legs::stage(static_cast<uint16_t>(Legs::stage() + (Wdg::running() ? 1u : 0u)));
            } else {
                Legs::stage(static_cast<uint16_t>(Legs::stage() + 1u));
            }
            for (uint8_t i = 0; i < 3u; ++i) {     // one and a half time-outs in all
                pause(half);
                Wdg::refresh();
            }
            const uint32_t t0 = Desk::cycles();
            Legs::stage(static_cast<uint16_t>(Legs::stage() + 1u));
            Legs::wait_for_reset(t0, 4u * half);
            return;
        }
        put_away();
        bench().equals("arm() answered true, its setting in force, and three refreshes held the reset off", Legs::stage(),
                       3u, "steps");
        (void)lasted("the reset after the last refresh", Legs::elapsed(), 8u * (t_reload + 1u), 8u * landing_steps);
        // One and a half of the time-outs just measured, and nothing refreshes.
        pause(cycles_of(12u * (t_reload + 1u)));
        bench().verdict("this boot outlives the time-out: the watchdog is not inherited", true);
        Legs::end();
    }

    // =========================================================================
    // f: a reset asked for
    // =========================================================================

    /// force_reset() in periods, from the call to the reset, with the
    /// counter stepping every `divider` periods. Version 1: two crossings of
    /// 5, the refresh's 3 and the step it waits for, at the old divider at
    /// worst, one step of 4. Version 2: four steps. Version 3: the window's
    /// crossing, 6 and the step it ends with, 2 and a step waited out at the
    /// oscillator's floor, a sixth more at its ceiling, then 2, the step the
    /// refresh waits for and the one after it: 11 periods and 4 steps and a
    /// sixth. The most of the three is under 20 periods and 4 steps and a
    /// quarter.
    static constexpr uint32_t forced_periods(uint32_t divider) { return 20u + 4u * divider + divider / 4u; }

    static void forced() { weigh('f'); }

    static void forced_boot() {
        if (Legs::leg() == 0u) {
            if (!weighed()) {
                return;
            }
            Legs::begin('f', 1, "force_reset() of a stopped watchdog");
            force(Prescaler::div4, true);
            return;
        }
        put_away();
        bench().equals("force_reset() answered true, and arm() before it", Legs::stage(), 1u, "");
        const bool first = Legs::leg() == 1u;
        const uint32_t most = cycles_of(forced_periods(first ? 4u : iwdg_divider(slowest())));
        // The oscillator's start-up is the first call's alone.
        (void)bench().at_most(first ? "from the call on a stopped watchdog to the reset"
                                    : "from the call on a watchdog running at its slowest prescaler to the reset",
                              us_of(Legs::elapsed()), us_of(most + most / wander) + (first ? start_us : 0u), "us");
        if (first) {
            Config c{};
            c.prescaler = slowest();
            Legs::begin('f', 2, "force_reset() of a watchdog running at its slowest prescaler");
            const bool armed = Wdg::arm(c);
            // arm()'s closing refresh lands first. Still on its way, it would
            // meet the window that force_reset() closes and be the reset
            // itself, whatever force_reset() did after.
            pause(cycles_of(2u + landing_steps * iwdg_divider(c.prescaler)));
            force(c.prescaler, armed);
            return;
        }
        Legs::end();
    }
    /// Stage 1 when every verb of the leg answered true: a verdict given here
    /// would be lost, the tally having gone into the token at begin().
    static void force(Prescaler running_at, bool armed) {
        const uint32_t t0 = Desk::cycles();
        const bool ok = Wdg::force_reset();
        Legs::stage(ok && armed ? 1u : 2u);
        Legs::wait_for_reset(t0, us(start_us) + 4u * cycles_of(forced_periods(iwdg_divider(running_at))));
    }

    // =========================================================================
    // w: the window
    // =========================================================================

    static constexpr uint16_t w_reload = 1000;
    static constexpr uint16_t w_window = 800;
    /// How near the edge a refresh is tried, in steps: what it may be late
    /// in reaching the counter, and the wander over the 200 steps before the
    /// edge (4), and one for the step the reload before it landed in.
    static constexpr uint32_t w_near = landing_steps + 4u + 1u;

    static Config w_config(Prescaler p) {
        Config c{};
        c.prescaler = p;
        c.reload = w_reload;
        if constexpr (window) {
            c.window = w_window;
        }
        return c;
    }

    static void windowed() { weigh('w'); }

    static void windowed_boot()
        requires window
    {
        if (Legs::leg() == 0u) {
            if (!weighed()) {
                return;
            }
            const uint32_t edge = w_reload - w_window;   // steps from a reload to the first legal refresh
            Legs::begin('w', 1, "a window: refreshes just inside it, three new timings, then one just outside");
            bool ok = Wdg::arm(w_config(Prescaler::div4));
            Legs::stage(ok ? 1u : 100u);
            pause(cycles_of(4u * (edge + w_near)));
            Wdg::refresh();                              // the counter is just below the window
            Legs::stage(static_cast<uint16_t>(Legs::stage() + 1u));
            pause(cycles_of(4u * (w_reload - 100u)));
            Wdg::refresh();                              // and here it is near its end
            Legs::stage(static_cast<uint16_t>(Legs::stage() + 1u));

            // Re-timed while it runs, to the slowest prescaler and from there
            // to the fastest. On version 3 each call waits for updates that
            // end with a step of the slow prescaler, tens of milliseconds
            // after the store, and must not give up before. The counter stood at 0xFFF: with the new reload
            // lost behind a step of the old prescaler, a refresh inside the
            // window counted from w_reload is far above it, once that step
            // is over. The pause covers it, and leaves 500 steps to the end.
            Config slow{};
            slow.prescaler = slowest();
            ok = Wdg::configure(slow) && Wdg::configure(w_config(Prescaler::div4)) && in_force(w_config(Prescaler::div4));
            pause(cycles_of(iwdg_divider(slow.prescaler) + 4u * (edge + w_near)));
            Wdg::refresh();
            Legs::stage(static_cast<uint16_t>(Legs::stage() + (ok ? 1u : 100u)));

            // And to a slower one: at /16 a refresh 1580 old steps after
            // the reload is inside the window, where at /4 the reset would
            // have come.
            pause(cycles_of(4u * (edge + w_near)));
            ok = Wdg::configure(w_config(Prescaler::div16));
            if (ok && in_force(w_config(Prescaler::div16))) {
                Legs::stage(static_cast<uint16_t>(Legs::stage() + 1u));
            }
            // The window was written unchanged, and that reloads nothing, so
            // on version 2 the program refreshes, inside the window still.
            // On version 3 the write of EWCR has reloaded the counter (49.6),
            // and a refresh here would be above the window.
            if constexpr (!early) {
                Wdg::refresh();
            }
            pause(cycles_of(16u * (edge + 2u * w_near + 175u)));
            Wdg::refresh();
            Legs::stage(static_cast<uint16_t>(Legs::stage() + 1u));

            pause(cycles_of(16u * (edge - w_near)));
            const uint32_t t0 = Desk::cycles();
            Legs::stage(static_cast<uint16_t>(Legs::stage() + 1u));
            Wdg::refresh();                              // the counter is just above the window
            Legs::wait_for_reset(t0, cycles_of(16u * 2u * w_reload));
            return;
        }
        put_away();
        bench().equals("the refreshes inside the window were taken, under each new timing too", Legs::stage(), 7u,
                       "steps");
        // Four steps for the refresh to reach the counter (version 2), or two
        // periods, the next step and one more (version 3).
        (void)bench().at_most("from the refresh above the window to the reset", us_of(Legs::elapsed()),
                              us_of(cycles_of(16u * landing_steps)), "us");
        Legs::end();
    }

    // =========================================================================
    // e: the early interrupt
    // =========================================================================

    static constexpr uint16_t e_reload = 1200;
    static constexpr uint16_t e_early = 600;
    static inline volatile uint32_t mark_ = 0;

    static Config e_config() {
        Config c{};
        c.prescaler = Prescaler::div8;
        c.reload = e_reload;
        if constexpr (early) {
            c.early_wakeup = e_early;
        }
        return c;
    }
    /// From a refresh's landing to the flag, the counter from RL down to
    /// EWIT - 1; and from there to the reset, one step past zero.
    static constexpr uint32_t e_to_flag = 8u * (e_reload - (e_early - 1u));
    static constexpr uint32_t e_to_reset = 8u * e_early;

    static void early_interrupt() { weigh('e'); }

    static void early_boot()
        requires early
    {
        switch (Legs::leg()) {
            case 0: {
                if (!weighed()) {
                    return;
                }
                Legs::begin('e', 1, "the flag polled and acknowledged, and the reset let come");
                const Config c = e_config();
                Legs::stage(Wdg::arm(c) && in_force(c) ? 1u : 100u);
                uint32_t t0 = Desk::cycles();
                const bool rose = wait([] { return Wdg::flag(); }, cycles_of(2u * e_to_flag));
                Legs::note(2, Desk::cycles() - t0);
                t0 = Desk::cycles();
                if (rose && Wdg::isr() && !Wdg::flag() && !Wdg::busy() && !Wdg::isr()) {
                    Legs::stage(static_cast<uint16_t>(Legs::stage() + 1u));
                }
                pause(cycles_of(e_to_reset / 2u));
                if (!Wdg::flag()) {
                    Legs::stage(static_cast<uint16_t>(Legs::stage() + 1u));
                }
                Legs::wait_for_reset(t0, cycles_of(4u * e_to_reset));
                return;
            }
            case 1:
                put_away();
                bench().equals("the flag rose, isr() lowered it with no update, and it stayed low", Legs::stage(), 3u,
                               "steps");
                (void)lasted("from arm() to the flag: the closing refresh was not lost", Legs::note(2), e_to_flag,
                             8u * landing_steps);
                (void)lasted("from the acknowledgement to the reset: it refreshes nothing", Legs::elapsed(), e_to_reset,
                             0);
                Legs::begin('e', 2, "the interrupt taken twice, refreshed the first time alone");
                Legs::note(4, 0);
                Legs::note(5, 0);
                Desk::enable(Wdg::irq());
                Legs::stage(Wdg::arm(e_config()) ? 1u : 100u);
                mark_ = Desk::cycles();
                (void)wait([] { return Legs::note(4) == 2u; }, cycles_of(4u * e_to_flag));
                Legs::wait_for_reset(mark_, cycles_of(4u * e_to_reset));
                return;
            default:
                put_away();
                bench().equals("arm() answered true", Legs::stage(), 1u, "");
                bench().equals("the interrupt came twice", Legs::note(4), 2u, "times");
                bench().equals("isr() reported and cleared each", Legs::note(5), 2u, "times");
                (void)lasted("the first, from arm()", Legs::note(2), e_to_flag, 8u * landing_steps);
                (void)lasted("the second, from the handler's refresh", Legs::note(3), e_to_flag, 8u * landing_steps);
                (void)lasted("the reset, from the second", Legs::elapsed(), e_to_reset, 0);
                Legs::end();
                return;
        }
    }
};

} // namespace brio
