/*
 * wwdg_v1_suite.hpp
 *
 * The suite of ST's system window watchdog, versions 1 and 2: one source
 * for every chip that carries one and for its model on a PC. Its verdicts
 * hold the driver (brio/st/wwdg_v1.hpp) and the peripheral against the
 * description of the version and the rules of the manual; no verdict
 * depends on the core that runs it. No wire is needed.
 *
 *     using Suite = brio::WwdgV1Suite<Desk>;
 *     extern "C" void WWDG_IRQHandler() { Suite::isr(); }
 *     Desk::begin(...);
 *     Suite::letters();
 *     Suite::resume();                                        // a letter that a reset interrupted
 *     Desk::serve();
 *
 * TWO KINDS OF LETTER. Those of `z` reset nothing. They can judge nearly all
 * of the block all the same, because the counter runs and the early flag rises
 * on a watchdog that is not started (29.3.3, 29.5.3 of RM0444). Where the
 * chip's table says that the counter stands still until the start
 * (counts_unstarted false, the CH32 families), letters d and e start the
 * watchdog and stop it with the block's reset line; they print nothing in
 * between, for 64 steps are a few milliseconds and a line of the console may
 * be as long. The other letters are run by name and reset the board, and each
 * goes on by itself after its resets (test/st/reboot.hpp):
 *
 *   t   the early interrupt as a recovery, then as a last word; the time-out
 *   w   a refresh at the window's edge, and one step above it
 *   f   force_reset()
 *
 * TIME. The counter steps every 4096 << WDGTB cycles of the bus clock, and
 * the first step after a write of CR comes after anything up to a whole one
 * (29.3.3), so a time of n steps from a write is judged from n - 1 to n.
 *
 * The DESK, beside what SuiteTools and Reboot ask:
 *
 *   Chip          the chip's table of the watchdog (WwdgV1Chip)
 *   bus_hz        the rate of the bus clock it counts, Clock::hz over a
 *                 whole number
 *   enable(line), disable(line)   an interrupt line, in the interrupt
 *                 controller
 */

#pragma once

#include <stdint.h>

#include "st/wwdg_v1.hpp"
#include "util/print.hpp"

#include "reboot.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class WwdgV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say, Tools::wait, Tools::pause, Tools::us;
    using Legs = Reboot<Desk>;

    using Chip = typename Desk::Chip;
    using Wdg = WwdgV1<Chip>;
    using Regs = typename Wdg::Regs;
    using Config = typename Wdg::Config;
    using Prescaler = typename Wdg::Prescaler;
    static constexpr uint8_t codes = 1u << Regs::Cfr::wdgtb.width;

    static_assert(Desk::Clock::hz % Desk::bus_hz == 0u, "the bus clock is the core's over a whole number");
    /// The counter stands still until the watchdog is started, and what a
    /// letter of z starts it must be able to stop.
    static constexpr bool stands = !Wdg::counts_unstarted;
    static_assert(!stands || requires { Wdg::reset_block(); }, "a started watchdog has no way back but the reset line");
    /// The desk's cycles in one step of the counter.
    static constexpr uint32_t step(Prescaler p) { return wwdg_step_cycles(p) * (Desk::Clock::hz / Desk::bus_hz); }
    /// What a loop that polls the counter, and an interrupt that holds it,
    /// may be late: an eighth of the shortest step, 512 bus cycles.
    static constexpr uint32_t slack = step(Prescaler::div1) / 8u;

    static auto& bench() { return Desk::bench; }

public:
    static void letters() {
        bench().letter('a', "the clock gate, and the registers as a reset leaves them", &registers);
        bench().letter('b', "settings: written, read back, refused", &settings);
        bench().letter('c', "the time-out's arithmetic", &arithmetic);
        bench().letter('d', stands ? "the counter: loaded, stepped by the bus clock once started, and stopped"
                                         : "the counter, not started: loaded, and stepped by the bus clock", &counting);
        bench().letter('e', stands ? "the early flag and the window"
                                         : "the early flag and the window, not started", &flags);
        bench().letter('g', "the early interrupt, enabled but not started: no request", &unarmed);
        bench().letter('h', "the debugger's freeze bit", &freeze);
        bench().letter('t', "RESETS TWICE: the early interrupt and the time-out", &time_out, false);
        bench().letter('w', "RESETS ONCE: a refresh at the window's edge and one step above", &windowed, false);
        bench().letter('f', "RESETS ONCE: a reset asked for", &forced, false);
    }

    /// Once at every boot: the part of a letter that a reset interrupted, and
    /// nothing more when none did.
    static void resume() {
        written_ = false;
        if (Legs::resumed('t')) {
            time_out_boot();
        } else if (Legs::resumed('w')) {
            windowed_boot();
        } else if (Legs::resumed('f')) {
            put_away();
            at_once("force_reset()");
            Legs::end();
        }
    }

    /// The watchdog's vector.
    static void isr() {
        const uint32_t now = Desk::cycles();
        const uint8_t t = Wdg::counter();
        const bool ours = Wdg::isr();
        calls_ = calls_ + 1u;
        if (!Wdg::enabled()) {
            return;
        }
        // Letter t: three warnings recovered from, the fourth left alone.
        Legs::note(0, calls_);
        Legs::note(1, Legs::note(1) + (ours && t == 0x40u && !Wdg::flag() ? 1u : 0u));
        if (calls_ <= 3u) {
            const uint32_t spent = now - mark_;
            Legs::note(2, spent < Legs::note(2) ? spent : Legs::note(2));
            Legs::note(3, spent > Legs::note(3) ? spent : Legs::note(3));
            Wdg::refresh();
            mark_ = Desk::cycles();
        } else {
            mark_ = now;
        }
    }

private:
    static inline volatile uint32_t calls_ = 0;
    static inline volatile uint32_t mark_ = 0;
    /// Whether an earlier letter of this boot wrote CFR.
    static inline bool written_ = false;

    static Prescaler code(uint8_t c) { return static_cast<Prescaler>(c); }

    /// The counter at `t` and running: started where it would stand still.
    static void run(uint8_t t = 0x7Fu) {
        if constexpr (stands) {
            Wdg::start(t);
        } else {
            Wdg::refresh(t);
        }
    }
    /// The gate closed, where software can: what comes next opens it itself.
    static void shut() {
        if constexpr (Chip::gate_closes) {
            Wdg::bus_clock(false);
        }
    }
    /// The end of what run() began, after which a letter may print.
    static void halt() {
        if constexpr (stands) {
            Wdg::reset_block();
            written_ = false;
        }
    }

    // =========================================================================
    // The letters of z: nothing resets
    // =========================================================================

    static void registers() {
        // Opened first: a reset left it closed, and that would answer for a
        // store that closes nothing.
        Wdg::bus_clock(true);
        bench().verdict("the gate opens", Wdg::bus_clock());
        Wdg::bus_clock(false);
        if constexpr (Chip::gate_closes) {
            bench().verdict("the gate closes", !Wdg::bus_clock());
        } else {
            bench().verdict("bus_clock(false) leaves it open, as the chip's table says", Wdg::bus_clock());
        }
        Wdg::bus_clock(true);
        bench().verdict("the watchdog is not started", !Wdg::enabled());
        if (written_) {
            bench().skip("CFR was written since the last reset");
            return;
        }
        bench().equals("CFR", Wdg::cfr(), Regs::Cfr::reg.reset);
        bench().verdict("the driver reads it as the default setting",
                        Wdg::prescaler() == Prescaler::div1 && Wdg::window() == 0x7Fu && !Wdg::early_wakeup_enabled());
    }

    static void settings() {
        Wdg::bus_clock(true);
        written_ = true;
        const bool ewi = Wdg::early_wakeup_enabled();     // letter g's, and it stays until a reset
        uint8_t good = 0;
        for (uint8_t c = 0; c < codes; ++c) {
            for (const uint8_t w : {uint8_t{0x40}, uint8_t{0x5A}, uint8_t{0x7F}}) {
                const bool taken = Wdg::configure(Config{.prescaler = code(c), .window = w});
                const uint32_t want = Regs::Cfr::wdgtb.of(c) | Regs::Cfr::w.of(w) | (ewi ? Regs::Cfr::ewi.mask : 0u);
                if (taken && Wdg::cfr() == want && Wdg::prescaler() == code(c) && Wdg::window() == w &&
                    Wdg::early_wakeup_enabled() == ewi) {
                    ++good;
                }
            }
        }
        bench().equals("every prescaler with the lowest window, one between and the highest", good, 3u * codes, "settings");
        (void)Wdg::configure(Config{});
        bench().equals("the default setting is what a reset leaves: CFR", Wdg::cfr() & ~Regs::Cfr::ewi.mask,
                       Regs::Cfr::reg.reset);
        if constexpr (Chip::gate_closes) {
            shut();
            const bool taken = Wdg::configure(Config{.window = 0x55});
            const bool opened = Wdg::bus_clock();
            Wdg::bus_clock(true);
            bench().verdict("the gate closed, configure() opens it and its setting is in force",
                            taken && opened && Wdg::window() == 0x55u);
            shut();
            const bool no = Wdg::configure(Config{.window = 0x3F});
            bench().verdict("a refused one leaves it closed", !no && !Wdg::bus_clock());
            Wdg::bus_clock(true);
            (void)Wdg::configure(Config{});
        }
        const uint32_t before = Wdg::cfr();
        refused("a window of 0x3F, where no refresh is legal", Config{.window = 0x3F});
        refused("a window of eight bits", Config{.window = 0x80});
        refused("a prescaler code the field does not hold", Config{.prescaler = code(codes)});
        bench().equals("CFR: nothing was written", Wdg::cfr(), before);
        bench().verdict("the watchdog is not started", !Wdg::enabled());
    }
    static void refused(const char* what, const Config& c) {
        bench().verdict(what, !wwdg_config_valid(c) && !Wdg::configure(c));
    }

    static void arithmetic() {
        bench().equals("a step at /1", wwdg_step_cycles(Prescaler::div1), 4096u, "bus cycles");
        bench().equals("a step at the slowest", wwdg_step_cycles(code(codes - 1u)), 4096u * (1u << (codes - 1u)), "bus cycles");
        // RM0444 29.3.4's example: 48 MHz, WDGTB 3, T[5:0] 63: 43.69 ms.
        bench().equals("48 MHz at /8 from 0x7F", wwdg_timeout_us(48'000'000, Prescaler::div8, 0x7F), 43'690u, "us");
        // RM0090 table 109, 30 MHz: 136.53 us and 69.91 ms.
        bench().equals("30 MHz at /1 from 0x40", wwdg_timeout_us(30'000'000, Prescaler::div1, 0x40), 136u, "us");
        bench().equals("30 MHz at /8 from 0x7F", wwdg_timeout_us(30'000'000, Prescaler::div8, 0x7F), 69'905u, "us");
        bench().equals("from 0x3F, no step left", wwdg_timeout_us(48'000'000, Prescaler::div8, 0x3F), 0u, "us");
        bench().equals("from 0x3E, past the reset", wwdg_timeout_us(48'000'000, Prescaler::div8, 0x3E), 0u, "us");
        bench().equals("no rate: no answer", wwdg_timeout_us(0, Prescaler::div8, 0x7F), 0u, "us");
        bench().equals("a rate below a megahertz: no answer", wwdg_timeout_us(999'999, Prescaler::div8, 0x7F), 0u, "us");
        bench().equals("a rate of one and a half: no answer", wwdg_timeout_us(1'500'000, Prescaler::div8, 0x7F), 0u, "us");
        bench().equals("the longest there is, at 1 MHz", wwdg_timeout_us(1'000'000, code(codes - 1u), 0x7F),
                       4096u * 64u * (1u << (codes - 1u)), "us");
    }

    /// Wait for the counter to step, and for the steps of an older, slower
    /// setting to be over: the second divider was seen to go on to its last
    /// wrap after a change to a shorter one (STM32H562RG), 128 steps of /1.
    static bool next_step(Prescaler p) {
        const uint8_t t = Wdg::counter();
        return wait([t] { return Wdg::counter() != t; }, 2u * (step(p) > 128u * step(Prescaler::div1)
                                                                  ? step(p)
                                                                  : 128u * step(Prescaler::div1)));
    }

    static void counting() {
        Wdg::bus_clock(true);
        written_ = true;
        if constexpr (stands) {
            (void)Wdg::configure(Config{});
            Wdg::clear_flag();
            Wdg::refresh(0x65);
            pause(3u * step(Prescaler::div1));
            bench().equals("not started, it stands where refresh(0x65) put it", Wdg::counter(), 0x65u);
        }
        counted(Prescaler::div1, "32 steps at /1");
        counted(Prescaler::div8, "32 steps at /8");
        if constexpr (codes > 4u) {
            // The slowest of version 2; /8 is version 1's.
            counted(code(codes - 1u), "32 steps at the slowest prescaler");
        }
        bench().verdict(stands ? "the reset line stopped it" : "the watchdog is not started", !Wdg::enabled());
        if constexpr (stands) {
            bench().equals("and put its setting away: CFR", Wdg::cfr(), Regs::Cfr::reg.reset);
        }
    }
    static void counted(Prescaler p, const char* what) {
        const bool set = Wdg::configure(Config{.prescaler = p});
        if constexpr (stands) {
            shut();                                 // start() opens it
        }
        run();
        const bool fresh = next_step(p);
        Wdg::refresh(0x65);
        const uint8_t plain = Wdg::counter();
        Wdg::refresh(0x15);
        const uint8_t topped = Wdg::counter();
        Wdg::refresh();
        const uint8_t most = Wdg::counter();
        const bool stepped = fresh && next_step(p);
        const uint32_t t0 = Desk::cycles();
        const uint8_t from = Wdg::counter();
        const bool down = wait([from] { return Wdg::counter() == from - 32u; }, 40u * step(p));
        const uint32_t spent = Desk::cycles() - t0;
        const bool started = Wdg::enabled();
        halt();
        bench().verdict("configured", set && started == stands);
        (void)bench().within("refresh(0x65) loads the counter", plain, 0x64u, 0x65u);
        (void)bench().within("refresh(0x15) sets the top bit for the program", topped, 0x54u, 0x55u);
        (void)bench().within("refresh() loads the most there is", most, 0x7Eu, 0x7Fu);
        bench().verdict("the counter steps", stepped && down);
        (void)bench().within(what, spent, 32u * step(p) - slack, 32u * step(p) + slack, "cycles");
    }

    static void flags() {
        Wdg::bus_clock(true);
        written_ = true;
        auto& r = Chip::regs();
        constexpr Prescaler p = Prescaler::div2;
        constexpr uint8_t edge = 0x48;
        const bool set = Wdg::configure(Config{.prescaler = p, .window = edge});
        if constexpr (!stands) {
            (void)next_step(p);
        }
        run(0x50);
        Wdg::clear_flag();
        const bool down = !Wdg::flag() && !Wdg::isr();

        // Down through the window's edge and past 0x40, the counter read on
        // both sides of the question, so that a step between the two is seen.
        // A started watchdog resets at the step after 0x40, so there the walk
        // ends at 0x40: with the flag, or half a step later without it.
        uint32_t wrong = 0;
        uint32_t above = 0;
        uint32_t inside = 0;
        uint32_t below = 0;
        uint8_t rose = 0;
        uint32_t last = 0;
        bool at_last = false;
        (void)wait(
            [&] {
                const uint8_t t = Wdg::counter();
                const bool open = Wdg::in_window();
                const bool up = Wdg::flag();
                if (Wdg::counter() != t) {
                    return false;
                }
                rose = up && rose == 0u ? t : rose;
                const bool want = t <= edge && t >= 0x40u;
                wrong += open != want ? 1u : 0u;
                above += t > edge ? 1u : 0u;
                inside += want ? 1u : 0u;
                below += t < 0x40u ? 1u : 0u;
                if constexpr (!stands) {
                    return t == 0x3Cu;
                }
                if (t != 0x40u) {
                    return false;
                }
                last = at_last ? last : Desk::cycles();
                at_last = true;
                return up || Desk::cycles() - last > step(p) / 2u;
            },
            40u * step(p));
        Wdg::refresh(0x45);                         // room for what follows; legal, inside the window

        r.SR = Regs::Sr::ewif.mask;
        const bool kept = Wdg::flag();
        Wdg::clear_flag();
        const bool cleared = !Wdg::flag();
        Wdg::refresh(0x41);
        const bool again = wait([] { return Wdg::flag(); }, 4u * step(p));
        const bool first = Wdg::isr();
        const bool second = Wdg::isr();
        const bool gone = !Wdg::flag();
        halt();

        bench().verdict("configured", set);
        bench().verdict("the flag is down", down);
        bench().equals("the early flag rises with the counter at", rose, 0x40u);
        bench().equals("in_window() is wrong", wrong, 0u, "times");
        if constexpr (stands) {
            bench().verdict("having been asked above the window and inside it", above != 0u && inside != 0u);
        } else {
            bench().verdict("having been asked above the window, inside it and below",
                            above != 0u && inside != 0u && below != 0u);
        }
        bench().verdict("a 1 written to the flag leaves it", kept);
        bench().verdict("a 0 clears it", cleared);
        bench().verdict("and it rises again", again);
        bench().verdict("isr() reports it once and clears it", first && !second && gone);
        bench().verdict(stands ? "the reset line stopped it" : "the watchdog is not started", !Wdg::enabled());
    }

    static void unarmed() {
        Wdg::bus_clock(true);
        written_ = true;
        bench().verdict("configured", Wdg::configure(Config{.early_wakeup = true}));
        bench().verdict("the interrupt is enabled", Wdg::early_wakeup_enabled());
        if constexpr (!stands) {
            (void)next_step(Prescaler::div1);
        }
        Wdg::clear_flag();
        calls_ = 0;
        Desk::enable(Wdg::irq());
        Wdg::refresh(0x41);
        if constexpr (stands) {
            pause(4u * step(Prescaler::div1));
            bench().verdict("the counter stands and the flag stays down", Wdg::counter() == 0x41u && !Wdg::flag());
        } else {
            bench().verdict("the flag rises", wait([] { return Wdg::flag(); }, 4u * step(Prescaler::div1)));
            pause(step(Prescaler::div1));
        }
        bench().equals("the watchdog not started, its interrupt comes", calls_, 0u, "times");
        Desk::disable(Wdg::irq());
        Wdg::clear_flag();
        bench().verdict("a setting without the interrupt does not switch it off",
                        Wdg::configure(Config{}) && Wdg::early_wakeup_enabled());
        if constexpr (stands) {
            halt();
            bench().verdict("the reset line does", !Wdg::early_wakeup_enabled());
        }
        bench().verdict("the watchdog is not started", !Wdg::enabled());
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
    // The letters that reset
    // =========================================================================

    /// What every boot after a watchdog's reset finds.
    static void put_away() {
        bench().verdict("the window watchdog reset the board", Desk::ended_by() == StReset::window);
        bench().verdict("the reset closed its clock gate", !Wdg::bus_clock());
        Wdg::bus_clock(true);
        bench().verdict("stopped it", !Wdg::enabled());
        bench().equals("and put its setting away: CFR", Wdg::cfr(), Regs::Cfr::reg.reset);
    }

    /// At once: long before a step of the counter could have ended, a
    /// quarter of the shortest.
    static void at_once(const char* what) {
        (void)bench().at_most(what, Legs::elapsed(), step(Prescaler::div1) / 4u, "cycles");
    }

    /// `n` steps from a write of CR, whose first may be short.
    static void after_steps(const char* what, uint32_t cycles, uint32_t n) {
        (void)bench().within(what, cycles, (n - 1u) * step(t_step) - slack, n * step(t_step) + slack, "cycles");
    }

    static constexpr Prescaler t_step = Prescaler::div8;

    static void time_out() {
        Wdg::bus_clock(true);
        Legs::begin('t', 1, "three early interrupts recovered from, the fourth left alone");
        Legs::note(0, 0);
        Legs::note(1, 0);
        Legs::note(2, ~uint32_t{0});
        Legs::note(3, 0);
        calls_ = 0;
        Wdg::clear_flag();
        Legs::stage(Wdg::configure(Config{.prescaler = t_step, .early_wakeup = true}) ? 1u : 0u);
        Desk::enable(Wdg::irq());
        mark_ = Desk::cycles();
        Wdg::start();
        Legs::stage(static_cast<uint16_t>(Legs::stage() + (Wdg::enabled() ? 1u : 0u)));
        (void)wait([] { return calls_ == 4u; }, 5u * 64u * step(t_step));
        Legs::wait_for_reset(mark_, 64u * step(t_step));
    }

    static void time_out_boot() {
        put_away();
        if (Legs::leg() == 1u) {
            bench().equals("configured and started", Legs::stage(), 2u, "steps");
            bench().equals("the early interrupt came", Legs::note(0), 4u, "times");
            bench().equals("each time with the counter at 0x40, reported and cleared by isr()", Legs::note(1), 4u, "times");
            after_steps("from a start or a refresh to the interrupt, the shortest", Legs::note(2), 63);
            after_steps("the longest", Legs::note(3), 63);
            (void)bench().within("from the last interrupt to the reset, one step", Legs::elapsed(), step(t_step) - slack,
                                 step(t_step) + slack, "cycles");
            Legs::begin('t', 2, "started low, six steps from the end");
            Legs::stage(Wdg::configure(Config{.prescaler = t_step}) ? 1u : 0u);
            shut();                                 // start() opens it
            const uint32_t t0 = Desk::cycles();
            Wdg::start(0x05);                       // 0x45, the top bit set by the driver
            Legs::wait_for_reset(t0, 64u * step(t_step));
            return;
        }
        bench().equals("configured", Legs::stage(), 1u, "");
        after_steps("from a start at 0x45 to the reset", Legs::elapsed(), 6);
        Legs::end();
    }

    static void windowed() {
        constexpr uint8_t edge = 0x5F;
        constexpr Prescaler p = Prescaler::div8;
        shut();                                     // configure() opens it
        Legs::begin('w', 1, "refreshes inside the window, then one a step above it");
        const auto at = [](uint8_t t) { return wait([t] { return Wdg::counter() == t; }, 80u * step(p)); };
        uint16_t stage = Wdg::configure(Config{.prescaler = p, .window = edge}) ? 1u : 100u;
        Wdg::start();
        for (const uint8_t t : {edge, uint8_t{0x42}, edge}) {
            stage = static_cast<uint16_t>(stage + (at(t) && Wdg::in_window() ? 1u : 100u));
            Wdg::refresh();
            Legs::stage(stage);
        }
        const bool above = at(edge + 1u) && !Wdg::in_window() && Wdg::enabled();
        Legs::stage(static_cast<uint16_t>(stage + (above ? 1u : 100u)));
        const uint32_t t0 = Desk::cycles();
        Wdg::refresh();
        Legs::wait_for_reset(t0, 80u * step(p));
    }
    static void windowed_boot() {
        put_away();
        bench().equals("two refreshes at the window's edge and one near its end were taken", Legs::stage(), 5u, "steps");
        at_once("from a refresh one step above the window to the reset");
        Legs::end();
    }

    static void forced() {
        Wdg::bus_clock(true);
        Legs::begin('f', 1, "force_reset()");
        const uint32_t t0 = Desk::cycles();
        Wdg::force_reset();
        Legs::wait_for_reset(t0, 128u * step(Prescaler::div1));
    }
};

} // namespace brio
