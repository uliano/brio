/*
 * comp_v1_suite.hpp
 *
 * The suite of ST's analog comparator, versions 1 and 2: one source for
 * every chip that carries one and for its model on a PC. Its verdicts hold
 * the driver (brio/st/comp_v1.hpp) and the peripheral against the description
 * of the version and the rules of the manual; no verdict depends on the core
 * that runs it.
 *
 *     using Suite = brio::CompV1Suite<Desk>;
 *     Desk::begin(...);
 *     Suite::letters();
 *     Desk::serve();
 *
 * THE SIGNAL WITH NO WIRE. A comparator's plus input is a pad, and nothing
 * inside the chip drives one. So a letter drives the pad to a rail as an
 * output, then hands it over in analog mode, where its own capacitance holds
 * the rail for longer than the letter takes to look. The 150 nA a data sheet
 * lets a pad leak move its 5 pF by 30 mV in a microsecond: 60 mV in the two
 * before an output is read, against the 300 mV between ground and the lowest
 * threshold, and 1.8 V in the sixty that a blanked pad waits at the supply,
 * 2.7 V above its own. A pad the board itself holds (a pull, another chip) is
 * found first, and its comparator skipped.
 *
 * ONE WIRE, for letter w alone: from the DAC's output to the plus input of
 * the first comparator. The letter looks for it and skips without it. Every
 * other letter passes with the wire in its place.
 *
 * TIME. A letter waits the data sheet's longest start before it reads an
 * output (Comp::start_us, scaler_start_us) and two microseconds after the
 * last change of an input: the propagation is 1.2 us at most in the slow
 * speed.
 *
 * EVERY LETTER sets what it uses and ends with release(), so none depends on
 * the one before. LOCK is never set here: only a reset of the chip would clear
 * it. The model's test does (test/test_st_comp_v1).
 *
 * The DESK, beside what SuiteTools asks:
 *
 *   Legs            a CompLegs<...> of the comparators under test. A leg has
 *                   `Chip`, the comparator's table (CompV1Chip); `input`, the
 *                   plus input used, and `Pad`, that pad's type; and `name`
 *   Pull            the pad verbs' word for a pull: `up`, `down`
 *   blanks          an array of CompBlankSource: the signals this desk can
 *                   force. One entry with a null `force` where it has none
 *   counts_edges    whether an EXTI driver counts the output's edges; then
 *                   watch<Leg>(on) starts from zero or stops, and
 *                   edges<Leg>() gives a CompEdges
 *   shows_output    whether the first leg's COMPx_OUT reaches a pad; then
 *                   output(on) routes it there and output() reads it
 *   wire(code)      the voltage at the far end of the wire, as a code of 4096
 *                   on the supply; false where the desk has no DAC for it
 *   wire_off()      the source put away
 *   dacs            an array of CompDacSource: the DAC channels at the first
 *                   leg's minus input. One entry with a null `set` where there
 *                   is none
 *   vref_min_mv, vref_max_mv, supply_min_mv, supply_max_mv
 *   error_mv        what the crossing may be off by: the comparator's offset,
 *                   the divider's and the DAC's total error
 *   bands           the hysteresis by its code from 1, in millivolts; a zero
 *                   `most` where the data sheet gives no limits
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <type_traits>

#include "st/comp_v1.hpp"
#include "util/print.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename... L>
struct CompLegs {};
template <typename Legs>
struct CompFirstLeg;
template <typename L, typename... Rest>
struct CompFirstLeg<CompLegs<L, Rest...>> {
    using Leg = L;
};

/// A signal that blanks an output: `arm` prepares its source with the signal
/// low, `force` moves it, `drop` puts the source away.
template <typename Blanking>
struct CompBlankSource {
    const char* name;
    Blanking source;
    bool (*arm)();
    void (*force)(bool active);
    void (*drop)();
};

template <typename Negative>
struct CompDacSource {
    const char* name;
    Negative input;
    bool (*set)(uint16_t code);
    void (*drop)();
    /// Whether it is the channel that also feeds the wire.
    bool on_wire = false;
};

struct CompEdges {
    uint32_t rising = 0;
    uint32_t falling = 0;
};
struct CompBand {
    uint32_t least = 0;
    uint32_t most = 0;
};

template <typename Desk>
class CompV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say, Tools::wait, Tools::pause, Tools::settle, Tools::us;

    template <typename Leg>
    using Comp = CompV1<typename Leg::Chip>;

    using First = typename CompFirstLeg<typename Desk::Legs>::Leg;
    using Regs = typename First::Chip::Regs;
    using Csr = typename Regs::Csr;
    using Config = typename Comp<First>::Config;
    using Positive = typename Comp<First>::Positive;
    using Negative = typename Comp<First>::Negative;
    using Hysteresis = typename Comp<First>::Hysteresis;
    using Words = CompV1Words<typename First::Chip>;

    static constexpr bool has_window = CompHasWindow<Regs>;
    static constexpr bool has_scaler = CompHasScaler<Regs>;

    static auto& bench() { return Desk::bench; }

public:
    static void letters() {
        bench().letter('a', "the clock gate, and one register a comparator", &registers);
        bench().letter('b', "settings: written, read back, refused", &settings);
        bench().letter('c', "the four thresholds of the reference, and the polarity", &thresholds);
        bench().letter('d', "the output's edges, counted by its EXTI line", &edges);
        bench().letter('e', "the output on a pad", &output);
        bench().letter('f', "blanking, by every signal the desk can force", &blanking);
        bench().letter('g', "the window: a neighbour's plus input borrowed", &window);
        bench().letter('h', "the DAC as a threshold", &dacs);
        bench().letter('w', "thresholds and hysteresis in millivolts, over the wire", &wired);
    }

private:
    // ---- steps shared by the letters ----------------------------------------------------

    template <typename... L, typename F>
    static void each(CompLegs<L...>, F f) {
        (f.template operator()<L>(), ...);
    }
    template <typename F>
    static void each(F f) {
        each(typename Desk::Legs{}, f);
    }

    /// The pad driven to a rail and let go of, analog again.
    template <typename Leg>
    static void rail(bool high) {
        Leg::Pad::output(high);
        settle();
        Leg::Pad::analog();
        pause(us(2));
    }
    /// Whether nothing but its own pulls moves the pad.
    template <typename Leg>
    static bool free_pad() {
        Leg::Pad::input(Desk::Pull::up);
        settle();
        const bool up = Leg::Pad::read();
        Leg::Pad::input(Desk::Pull::down);
        settle();
        const bool down = Leg::Pad::read();
        Leg::Pad::analog();
        if (!up || down) {
            say(Leg::name, ": the board holds the pad ", up ? "high" : "low");
            bench().skip("the pad is not free");
        }
        return up && !down;
    }

    static Config plain(Positive input, Negative threshold = Negative::vrefint_half) {
        Config c{};
        c.positive = input;
        c.negative = threshold;
        return c;
    }
    /// Set, pads claimed, on, and past its start.
    template <typename Leg>
    static bool start(const Config& c) {
        using X = Comp<Leg>;
        X::init();
        const bool ok = X::claim_inputs(c) && X::configure(c) && X::enable(true);
        pause(us(X::start_us + X::scaler_start_us + 1u));
        return ok;
    }
    static const char* digit(bool v) { return v ? "1" : "0"; }

    // ---- the letters ----------------------------------------------------------------------

    static void registers() {
        each([]<typename Leg>() {
            using X = Comp<Leg>;
            X::init();
            (void)X::release();
            bench().verdict("init() opens the gate, and the register is at its reset value: ", Leg::name,
                            X::bus_clock() && static_cast<uint32_t>(X::regs().CSR) == Csr::reg.reset &&
                                !X::enabled() && !X::locked());
        });
        // Each register is its comparator's own: a different hysteresis and
        // threshold in each, all of them written before the first is read.
        each([]<typename Leg>() {
            Config c = plain(Leg::input, static_cast<Negative>(Comp<Leg>::index % 4u));
            c.hysteresis = static_cast<Hysteresis>(Comp<Leg>::index % (Words::last_hysteresis + 1u));
            (void)Comp<Leg>::configure(c);
        });
        each([]<typename Leg>() {
            using X = Comp<Leg>;
            bench().verdict("each keeps what it was given: ", Leg::name,
                            X::negative() == static_cast<Negative>(X::index % 4u) &&
                                X::hysteresis() == static_cast<Hysteresis>(X::index % (Words::last_hysteresis + 1u)));
        });
        each([]<typename Leg>() {
            using X = Comp<Leg>;
            const bool on = X::enable(true) && X::enabled();
            bench().verdict("release() turns it off, resets the register and leaves the gate open: ", Leg::name,
                            on && X::release() && static_cast<uint32_t>(X::regs().CSR) == Csr::reg.reset &&
                                X::bus_clock());
        });
    }

    /// The register the manual asks for, written from the description's
    /// fields and not through the driver.
    template <typename Chip>
    static uint32_t expected(const Config& c) {
        uint32_t w = static_cast<uint32_t>(c.negative) << 4 | static_cast<uint32_t>(c.positive) << 8 |
                     static_cast<uint32_t>(c.hysteresis) << 16 | (c.inverted ? 1UL << 15 : 0u);
        if constexpr (has_window) {
            w |= (c.window_input ? 1UL << 11 : 0u) | (c.window_output ? 1UL << 14 : 0u) |
                 static_cast<uint32_t>(c.power) << 18 | static_cast<uint32_t>(c.blanking) << 20;
        }
        if constexpr (has_scaler) {
            const uint32_t tap = static_cast<uint32_t>(c.negative);
            w |= Chip::blanking_code(c.blanking) << 19 | (tap <= 3u ? 1UL << 23 : 0u) | (tap <= 2u ? 1UL << 22 : 0u);
        }
        return w;
    }
    template <typename X>
    static bool taken(const Config& c) {
        bool ok = X::config_valid(c) && X::configure(c) && X::enable(true) && X::configure(c);
        // VALUE is the output's, not the setting's.
        ok = ok && (static_cast<uint32_t>(X::regs().CSR) & ~Csr::value.mask) == expected<typename X::Table>(c) &&
             !X::enabled();
        ok = ok && X::positive() == c.positive && X::negative() == c.negative && X::hysteresis() == c.hysteresis &&
             X::inverted() == c.inverted && X::blanking() == c.blanking;
        if constexpr (has_window) {
            ok = ok && X::power() == c.power && X::window_input() == c.window_input &&
                 X::window_output() == c.window_output;
        }
        return ok;
    }
    template <typename X>
    static bool refused(const Config& c) {
        const uint32_t before = static_cast<uint32_t>(X::regs().CSR) & ~Csr::value.mask;
        return !X::config_valid(c) && !X::configure(c) && !X::claim_inputs(c) &&
               (static_cast<uint32_t>(X::regs().CSR) & ~Csr::value.mask) == before;
    }

    static void settings() {
        each([]<typename Leg>() {
            using X = Comp<Leg>;
            X::init();
            (void)X::release();

            bool fits = true;
            uint32_t here = 0, elsewhere = 0;
            for (uint8_t i = 0; i <= Words::last_positive; ++i) {
                const Config c = plain(static_cast<Positive>(i));
                const bool pad = X::positive_pin(c.positive).valid || i == 3u;
                ++(pad ? here : elsewhere);
                fits = fits && (pad ? taken<X>(c) : refused<X>(c));
            }
            for (uint8_t i = 0; i <= Words::last_negative; ++i) {
                const Config c = plain(Leg::input, static_cast<Negative>(i));
                const bool there = Leg::Chip::negative_present(c.negative);
                ++(there ? here : elsewhere);
                fits = fits && (there ? taken<X>(c) : refused<X>(c));
            }
            bench().verdict("every input the part has is taken, and no other: ", Leg::name, fits && here >= 6u);
            say(here, " inputs here, ", elsewhere, " on pads or channels this part has not");

            bool rest = true;
            for (uint8_t i = 0; i <= Words::last_hysteresis; ++i) {
                Config c = plain(Leg::input);
                c.hysteresis = static_cast<Hysteresis>(i);
                c.inverted = (i & 1u) != 0u;
                rest = rest && taken<X>(c);
            }
            if constexpr (has_window) {
                for (uint8_t i = 0; i < 8u; ++i) {
                    Config c = plain(Leg::input);
                    c.power = (i & 1u) != 0u ? CompV1Power::medium_speed : CompV1Power::high_speed;
                    c.window_input = (i & 2u) != 0u;
                    c.window_output = (i & 4u) != 0u;
                    rest = rest && taken<X>(c);
                }
            }
            bench().verdict("hysteresis, polarity and the version's own fields: ", Leg::name, rest);

            bool blanks = true;
            uint32_t codes = 0;
            for (uint32_t code = 0; code <= Csr::blanksel.in(0xFFFF'FFFFu); ++code) {
                Config c = plain(Leg::input);
                c.blanking = Leg::Chip::blanking_from(code);
                blanks = blanks && taken<X>(c);
                codes += X::blanking() != typename X::Blanking{} ? 1u : 0u;
            }
            bench().verdict("every blanking signal it has: ", Leg::name, blanks && codes >= 1u);

            Config wrong = plain(static_cast<Positive>(Words::last_positive + 1u));
            bool no = refused<X>(wrong);
            wrong = plain(Leg::input, static_cast<Negative>(Words::last_negative + 1u));
            no = no && refused<X>(wrong);
            wrong = plain(Leg::input);
            wrong.hysteresis = static_cast<Hysteresis>(Words::last_hysteresis + 1u);
            no = no && refused<X>(wrong);
            wrong = plain(Leg::input);
            wrong.blanking = static_cast<typename X::Blanking>(0x20);
            no = no && refused<X>(wrong);
            if constexpr (has_window) {
                wrong = plain(Leg::input);
                wrong.power = static_cast<CompV1Power>(2);
                no = no && refused<X>(wrong);
            }
            bench().verdict("codes the register has not are refused, and nothing is written: ", Leg::name, no);

            // enable() moves EN alone.
            Config c = plain(Leg::input, Negative::vrefint);
            c.hysteresis = static_cast<Hysteresis>(Words::last_hysteresis);
            c.inverted = true;
            const bool set = X::configure(c);
            const uint32_t off = static_cast<uint32_t>(X::regs().CSR) & ~Csr::value.mask;
            const bool on = X::enable(true) && X::enabled() &&
                            (static_cast<uint32_t>(X::regs().CSR) & ~Csr::value.mask) == (off | 1u);
            const bool back = X::enable(false) && !X::enabled() &&
                              (static_cast<uint32_t>(X::regs().CSR) & ~Csr::value.mask) == off;
            bench().verdict("enable() moves EN and nothing else: ", Leg::name, set && on && back);
            (void)X::release();
        });
    }

    static void thresholds() {
        each([]<typename Leg>() {
            using X = Comp<Leg>;
            if (!free_pad<Leg>()) {
                return;
            }
            bool above = true, below = true;
            for (const Negative tap : {Negative::vrefint_quarter, Negative::vrefint_half,
                                       Negative::vrefint_three_quarters, Negative::vrefint}) {
                const bool ok = start<Leg>(plain(Leg::input, tap));
                rail<Leg>(true);
                above = above && ok && X::value();
                rail<Leg>(false);
                below = below && ok && !X::value();
                (void)X::enable(false);
            }
            bench().verdict("a pad at the supply is above all four parts of VREFINT: ", Leg::name, above);
            bench().verdict("a pad at ground is below them: ", Leg::name, below);

            Config c = plain(Leg::input);
            c.inverted = true;
            const bool ok = start<Leg>(c);
            rail<Leg>(true);
            const bool high = X::value();
            rail<Leg>(false);
            const bool low = X::value();
            if constexpr (has_window) {
                bench().verdict("inverted, VALUE says the opposite: ", Leg::name, ok && !high && low);
            } else {
                // The manual puts this version's VALUE before the polarity,
                // which makes it no proof of the polarity: letters d and e
                // judge that on the output itself.
                bench().verdict("inverted, it is still set and answers: ", Leg::name, ok && high != low);
                say("inverted, VALUE is ", digit(high), " above and ", digit(low), " below");
            }

            (void)X::release();
        });
    }

    static void edges() {
        if constexpr (!Desk::counts_edges) {
            bench().skip("no EXTI driver on this desk to count the edges");
        } else {
            each([]<typename Leg>() {
                using X = Comp<Leg>;
                if (!free_pad<Leg>()) {
                    return;
                }
                constexpr uint32_t trips = 4;
                const bool ok = start<Leg>(plain(Leg::input));
                rail<Leg>(false);
                Desk::template watch<Leg>(true);
                for (uint32_t i = 0; i < trips; ++i) {
                    rail<Leg>(true);
                    rail<Leg>(false);
                }
                CompEdges got = Desk::template edges<Leg>();
                // The pad moves rail to rail in nanoseconds, through the
                // threshold once: an edge a move.
                bench().verdict("four trips of the input, four rising edges and four falling: ", Leg::name,
                                ok && got.rising == trips && got.falling == trips);
                say(got.rising, " rising, ", got.falling, " falling");
                Desk::template watch<Leg>(false);

                Config c = plain(Leg::input);
                c.inverted = true;
                const bool inverted = start<Leg>(c);
                rail<Leg>(false);
                Desk::template watch<Leg>(true);
                rail<Leg>(true);
                got = Desk::template edges<Leg>();
                bench().verdict("inverted, the input's rise is the output's fall: ", Leg::name,
                                inverted && got.rising == 0u && got.falling == 1u);

                (void)X::enable(false);
                settle();
                Desk::template watch<Leg>(true);
                rail<Leg>(false);
                rail<Leg>(true);
                got = Desk::template edges<Leg>();
                bench().verdict("turned off, it raises none: ", Leg::name, got.rising == 0u && got.falling == 0u);
                Desk::template watch<Leg>(false);
                (void)X::release();
            });
        }
    }

    static void output() {
        if constexpr (!Desk::shows_output) {
            bench().skip("the desk routes no output to a pad");
        } else {
            using X = Comp<First>;
            if (!free_pad<First>()) {
                return;
            }
            Desk::output(true);
            bool ok = start<First>(plain(First::input));
            rail<First>(true);
            const bool high = Desk::output();
            rail<First>(false);
            const bool low = Desk::output();
            bench().verdict("the output's pad follows the input", ok && high && !low);
            Config c = plain(First::input);
            c.inverted = true;
            ok = start<First>(c);
            rail<First>(true);
            const bool above = Desk::output();
            rail<First>(false);
            const bool below = Desk::output();
            bench().verdict("and its opposite when inverted", ok && !above && below);
            Desk::output(false);
            (void)X::release();
        }
    }

    /// The output where the blanking shows: VALUE on version 1, the pad on
    /// version 2, whose VALUE comes before it.
    template <typename Leg>
    static constexpr bool sees_blanking = has_window || (Desk::shows_output && std::is_same_v<Leg, First>);
    template <typename Leg>
    static bool blanked_output() {
        if constexpr (has_window) {
            return Comp<Leg>::value();
        } else {
            return Desk::output();
        }
    }

    static void blanking() {
        if constexpr (Desk::blanks[0].force == nullptr) {
            bench().skip("the desk can force no blanking signal");
        } else {
            each([]<typename Leg>() {
                if constexpr (sees_blanking<Leg>) {
                    blanking_of<Leg>();
                } else {
                    Tools::say(Leg::name, ": its output reaches no pad here");
                }
            });
        }
    }
    template <typename Leg>
    static void blanking_of() {
        using X = Comp<Leg>;
        if (!free_pad<Leg>()) {
            return;
        }
        if constexpr (!has_window) {
            Desk::output(true);
        }
        uint32_t tried = 0;
        for (const auto& b : Desk::blanks) {
            Config c = plain(Leg::input);
            c.blanking = b.source;
            if (!X::config_valid(c)) {
                continue;
            }
            ++tried;
            const bool armed = b.arm();
            const bool ok = start<Leg>(c);
            // The comparator runs before the signal rises: on the STM32G0B1 a
            // signal already up when the comparator starts did not blank it.
            rail<Leg>(true);
            const bool before = blanked_output<Leg>();
            b.force(true);
            settle();
            const bool during = blanked_output<Leg>();
            b.force(false);
            settle();
            const bool after = blanked_output<Leg>();
            say(Leg::name, ", ", b.name, ": ", digit(before), " then ", digit(during), " then ", digit(after));
            bench().verdict("the output is held low while the signal is up: ", b.name,
                            armed && ok && before && !during && after);

            const bool plainly = start<Leg>(plain(Leg::input));
            rail<Leg>(true);
            b.force(true);
            settle();
            bench().verdict("and is not where the comparator does not name it: ", b.name,
                            plainly && blanked_output<Leg>());
            b.force(false);
            b.drop();
        }
        if (tried == 0u) {
            say(Leg::name, " takes none of the signals this desk forces");
        }
        if constexpr (!has_window) {
            Desk::output(false);
        }
        (void)X::release();
    }

    static void window() {
        if constexpr (!has_window) {
            bench().skip("this version has no window");
        } else {
            each([]<typename Leg>() {
                each([]<typename Owner>() {
                    if constexpr (Comp<Leg>::window_partner == Comp<Owner>::index) {
                        window_of<Leg, Owner>();
                    }
                });
            });
        }
    }
    /// `Leg` watches the pad `Owner` has chosen, with no pad of its own.
    template <typename Leg, typename Owner>
    static void window_of() {
        if (!free_pad<Owner>()) {
            return;
        }
        Config upper = plain(Owner::input, Negative::vrefint_three_quarters);
        Config lower = plain(Positive::open, Negative::vrefint_quarter);
        lower.window_input = true;
        const bool ok = start<Owner>(upper) && start<Leg>(lower);
        rail<Owner>(true);
        const bool above = Comp<Owner>::value() && Comp<Leg>::value();
        rail<Owner>(false);
        const bool below = !Comp<Owner>::value() && !Comp<Leg>::value();
        say(Leg::name, " on the input of ", Owner::name);
        bench().verdict("one pad, two comparators: both above, both below: ", Leg::name, ok && above && below);

        // Without the window an input left open is no input, and no manual
        // says what VALUE makes of one: printed.
        lower.window_input = false;
        const bool alone = start<Leg>(lower);
        rail<Owner>(true);
        const bool high = Comp<Leg>::value();
        rail<Owner>(false);
        const bool low = Comp<Leg>::value();
        bench().verdict("and it is set without window_input: ", Leg::name, alone);
        say("with its input open VALUE is ", digit(high), " and ", digit(low), " as that pad goes up and down");
        (void)Comp<Leg>::release();
        (void)Comp<Owner>::release();
    }

    static void dacs() {
        if constexpr (Desk::dacs[0].set == nullptr) {
            bench().skip("the desk has no DAC for a threshold");
        } else {
            if (!free_pad<First>()) {
                return;
            }
            for (const auto& d : Desk::dacs) {
                // Half of the supply, more than a volt from either rail.
                const bool set = d.set(2048);
                const bool ok = start<First>(plain(First::input, d.input));
                rail<First>(true);
                const bool high = Comp<First>::value();
                rail<First>(false);
                const bool low = Comp<First>::value();
                bench().verdict("a rail either side of half the supply: ", d.name, set && ok && high && !low);
                d.drop();
            }
            (void)Comp<First>::release();
        }
    }

    // ---- the wire ----------------------------------------------------------------------------

    /// Both rails of the source against the pad's own pulls the other way:
    /// 40 kOhm against an output that gives milliamperes.
    static bool wire_there() {
        using Pad = typename First::Pad;
        if (!Desk::wire(4000)) {
            return false;
        }
        Pad::input(Desk::Pull::down);
        settle();
        const bool high = Pad::read();
        (void)Desk::wire(96);
        Pad::input(Desk::Pull::up);
        settle();
        const bool low = Pad::read();
        Pad::analog();
        return high && !low;
    }
    static void put(uint32_t code) {
        (void)Desk::wire(static_cast<uint16_t>(code));
        pause(us(10));      // the DAC settles in 3 us at most, the comparator in 1.2
    }
    /// The first code, going up from `low`, at which the output is 1, or going
    /// down from `high` at which it is 0; 0 for none in between.
    static uint32_t crossing(bool rising, uint32_t low, uint32_t high) {
        put(rising ? 0u : 4095u);
        settle();
        for (uint32_t i = 0; i <= high - low; ++i) {
            const uint32_t code = rising ? low + i : high - i;
            put(code);
            if (Comp<First>::value() == rising) {
                return i == 0u ? 0u : code;
            }
        }
        return 0;
    }

    static void wired() {
        using X = Comp<First>;
        if (!wire_there()) {
            Desk::wire_off();
            bench().skip("no wire from the DAC's output to the first comparator's plus input");
            return;
        }
        // Each part of VREFINT, by the code of the DAC at which the output
        // rises: the reference at its two ends, the errors of the desk's sum,
        // over the supply at its two ends, and one step of the search.
        uint32_t found[4]{};
        for (uint32_t k = 1; k <= 4u; ++k) {
            const uint32_t least = (Desk::vref_min_mv * k / 4u - Desk::error_mv) * 4096u / Desk::supply_max_mv - 1u;
            const uint32_t most = (Desk::vref_max_mv * k / 4u + Desk::error_mv) * 4096u / Desk::supply_min_mv + 2u;
            const bool ok = start<First>(plain(First::input, static_cast<Negative>(k - 1u)));
            found[k - 1u] = ok ? crossing(true, least > 100u ? least - 100u : 0u, most + 100u) : 0u;
            constexpr const char* name[] = {"a quarter of VREFINT", "half of VREFINT", "three quarters of VREFINT",
                                            "VREFINT"};
            (void)bench().within(name[k - 1u], found[k - 1u], least, most, "of 4096");
        }

        // The hysteresis: the way up against the way down, four times each,
        // against half of VREFINT.
        const uint32_t middle = found[1];
        uint32_t none = 0, widest = 0;
        for (uint8_t h = 0; h <= Words::last_hysteresis; ++h) {
            Config c = plain(First::input);
            c.hysteresis = static_cast<Hysteresis>(h);
            const bool ok = start<First>(c);
            uint32_t up = 0, down = 0;
            bool all = ok && middle > 300u;
            for (uint32_t i = 0; all && i < 4u; ++i) {
                const uint32_t u = crossing(true, middle - 100u, middle + 100u);
                const uint32_t d = crossing(false, middle - 250u, middle + 100u);
                all = u != 0u && d != 0u;
                up += u;
                down += d;
            }
            const uint32_t band = up > down ? (up - down) * Desk::supply_max_mv / 4u / 4096u : 0u;
            say("hysteresis code ", h, ": ", band, " mV");
            bench().verdict("the output crosses in both directions, code ", digit_of(h), all);
            if (h == 0u) {
                none = band;
                continue;
            }
            widest = band;
            const CompBand limit = Desk::bands[h - 1u];
            if (limit.most != 0u) {
                // Two crossings, each found to a step of 0.8 mV, and five
                // times the 0.3 mV of the DAC's noise: 3 mV.
                (void)bench().within("the band the data sheet gives", band, limit.least - 3u, limit.most + 3u, "mV");
            }
        }
        bench().verdict("the widest hysteresis is wider than none", widest > none);

        // A DAC channel inside, 120 codes either side of the wire's level: 97
        // mV, against the comparator's offset and two DACs' errors.
        if constexpr (Desk::dacs[0].set != nullptr) {
            for (const auto& d : Desk::dacs) {
                if (d.on_wire) {
                    continue;   // both inputs would be one voltage
                }
                const bool under = d.set(1880);
                const bool ok = start<First>(plain(First::input, d.input));
                put(2000);
                const bool above = X::value();
                const bool over = d.set(2120);
                settle();
                const bool below = !X::value();
                bench().verdict("the threshold follows the channel's code: ", d.name,
                                under && ok && above && over && below);
                d.drop();
            }
        }

        if constexpr (has_window) {
            window_inside();
        }
        (void)X::release();
        Desk::wire_off();
    }
    /// The pad between the two thresholds, which only the wire can hold.
    static void window_inside()
        requires has_window
    {
        each([]<typename Leg>() {
            if constexpr (Comp<Leg>::window_partner == Comp<First>::index) {
                inside_of<Leg>();
            }
        });
    }
    template <typename Leg>
    static void inside_of() {
        Config upper = plain(First::input, Negative::vrefint_three_quarters);
        upper.window_output = true;
        Config lower = plain(Positive::open, Negative::vrefint_quarter);
        lower.window_input = true;
        bool shown[3]{};
        if constexpr (Desk::shows_output) {
            Desk::output(true);
        }
        bool right = start<First>(upper) && start<Leg>(lower);
        for (uint32_t k = 0; k < 3u; ++k) {
            // An eighth, half and nine eighths of VREFINT.
            constexpr uint32_t eighths[] = {1, 4, 9};
            put((Desk::vref_min_mv + Desk::vref_max_mv) / 2u * eighths[k] / 8u * 4096u / Desk::supply_max_mv);
            settle();
            right = right && Comp<First>::value() == (k == 2u) && Comp<Leg>::value() == (k >= 1u);
            if constexpr (Desk::shows_output) {
                shown[k] = Desk::output();
            }
        }
        bench().verdict("below, inside and above a window: ", Leg::name, right);
        if constexpr (Desk::shows_output) {
            // Judged by nobody: on the STM32G0B1 the bit moved nothing.
            say("with window_output the pad says ", digit(shown[0]), " below, ", digit(shown[1]), " inside, ",
                digit(shown[2]), " above");
            Desk::output(false);
        }
        (void)Comp<Leg>::release();
    }
    static const char* digit_of(uint8_t v) {
        static constexpr const char* text[] = {"0", "1", "2", "3", "4", "5", "6", "7"};
        return text[v & 7u];
    }
};

} // namespace brio
