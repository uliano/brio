/*
 * gpio_v2_suite.hpp
 *
 * The test suite of ST's GPIO port, version 2 (brio/st/gpio_v2.hpp): one set
 * of letters for every chip that carries the block, and for its model on a
 * PC. It judges the driver against the block's description, the manual's
 * (RM0481 chapter 13 and the same chapter of the RM0440, RM0444 and RM0090)
 * and the registers' (brio/st/regs/gpio_v2.hpp), and it judges nothing else:
 * not the core that runs it, not its compiler, not the family's other
 * drivers.
 *
 * THE PADS. Two of them, `near` and `far`, are joined by a jumper and by
 * nothing else; every other pad the suite takes has nothing connected to it,
 * so that no pull of the board's and no other output meets what a letter
 * does. On a PC the jumper is SimPads::join().
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (GpioV2Chip)
 *         using Clock = ...;                 // with its hz
 *         using Sel = GpioV2PinSel<Chip>;
 *         static constexpr Sel near{'C', 6}, far{'A', 3};     // the two ends of a jumper
 *         static constexpr Sel low{'C', 4}, high{'B', 8};     // free, a pin of 0 to 7 and one of 8 to 15
 *         static constexpr char group_port = 'C';             // free pads of one port, two or more
 *         static constexpr uint16_t group = 0x000F;
 *         static constexpr Sel lock{'C', 5};                  // a free pad to freeze until the next
 *                                                             // reset, or Sel{} for none
 *         static uint32_t cycles();          // a counter at Clock::hz
 *         static void idle();                // one turn of a wait with no register in it
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::GpioV2Suite<Desk>;
 *
 * The program calls Suite::note_reset() before anything has configured a
 * pad, first thing in main(), then Suite::letters() once, and drives the
 * bench's menu. No letter needs an interrupt.
 *
 * NO VERDICT DEPENDS ON THE CORE. A wire that a pull moves is read after
 * settle(), many times what the pull needs; everything else is a register
 * read back. What the verbs cost the core is printed and fails nothing.
 */

#pragma once

#include <stdint.h>

#include <array>

#include "st/gpio_v2.hpp"
#include "util/print.hpp"
#include "util/register.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class GpioV2Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say;
    using Tools::settle;

    using C = typename Desk::Chip;
    using Regs = GpioV2Regs;
    using Sel = GpioV2PinSel<C>;
    using Ref = GpioV2PinRef<C>;

    template <Sel sel>
    using PadOf = GpioV2Pin<C, sel.port, sel.pin>;
    using Near = PadOf<Desk::near>;
    using Far = PadOf<Desk::far>;
    using Low = PadOf<Desk::low>;
    using High = PadOf<Desk::high>;
    using Group = GpioV2Port<C, Desk::group_port>;

    static_assert(Desk::low.pin < 8u && Desk::high.pin >= 8u, "one free pad in AFRL and one in AFRH");
    static_assert((Desk::group & (Desk::group - 1u)) != 0u && (Desk::group & ~Group::bonded) == 0u,
                  "the group is two bonded pads or more");

    static constexpr std::array<PinPull, 3> pulls{PinPull::none, PinPull::up, PinPull::down};
    static constexpr std::array<PinSpeed, 4> speeds{PinSpeed::low, PinSpeed::medium, PinSpeed::high,
                                                    PinSpeed::very_high};
    // No wire shows a speed, so its codes are held to the manual here (13.4.3).
    static_assert(static_cast<uint8_t>(PinSpeed::low) == 0u && static_cast<uint8_t>(PinSpeed::medium) == 1u &&
                  static_cast<uint8_t>(PinSpeed::high) == 2u && static_cast<uint8_t>(PinSpeed::very_high) == 3u);
    /// What a verb writes where nothing is asked for: spelled out, not the
    /// driver's own defaults.
    static constexpr PinConfig plain{.pull = PinPull::none, .open_drain = false, .speed = PinSpeed::low};

public:
    GpioV2Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the reset state of every port, as the program found it", reset_state);
        b.letter('b', "what each configuring verb writes, and that it writes nothing else", verbs);
        b.letter('c', "the sixteen alternate function numbers, in both registers", functions);
        b.letter('d', "inputs: a pad walked by its own pulls, and blind in analog mode", inputs);
        b.letter('e', "outputs, over the jumper: push-pull, open drain, the value verbs", outputs);
        b.letter('f', "a set of pads at once, the port's others untouched", masks);
        b.letter('g', "a pin carried by value, and a pin as a dimmer of one step", by_value);
        b.letter('h', "the port's clock: opened by the verbs that need it", port_clock);
        b.letter('k', "the configuration lock: its key, and what it freezes", lock);
        b.letter('p', "what the verbs cost the core, printed", cost);
    }

    /// Look at every port's registers and keep them for letter a.
    static void note_reset() {
        each_port([]<char L>() { found_[index(L)] = look<L>(); });
    }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    /// What a port's registers hold; not IDR, which is the wires'.
    struct Look {
        uint32_t moder = 0, otyper = 0, ospeedr = 0, pupdr = 0, odr = 0, lckr = 0, afrl = 0, afrh = 0;
        uint32_t hslvr = 0;     // 0 on a chip whose port has none
        bool operator==(const Look&) const = default;
    };

    template <char L>
    static Look look() {
        GpioV2Port<C, L>::clock(true);
        auto& r = GpioV2Port<C, L>::regs();
        Look now{r.MODER, r.OTYPER, r.OSPEEDR, r.PUPDR, r.ODR, r.LCKR, r.AFRL, r.AFRH};
        if constexpr (C::has_hslvr) {
            now.hslvr = r.HSLVR;
        }
        return now;
    }
    template <typename P>
    static Look look_at() { return look<P::port_letter>(); }

    static constexpr char last_letter = 'K';
    static constexpr uint8_t index(char letter) { return static_cast<uint8_t>(letter - 'A'); }
    /// `fn` for every port the chip has.
    template <char L = 'A', typename F>
    static void each_port(F fn) {
        if constexpr (C::port_present(L)) {
            fn.template operator()<L>();
        }
        if constexpr (L < last_letter) {
            each_port<static_cast<char>(L + 1)>(fn);
        }
    }

    static constexpr uint32_t put(uint32_t word, uint32_t mask, uint32_t bits) { return (word & ~mask) | (bits & mask); }

    /// What `was` becomes when the pads of `pins` are configured: the
    /// description's arithmetic, against which the driver's writes are held.
    static Look configured(Look was, uint32_t pins, PinMode mode, const PinConfig& cfg,
                           PinFunction fn = PinFunction::af0) {
        for (uint8_t p = 0; p < 16u; ++p) {
            if (((pins >> p) & 1u) == 0u) {
                continue;
            }
            const uint32_t two = 0x3u << (2u * p);
            const uint32_t four = 0xFu << (4u * (p % 8u));
            was.moder = put(was.moder, two, static_cast<uint32_t>(mode) << (2u * p));
            was.otyper = put(was.otyper, 1u << p, cfg.open_drain ? 1u << p : 0u);
            was.ospeedr = put(was.ospeedr, two, static_cast<uint32_t>(cfg.speed) << (2u * p));
            was.pupdr = put(was.pupdr, two,
                            mode == PinMode::analog ? 0u : static_cast<uint32_t>(cfg.pull) << (2u * p));
            if (mode == PinMode::alternate) {
                uint32_t& af = p < 8u ? was.afrl : was.afrh;
                af = put(af, four, static_cast<uint32_t>(fn) << (4u * (p % 8u)));
            }
        }
        return was;
    }

    /// Whether the port holds `want`; the first difference of a letter is said.
    static bool holds(const Look& got, const Look& want) {
        if (got == want) {
            return true;
        }
        if (!told_) {
            told_ = true;
            tell("MODER", got.moder, want.moder);
            tell("OTYPER", got.otyper, want.otyper);
            tell("OSPEEDR", got.ospeedr, want.ospeedr);
            tell("PUPDR", got.pupdr, want.pupdr);
            tell("ODR", got.odr, want.odr);
            tell("LCKR", got.lckr, want.lckr);
            tell("AFRL", got.afrl, want.afrl);
            tell("AFRH", got.afrh, want.afrh);
            tell("HSLVR", got.hslvr, want.hslvr);
        }
        return false;
    }
    static void tell(const char* name, uint32_t got, uint32_t want) {
        if (got != want) {
            say(name, " ", hex(got), " instead of ", hex(want));
        }
    }

    /// Every pad the letters take back to its parked state.
    static void park() {
        GpioV2PinSet<Near, Far, Low, High>::configure(PinMode::analog);
        Group::configure_mask(Desk::group, PinMode::analog, {});
    }

    // =============================================================================
    // a - the reset state (13.4.1 to 13.4.10)
    // =============================================================================

    static void reset_state() {
        auto& b = Desk::bench;
        told_ = false;
        uint8_t ports = 0;
        bool moder = true, speeds_ok = true, pulls_ok = true, zeros = true;
        each_port([&]<char L>() {
            ++ports;
            const Look& got = found_[index(L)];
            constexpr GpioV2Reset want = C::reset_state(L);
            // A pad the package does not bond is not judged.
            uint32_t two = 0, one = C::bonded_pads(L);
            for (uint8_t p = 0; p < 16u; ++p) {
                two |= ((one >> p) & 1u) != 0u ? 0x3u << (2u * p) : 0u;
            }
            const auto same = [&](const char* name, uint32_t value, uint32_t expected) {
                if ((value & two) != (expected & two)) {
                    say("port ", L, " ", name, " ", hex(value), " instead of ", hex(expected));
                    return false;
                }
                return true;
            };
            moder = same("MODER", got.moder, want.moder) && moder;
            speeds_ok = same("OSPEEDR", got.ospeedr, want.ospeedr) && speeds_ok;
            pulls_ok = same("PUPDR", got.pupdr, want.pupdr) && pulls_ok;
            if ((got.otyper & one) != 0u || (got.odr & one) != 0u || got.lckr != 0u || got.afrl != 0u ||
                got.afrh != 0u || got.hslvr != 0u) {
                say("port ", L, ": OTYPER ", hex(got.otyper), " ODR ", hex(got.odr), " LCKR ", hex(got.lckr), " AFRL ",
                    hex(got.afrl), " AFRH ", hex(got.afrh), " HSLVR ", hex(got.hslvr));
                zeros = false;
            }
        });
        say(ports, " ports");
        b.verdict("MODER: each port's value after a reset", moder);
        b.verdict("OSPEEDR: the debug port's pads fast, the rest slow", speeds_ok);
        b.verdict("PUPDR: the debug port's pulls, no other", pulls_ok);
        b.verdict("OTYPER, ODR, LCKR, AFRL, AFRH, and HSLVR where the port has it: zero", zeros);
    }

    // =============================================================================
    // b - the configuring verbs
    // =============================================================================

    static void verbs() {
        verbs_on<Low>(", a pin of 0 to 7");
        verbs_on<High>(", a pin of 8 to 15");
        park();
    }

    /// Each verb of one pin, with every configuration it takes: the pin's
    /// fields as the description has them, every other bit of the port as it
    /// was.
    template <typename P>
    static void verbs_on(const char* which) {
        auto& b = Desk::bench;
        told_ = false;
        bool out = true, fn = true;
        P::release();
        for (const PinSpeed speed : speeds) {
            for (const PinPull pull : pulls) {
                for (const bool open_drain : {false, true}) {
                    const PinConfig cfg{.pull = pull, .open_drain = open_drain, .speed = speed};
                    Look was = look_at<P>();
                    P::output(cfg);
                    out = holds(look_at<P>(), configured(was, P::mask, PinMode::output, cfg)) && out;
                    out = P::is_output() && !P::has_function() && out;
                    was = look_at<P>();
                    P::function(PinFunction::af15, cfg);
                    fn = holds(look_at<P>(), configured(was, P::mask, PinMode::alternate, cfg, PinFunction::af15)) && fn;
                    fn = P::has_function() && !P::is_output() && fn;
                }
            }
        }
        b.verdict("output(): mode, type, speed and pull, nothing else", which, out);
        b.verdict("function(): the same, and its number", which, fn);

        bool level = true;
        for (const bool high : {true, false, true}) {
            P::input();
            Look want = configured(look_at<P>(), P::mask, PinMode::output, plain);
            want.odr = put(want.odr, P::mask, high ? P::mask : 0u);
            P::output(high);
            level = holds(look_at<P>(), want) && P::read_out() == high && level;
        }
        P::clear();
        b.verdict("output(level): the level in ODR too", which, level);

        bool in = true, alone = true;
        for (const PinPull pull : pulls) {
            // From an output with everything set, so each field has to go back.
            P::output({.pull = PinPull::down, .open_drain = true, .speed = PinSpeed::very_high});
            const Look was = look_at<P>();
            P::input(pull);
            in = holds(look_at<P>(), configured(was, P::mask, PinMode::input,
                                                 {.pull = pull, .open_drain = false, .speed = PinSpeed::low})) &&
                 in;
            in = !P::is_output() && !P::has_function() && in;
            for (const PinPull next : pulls) {
                Look want = look_at<P>();
                want.pupdr = put(want.pupdr, 0x3u << (2u * P::pin_number),
                                 static_cast<uint32_t>(next) << (2u * P::pin_number));
                P::pull(next);
                alone = holds(look_at<P>(), want) && alone;
            }
        }
        b.verdict("input(): the pull asked for, push-pull and slow again", which, in);
        b.verdict("pull(): that field alone", which, alone);

        bool away = true;
        for (const bool by_name : {false, true}) {
            P::function(PinFunction::af15, {.pull = PinPull::up, .open_drain = true, .speed = PinSpeed::high});
            const Look was = look_at<P>();
            by_name ? P::release() : P::analog();
            away = holds(look_at<P>(), configured(was, P::mask, PinMode::analog, plain)) && away;
            away = !P::is_output() && !P::has_function() && away;
        }
        b.verdict("analog() and release(): analog, no pull", which, away);
    }

    // =============================================================================
    // c - the alternate functions (13.4.9, 13.4.10)
    // =============================================================================

    template <typename P>
    static bool functions_on() {
        bool ok = true;
        for (uint8_t n = 0; n < 16u; ++n) {
            const uint8_t code = static_cast<uint8_t>((n * 7u + 3u) % 16u);   // every number, neighbours far apart
            const Look was = look_at<P>();
            P::function(static_cast<PinFunction>(code));
            const Look now = look_at<P>();
            ok = holds(now, configured(was, P::mask, PinMode::alternate, plain,
                                       static_cast<PinFunction>(code))) &&
                 ok;
            // Read once more by hand: the number, in the register the pin's half says.
            const uint32_t word = P::pin_number < 8u ? now.afrl : now.afrh;
            ok = ((word >> (4u * (P::pin_number % 8u))) & 0xFu) == code && ok;
        }
        P::release();
        return ok;
    }

    static void functions() {
        auto& b = Desk::bench;
        told_ = false;
        b.verdict("a pin of 0 to 7: the sixteen numbers in AFRL", functions_on<Low>());
        b.verdict("a pin of 8 to 15: the sixteen numbers in AFRH", functions_on<High>());
    }

    // =============================================================================
    // d - inputs (13.3.8, 13.3.11)
    // =============================================================================

    template <typename P>
    static bool walked() {
        bool ok = true;
        for (const PinPull pull : {PinPull::up, PinPull::down, PinPull::up, PinPull::down}) {
            P::input(pull);
            settle();
            const bool level = P::read();
            const bool in_port = (P::P::in() & P::mask) != 0u;
            ok = level == (pull == PinPull::up) && in_port == level && ok;
        }
        P::pull(PinPull::up);
        settle();
        ok = P::read() && ok;
        P::release();
        return ok;
    }

    static void inputs() {
        auto& b = Desk::bench;
        b.verdict("a pad of 0 to 7 follows its own pull, up and down", walked<Low>());
        b.verdict("a pad of 8 to 15 does", walked<High>());

        // One end holds the wire high, the other reads it in the four modes.
        Near::output(true);
        Far::input();
        settle();
        const bool floating = Far::read();
        Far::analog();
        settle();
        const bool blind = !Far::read();
        Far::input();
        settle();
        const bool again = Far::read();
        Near::clear();
        settle();
        b.verdict("an input without a pull reads the wire", floating && again && !Far::read());
        b.verdict("in analog mode it reads 0 on a high wire", blind);
        Far::input(PinPull::up);
        settle();
        b.verdict("an output low wins over a pull-up", !Far::read());
        park();
    }

    // =============================================================================
    // e - outputs (13.3.9)
    // =============================================================================

    static void outputs() {
        auto& b = Desk::bench;
        // Push-pull: it drives both levels against the far end's pulls.
        bool drives = true, own = true;
        for (const bool high : {true, false, true, false}) {
            Far::input(high ? PinPull::down : PinPull::up);
            high ? Near::set() : Near::clear();
            Near::output();
            settle();
            drives = Far::read() == high && drives;
            own = Near::read() == high && Near::read_out() == high && own;
        }
        b.verdict("push-pull: both levels against a pull the other way", drives);
        b.verdict("the pin reads its own pad while it drives it", own);

        // Open drain: a low is driven, a high is left to the wire.
        Near::output(true, {.open_drain = true});
        Far::input(PinPull::down);
        settle();
        const bool let_go = !Far::read() && !Near::read() && Near::read_out();
        Far::input(PinPull::up);
        settle();
        const bool pulled = Far::read() && Near::read();
        Near::clear();
        settle();
        const bool low = !Far::read() && !Near::read();
        b.verdict("open drain: a high is left to the wire's pull", let_go && pulled);
        b.verdict("open drain: a low is driven over the pull-up", low);
        Near::output(true, {.pull = PinPull::up, .open_drain = true});
        Far::input();
        settle();
        const bool by_itself = Far::read();
        b.verdict("open drain with the pin's own pull-up: the wire is high", by_itself);

        // The value verbs, each from both levels.
        Near::output(false);
        Far::input();
        bool verbs = true;
        const auto reads = [&](bool high) {
            settle();
            verbs = Far::read() == high && Near::read_out() == high && verbs;
        };
        Near::set(), reads(true);
        Near::set(), reads(true);
        Near::toggle(), reads(false);
        Near::toggle(), reads(true);
        Near::clear(), reads(false);
        Near::clear(), reads(false);
        Near::toggle(), reads(true);
        b.verdict("set(), clear(), toggle(), from both levels", verbs);

        // The direction the other way round, so each end has been both.
        Near::input();
        Far::output(true);
        settle();
        const bool back = Near::read();
        Far::clear();
        settle();
        b.verdict("the same wire, driven from the other end", back && !Near::read());
        park();
    }

    // =============================================================================
    // f - a set of pads at once (13.4.6, 13.4.7, 13.4.11)
    // =============================================================================

    static void masks() {
        auto& b = Desk::bench;
        told_ = false;
        constexpr uint32_t all = Desk::group;
        constexpr uint32_t some = all & (all - 1u);     // all but the lowest
        constexpr uint32_t one = all & ~some;
        const PinConfig cfg{.pull = PinPull::up, .open_drain = false, .speed = PinSpeed::medium};
        const Look was = look<Desk::group_port>();
        Group::out_clear(all);
        Look want = configured(was, all, PinMode::output, cfg);
        want.odr = put(want.odr, all, 0);
        // The upper half of the word is no pad's: it configures nothing.
        Group::configure_mask(all | (all << 16), PinMode::output, cfg);
        b.verdict("configure_mask(): each pad of the set, no other of the port", holds(look<Desk::group_port>(), want));

        bool data = true, wires = true;
        const auto expect = [&](uint32_t high) {
            want.odr = put(want.odr, all, high);
            data = holds(look<Desk::group_port>(), want) && (Group::out() & all) == high && data;
            settle();
            wires = (Group::in() & all) == high && wires;
        };
        expect(0);
        Group::out_set(some), expect(some);
        Group::out_toggle(all), expect(one);
        Group::out_toggle(one), expect(0);
        Group::out_set(all), expect(all);
        Group::out_clear(one), expect(some);
        Group::out_toggle(some), expect(0);
        // Nor does it set, clear or toggle there.
        Group::out_set(all), expect(all);
        Group::out_set(one | (all << 16)), expect(all);
        Group::out_clear(all), expect(0);
        Group::out_clear(one | (all << 16)), expect(0);
        Group::out_set(all), expect(all);
        Group::out_toggle(one | (all << 16)), expect(some);
        // Both halves of BSRR for one pad: it is set (13.4.7).
        Group::regs().BSRR = all | (all << Regs::Bsrr::reset_pos), expect(all);
        b.verdict("out_set(), out_clear(), out_toggle(): ODR, those pads alone", data);
        b.verdict("the same on the pads", wires);

        // The register and the pads apart: inputs, pulled down under a register
        // of ones. What is read back and toggled is the register.
        const PinConfig down{.pull = PinPull::down, .open_drain = false, .speed = PinSpeed::low};
        Group::configure_mask(all, PinMode::input, down);
        settle();
        bool held = (Group::out() & all) == all && (Group::in() & all) == 0u;
        Group::out_toggle(all);
        held = (Group::out() & all) == 0u && held;
        b.verdict("out() and out_toggle() read the register, not the pads", held);

        // Analog, with a pull asked for: none is written.
        const PinConfig up{.pull = PinPull::up, .open_drain = true, .speed = PinSpeed::low};
        want = configured(look<Desk::group_port>(), all, PinMode::analog, up);
        Group::configure_mask(all | (all << 16), PinMode::analog, up);
        b.verdict("configure_mask() to analog keeps the pull off", holds(look<Desk::group_port>(), want));
        // A set of pins of several ports.
        GpioV2PinSet<Near, Low, High>::configure(PinMode::input, {.pull = PinPull::down});
        settle();
        bool set = !Near::read() && !Low::read() && !High::read();
        GpioV2PinSet<Near, Low, High>::configure(PinMode::input, {.pull = PinPull::up});
        settle();
        set = Near::read() && Low::read() && High::read() && set;
        b.verdict("PinSet: every pin of it, whatever its port", set);
        park();
    }

    // =============================================================================
    // g - by value
    // =============================================================================

    static void by_value() {
        auto& b = Desk::bench;
        const Ref none{};
        none.set();
        none.clear();
        b.verdict("a PinRef made of nothing is not valid, and its edges do nothing", !none.valid());

        Near::output(false);
        Far::input();
        Low::output(true);
        std::array<Ref, 2> held{Near::ref(), Low::ref()};     // as a request carries one, kept in RAM
        held[0].set();
        settle();
        const bool up = Far::read() && Low::read_out();
        held[1].clear();
        const bool apart = Near::read_out() && !Low::read_out();
        held[0].clear();
        settle();
        b.verdict("a pin's PinRef drives that pin, and only it", held[0].valid() && up && apart && !Far::read());

        Near::duty(Near::max);
        settle();
        const bool full = Far::read();
        Near::duty(0);
        settle();
        b.verdict("duty(): full is high, 0 is low", full && !Far::read());

        constexpr bool sel = Desk::near.valid() && !Sel{}.valid() && !Sel{Desk::near.port, 16}.valid() &&
                             !Sel{'Z', 0}.valid();
        b.verdict("PinSel::valid(): a pad of a port the part has", sel);
        park();
    }

    // =============================================================================
    // h - the port's clock (11.4.16)
    // =============================================================================

    static void port_clock() {
        auto& b = Desk::bench;
        using P = typename Low::P;
        bool opened = true;
        const auto after = [&](auto verb) {
            P::clock(false);
            const bool off = !P::clock();
            verb();
            opened = off && P::clock() && opened;
        };
        after([] { Low::input(PinPull::up); });
        after([] { Low::output(); });
        after([] { Low::output(true); });
        const bool level = Low::read_out() && Low::is_output();
        after([] { Low::function(PinFunction::af15); });
        after([] { Low::analog(); });
        after([] { Low::release(); });
        after([] { P::configure_mask(Low::mask, PinMode::input, {}); });
        b.verdict("every configuring verb opens it", opened);
        b.verdict("output(level) before it writes the level", level);
        park();
    }

    // =============================================================================
    // k - the configuration lock (13.3.5, 13.4.8)
    // =============================================================================

    /// The driver has no verb for it: the key is turned by hand.
    static void lock() {
        auto& b = Desk::bench;
        if constexpr (!Desk::lock.valid()) {
            b.skip("the desk gives no pad to freeze until the next reset");
        } else {
            using L = PadOf<Desk::lock>;
            constexpr uint32_t key = Regs::Lckr::lckk.mask;
            auto& lckr = L::P::regs().LCKR;
            told_ = false;
            L::P::clock(true);
            const auto turn = [&](uint32_t first, uint32_t second, uint32_t third) {
                lckr = 0;       // whatever an earlier wrong key left half turned
                lckr = first;
                lckr = second;
                lckr = third;
                // Two reads (RM0440, RM0444): the first is the key's last step,
                // and the STM32H562 answers 0 to it; the second confirms.
                (void)static_cast<uint32_t>(lckr);
                return (static_cast<uint32_t>(lckr) & key) != 0u;
            };
            if ((static_cast<uint32_t>(lckr) & key) == 0u) {
                L::input(PinPull::up);
                const bool wrong = turn(L::mask, key | L::mask, L::mask) ||               // begun without LCKK
                                   turn(key | L::mask, key | L::mask, key | L::mask) ||   // LCKK never 0
                                   turn(key | L::mask, L::mask, L::mask) ||               // nor 1 at the end
                                   turn(key | L::mask, 0, key | L::mask);                 // the pads changed
                L::input(PinPull::down);
                b.verdict("a wrong key locks nothing", !wrong && !L::is_output() &&
                                                           Regs::Pupdr::pad.in(L::pin_number, L::port().PUPDR) == 2u);
                L::output(false, {.pull = PinPull::down, .speed = PinSpeed::medium});
                b.verdict("the key: LCKK reads 1 at the second read", turn(key | L::mask, L::mask, key | L::mask));
            } else {
                b.skip("the lock stands since an earlier run: its key is judged after a reset");
            }

            // A pad locked, then every verb on it: the port holds still but for ODR.
            const Look frozen = look_at<L>();
            bool still = true;
            const auto keeps = [&](bool ok) { still = ok && still; };
            L::input(PinPull::up), keeps(holds(look_at<L>(), frozen));
            L::function(PinFunction::af15, {.open_drain = true, .speed = PinSpeed::very_high}),
                keeps(holds(look_at<L>(), frozen));
            L::analog(), keeps(holds(look_at<L>(), frozen));
            L::pull(PinPull::none), keeps(holds(look_at<L>(), frozen));
            b.verdict("a locked pad's mode, type, speed, pull and number do not move", still);

            lckr = 0;
            lckr = key;
            b.verdict("nor does LCKR", (static_cast<uint32_t>(lckr) & (key | 0xFFFFu)) == (key | L::mask));

            L::set();
            settle();
            const bool high = L::read_out() && L::read();
            L::clear();
            settle();
            b.verdict("its level is still the program's", high && !L::read_out() && !L::read());

            // The port's other pads are as free as they were.
            constexpr uint32_t others = Desk::group & ~L::mask;
            if constexpr (Desk::group_port == L::port_letter && others != 0u) {
                const Look was = look<Desk::group_port>();
                Group::configure_mask(others, PinMode::input, {.pull = PinPull::up});
                b.verdict("a pad of the port that is not locked still moves",
                          holds(look<Desk::group_port>(),
                                configured(was, others, PinMode::input, {.pull = PinPull::up})));
            }
        }
        park();
    }

    // =============================================================================
    // p - the cost, which judges nothing
    // =============================================================================

    /// Cycles of the desk's counter for one call, the counter's own cost taken
    /// off, over a run of calls.
    template <typename F>
    static uint32_t cycles_of(F fn) {
        constexpr uint32_t runs = 64;
        uint32_t t0 = Desk::cycles();
        for (uint32_t i = 0; i < runs; ++i) {
            touch(Low::port().IDR);
        }
        const uint32_t empty = Desk::cycles() - t0;
        t0 = Desk::cycles();
        for (uint32_t i = 0; i < runs; ++i) {
            touch(Low::port().IDR);
            fn();
        }
        const uint32_t full = Desk::cycles() - t0;
        return full > empty ? (full - empty + runs / 2u) / runs : 0u;
    }

    static void cost() {
        Low::output(false);
        const Ref ref = Low::ref();
        say("cycles a call: set() ", cycles_of([] { Low::set(); }), ", clear() ", cycles_of([] { Low::clear(); }),
            ", toggle() ", cycles_of([] { Low::toggle(); }), ", read() ", cycles_of([] { (void)Low::read(); }));
        say("  PinRef::set() ", cycles_of([&] { ref.set(); }), ", output() ", cycles_of([] { Low::output(); }),
            ", function() ", cycles_of([] { Low::function(PinFunction::af15); }), ", input() ",
            cycles_of([] { Low::input(); }));
        Low::output(true);
        Desk::bench.verdict("the pin still answers", Low::read_out() && Low::is_output());
        park();
    }

    static inline std::array<Look, last_letter - 'A' + 1> found_{};
    static inline bool told_ = false;
};

} // namespace brio
