/*
 * harness_suite.hpp (test/st)
 *
 * The suite that checks the wires of a board under test against the board's
 * table (test/st/harness.hpp): whether every jumper is in place, whether two
 * wires touch, whether something holds a pad. It judges no driver. What it
 * finds wrong it names by the pads of the board, and no other suite is worth
 * running before it passes.
 *
 *     struct Desk : brio::Stm32h5Desk {
 *         using Chip = brio::Stm32h5Gpio;
 *         using Nets = brio::Nets;              // the board's, test/st/nets_<family>.hpp
 *     };
 *     using Suite = brio::HarnessSuite<Desk>;
 *
 *     Nets::rest();                             // after Desk::begin()
 *     Suite::letters();
 *     Desk::serve();
 *
 * HOW A WIRE IS WALKED. All the pads are released. One pad pulls its wire low
 * as an open drain, every other listens with its own pull-up on; the same
 * pads listen once before, with nobody pulling, so that a wire something
 * holds is not taken for one that answers. Then the other level: the one pad
 * drives high and the rest of its wire listens with its pull-downs on.
 *
 * NO PAD IS DRIVEN INTO A SHORT. High is driven on a wire only after every
 * pad of it has been seen to rise by nothing but its own pull-up and to fall
 * by its own pull-down: nobody holds it. A wire the table gives to an I2C, or
 * to a resistor of the board, is never driven high. Low is an open drain, and
 * is driven only on a wire that is not held high, or that has a pull-up by
 * the table; a pad that has not brought such a wire down by `fall` lets go.
 *
 * WHAT IT CANNOT TELL. A wire the table says the board holds low reads the same
 * shorted to ground: a pad's pull is weaker than either. Letter b says so on
 * the wire's line.
 *
 * THE I2C'S PULL-UPS may be on the board, on the harness or nowhere, where the
 * pads' own do. So letter d says what it finds, and fails only what no harness
 * has: one line with a pull-up and the other without, or none where the
 * board's table says its own resistors are.
 *
 * TIME. A level is read `slow_rise` after the last change: the pull of a pad,
 * 55 kOhm at most, and a wire of several pads, a jumper each and an
 * instrument's lead, 300 pF, make 17 us, and this is six of them. An output
 * moves the same wire in `fall`, a resistor of 1 kOhm in its way or none.
 *
 * The DESK, beside what SuiteTools asks: `Chip`, the family's table of the
 * GPIO (GpioV2Chip), `Nets`, a Harness, and `bench`.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <utility>

#include "harness.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class HarnessSuite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::us;

    using Gpio = typename Desk::Chip;
    using Table = typename Desk::Nets::Table;

public:
    HarnessSuite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "nobody holds a pad: each follows its own pull", &at_rest);
        b.letter('b', "the jumpers: each wire walked from each of its pads, at both levels", &jumpers);
        b.letter('c', "no wire reaches another, nor a pad that is to be bare", &shorts);
        b.letter('d', "the pull-ups of the I2C", &pull_ups);
        b.letter('e', "the jumpers of one suite alone: in, or out", &own_jumpers);
    }

private:
    static constexpr uint32_t slow_rise = us(100);
    static constexpr uint32_t fall = us(5);

    // ---- the wires, as the jumpers make them --------------------------------------

    /// One wire: a net, or two that share a pad, or one of the board's own.
    struct Wire {
        uint16_t nets = 0;             ///< bit_of() each
        const char* own = nullptr;     ///< its name, where it is none of the ten
        std::array<HarnessPad, 10> pads{};
        uint8_t count = 0;
        BoardPull board = BoardPull::none;

        constexpr void take(const HarnessPads& more) {
            for (const HarnessPad& p : more) {
                bool known = !p.valid();
                for (uint8_t i = 0; i < count; ++i) known = known || pads[i] == p;
                if (!known) pads[count++] = p;
            }
        }
        /// Whether a pull-up off the chip belongs on it.
        constexpr bool may_be_pulled_up() const {
            return (nets & partner::open_drain_nets) != 0u || board == BoardPull::up;
        }
    };
    struct Wires {
        std::array<Wire, partner::net_count + Table::own.size()> at{};
        uint8_t count = 0;
    };
    static constexpr Wires wires = [] {
        Wires w{};
        for (const HarnessNet& r : Table::nets) {
            if (!r.present()) continue;
            uint8_t k = 0;
            while (k < w.count && (w.at[k].nets & bit_of(r.joined)) == 0u) ++k;
            Wire& to = w.at[k];
            w.count = static_cast<uint8_t>(k == w.count ? k + 1u : w.count);
            to.nets = static_cast<uint16_t>(to.nets | bit_of(r.net));
            to.take(r.pads);
            to.board = r.board != BoardPull::none ? r.board : to.board;
        }
        for (const HarnessWire& o : Table::own) {
            if (!o.standing) continue;
            Wire& to = w.at[w.count++];
            to.own = o.name;
            to.take(o.pads);
        }
        return w;
    }();

    /// Every pad on a wire, and after them the bare ones.
    struct Place {
        HarnessPad pad{};
        uint8_t wire = 0xFF;    ///< of `wires`; 0xFF, a bare pad
        bool loaded = false;    ///< a part of the board hangs on it: it may read anything
    };
    static constexpr size_t wired_count = [] {
        size_t n = 0;
        for (uint8_t i = 0; i < wires.count; ++i) n += wires.at[i].count;
        return n;
    }();
    static constexpr size_t count = wired_count + Table::bare.size();
    static constexpr std::array<Place, count> places = [] {
        std::array<Place, count> p{};
        size_t n = 0;
        for (uint8_t i = 0; i < wires.count; ++i) {
            for (uint8_t k = 0; k < wires.at[i].count; ++k) p[n++] = {wires.at[i].pads[k], i, false};
        }
        for (const HarnessBare& b : Table::bare) p[n++] = {b.pad, 0xFF, b.loaded};
        return p;
    }();
    static_assert(count <= 64u, "the pads of a table, a bit each in a word of 64");
    using Set = uint64_t;
    static constexpr Set one(size_t i) { return Set{1} << i; }
    static constexpr Set all = count == 64u ? ~Set{0} : one(count) - 1u;
    static constexpr Set on_wire(uint8_t w) {
        Set s = 0;
        for (size_t i = 0; i < count; ++i) s |= places[i].wire == w ? one(i) : Set{0};
        return s;
    }

    // ---- the pads' verbs, the port chosen as the program runs -----------------------

    static constexpr size_t ports = 11;   // A to K
    static constexpr bool has_port(char port) {
        for (const Place& p : places) {
            if (p.pad.port == port) return true;
        }
        for (const HarnessWire& o : Table::own) {
            for (const HarnessPad& p : o.pads) {
                if (p.port == port) return true;
            }
        }
        return false;
    }
    template <typename F>
    static void on_port(char port, F f) {
        [&]<size_t... i>(std::index_sequence<i...>) {
            (
                [&] {
                    constexpr char letter = static_cast<char>('A' + i);
                    if constexpr (has_port(letter)) {
                        if (port == letter) f.template operator()<GpioV2Port<Gpio, letter>>();
                    }
                }(),
                ...);
        }(std::make_index_sequence<ports>{});
    }
    static constexpr uint32_t mask(HarnessPad p) { return 1UL << p.pin; }

    static void listen(HarnessPad p, PinPull pull) {
        on_port(p.port, [&]<typename Port>() { Port::configure_mask(mask(p), PinMode::input, {.pull = pull}); });
    }
    static void let_go(HarnessPad p) {
        on_port(p.port, [&]<typename Port>() { Port::configure_mask(mask(p), PinMode::analog, {}); });
    }
    static bool read(HarnessPad p) {
        bool level = false;
        on_port(p.port, [&]<typename Port>() { level = (Port::in() & mask(p)) != 0u; });
        return level;
    }
    /// Low by an open drain, which never says high.
    static void pull_low(HarnessPad p) {
        on_port(p.port, [&]<typename Port>() {
            Port::clock(true);   // a store into a port with no clock is lost
            Port::out_clear(mask(p));
            Port::configure_mask(mask(p), PinMode::output, {.open_drain = true});
        });
    }
    /// High by a push-pull output, on a wire known to be nobody's.
    static void drive_high(HarnessPad p) {
        on_port(p.port, [&]<typename Port>() {
            Port::clock(true);
            Port::out_set(mask(p));
            Port::configure_mask(mask(p), PinMode::output, {});
        });
    }

    static void listen_all(Set s, PinPull pull) {
        for (size_t i = 0; i < count; ++i) {
            if ((s & one(i)) != 0u) listen(places[i].pad, pull);
        }
    }
    static Set read_all(Set s) {
        Set high = 0;
        for (size_t i = 0; i < count; ++i) {
            if ((s & one(i)) != 0u && read(places[i].pad)) high |= one(i);
        }
        return high;
    }

    /// A letter leaves every pad released, and begins so: the one before it
    /// may have been another suite's.
    struct Released {
        Released() { all_go(); }
        Released(const Released&) = delete;
        Released& operator=(const Released&) = delete;
        ~Released() { all_go(); }
        static void all_go() {
            for (const Place& p : places) let_go(p.pad);
        }
    };

    // ---- what rests on the pads ----------------------------------------------------

    /// The pads that read high under nothing but their pull-down, and those
    /// that read low under nothing but their pull-up: somebody holds them.
    /// One pad at a time, the rest released, so that a pad is told apart from
    /// the wire it should be on.
    struct Held {
        Set high = 0;
        Set low = 0;
    };
    static Held look() {
        Held h;
        for (size_t i = 0; i < count; ++i) {
            const HarnessPad p = places[i].pad;
            listen(p, PinPull::up);
            pause(slow_rise);
            if (!read(p)) h.low |= one(i);
            listen(p, PinPull::down);
            pause(slow_rise);
            if (read(p)) h.high |= one(i);
            let_go(p);
        }
        return h;
    }

    // ---- the words -----------------------------------------------------------------

    static void put(HarnessPad p) { print(typename Desk::Console{}, 'P', p.port, static_cast<uint32_t>(p.pin)); }
    /// " PB4 PB14", those of `s` in the table's order.
    static void put(Set s) {
        for (size_t i = 0; i < count; ++i) {
            if ((s & one(i)) != 0u) {
                print(typename Desk::Console{}, ' ');
                put(places[i].pad);
            }
        }
    }
    static void put_names(const Wire& w) {
        bool first = true;
        for (uint8_t n = 0; n < partner::net_count; ++n) {
            const Net net = static_cast<Net>(n);
            if ((w.nets & bit_of(net)) != 0u) {
                print(typename Desk::Console{}, first ? "" : " and ", partner::name_of(net));
                first = false;
            }
        }
        if (w.own != nullptr) print(typename Desk::Console{}, w.own);
    }
    static void complain(const char* what, Set pads, const char* rest = "") {
        print(typename Desk::Console{}, "    ", what);
        put(pads);
        print(typename Desk::Console{}, rest, crlf);
    }

    /// A wire's verdict is named after it: "nss and sda: PA15 PB12 PB7".
    class Name {
    public:
        constexpr operator const char*() const { return text_.data(); }
        static constexpr Name of(const Wire& w) {
            Name n;
            for (uint8_t i = 0; i < partner::net_count; ++i) {
                const Net net = static_cast<Net>(i);
                if ((w.nets & bit_of(net)) != 0u) {
                    n.add(n.used_ == 0u ? "" : " and ");
                    n.add(partner::name_of(net));
                }
            }
            if (w.own != nullptr) n.add(w.own);
            n.add(":");
            for (uint8_t i = 0; i < w.count; ++i) {
                n.add(" P");
                n.add(w.pads[i].port);
                if (w.pads[i].pin > 9u) n.add('1');
                n.add(static_cast<char>('0' + w.pads[i].pin % 10u));
            }
            return n;
        }

    private:
        constexpr void add(char c) {
            if (used_ + 1u < text_.size()) text_[used_++] = c;
        }
        constexpr void add(const char* s) {
            while (*s != '\0') add(*s++);
        }
        std::array<char, 80> text_{};
        size_t used_ = 0;
    };
    static constexpr auto names = [] {
        std::array<Name, wires.at.size()> n{};
        for (uint8_t i = 0; i < wires.count; ++i) n[i] = Name::of(wires.at[i]);
        return n;
    }();

    // ---- a: at rest ------------------------------------------------------------------

    static void at_rest() {
        const Released released;
        for (const HarnessNet& r : Table::nets) {
            if (!r.present()) Tools::say("no ", partner::name_of(r.net), " here: ", r.absent);
        }
        const Held h = look();
        for (uint8_t w = 0; w < wires.count; ++w) {
            const Wire& wire = wires.at[w];
            const Set mine = on_wire(w);
            const Set low = wire.board == BoardPull::down ? Set{0} : h.low & mine;
            const Set high = wire.may_be_pulled_up() ? Set{0} : h.high & mine;
            if (low != 0u) complain("held low:", low);
            if (high != 0u) complain("held high:", high);
            Desk::bench.verdict(names[w], low == 0u && high == 0u);
        }
        Set bare = 0;
        for (size_t i = 0; i < count; ++i) bare |= places[i].wire == 0xFFu && !places[i].loaded ? one(i) : Set{0};
        if ((h.low & bare) != 0u) complain("held low, and to be bare:", h.low & bare);
        if ((h.high & bare) != 0u) complain("held high, and to be bare:", h.high & bare);
        Desk::bench.verdict("the pads that are to be bare", ((h.low | h.high) & bare) == 0u);
    }

    // ---- b: the jumpers ----------------------------------------------------------------

    /// Pad `i` brings its wire low: which of `others` go low with it that were
    /// high without it. They keep their pull-ups. `heard` is what was high.
    static Set follow_low(size_t i, Set others, Set& heard, bool& driven) {
        const HarnessPad p = places[i].pad;
        listen_all(others, PinPull::up);
        let_go(p);
        pause(slow_rise);
        heard = read_all(others);
        pull_low(p);
        pause(fall);
        driven = !read(p);
        const Set low = driven ? heard & ~read_all(others) : Set{0};
        let_go(p);
        return low;
    }
    /// Pad `i` drives its wire high: which of `others` go high with it that
    /// were low without it, their pull-downs on.
    static Set follow_high(size_t i, Set others) {
        const HarnessPad p = places[i].pad;
        listen_all(others, PinPull::down);
        pause(slow_rise);
        const Set quiet = ~read_all(others) & others;
        drive_high(p);
        pause(slow_rise);
        const Set high = quiet & read_all(others);
        let_go(p);
        return high;
    }

    static void jumpers() {
        const Released released;
        const Held h = look();
        for (uint8_t w = 0; w < wires.count; ++w) {
            const Wire& wire = wires.at[w];
            const Set mine = on_wire(w);
            if (wire.count < 2u) {
                continue;
            }
            const bool leans = wire.board == BoardPull::down && (h.low & mine) != 0u;
            const bool stuck = (!wire.may_be_pulled_up() && (h.high & mine) != 0u) || (!leans && (h.low & mine) != 0u);
            bool whole = true;
            if (leans) {
                // The board's resistor holds the wire low, and a pad at the
                // other end of a jumper feels it: one that does not is off.
                whole = (h.low & mine) == mine;
                if (!whole) complain("not on the wire the board holds low:", mine & ~h.low);
                Tools::say("held low, as the table says: a short to ground reads the same");
            } else if (stuck) {
                complain("held, so not walked:", (h.high | h.low) & mine);
                whole = false;
            } else {
                const bool both_levels = !wire.may_be_pulled_up();
                whole = walk(mine, both_levels);
            }
            Desk::bench.verdict(names[w], whole);
        }
    }
    /// From every pad of a wire to every other. A pair counts as joined where
    /// it is at every level walked; the parts a wire falls into are named.
    static bool walk(Set mine, bool both_levels) {
        bool whole = true;
        Set left = mine;
        Set first = 0;
        for (size_t i = 0; i < count; ++i) {
            if ((mine & one(i)) == 0u) continue;
            const Set others = mine & ~one(i);
            Set heard = 0;
            bool driven = false;
            Set joined = follow_low(i, others, heard, driven);
            if (!driven) {
                complain("held high, more than a pull-up holds:", one(i));
            }
            if (both_levels) {
                const Set high = follow_high(i, others);
                if ((joined & ~high) != 0u) complain("follow low and not high:", joined & ~high);
                joined &= high;
            }
            for (size_t k = 0; k < count; ++k) {
                if ((others & one(k)) != 0u) let_go(places[k].pad);
            }
            whole = whole && driven && joined == others;
            const Set part = joined | one(i);
            if ((left & one(i)) != 0u && part != mine) {
                complain(first == 0u ? "one end:" : "apart from it:", part);
                first = part;
                left &= ~part;
            }
        }
        if (!whole) Tools::say("a jumper is missing, or has come out");
        return whole;
    }

    // ---- c: two wires that touch -------------------------------------------------------

    static void shorts() {
        const Released released;
        const Held h = look();
        for (uint8_t w = 0; w < wires.count; ++w) {
            const Wire& wire = wires.at[w];
            const Set mine = on_wire(w);
            bool alone = true;
            for (size_t i = 0; i < count; ++i) {
                if ((mine & one(i)) == 0u) continue;
                if (!wire.may_be_pulled_up() && (h.high & one(i)) != 0u) {
                    complain("held high, so not walked:", one(i));
                    alone = false;
                    continue;
                }
                Set others = all & ~mine;
                Set heard = 0;
                bool driven = false;
                const Set touched = follow_low(i, others, heard, driven);
                for (size_t k = 0; k < count; ++k) {
                    if ((touched & one(k)) == 0u) continue;
                    print(typename Desk::Console{}, "    ");
                    put(places[i].pad);
                    print(typename Desk::Console{}, " reaches ");
                    put(places[k].pad);
                    print(typename Desk::Console{}, ", ");
                    if (places[k].wire == 0xFFu) {
                        print(typename Desk::Console{}, "which is to be bare", crlf);
                    } else {
                        print(typename Desk::Console{}, "on ");
                        put_names(wires.at[places[k].wire]);
                        print(typename Desk::Console{}, crlf);
                    }
                }
                alone = alone && touched == 0u && driven;
            }
            Desk::bench.verdict(names[w], alone);
        }
        // And the bare pads among themselves. One that is held is letter a's.
        Set bare = 0;
        for (size_t i = 0; i < count; ++i) bare |= places[i].wire == 0xFFu ? one(i) : Set{0};
        bool apart = true;
        for (size_t i = 0; i < count; ++i) {
            if ((bare & one(i)) == 0u || places[i].loaded || ((h.high | h.low) & one(i)) != 0u) continue;
            Set heard = 0;
            bool driven = false;
            const Set touched = follow_low(i, bare & ~one(i), heard, driven);
            if (touched != 0u) complain("to be bare, and it touches:", one(i) | touched);
            apart = apart && touched == 0u && driven;
        }
        Desk::bench.verdict("the pads that are to be bare", apart);
        // A pad already low says nothing when another pulls low: its wire, and
        // the one that holds it, are told by letter a.
        Set deaf = 0;
        for (size_t i = 0; i < count; ++i) {
            const bool expected = places[i].loaded || (places[i].wire != 0xFFu && wires.at[places[i].wire].board == BoardPull::down);
            deaf |= !expected && (h.low & one(i)) != 0u ? one(i) : Set{0};
        }
        if (deaf != 0u) complain("held low, so a wire that reaches them goes unseen:", deaf);
        Desk::bench.verdict("every pad could answer", deaf == 0u);
    }

    // ---- d: the I2C's pull-ups -----------------------------------------------------------

    static void pull_ups() {
        if constexpr (!Desk::Nets::has(Net::scl) || !Desk::Nets::has(Net::sda)) {
            Desk::bench.skip("no I2C on this board");
        } else {
            const Released released;
            const auto pulled = [](Net n) {
                const HarnessPad p = Desk::Nets::Rules::row(n).pads[0];
                listen(p, PinPull::down);
                pause(slow_rise);
                const bool up = read(p);
                let_go(p);
                Tools::say(partner::name_of(n), up ? ": a pull-up holds it" : ": no pull-up but the pads' own");
                return up;
            };
            const bool scl = pulled(Net::scl);
            const bool sda = pulled(Net::sda);
            constexpr bool stated = Desk::Nets::Rules::row(Net::scl).board == BoardPull::up;
            if (!scl && !sda && !stated) {
                Desk::bench.skip("the bus is raised by its pads: 100 kHz and no more");
            } else {
                Desk::bench.verdict("a pull-up on scl", scl);
                Desk::bench.verdict("  and on sda", sda);
            }
        }
    }

    // ---- e: what is put in for one suite ---------------------------------------------------

    static void own_jumpers() {
        const Released released;
        bool any = false;
        for (const HarnessWire& o : Table::own) {
            if (o.standing) continue;
            any = true;
            uint8_t joined = 0;
            bool held = false;
            const uint8_t ends = pads_in(o.pads);
            for (uint8_t k = 1; k < ends; ++k) {
                // With the jumper out this is a pad of another wire: looked at
                // before it is pulled low, with nothing else on it.
                let_go(o.pads[0]);
                listen(o.pads[k], PinPull::down);
                pause(slow_rise);
                const bool high = read(o.pads[k]);
                let_go(o.pads[k]);
                if (high) {
                    print(typename Desk::Console{}, "    held high, so not pulled low: ");
                    put(o.pads[k]);
                    print(typename Desk::Console{}, crlf);
                    held = true;
                    continue;
                }
                listen(o.pads[0], PinPull::up);
                pause(slow_rise);
                const bool free = read(o.pads[0]);
                pull_low(o.pads[k]);
                pause(fall);
                joined = static_cast<uint8_t>(joined + (free && !read(o.pads[0]) ? 1u : 0u));
                let_go(o.pads[k]);
            }
            let_go(o.pads[0]);
            print(typename Desk::Console{}, "    for ", o.suite, ", ", o.name, ":");
            for (uint8_t k = 0; k < ends; ++k) {
                print(typename Desk::Console{}, ' ');
                put(o.pads[k]);
            }
            print(typename Desk::Console{}, joined == 0u ? ", out" : joined + 1u == ends ? ", in" : ", in part", crlf);
            Desk::bench.verdict("whole, or out", !held && (joined == 0u || joined + 1u == ends));
        }
        if (!any) {
            Desk::bench.skip("this board has none");
        }
    }
};

} // namespace brio
