/*
 * harness.hpp (test/st)
 *
 * The wires of a board under test, stated once. Every suite of test/st/ that
 * needs a wire finds it among ten nets with the same ten names on every
 * board (partner::Net, test/partner/net_names.hpp, the names the harness's
 * far end uses too). Which pads a net has on a board is the board's table,
 * in test/st/nets_<family>.hpp, and nowhere else: a program names a net and
 * an end of it, never a pad.
 *
 *     #include "../../../test/st/desk_stm32h5.hpp"
 *     #include "../../../test/st/nets_stm32h5.hpp"
 *
 *     using brio::Net;
 *     static constexpr PinSel near_cts = Nets::near(Net::cts_rts, PinFunction::af7);
 *     static constexpr PinSel dc = Nets::bare('B', 0);
 *
 * NEAR AND FAR. A net's first pad is its near end, the pad of the first of
 * the two instances a suite joins (the host, the transmitter of `tx_rx`, the
 * receiver of `rx_tx`); the second is its far end. A net may have more pads,
 * `third` and `fourth`, where the timers or an analog input want one the
 * first two have not. A suite drives a net from one pad at a time, and what
 * it does not use rest() has released, so that the pads left over are loads
 * and no more.
 *
 * WHAT A TABLE SAYS, and the compiler holds it to it (Harness below):
 *
 *   nets    all ten, in the order of partner::Net. One the board has no use
 *           for is there with the reason, `no_net()`. Two that share a pad,
 *           and so are one wire, say so: `joined`
 *   own     wires that are none of the ten, each with the suite it is for:
 *           `standing` beside the ten, or put in for that suite alone
 *   bare    the pads a suite wants with no wire on them, each with its use
 *   fixed   the pads the board itself has taken: its console, its debug
 *           port, its crystals, its USB, its LED and keys
 *
 * The alternate function is the program's to say, for one pad has several;
 * the chip's own tables refuse the one a pad has not got, where they know.
 *
 * test/st/harness_suite.hpp is the suite that checks the wires themselves.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <concepts>
#include <utility>

#include "../partner/net_names.hpp"
#include "st/gpio_v2.hpp"

namespace brio {

using partner::Net;

/// A pad by its port's letter and its number; a default-made one is no pad.
struct HarnessPad {
    char port = 0;
    uint8_t pin = 0;

    constexpr bool valid() const { return port != 0; }
    constexpr bool operator==(const HarnessPad&) const = default;
};

/// The pads of a wire, the unused ones last and not valid.
using HarnessPads = std::array<HarnessPad, 5>;

/// Which pad of a wire, by the order of the table.
enum class WireEnd : uint8_t { near, far, third, fourth, fifth };

/// What a resistor of the board does to a wire.
enum class BoardPull : uint8_t { none, up, down };

struct HarnessNet {
    Net net = Net::sck;
    HarnessPads pads{};
    /// Why the board has no such net; null where it has.
    const char* absent = nullptr;
    BoardPull board = BoardPull::none;
    /// The net this one shares a pad with; itself where there is none.
    Net joined = net;

    constexpr bool present() const { return pads[0].valid(); }
};

/// A wire that is none of the ten.
struct HarnessWire {
    const char* name = "";
    const char* suite = "";   ///< the suite it is for
    HarnessPads pads{};
    bool standing = false;    ///< in place together with the ten nets
};

struct HarnessBare {
    HarnessPad pad{};
    const char* use = "";
    /// Whether a part of the board hangs on the pad (an LED, a resistor), so
    /// that it need not follow its own pull.
    bool loaded = false;
};

struct HarnessFixed {
    HarnessPad pad{};
    const char* what = "";
};

/// The rows of a table, in the words it is read with.
constexpr HarnessNet net_of(Net n, HarnessPad near, HarnessPad far = {}, HarnessPad third = {}, HarnessPad fourth = {},
                            HarnessPad fifth = {}) {
    return {.net = n, .pads = {near, far, third, fourth, fifth}};
}
constexpr HarnessNet no_net(Net n, const char* why) { return {.net = n, .absent = why}; }
constexpr HarnessNet joined_to(Net other, HarnessNet row) {
    row.joined = other;
    return row;
}
constexpr HarnessNet pulled_by_board(BoardPull to, HarnessNet row) {
    row.board = to;
    return row;
}

// ---- the concept -------------------------------------------------------------------

template <typename T>
concept HarnessTable = requires {
    { T::board } -> std::convertible_to<const char*>;
    { T::nets } -> std::convertible_to<std::array<HarnessNet, partner::net_count>>;
    { T::own.size() } -> std::convertible_to<size_t>;
    { T::own[0] } -> std::convertible_to<HarnessWire>;
    { T::bare.size() } -> std::convertible_to<size_t>;
    { T::bare[0] } -> std::convertible_to<HarnessBare>;
    { T::fixed.size() } -> std::convertible_to<size_t>;
    { T::fixed[0] } -> std::convertible_to<HarnessFixed>;
};

constexpr bool has_pad(const HarnessPads& pads, HarnessPad p) {
    for (const HarnessPad& q : pads) {
        if (q.valid() && q == p) return true;
    }
    return false;
}
constexpr bool share_a_pad(const HarnessPads& a, const HarnessPads& b) {
    for (const HarnessPad& p : a) {
        if (p.valid() && has_pad(b, p)) return true;
    }
    return false;
}
constexpr uint8_t pads_in(const HarnessPads& pads) {
    uint8_t n = 0;
    for (const HarnessPad& p : pads) n = static_cast<uint8_t>(n + (p.valid() ? 1u : 0u));
    return n;
}

/// The rules every board's table keeps, one function for each, so that a
/// table that breaks one is refused in that rule's words.
template <HarnessTable T>
struct HarnessRules {
    HarnessRules() = delete;

    static constexpr const HarnessNet& row(Net n) { return T::nets[partner::number(n)]; }

    static consteval bool every_net_is_said() {
        for (uint8_t i = 0; i < partner::net_count; ++i) {
            const HarnessNet& r = T::nets[i];
            if (partner::number(r.net) != i || r.present() == (r.absent != nullptr)) return false;
        }
        return true;
    }

    template <typename F>
    static consteval bool every_wire(F ok) {
        for (const HarnessNet& r : T::nets) {
            if (!ok(r.pads)) return false;
        }
        for (const HarnessWire& w : T::own) {
            if (!ok(w.pads)) return false;
        }
        return true;
    }
    /// The unused places last, and no pad twice in one wire.
    static consteval bool wires_are_whole() {
        return every_wire([](const HarnessPads& pads) {
            for (size_t i = 0; i < pads.size(); ++i) {
                if (!pads[i].valid()) {
                    for (size_t k = i; k < pads.size(); ++k) {
                        if (pads[k].valid()) return false;
                    }
                    return true;
                }
                for (size_t k = 0; k < i; ++k) {
                    if (pads[k] == pads[i]) return false;
                }
            }
            return true;
        });
    }
    /// Every pad is the package's.
    template <typename Gpio>
    static consteval bool pads_are_bonded() {
        const auto bonded = [](HarnessPad p) {
            return !p.valid() || (Gpio::port_present(p.port) && p.pin < 16u && ((Gpio::bonded_pads(p.port) >> p.pin) & 1u) != 0u);
        };
        for (const HarnessBare& b : T::bare) {
            if (!b.pad.valid() || !bonded(b.pad)) return false;
        }
        for (const HarnessFixed& f : T::fixed) {
            if (!f.pad.valid() || !bonded(f.pad)) return false;
        }
        return every_wire([bonded](const HarnessPads& pads) {
            for (const HarnessPad& p : pads) {
                if (!bonded(p)) return false;
            }
            return true;
        });
    }
    /// Two nets share a pad exactly where the second of them says it is
    /// joined to the first, and a wire of its own that stands shares none.
    static consteval bool joins_are_said() {
        for (uint8_t i = 0; i < partner::net_count; ++i) {
            const HarnessNet& b = T::nets[i];
            if (partner::number(b.joined) > i) return false;
            for (uint8_t k = 0; k < i; ++k) {
                const bool shared = share_a_pad(T::nets[k].pads, b.pads);
                if (shared != (partner::number(b.joined) == k)) return false;
            }
        }
        for (size_t i = 0; i < T::own.size(); ++i) {
            if (!T::own[i].standing) continue;
            for (const HarnessNet& r : T::nets) {
                if (share_a_pad(r.pads, T::own[i].pads)) return false;
            }
            for (size_t k = 0; k < i; ++k) {
                if (T::own[k].standing && share_a_pad(T::own[k].pads, T::own[i].pads)) return false;
            }
        }
        return true;
    }
    /// What one suite calls two lines is never one wire: the four of an SPI
    /// and its ready line, the two of an I2C, the three of a serial link.
    static consteval bool lines_are_apart() {
        const auto suite_of = [](uint8_t net) {
            return net <= partner::number(Net::rdy) ? 0 : net <= partner::number(Net::sda) ? 1 : 2;
        };
        for (uint8_t i = 0; i < partner::net_count; ++i) {
            for (uint8_t k = 0; k < i; ++k) {
                if (suite_of(i) == suite_of(k) && share_a_pad(T::nets[i].pads, T::nets[k].pads)) return false;
            }
        }
        return true;
    }
    static consteval bool on_a_standing_wire(HarnessPad p) {
        for (const HarnessNet& r : T::nets) {
            if (has_pad(r.pads, p)) return true;
        }
        for (const HarnessWire& w : T::own) {
            if (w.standing && has_pad(w.pads, p)) return true;
        }
        return false;
    }
    static consteval bool fixed_pads_are_left_alone() {
        for (const HarnessFixed& f : T::fixed) {
            if (on_a_standing_wire(f.pad)) return false;
        }
        return true;
    }
    static consteval bool bare_pads_are_bare() {
        for (size_t i = 0; i < T::bare.size(); ++i) {
            if (on_a_standing_wire(T::bare[i].pad)) return false;
            for (const HarnessFixed& f : T::fixed) {
                if (f.pad == T::bare[i].pad) return false;
            }
            for (size_t k = 0; k < i; ++k) {
                if (T::bare[k].pad == T::bare[i].pad) return false;
            }
        }
        return true;
    }
};

// ---- what a program writes ---------------------------------------------------------

/// Not defined, and not constexpr: a pad asked for that the table does not
/// give ends the compilation with this name in the message.
void the_boards_table_has_no_such_pad();

/// A board's wires: its table `T`, held to the rules, over the family's table
/// of the GPIO (Stm32h5Gpio and its siblings).
template <HarnessTable T, GpioV2Chip Gpio>
struct Harness {
    using Table = T;
    using Rules = HarnessRules<T>;
    using PinSel = GpioV2PinSel<Gpio>;

    static_assert(Rules::every_net_is_said(), "a board's table: the ten nets in their order, each with pads or a reason");
    static_assert(Rules::wires_are_whole(), "a board's table: a wire with a hole in its pads, or a pad twice");
    static_assert(Rules::template pads_are_bonded<Gpio>(), "a board's table: a pad the package has not got");
    static_assert(Rules::joins_are_said(), "a board's table: two wires share a pad and do not say so");
    static_assert(Rules::lines_are_apart(), "a board's table: two lines of one suite on one wire");
    static_assert(Rules::fixed_pads_are_left_alone(), "a board's table: a wire on a pad the board has taken");
    static_assert(Rules::bare_pads_are_bare(), "a board's table: a bare pad that is on a wire, or taken, or twice");

    Harness() = delete;

    /// The pin of a pad below, for a verb: `Nets::PinOf<Nets::bare('A', 4)>`.
    template <PinSel sel>
    using PinOf = GpioV2Pin<Gpio, sel.port, sel.pin>;

    static consteval bool has(Net n) { return Rules::row(n).present(); }

    // ---- the ends of a net ------------------------------------------------------

    static consteval PinSel pad(Net n, WireEnd end, PinFunction function = PinFunction::af0) {
        return sel(Rules::row(n).pads[static_cast<uint8_t>(end)], function);
    }
    static consteval PinSel near(Net n, PinFunction f = PinFunction::af0) { return pad(n, WireEnd::near, f); }
    static consteval PinSel far(Net n, PinFunction f = PinFunction::af0) { return pad(n, WireEnd::far, f); }
    static consteval PinSel third(Net n, PinFunction f = PinFunction::af0) { return pad(n, WireEnd::third, f); }
    static consteval PinSel fourth(Net n, PinFunction f = PinFunction::af0) { return pad(n, WireEnd::fourth, f); }

    // ---- the pads that are on none ----------------------------------------------

    /// An end of a wire of the board's own, by the name the table gives it.
    static consteval PinSel own(const char* name, WireEnd end, PinFunction function = PinFunction::af0) {
        for (const HarnessWire& w : T::own) {
            if (same(w.name, name)) return sel(w.pads[static_cast<uint8_t>(end)], function);
        }
        the_boards_table_has_no_such_pad();
        return {};
    }
    /// A pad the table keeps free of wires.
    static consteval PinSel bare(char port, uint8_t pin, PinFunction function = PinFunction::af0) {
        for (const HarnessBare& b : T::bare) {
            if (b.pad == HarnessPad{port, pin}) return sel(b.pad, function);
        }
        the_boards_table_has_no_such_pad();
        return {};
    }
    /// Some of them on one port, as the mask its registers take.
    static consteval uint16_t bare_set(char port, auto... pins) {
        return static_cast<uint16_t>((0u | ... | (1u << bare(port, static_cast<uint8_t>(pins)).pin)));
    }

    /// A pad a suite uses with no wire, where one board of the family has it on
    /// a net and another bare: on the net, its other pads are released.
    static consteval PinSel alone(char port, uint8_t pin, PinFunction function = PinFunction::af0) {
        const HarnessPad p{port, pin};
        for (const HarnessNet& r : T::nets) {
            if (has_pad(r.pads, p)) return sel(p, function);
        }
        return bare(port, pin, function);
    }
    /// An end of a net, and a bare pad, on a board that may not have it: no pad
    /// then.
    static consteval PinSel pad_or_none(Net n, WireEnd end, PinFunction function = PinFunction::af0) {
        const HarnessPad p = Rules::row(n).pads[static_cast<uint8_t>(end)];
        return p.valid() ? PinSel{p.port, p.pin, function} : PinSel{};
    }
    static consteval PinSel bare_or_none(char port, uint8_t pin, PinFunction function = PinFunction::af0) {
        for (const HarnessBare& b : T::bare) {
            if (b.pad == HarnessPad{port, pin}) return sel(b.pad, function);
        }
        return {};
    }

    // ---- at the start of a program ----------------------------------------------

    /// Every pad of every wire let go of: analog, no pull. Out of a reset some
    /// are not: the debug port pulls on PA15 and PB4, and a Type-C pull-down
    /// stands on others, which releasing takes off. Main context, before the
    /// suite configures a pad.
    static void rest() {
        [&]<size_t... i>(std::index_sequence<i...>) { (rest_port<static_cast<char>('A' + i)>(), ...); }(
            std::make_index_sequence<letters>{});
    }

private:
    static constexpr size_t letters = 11;   // ports A to K

    static consteval PinSel sel(HarnessPad p, PinFunction function) {
        if (!p.valid()) {
            the_boards_table_has_no_such_pad();
        }
        return {p.port, p.pin, function};
    }
    static consteval bool same(const char* a, const char* b) {
        while (*a != '\0' && *a == *b) {
            ++a;
            ++b;
        }
        return *a == *b;
    }
    static consteval uint16_t wired_pads(char port) {
        uint16_t mask = 0;
        const auto take = [&mask, port](const HarnessPads& pads) {
            for (const HarnessPad& p : pads) {
                if (p.valid() && p.port == port) mask = static_cast<uint16_t>(mask | (1u << p.pin));
            }
        };
        for (const HarnessNet& r : T::nets) take(r.pads);
        for (const HarnessWire& w : T::own) {
            if (w.standing) take(w.pads);
        }
        return mask;
    }
    template <char port>
    static void rest_port() {
        constexpr uint16_t mask = wired_pads(port);
        if constexpr (mask != 0u) {
            GpioV2Port<Gpio, port>::configure_mask(mask, PinMode::analog, {});
        }
    }
};

} // namespace brio
