// The lines between the harness's partner and those who ask it: a PC over
// USB, or the board under test over its own console. Text only, no hardware
// and no memory but the caller's; both ends read and write with this file.
//
//     @fault watch=sck+ count=4 hold=nss level=1 time=2000
//     @ok role=fault for=2000000000
//     @drive net=sck level=1
//     @no sck is driven by spi-host
//
// THE GRAMMAR. A line for or from the partner begins with '@', in its first
// column, and is at most 240 characters with it; every other line on the same
// wire is somebody else's and is passed over. After the '@' a verb, then
// fields `name=value` between spaces, in any order, each name once. Verbs and
// names are small letters, digits, '-' and '_'. A value is one of these:
//
//     a number         decimal, or hexadecimal after 0x; `off` alone may be negative
//     a time           in nanoseconds
//     a rate           in hertz
//     a net            by its name: sck miso mosi nss rdy scl sda tx_rx rx_tx cts_rts
//     an edge          a net and '+' for its rise or '-' for its fall: nss-
//     a list           hexadecimal numbers between commas: 1ff,0,a5
//
// THE ANSWER is one line. `@ok` with fields: done, and for a command that
// arms a role, armed when the line leaves. `@no` and a reason in words:
// nothing was done, and where the verb is one that arms a role, that role is
// let go of, whatever was wrong with the rest of the line. After three kinds
// of `@no` everything stands as it stood: to a line that was spoiled, too long
// or with a character no text has, for nobody can say whose it was; to one
// whose verb is not known; and to a verb that arms nothing, `@drive` and
// `@pull` among them, whose nets held before stay held.
//
// A LINE HAS NO CHECKSUM. A character gone wrong gives an unknown word, which
// is refused, or another number, net or level. The worst of those is a net
// held against the board's output, and what bounds that is not the line: the
// harness's series resistors bound the current, and every arming command's
// `for` bounds the time. The answer to an arming command says the values it
// came to, for an asker that wants to compare.

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <concepts>
#include <optional>
#include <span>
#include <string_view>

#include "net_names.hpp"

namespace partner {

/// Characters of a line, its '@' among them and its end not.
inline constexpr uint16_t line_most = 240;

/// The first `n` characters of a text, and all after them; `n` is not past its
/// end. string_view::substr() answers that case by throwing, which a program
/// without exceptions cannot link.
constexpr std::string_view first(std::string_view s, size_t n) { return {s.data(), n}; }
constexpr std::string_view beyond(std::string_view s, size_t n) { return {s.data() + n, s.size() - n}; }

// ---- characters into lines ------------------------------------------------------

/// The partner's lines picked out of a stream of characters, one at a time.
/// Both '\n' and '\r' end a line.
class LineKeeper {
public:
    enum class Took : uint8_t {
        nothing,
        line,                      ///< line() is one
        spoiled,                   ///< one ended that was too long, or had a character no text has
    };
    constexpr Took feed(uint8_t c) {
        if (c == '\n' || c == '\r') {
            const State was = state_;
            state_ = State::start;
            return was == State::keep ? Took::line : was == State::spoiled ? Took::spoiled : Took::nothing;
        }
        if (state_ == State::start) {
            length_ = 0;
            state_ = c == '@' ? State::keep : State::pass;
        }
        if (state_ == State::keep) {
            if (length_ == line_most || c < ' ' || c > '~') {
                state_ = State::spoiled;
            } else {
                text_[length_++] = static_cast<char>(c);
            }
        }
        return Took::nothing;
    }
    /// The line, '@' first, until the next character.
    constexpr std::string_view line() const { return {text_.data(), length_}; }

private:
    enum class State : uint8_t { start, keep, pass, spoiled };
    std::array<char, line_most> text_{};
    uint16_t length_ = 0;
    State state_ = State::start;
};

// ---- a line into fields ----------------------------------------------------------

/// Why a line is no command, and which of its fields.
struct Problem {
    const char* why = nullptr;     ///< null: none
    std::string_view field{};
    constexpr explicit operator bool() const { return why != nullptr; }
};

struct Field {
    std::string_view name{};
    std::string_view value{};
};

/// A line taken apart; its texts are pieces of the line, which must outlive it.
struct Command {
    static constexpr uint8_t most_fields = 16;
    std::string_view verb{};
    std::string_view rest{};       ///< all after the verb, for the words of an `@no`
    std::array<Field, most_fields> fields{};
    uint8_t count = 0;

    constexpr std::optional<std::string_view> find(std::string_view name) const {
        for (uint8_t i = 0; i < count; ++i) {
            if (fields[i].name == name) {
                return fields[i].value;
            }
        }
        return {};
    }
};

constexpr bool word_character(char c) { return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_'; }

/// `line` with its '@' as a command, or what is wrong with it; the verb is
/// there also when the fault is after it. The words of an `@no` are left as
/// they are.
constexpr Problem parse(std::string_view line, Command& c) {
    c = {};
    if (line.empty() || line[0] != '@') {
        return {"no line of the partner's"};
    }
    line.remove_prefix(1);
    const auto word = [&line] {
        size_t n = 0;
        while (n < line.size() && word_character(line[n])) {
            ++n;
        }
        const std::string_view w = first(line, n);
        line.remove_prefix(n);
        return w;
    };
    const auto spaces = [&line] {
        while (!line.empty() && line[0] == ' ') {
            line.remove_prefix(1);
        }
    };
    c.verb = word();
    if (c.verb.empty() || (!line.empty() && line[0] != ' ')) {
        c.verb = {};               // the beginning of a word is not the word
        return {"no verb after the @"};
    }
    spaces();
    c.rest = line;
    if (c.verb == "no") {
        return {};
    }
    while (!line.empty()) {
        Field f{};
        f.name = word();
        if (f.name.empty() || line.empty() || line[0] != '=') {
            return {"a field is name=value", f.name};
        }
        line.remove_prefix(1);
        size_t n = 0;
        while (n < line.size() && line[n] != ' ') {
            ++n;
        }
        f.value = first(line, n);
        line.remove_prefix(n);
        spaces();
        if (f.value.empty()) {
            return {"no value", f.name};
        }
        if (c.find(f.name)) {
            return {"twice on one line", f.name};
        }
        if (c.count == Command::most_fields) {
            return {"too many fields", f.name};
        }
        c.fields[c.count++] = f;
    }
    return {};
}

// ---- texts into values ------------------------------------------------------------

/// Digits of `base` and nothing else, up to 64 bits.
constexpr std::optional<uint64_t> digits(std::string_view text, uint8_t base) {
    if (text.empty()) {
        return {};
    }
    uint64_t v = 0;
    for (const char c : text) {
        const uint8_t d = c >= '0' && c <= '9'   ? static_cast<uint8_t>(c - '0')
                          : c >= 'a' && c <= 'f' ? static_cast<uint8_t>(c - 'a' + 10)
                          : c >= 'A' && c <= 'F' ? static_cast<uint8_t>(c - 'A' + 10)
                                                 : uint8_t{255};
        if (d >= base || v > (~uint64_t{0} - d) / base) {
            return {};
        }
        v = v * base + d;
    }
    return v;
}
constexpr std::optional<uint64_t> number_of(std::string_view text) {
    return text.starts_with("0x") ? digits(beyond(text, 2), 16) : digits(text, 10);
}
constexpr std::optional<Net> net_of(std::string_view text) {
    for (uint8_t i = 0; i < net_count; ++i) {
        if (text == name_of(static_cast<Net>(i))) {
            return static_cast<Net>(i);
        }
    }
    return {};
}
constexpr std::optional<Edge> edge_of(std::string_view text) {
    if (text.empty() || (text.back() != '+' && text.back() != '-')) {
        return {};
    }
    const auto n = net_of(first(text, text.size() - 1u));
    return n ? std::optional<Edge>{{*n, text.back() == '+'}} : std::nullopt;
}

/// A command's fields read by name. The first thing wrong is kept, and the
/// reader is told once at the end: wrong() has it, a field nobody asked for
/// among them.
class Reading {
public:
    constexpr explicit Reading(const Command& c) : command_(c) {}

    constexpr bool has(std::string_view name) const { return command_.find(name).has_value(); }
    /// The field's text, asked for or not there.
    constexpr std::optional<std::string_view> text(std::string_view name) {
        for (uint8_t i = 0; i < command_.count; ++i) {
            if (command_.fields[i].name == name) {
                asked_ = static_cast<uint16_t>(asked_ | (1u << i));
                return command_.fields[i].value;
            }
        }
        return {};
    }
    /// A number from `least` to `most`; without `otherwise` the field must be
    /// there.
    constexpr uint64_t number(std::string_view name, std::optional<uint64_t> otherwise, uint64_t least, uint64_t most) {
        const auto t = text(name);
        if (!t) {
            if (!otherwise) {
                wrong(name, "missing");
            }
            return otherwise.value_or(least);
        }
        const auto v = number_of(*t);
        if (!v) {
            wrong(name, "not a number");
            return least;
        }
        if (*v < least || *v > most) {
            wrong(name, *v < least ? "too small" : "too large");
            return least;
        }
        return *v;
    }
    constexpr bool flag(std::string_view name, std::optional<bool> otherwise = false) {
        return number(name, otherwise ? std::optional<uint64_t>{*otherwise ? 1u : 0u} : std::nullopt, 0, 1) != 0u;
    }
    constexpr Net net(std::string_view name, std::optional<Net> otherwise = {}) {
        const auto t = text(name);
        if (!t && otherwise) {
            return *otherwise;
        }
        const auto n = t ? net_of(*t) : std::nullopt;
        if (!n) {
            wrong(name, t ? "no net has this name" : "missing");
        }
        return n.value_or(Net::sck);
    }
    constexpr std::optional<Edge> edge(std::string_view name, bool needed = false) {
        const auto t = text(name);
        const auto e = t ? edge_of(*t) : std::nullopt;
        if ((t && !e) || (!t && needed)) {
            wrong(name, t ? "an edge is a net and + or -" : "missing");
        }
        return e;
    }
    /// One of `names`: its place among them.
    template <size_t n>
    constexpr uint8_t choice(std::string_view name, const std::array<std::string_view, n>& names, uint8_t otherwise) {
        const auto t = text(name);
        for (uint8_t i = 0; t && i < n; ++i) {
            if (*t == names[i]) {
                return i;
            }
        }
        if (t) {
            wrong(name, "not one of its words");
        }
        return otherwise;
    }
    /// Hexadecimal numbers between commas, none above `most`: how many.
    constexpr uint32_t list(std::string_view name, std::span<uint32_t> into, uint32_t most) {
        auto t = text(name);
        uint32_t n = 0;
        while (t) {
            const size_t comma = t->find(',');
            const auto v = digits(comma == std::string_view::npos ? *t : first(*t, comma), 16);
            if (!v || *v > most || n == into.size()) {
                wrong(name, !v ? "a list is hexadecimal numbers between commas" : *v > most ? "a value too large" : "too long");
                return 0;
            }
            into[n++] = static_cast<uint32_t>(*v);
            if (comma == std::string_view::npos) {
                break;
            }
            t->remove_prefix(comma + 1u);
        }
        return n;
    }
    /// Something the values say together.
    constexpr void wrong(std::string_view name, const char* why) {
        if (!first_) {
            first_ = {why, name};
        }
    }
    constexpr Problem wrong() const {
        for (uint8_t i = 0; !first_ && i < command_.count; ++i) {
            if (((asked_ >> i) & 1u) == 0u) {
                return {"no such field", command_.fields[i].name};
            }
        }
        return first_;
    }

private:
    const Command& command_;
    Problem first_{};
    uint16_t asked_ = 0;
};
static_assert(Command::most_fields <= 16u);

// ---- values into a line -------------------------------------------------------------

/// A line being written. What does not fit is left out whole, and whole()
/// says so.
class Answer {
public:
    constexpr void clear() {
        length_ = 0;
        whole_ = true;
    }
    constexpr std::string_view text() const { return {text_.data(), length_}; }
    constexpr bool whole() const { return whole_; }
    constexpr uint16_t room() const { return static_cast<uint16_t>(line_most - length_); }

    constexpr Answer& put(std::string_view s) {
        if (s.size() > room()) {
            whole_ = false;
            return *this;
        }
        for (const char c : s) {
            text_[length_++] = c;
        }
        return *this;
    }
    constexpr Answer& put(uint64_t v, uint8_t base = 10, uint8_t width = 1) {
        std::array<char, 20> d{};
        uint8_t at = 20;
        do {
            d[--at] = "0123456789abcdef"[v % base];
            v /= base;
        } while (v != 0u || 20u - at < width);
        return put(std::string_view{d.data() + at, 20u - at});
    }
    constexpr Answer& ok() {
        clear();
        return put("@ok");
    }
    constexpr Answer& no(std::string_view why, std::string_view more = {}, std::string_view last = {}) {
        clear();
        return put("@no ").put(why).put(more).put(last);
    }
    constexpr Answer& no(const Problem& p) { return p.field.empty() ? no(p.why) : no(p.field, ": ", p.why); }
    constexpr Answer& name(std::string_view n) { return put(" ").put(n).put("="); }
    constexpr Answer& field(std::string_view n, std::string_view value) { return name(n).put(value); }
    constexpr Answer& field(std::string_view n, const char* value) { return name(n).put(std::string_view{value}); }
    template <std::unsigned_integral T>
    constexpr Answer& field(std::string_view n, T value) {
        return name(n).put(static_cast<uint64_t>(value));
    }
    constexpr Answer& hex(std::string_view n, uint32_t value) { return name(n).put(value, 16, 8); }

private:
    std::array<char, line_most> text_{};
    uint16_t length_ = 0;
    bool whole_ = true;
};

// ---- what both ends make by themselves -----------------------------------------------

/// Value `i` of the pattern `seed`, of `bits` bits: what `pattern=` stands
/// for, so that a long transfer needs no data on a line. From one value to the
/// next about half of the bits move.
constexpr uint32_t pattern(uint32_t seed, uint32_t i, uint8_t bits) {
    uint32_t x = seed * 0x9E37'79B9UL + i * 0x85EB'CA6BUL + 1u;
    x ^= x >> 15;
    x *= 0xC2B2'AE35UL;
    x ^= x >> 13;
    x *= 0x27D4'EB2FUL;
    x ^= x >> 16;
    return bits >= 32u ? x : x & ((1UL << bits) - 1u);
}

/// The `sum` of a report: FNV-1a over the values in order, four bytes each,
/// the low one first.
struct Sum {
    uint32_t value = 2'166'136'261UL;
    constexpr void add(uint32_t v) {
        for (uint8_t i = 0; i < 4u; ++i) {
            value = (value ^ ((v >> (8u * i)) & 0xFFu)) * 16'777'619UL;
        }
    }
};

} // namespace partner
