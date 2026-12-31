// The partner as one thing: commands in, instruments on the nets, answers
// out, and the WATCH that lets go of everything when it should.
//
//     struct House { ... };                          // time, supply, link, reset (the concept below)
//     using P = partner::Partner<Board, House>;
//
//     P::begin();
//     partner::Answer a;
//     for (;;) {
//         P::poll();                                  // the watch: as often as the loop comes round
//         if (...a character came... && P::take(keeper, c, a)) { ...send a.text()... }
//         if (P::more(a)) { ...send a.text()... }     // a recording on its way out
//     }
//
// WHERE THE ROLES ARE. Each role has its machine and its DMA channels for
// good, in the table Seats below: a command never looks for room, and is
// refused only by the role that shares its place. Two pairs do: the ear of
// the I2C and the quadrature, the I2C's target and its controller.
//
// ONE RULE FOR EVERY COMMAND THAT ARMS. What the role was doing is over, then
// the command is judged; `@ok` leaves when the instrument waits for its edge
// or has begun, `@no` when the role does nothing and holds nothing. So it is
// for a line that does not parse too, as long as its verb is one that arms.
// `@drive` and `@pull` are no such commands: each adds a net to those held by
// hand, and refused it changes nothing. A net another role drives is not taken
// from it: the answer says whose it is, and `@release` is the asker's.
//
// THE WATCH lets go
//
//   - of every role that holds a net, and of the road to the board's console,
//     when the supply of the board under test is no longer seen: a level
//     driven into a chip without supply feeds it through its pads. A role that
//     only listens stays, so a recording goes on through the board's supply
//     coming up or going away;
//   - of every role when the link to the PC is gone: nobody is left to say
//     stop;
//   - of every role before the partner resets the board, whose pads change
//     under them; the road stays;
//   - of a role whose longest time is over: `for`, two seconds unless said.
//
// A role that holds a net, by a level or by a pull, is armed only while the
// supply is seen. What a role recorded, received or counted stays readable by
// `@report` after it was let go of, until it is armed again, and the report
// says what ended it.
//
// SCL AND SDA ARE NEVER DRIVEN HIGH. The board's outputs there only pull low,
// and nothing stands between them and the partner's: a role that would drive
// one of the two high, at once or in the course of its work, is refused. A
// pull is none of these: it yields.
//
// Everything runs in one context, the loop's. No interrupt is used.

#pragma once

#include <stdint.h>

#include <algorithm>
#include <array>
#include <concepts>
#include <optional>
#include <span>
#include <string_view>

#include "command.hpp"
#include "fault.hpp"
#include "i2c.hpp"
#include "level.hpp"
#include "nets.hpp"
#include "recorder.hpp"
#include "spi.hpp"
#include "uart.hpp"
#include "vcd.hpp"
#include "wave.hpp"

namespace partner {

/// What stands around the roles, for the watch.
template <typename H>
concept House = requires(bool on) {
    { H::now_us() } -> std::same_as<uint64_t>;        // never back, never round
    { H::supply_mv() } -> std::same_as<uint32_t>;     // of the board under test
    { H::linked() } -> std::same_as<bool>;            // a program on the PC holds the port open
    H::hold_reset(on);                                // the board's reset line low, or let go of
    H::board_road(on);                                // the serial line to the board's console, whose
                                                      // transmitter idles high, or both its pads let go of
    { H::revision() } -> std::same_as<uint8_t>;       // of the partner's own chip, as the chip says it
};

/// The fastest each role is asked for. THESE FIGURES ARE THE MODEL'S: the
/// programs' cycles, which are exact, and 14 ns for pads and wires. The
/// harness has longer wires and series resistors and will carry less; what is
/// measured on it replaces them here, and nowhere else.
struct Ceilings {
    uint32_t spi_client_hz = 12'000'000;       ///< its answer right at the host
    uint32_t spi_listen_hz = 37'000'000;       ///< hearing alone
    uint32_t spi_host_hz = 25'000'000;
    uint32_t spi_host_cpha_hz = 18'750'000;    ///< with CPHA 1
    uint32_t uart_tx_baud = 75'000'000;
    uint32_t uart_rx_baud = 15'000'000;
    uint32_t i2c_hz = 2'272'727;
};
inline constexpr Ceilings ceilings{};

/// The supply is seen from the first and lost under the second, for a board at
/// 3.3 V: five per cent under it and four of the reading's own are 3.01 V.
inline constexpr uint32_t supply_seen_mv = 2'900;
inline constexpr uint32_t supply_lost_mv = 2'700;

/// A role's longest time, in nanoseconds: unless said, and at most.
inline constexpr uint64_t longest_ns = 2'000'000'000;
inline constexpr uint64_t longest_most_ns = 60'000'000'000;

enum class Role : uint8_t {
    record,
    fault,
    wave,
    quadrature,
    uart_tx,
    uart_rx,
    spi_client,
    spi_host,
    i2c_ear,
    i2c_target,
    i2c_host,
    level,
    console,
};
inline constexpr uint8_t role_count = 13;
inline constexpr std::array<std::string_view, role_count> role_names{
    "record",   "fault",   "wave",       "quadrature", "uart-tx", "uart-rx", "spi-client",
    "spi-host", "i2c-ear", "i2c-target", "i2c-host",   "level",   "console"};
constexpr std::string_view name_of(Role r) { return role_names[static_cast<uint8_t>(r)]; }

/// Block, machine and DMA channels of every role.
template <Chip C, uint32_t record_words>
struct Seats {
    using Record = Recorder<C, 0, 0, 0>;
    using Strike = Fault<C, 0, 1>;
    using Clocked = Wave<C, 0, 2>;
    using Encoder = Quadrature<C, 0, 3, 1>;
    using Ear = I2cEar<C, 0, 3, 1>;
    using Sender = UartTx<C, 1, 0, 2>;
    using Receiver = UartRx<C, 1, 1, 3>;
    using Client = SpiClient<C, 1, 2, 4, 5>;
    using Clocker = SpiHost<C, 1, 3, 6, 7>;
    using Target = I2cTarget<C, 2, 8, 9>;
    using Controller = I2cHost<C, 2, 3, 10, 11>;
    using Hand = Level<C>;
    static inline std::array<uint32_t, record_words> memory{};
};

/// `Words` is what a report reads the recording's words through: a test puts
/// one there that counts.
template <Chip C, House H, uint32_t record_words = 32'768, typename Words = std::span<const uint32_t>>
class Partner {
    using Seat_ = Seats<C, record_words>;
    using Record = typename Seat_::Record;
    using Strike = typename Seat_::Strike;
    using Clocked = typename Seat_::Clocked;
    using Encoder = typename Seat_::Encoder;
    using Ear = typename Seat_::Ear;
    using Sender = typename Seat_::Sender;
    using Receiver = typename Seat_::Receiver;
    using Client = typename Seat_::Client;
    using Clocker = typename Seat_::Clocker;
    using Target = typename Seat_::Target;
    using Controller = typename Seat_::Controller;
    using Hand = typename Seat_::Hand;

public:
    Partner() = delete;
    static constexpr uint32_t recording_words = record_words;

    /// Every net let go of, the board out of reset. Once, after the chip's
    /// clock, blocks and DMA are up.
    static void begin() {
        release_all(Ended::asked);
        Nets<C>::open();
        H::hold_reset(false);
        resetting_ = false;
        seen_ = false;
        slots_ = {};
        kept_ = {};
        lines_ = {};
        streaming_ = false;
    }

    /// The watch. Cheap: a time, a reading of the supply, a look at the link.
    static void poll() {
        const uint64_t now = H::now_us();
        const uint32_t mv = H::supply_mv();
        seen_ = mv >= (seen_ ? supply_lost_mv : supply_seen_mv);
        if (resetting_ && now >= reset_until_) {
            H::hold_reset(false);
            resetting_ = false;
        }
        if (!H::linked()) {
            release_all(Ended::link);
            streaming_ = false;            // the next reader of the port did not ask for it
        }
        if (!seen_) {
            for (uint8_t i = 0; i < role_count; ++i) {
                if (slots_[i].drives != 0u || static_cast<Role>(i) == Role::console) {
                    release(static_cast<Role>(i), Ended::supply);
                }
            }
        }
        for (uint8_t i = 0; i < role_count; ++i) {
            if (slots_[i].armed && now >= slots_[i].until) {
                release(static_cast<Role>(i), Ended::time);
            }
        }
    }

    /// Something is armed: the lamp.
    static bool armed() {
        return std::ranges::any_of(slots_, [](const Slot& s) { return s.armed; });
    }

    /// One line, '@' first, and its answer. `from_board` for one that came
    /// over the board's own console, which is not sent a recording and does
    /// not turn its own road on or off: closed, it would lose the answer.
    static void command(std::string_view line, Answer& a, bool from_board = false) {
        poll();
        from_board_ = from_board;
        Command c{};
        if (const Problem p = parse(line, c)) {
            for (const Verb& v : verbs) {
                if (v.arms && v.name == c.verb) {
                    release(v.role, Ended::again);
                }
            }
            a.no(p);
            return;
        }
        Reading r{c};
        for (const Verb& v : verbs) {
            if (v.name == c.verb) {
                if (from_board && v.of_the_pc) {
                    a.no("only the PC asks for this");
                    return;
                }
                if (v.arms) {
                    release(v.role, Ended::again);
                }
                v.act(r, a);
                if (!a.whole()) {
                    a.no("the answer does not fit on a line");
                }
                return;
            }
        }
        a.no("no such command: ", c.verb);
    }

    /// A character of a road, its keeper beside it: true when a line ended
    /// that has an answer, which is in `a`.
    static bool take(LineKeeper& keeper, uint8_t c, Answer& a, bool from_board = false) {
        switch (keeper.feed(c)) {
            case LineKeeper::Took::line: command(keeper.line(), a, from_board); return true;
            case LineKeeper::Took::spoiled: a.no("a line too long, or not text"); return true;
            default: return false;
        }
    }

    /// The next line of a recording `@vcd` asked for; false when there is
    /// none. After the last comes `@end lines=<how many>`, with `cut=1` when
    /// the recorder was armed again meanwhile.
    static bool more(Answer& a) {
        if (!streaming_) {
            return false;
        }
        if (!cut_ && lines_.next(a)) {
            ++sent_;
            return true;
        }
        a.clear();
        a.put("@end").field("lines", sent_);
        if (cut_) {
            a.field("cut", 1u);
        }
        streaming_ = false;
        return true;
    }

private:
    enum class Ended : uint8_t { never, asked, again, time, supply, link, reset };
    static constexpr std::array<std::string_view, 7> ended_names{"", "asked", "again", "time", "supply", "link", "reset"};

    struct Slot {
        bool armed = false;
        bool done = false;             ///< as it stood when it was let go of
        Ended ended = Ended::never;
        uint16_t drives = 0;           ///< the nets it drives
        uint64_t until = 0;            ///< in microseconds
        std::optional<Net> waits{};    ///< the net whose edge starts it
        uint32_t needs = 0;            ///< cycles a level of that net must stand
        uint32_t stands = 0;           ///< the shortest level its own nets show, 0 when not known
    };
    static Slot& slot(Role r) { return slots_[static_cast<uint8_t>(r)]; }

    // ---- letting go --------------------------------------------------------------

    static bool done(Role r) {
        switch (r) {
            case Role::record: return Record::done();
            case Role::fault: return Strike::done();
            case Role::wave: return Clocked::done();
            case Role::quadrature: return Encoder::done();
            case Role::uart_tx: return Sender::done();
            case Role::uart_rx: return Receiver::done();
            case Role::spi_client: return Client::done();
            case Role::spi_host: return Clocker::done();
            case Role::i2c_host: return Controller::done();
            default: return false;
        }
    }
    static void release(Role r, Ended why) {
        Slot& s = slot(r);
        if (!s.armed) {
            return;
        }
        s.done = done(r);
        switch (r) {
            case Role::record:
                kept_ = Record::samples();
                Record::release();
                break;
            case Role::fault:
                struck_ = Strike::struck();
                Strike::release();
                break;
            case Role::wave: Clocked::release(); break;
            case Role::quadrature: Encoder::release(); break;
            case Role::uart_tx: Sender::release(); break;
            case Role::uart_rx: Receiver::release(); break;
            case Role::spi_client: Client::release(); break;
            case Role::spi_host: Clocker::release(); break;
            case Role::i2c_ear: Ear::release(); break;
            case Role::i2c_target: Target::release(); break;
            case Role::i2c_host: Controller::release(); break;
            case Role::level: Hand::release(); break;
            case Role::console: H::board_road(false); break;
        }
        s.armed = false;
        s.ended = why;
        s.drives = 0;
    }
    static void release_all(Ended why) {
        release_all_but_the_road(why);
        release(Role::console, why);
    }
    static void release_all_but_the_road(Ended why) {
        for (uint8_t i = 0; i < role_count; ++i) {
            if (static_cast<Role>(i) != Role::console) {
                release(static_cast<Role>(i), why);
            }
        }
    }

    // ---- arming --------------------------------------------------------------------

    static constexpr uint32_t mhz = C::sys_hz / 1'000'000u;
    static_assert(C::sys_hz % 1'000'000u == 0u);
    static constexpr uint64_t ns_most = 0xFFFF'FFFFull * 1000u / mhz;      ///< 32 bits of cycles

    static constexpr uint32_t cycles_of(uint64_t ns) { return static_cast<uint32_t>((ns * mhz + 500u) / 1000u); }
    static constexpr uint64_t ns_of(uint64_t cycles) { return (cycles * 1000u + mhz / 2u) / mhz; }
    /// A time as cycles, the nearest number of them.
    static uint32_t time(Reading& r, std::string_view name, std::optional<uint64_t> otherwise, uint32_t least = 0,
                         uint64_t most = ns_most) {
        const uint32_t cycles = cycles_of(r.number(name, otherwise, 0, most));
        if (cycles < least) {
            r.wrong(name, "shorter than the partner's cycles");
            return least;
        }
        return cycles;
    }

    /// What every arming command has: who it is, what it drives, what starts
    /// it, how long it may last.
    struct Request {
        Role role;
        uint16_t drives = 0;
        std::optional<Net> waits{};
        std::optional<uint32_t> needs = 1;     ///< cycles; none for settings the role refuses anyway
        uint32_t stands = 0;
        std::optional<Role> shares{};          ///< the role that has the same place
        uint16_t high = 0;                     ///< the nets it drives high at any time
    };
    /// Reads the fields every arming command has and judges what the role
    /// itself cannot; true when it may be armed.
    static bool may(Reading& r, Answer& a, const Request& q) {
        const uint64_t longest = r.number("for", longest_ns, 1'000, longest_most_ns);
        const auto stands = q.waits ? r.text("stays") : std::nullopt;
        if (stands) {
            const auto ns = number_of(*stands);
            if (!ns || *ns > ns_most) {
                r.wrong("stays", "not a time");
            } else if (q.needs && *ns * mhz < uint64_t{*q.needs} * 1000u) {
                r.wrong("stays", "too short a level to be seen at this rate");
            }
        }
        // The fault and the I2C's controller let go of their nets until then.
        const bool lets_go = q.role == Role::fault || q.role == Role::i2c_host;
        if (q.waits && ((q.drives >> number(*q.waits)) & 1u) != 0u && !lets_go) {
            r.wrong("after", "a net the role drives itself");
        }
        if (const Problem p = r.wrong()) {
            a.no(p);
            return false;
        }
        if (const uint16_t both = static_cast<uint16_t>(q.high & open_drain_nets); both != 0u) {
            a.no(name_of(static_cast<Net>(__builtin_ctz(both))), " is open drain: nothing here drives it high");
            return false;
        }
        if (resetting_) {
            a.no("the board is held in reset");
            return false;
        }
        if (!H::linked()) {
            a.no("no program on the PC holds the link");
            return false;
        }
        if (q.drives != 0u && !seen_) {
            a.no("no supply is seen at the board");
            return false;
        }
        if (q.shares && slot(*q.shares).armed) {
            a.no("its place is taken by ", name_of(*q.shares));
            return false;
        }
        for (uint8_t i = 0; i < role_count; ++i) {
            const Slot& s = slots_[i];
            if (!s.armed || i == static_cast<uint8_t>(q.role)) {
                continue;
            }
            if (const uint16_t both = static_cast<uint16_t>(s.drives & q.drives); both != 0u) {
                a.no(name_of(static_cast<Net>(__builtin_ctz(both))), " is driven by ", role_names[i]);
                return false;
            }
            // An edge between two roles of the partner: both ends are known.
            const bool hears = q.waits && ((s.drives >> number(*q.waits)) & 1u) != 0u;
            const bool heard = s.waits && ((q.drives >> number(*s.waits)) & 1u) != 0u;
            if ((hears && s.stands != 0u && s.stands < q.needs.value_or(0)) ||
                (heard && q.stands != 0u && q.stands < s.needs)) {
                a.no("a level too short for the role that waits for it: ", role_names[i]);
                return false;
            }
        }
        longest_us_ = (longest + 999u) / 1000u;
        return true;
    }
    /// The role armed, or not, and the first words of the answer.
    static bool armed(Answer& a, const Request& q, bool ok) {
        if (!ok) {
            a.no("not within what the role can do");
            return false;
        }
        Slot& s = slot(q.role);
        s = {.armed = true,
             .drives = q.drives,
             .until = H::now_us() + longest_us_,
             .waits = q.waits,
             .needs = q.needs.value_or(0),
             .stands = q.stands};
        a.ok().field("role", name_of(q.role)).field("for", longest_us_ * 1000u);
        if (q.waits) {
            a.field("stays", (static_cast<uint64_t>(s.needs) * 1000u + mhz - 1u) / mhz);
        }
        return true;
    }
    static std::optional<Net> net_of_edge(const std::optional<Edge>& e) {
        return e ? std::optional<Net>{e->net} : std::nullopt;
    }

    /// The values a role sends: `data`, or `n` of the pattern `pattern`.
    static std::span<const uint32_t> values(Reading& r, uint8_t bits, bool needed, uint32_t most = 256) {
        const uint32_t greatest = bits >= 32u ? ~uint32_t{0} : (1u << bits) - 1u;
        if (r.has("pattern")) {
            const uint32_t seed = static_cast<uint32_t>(r.number("pattern", {}, 0, 0xFFFF'FFFFu));
            const uint32_t n = static_cast<uint32_t>(r.number("n", {}, 1, most));
            for (uint32_t i = 0; i < n; ++i) {
                values_[i] = pattern(seed, i, bits);
            }
            return std::span<const uint32_t>{values_}.first(n);
        }
        const uint32_t n = r.list("data", values_, greatest);
        if (n == 0u && needed) {
            r.wrong("data", "missing, and no pattern");
        }
        if (n > most) {
            r.wrong("data", "too long");
        }
        return std::span<const uint32_t>{values_}.first(n);
    }
    template <typename T>
    static std::span<const T> as(std::span<const uint32_t> v) {
        static std::array<T, 256> narrow{};
        for (size_t i = 0; i < v.size(); ++i) {
            narrow[i] = static_cast<T>(v[i]);
        }
        return std::span<const T>{narrow}.first(v.size());
    }

    static void record(Reading& r, Answer& a) {
        kept_ = {};
        cut_ = true;
        RecorderSettings s{};
        const auto level = r.edge("level");
        s.trigger = r.edge("after");
        if (level && s.trigger) {
            r.wrong("level", "beside `after`: one of the two");
        }
        if (level) {
            s.trigger = level;
            s.level = true;
        }
        s.every = static_cast<uint16_t>(time(r, "every", 7, 1, ns_of(65'535)));
        const uint32_t most = record_words * samples_per_word;
        const uint32_t n = static_cast<uint32_t>(r.number("n", most, 1, most));
        const uint32_t words = (n + samples_per_word - 1u) / samples_per_word;
        const Request q{.role = Role::record, .waits = net_of_edge(s.trigger), .needs = s.level ? 1u : s.every};
        if (may(r, a, q) && armed(a, q, Record::arm(s, std::span{Seat_::memory}.first(words)))) {
            a.field("sample-ps", (uint64_t{s.every} * 1'000'000u + mhz / 2u) / mhz).field("n", words * samples_per_word);
        }
    }

    static void strike(Reading& r, Answer& a, FaultSettings s) {
        const uint32_t shortest = s.by_edges ? 0u : s.length;
        const Request q{.role = Role::fault, .drives = bit_of(s.hold), .waits = s.watch.net, .needs = 1, .stands = shortest,
                        .high = s.level ? bit_of(s.hold) : uint16_t{0}};
        struck_ = false;
        if (may(r, a, q)) {
            (void)armed(a, q, Strike::arm(s));
        }
    }
    static void fault(Reading& r, Answer& a) {
        FaultSettings s{};
        s.watch = r.edge("watch", true).value_or(Edge{});
        s.count = static_cast<uint32_t>(r.number("count", 1, 1, 0xFFFF'FFFFu));
        s.wait = time(r, "wait", 0);
        s.hold = r.net("hold");
        s.level = r.flag("level", std::nullopt);
        s.by_edges = r.has("edges");
        s.length = s.by_edges ? static_cast<uint32_t>(r.number("edges", {}, 1, 0xFFFF'FFFFu)) : time(r, "time", {}, 1);
        if (s.by_edges && s.hold == s.watch.net) {
            r.wrong("edges", "of the net that is held: there are none");
        }
        strike(r, a, s);
    }
    static void stretch(Reading& r, Answer& a) {
        const uint32_t frame = static_cast<uint32_t>(r.number("frame", {}, 0, 1'000'000));
        const uint8_t bit = static_cast<uint8_t>(r.number("bit", {}, 0, 8));
        strike(r, a, {.watch = {Net::scl, false}, .count = i2c_fall(frame, bit), .hold = Net::scl, .level = false,
                      .length = time(r, "time", {}, 1)});
    }

    static void wave(Reading& r, Answer& a) {
        WaveSettings s{};
        s.out = r.net("net");
        if (r.has("hz")) {
            const uint32_t hz = static_cast<uint32_t>(r.number("hz", {}, 1, C::sys_hz));
            const uint8_t duty = static_cast<uint8_t>(r.number("duty", 50, 1, 99));
            const auto w = wave_of(C::sys_hz, s.out, hz, duty, 1);
            if (w) {
                s = *w;
            } else {
                r.wrong("hz", "no whole cycles make this wave");
            }
        } else {
            s.low = time(r, "low", {}, 2);
            s.high = time(r, "high", {}, 3);
        }
        s.pulses = static_cast<uint32_t>(r.number("pulses", 1, 0, 0xFFFF'FFFFu));
        s.inverted = r.flag("inverted");
        s.after = r.edge("after");
        s.again = r.flag("again");
        if (s.again && (!s.after || s.pulses != 1u)) {
            r.wrong("again", "one pulse after each edge: with `after`, without `pulses`");
        }
        const Request q{.role = Role::wave, .drives = bit_of(s.out), .waits = net_of_edge(s.after), .needs = 1,
                        .stands = std::min(s.low, s.high), .high = bit_of(s.out)};
        if (may(r, a, q) && armed(a, q, Clocked::arm(s))) {
            a.field("low", ns_of(s.low)).field("high", ns_of(s.high)).field("hz", C::sys_hz / (s.low + s.high));
        }
    }

    static void quadrature(Reading& r, Answer& a) {
        QuadratureSettings s{};
        s.a = r.net("a", Net::miso);
        s.b = r.net("b", Net::mosi);
        s.steps = static_cast<uint32_t>(r.number("steps", {}, 1, Encoder::most_steps));
        s.forward = !r.flag("back");
        s.from = static_cast<uint8_t>(r.number("from", 0, 0, 3));
        s.step = time(r, "step", {}, 1);
        s.after = r.edge("after");
        if (number(s.a) + 1u != number(s.b) && number(s.b) + 1u != number(s.a)) {
            r.wrong("b", "no neighbour of a");
        }
        const uint16_t lines = static_cast<uint16_t>(bit_of(s.a) | bit_of(s.b));
        const Request q{.role = Role::quadrature,
                        .drives = lines,
                        .waits = net_of_edge(s.after),
                        .needs = Encoder::stays(s),
                        .stands = 2u * s.step,
                        .shares = Role::i2c_ear,
                        .high = lines};
        if (may(r, a, q)) {
            (void)armed(a, q, Encoder::arm(s));
        }
    }

    // ---- the ends of the links ----------------------------------------------------

    static UartSettings uart(Reading& r, Net line, uint32_t most_baud) {
        UartSettings s{};
        s.line = r.net("net", line);
        s.baud = static_cast<uint32_t>(r.number("baud", 115'200, 1, most_baud));
        if (const auto off = r.text("off")) {
            const bool under = off->starts_with("-");
            const auto ppm = number_of(under ? beyond(*off, 1) : *off);
            if (!ppm || *ppm > 500'000u) {
                r.wrong("off", "not a number of parts per million");
            } else {
                s.off_ppm = under ? -static_cast<int32_t>(*ppm) : static_cast<int32_t>(*ppm);
            }
        }
        s.bits = static_cast<uint8_t>(r.number("bits", 8, 5, 9));
        s.parity = static_cast<Parity>(r.choice("parity", std::array<std::string_view, 3>{"none", "even", "odd"}, 0));
        s.stop = static_cast<Stop>(1u + r.choice("stop", std::array<std::string_view, 4>{"0.5", "1", "1.5", "2"}, 1));
        s.inverted = r.flag("inverted");
        return s;
    }
    static void uart_tx(Reading& r, Answer& a) {
        UartSettings s = uart(r, Net::tx_rx, ceilings.uart_tx_baud);
        s.after = r.edge("after");
        const bool spoiled = r.flag("wrong-parity");
        const uint32_t low = r.has("break") ? static_cast<uint32_t>(r.number("break", {}, 1, 1'000)) : 0u;
        const auto v = low == 0u ? values(r, s.bits, true) : std::span<const uint32_t>{};
        if (spoiled && (s.parity == Parity::none || v.size() != 1u)) {
            r.wrong("wrong-parity", "of one frame that has a parity");
        }
        const Request q{.role = Role::uart_tx, .drives = bit_of(s.line), .waits = net_of_edge(s.after),
                        .needs = Sender::stays(s),
                        .stands = static_cast<uint32_t>(C::sys_hz / 2u / s.baud),
                        .high = bit_of(s.line)};
        if (may(r, a, q)) {
            (void)armed(a, q, low != 0u  ? Sender::arm_break(s, low)
                              : spoiled ? Sender::arm_wrong_parity(s, static_cast<uint16_t>(v[0]))
                                        : Sender::arm(s, as<uint16_t>(v)));
        }
    }
    static void uart_rx(Reading& r, Answer& a) {
        const UartSettings s = uart(r, Net::rx_tx, ceilings.uart_rx_baud);
        const uint32_t n = static_cast<uint32_t>(r.number("n", {}, 1, 256));
        const Request q{.role = Role::uart_rx};
        if (may(r, a, q) && armed(a, q, Receiver::arm(s, n))) {
            bits_[0] = s.bits;
        }
    }

    static SpiFormat spi(Reading& r) {
        return {.mode = static_cast<uint8_t>(r.number("mode", 0, 0, 3)),
                .bits = static_cast<uint8_t>(r.number("bits", 8, 4, 32)),
                .lsb_first = r.flag("lsb-first"),
                .select_high = r.flag("select-high")};
    }
    static void spi_client(Reading& r, Answer& a) {
        const SpiFormat f = spi(r);
        const bool listens = r.flag("listen");
        // The clock is the board's: its rate is asked for to be refused when
        // it is past what the client can answer.
        (void)r.number("hz", 1, 1, listens ? ceilings.spi_listen_hz : ceilings.spi_client_hz);
        const auto v = values(r, f.bits, true);
        const Request q{.role = Role::spi_client, .drives = bit_of(Net::miso)};
        if (may(r, a, q) && armed(a, q, Client::arm(f, v))) {
            bits_[1] = f.bits;
            a.field("n", v.size());
        }
    }
    static void spi_host(Reading& r, Answer& a) {
        SpiHostSettings s{};
        s.format = spi(r);
        s.hz = static_cast<uint32_t>(r.number("hz", 1'000'000, 1,
                                              s.format.cpha() ? ceilings.spi_host_cpha_hz : ceilings.spi_host_hz));
        s.pulsed = r.flag("pulsed");
        s.gap = static_cast<uint8_t>(r.number("gap", 0, 0, 32));
        s.after = r.edge("after");
        const auto v = values(r, s.format.bits, true);
        const Request q{.role = Role::spi_host,
                        .drives = static_cast<uint16_t>(bit_of(Net::sck) | bit_of(Net::mosi) | bit_of(Net::nss)),
                        .waits = net_of_edge(s.after),
                        .needs = Clocker::stays(s),
                        .stands = C::sys_hz / 2u / s.hz};
        if (may(r, a, q) && armed(a, q, Clocker::arm(s, v))) {
            bits_[2] = s.format.bits;
            a.field("hz", Clocker::hz()).field("n", v.size());
        }
    }

    static void i2c_ear(Reading& r, Answer& a) {
        const Request q{.role = Role::i2c_ear, .shares = Role::quadrature};
        if (may(r, a, q)) {
            (void)armed(a, q, Ear::arm());
        }
    }
    static uint16_t address(Reading& r, bool ten) {
        return static_cast<uint16_t>(r.number("address", {}, 0, ten ? 0x3FFu : 0x7Fu));
    }
    static void i2c_target(Reading& r, Answer& a) {
        I2cTargetSettings s{};
        s.ten = r.flag("ten");
        s.address = address(r, s.ten);
        if (r.has("second")) {
            s.second = static_cast<uint8_t>(r.number("second", {}, 0, 0x7F));
        }
        s.take = static_cast<uint32_t>(r.number("take", s.take, 0, s.take));
        s.hold = static_cast<uint8_t>(time(r, "hold", ns_of(s.hold), 0, ns_of(31)));
        const auto v = values(r, 8, false);
        const Request q{.role = Role::i2c_target, .drives = bit_of(Net::sda), .shares = Role::i2c_host};
        if (may(r, a, q)) {
            (void)armed(a, q, Target::arm(s, as<uint8_t>(v)));
        }
    }
    static void i2c_host(Reading& r, Answer& a) {
        I2cHostSettings s{};
        s.hz = static_cast<uint32_t>(r.number("hz", s.hz, 1, ceilings.i2c_hz));
        s.ten = r.flag("ten");
        s.address = address(r, s.ten);
        s.read = static_cast<uint16_t>(r.number("read", 0, 0, 256));
        if (r.has("cut")) {
            s.cut = static_cast<uint16_t>(r.number("cut", {}, 0, 0xFFFF));
        }
        s.alone = time(r, "alone", 0);
        s.after = r.edge("after");
        const auto v = values(r, 8, false);
        // Armed on sda's fall it is the second controller of the board's own
        // transfer: until then it lets go of both lines.
        const uint16_t drives = static_cast<uint16_t>(bit_of(Net::scl) | bit_of(Net::sda));
        const Request q{.role = Role::i2c_host, .drives = drives, .waits = net_of_edge(s.after),
                        .needs = Controller::stays(s), .shares = Role::i2c_target};
        if (may(r, a, q) && armed(a, q, Controller::arm(s, as<uint8_t>(v)))) {
            a.field("hz", Controller::hz());
        }
    }

    // ---- nets by hand ---------------------------------------------------------------

    static void hand(Reading& r, Answer& a, bool drives) {
        const Net n = r.net("net");
        const bool on = r.flag(drives ? "level" : "up", std::nullopt);
        const Request q{.role = Role::level, .drives = static_cast<uint16_t>(bit_of(n) | slot(Role::level).drives),
                        .high = drives && on ? bit_of(n) : uint16_t{0}};
        if (may(r, a, q)) {
            (void)armed(a, q, drives ? Hand::drive(n, on) : Hand::pull(n, on));
        }
    }
    static void drive(Reading& r, Answer& a) { hand(r, a, true); }
    static void pull(Reading& r, Answer& a) { hand(r, a, false); }
    static void let_go(Reading& r, Answer& a) {
        const Net n = r.net("net");
        if (const Problem p = r.wrong()) {
            a.no(p);
            return;
        }
        Slot& s = slot(Role::level);
        if ((s.drives & bit_of(n)) == 0u) {
            a.no(name_of(n), " is not held by hand");
            return;
        }
        (void)Hand::let_go(n);
        s.drives = static_cast<uint16_t>(s.drives & ~bit_of(n));
        if (s.drives == 0u) {
            release(Role::level, Ended::asked);
        }
        a.ok();
    }
    static void read(Reading& r, Answer& a) {
        const bool one = r.has("net");
        const Net n = r.net("net", Net::sck);
        if (const Problem p = r.wrong()) {
            a.no(p);
            return;
        }
        a.ok();
        for (uint8_t i = 0; i < net_count; ++i) {
            const Net m = static_cast<Net>(i);
            if (!one || m == n) {
                a.field(name_of(m), Nets<C>::read(m) ? 1u : 0u);
            }
        }
    }

    // ---- the house --------------------------------------------------------------------

    static bool plain(Reading& r, Answer& a) {
        if (const Problem p = r.wrong()) {
            a.no(p);
            return false;
        }
        a.ok();
        return true;
    }
    static void ping(Reading& r, Answer& a) {
        if (plain(r, a)) {
            a.field("partner", 1u).field("sys-hz", C::sys_hz).field("supply", seen_ ? 1u : 0u);
            a.field("revision", H::revision());
        }
    }
    static void supply(Reading& r, Answer& a) {
        if (plain(r, a)) {
            a.field("mv", H::supply_mv()).field("seen", seen_ ? 1u : 0u);
        }
    }
    static void reset(Reading& r, Answer& a) {
        const uint64_t ns = r.number("time", 1'000'000, 1'000, 1'000'000'000);
        if (!plain(r, a)) {
            return;
        }
        release_all_but_the_road(Ended::reset);            // the board asks again when it has started
        H::hold_reset(true);
        resetting_ = true;
        reset_until_ = H::now_us() + (ns + 999u) / 1000u;
    }
    static void release_asked(Reading& r, Answer& a) {
        const bool one = r.has("role");
        const uint8_t which = r.choice("role", role_names, 0);
        if (!plain(r, a)) {
            return;
        }
        if (!one) {
            release_all_but_the_road(Ended::asked);
            if (!from_board_) {
                release(Role::console, Ended::asked);
            }
        } else if (from_board_ && static_cast<Role>(which) == Role::console) {
            a.no("only the PC asks for this");
        } else {
            release(static_cast<Role>(which), Ended::asked);
        }
    }
    static void console(Reading& r, Answer& a) {
        const bool on = r.flag("on", std::nullopt);
        if (const Problem p = r.wrong()) {
            a.no(p);
            return;
        }
        if (!on) {
            release(Role::console, Ended::asked);
            a.ok();
            return;
        }
        if (!seen_ || !H::linked()) {
            a.no(seen_ ? "no program on the PC holds the link" : "no supply is seen at the board");
            return;
        }
        H::board_road(true);
        slot(Role::console) = {.armed = true, .until = ~uint64_t{0}};     // the one role without a longest time
        a.ok();
    }
    static void vcd(Reading& r, Answer& a) {
        if (const Problem p = r.wrong()) {
            a.no(p);
            return;
        }
        const Samples s = recording();
        if (slot(Role::record).armed && !Record::done()) {
            a.no("the recorder is not full; `@release role=record` ends it");
            return;
        }
        if (s.size() == 0u) {
            a.no("nothing is recorded");
            return;
        }
        lines_ = VcdLines{s, C::sys_hz};
        streaming_ = true;
        cut_ = false;
        sent_ = 0;
        a.ok().field("samples", s.size());
    }

    // ---- reports ------------------------------------------------------------------------

    static Samples recording() { return slot(Role::record).armed ? Record::samples() : kept_; }

    static void report(Reading& r, Answer& a) {
        const Role role = static_cast<Role>(r.choice("role", role_names, 0));
        if (!r.has("role")) {
            r.wrong("role", "missing");
        }
        const Slot& s = slot(role);
        if (const Problem p = r.wrong(); p && p.field == "role") {
            a.no(p);
            return;
        }
        if (!s.armed && s.ended == Ended::never) {
            a.no("never armed: ", name_of(role));
            return;
        }
        a.ok().field("role", name_of(role)).field("armed", s.armed ? 1u : 0u);
        if (!s.armed) {
            a.field("ended", ended_names[static_cast<uint8_t>(s.ended)]);
        }
        const bool is_done = s.armed ? done(role) : s.done;
        if (role != Role::i2c_ear && role != Role::i2c_target && role != Role::level && role != Role::console) {
            a.field("done", is_done ? 1u : 0u);
        }
        switch (role) {
            case Role::record: readings(r, a); break;
            case Role::fault: a.field("struck", (s.armed ? Strike::struck() : struck_) ? 1u : 0u); break;
            case Role::quadrature: a.field("phase", Encoder::phase()); break;
            case Role::uart_rx: {
                std::optional<uint32_t> faulty{};
                for (uint32_t i = 0; i < Receiver::received() && !faulty; ++i) {
                    if (!Receiver::frame(i).good()) {
                        faulty = i;
                    }
                }
                index(a, "faulty", faulty);
                heard(r, a, Receiver::received(), bits_[0], [](uint32_t i) { return uint32_t{Receiver::frame(i).value}; });
                break;
            }
            case Role::spi_client: heard(r, a, Client::received(), bits_[1], [](uint32_t i) { return Client::frame(i); }); break;
            case Role::spi_host: heard(r, a, Clocker::received(), bits_[2], [](uint32_t i) { return Clocker::frame(i); }); break;
            case Role::i2c_ear: story(r, a); break;
            case Role::i2c_host: transfer(r, a); break;
            default: break;
        }
        if (const Problem p = r.wrong()) {
            a.no(p);
        }
    }
    static void index(Answer& a, std::string_view name, std::optional<uint32_t> i) {
        if (i) {
            a.field(name, *i);
        } else {
            a.field(name, "none");
        }
    }
    /// What came in: how many, their sum, the first that is not what `data` or
    /// `pattern` says, and with `from` some of them, as many as the line holds.
    template <typename At>
    static void heard(Reading& r, Answer& a, uint32_t count, uint8_t bits, At at) {
        Sum sum{};
        for (uint32_t i = 0; i < count; ++i) {
            sum.add(at(i));
        }
        a.field("count", count).hex("sum", sum.value);
        if (r.has("data") || r.has("pattern")) {
            const auto want = values(r, bits, true);
            std::optional<uint32_t> bad{};
            for (uint32_t i = 0; i < std::max<uint32_t>(count, static_cast<uint32_t>(want.size())) && !bad; ++i) {
                if (i >= count || i >= want.size() || at(i) != want[i]) {
                    bad = i;
                }
            }
            index(a, "bad", bad);
        }
        if (r.has("from")) {
            const uint32_t from = static_cast<uint32_t>(r.number("from", {}, 0, 255));
            if (from < count) {
                a.name("data");
            }
            for (uint32_t i = from; i < count && a.room() >= 9u; ++i) {
                a.put(i == from ? "" : ",").put(at(i), 16);
            }
        }
    }
    /// The recording's figures for one net, or from one edge to another, in
    /// nanoseconds; a mean in picoseconds.
    static void readings(Reading& r, Answer& a) {
        const Samples s = recording();
        a.field("samples", s.size());
        const auto put = [&](std::string_view least, std::string_view most, std::string_view mean, const Spread& p) {
            if (p.count != 0u) {
                a.field(least, ns_of(uint64_t{p.least} * s.every)).field(most, ns_of(uint64_t{p.greatest} * s.every));
                a.field(mean, p.mean_milli() * s.every * 1000u / mhz);
            }
        };
        Asked asked{};
        if (r.has("net")) {
            asked.net = r.net("net");
        }
        if (r.has("from") || r.has("to")) {
            asked.from = r.edge("from", true);
            asked.to = r.edge("to", true);
        }
        if (r.wrong() || (!asked.net && !asked.from)) {
            return;
        }
        const Figures f = figures(Words{s.words}, asked);
        if (asked.net) {
            a.field("rises", f.rises).field("falls", f.falls);
            put("period-least", "period-most", "period-mean-ps", f.periods);
            put("high-least", "high-most", "high-mean-ps", f.highs);
        }
        if (asked.from) {
            a.field("delays", f.delays.count);
            put("delay-least", "delay-most", "delay-mean-ps", f.delays);
        }
    }
    /// What the ear heard: S and P for START and STOP, with the bits of a
    /// byte they cut; a byte in hexadecimal, then + acknowledged or - not.
    static void story(Reading& r, Answer& a) {
        const uint32_t from = static_cast<uint32_t>(r.number("from", 0, 0, 0xFFFF));
        uint32_t events = 0;
        Ear::each([&](const I2cEvent&) { ++events; });
        a.field("events", events).field("full", Ear::full() ? 1u : 0u);
        if (from >= events) {
            return;
        }
        a.name("story");
        uint32_t i = 0;
        bool room = true;
        Ear::each([&](const I2cEvent& e) {
            const uint32_t at = i++;
            room = room && a.room() >= 4u;
            if (at < from || !room) {
                return;
            }
            a.put(at == from ? "" : ",");
            if (e.kind == I2cEvent::Kind::byte) {
                a.put(e.value, 16, 2).put(e.acked ? "+" : "-");
            } else {
                a.put(e.kind == I2cEvent::Kind::start ? "S" : "P");
                if (e.cut != 0u) {
                    a.put(e.cut);
                }
            }
        });
    }
    static void transfer(Reading& r, Answer& a) {
        const I2cOutcome o = Controller::outcome();
        a.field("clocks", o.clocks).field("lost", o.lost ? 1u : 0u);
        index(a, "refused", o.refused == I2cOutcome::none ? std::nullopt : std::optional<uint32_t>{o.refused});
        static std::array<uint8_t, 256> bytes{};
        Controller::each_read([](uint16_t i, uint8_t v) { bytes[i] = v; });
        heard(r, a, o.read, 8, [](uint32_t i) { return uint32_t{bytes[i]}; });
    }

    // ---- the verbs -------------------------------------------------------------------------

    struct Verb {
        std::string_view name;
        void (*act)(Reading&, Answer&);
        bool arms = false;
        Role role = Role::record;
        bool of_the_pc = false;
    };
    static constexpr std::array verbs{
        Verb{"ping", &Partner::ping},
        Verb{"report", &Partner::report},
        Verb{"release", &Partner::release_asked},
        Verb{"record", &Partner::record, true, Role::record},
        Verb{"vcd", &Partner::vcd, false, Role::record, true},
        Verb{"fault", &Partner::fault, true, Role::fault},
        Verb{"stretch", &Partner::stretch, true, Role::fault},
        Verb{"wave", &Partner::wave, true, Role::wave},
        Verb{"quadrature", &Partner::quadrature, true, Role::quadrature},
        Verb{"uart-tx", &Partner::uart_tx, true, Role::uart_tx},
        Verb{"uart-rx", &Partner::uart_rx, true, Role::uart_rx},
        Verb{"spi-client", &Partner::spi_client, true, Role::spi_client},
        Verb{"spi-host", &Partner::spi_host, true, Role::spi_host},
        Verb{"i2c-ear", &Partner::i2c_ear, true, Role::i2c_ear},
        Verb{"i2c-target", &Partner::i2c_target, true, Role::i2c_target},
        Verb{"i2c-host", &Partner::i2c_host, true, Role::i2c_host},
        Verb{"drive", &Partner::drive},
        Verb{"pull", &Partner::pull},
        Verb{"let-go", &Partner::let_go},
        Verb{"read", &Partner::read},
        Verb{"supply", &Partner::supply},
        Verb{"reset", &Partner::reset},
        Verb{"console", &Partner::console, false, Role::console, true},
    };

    static inline std::array<Slot, role_count> slots_{};
    static inline std::array<uint32_t, 256> values_{};
    static inline std::array<uint8_t, 3> bits_{8, 8, 8};     ///< of a frame: the UART's receiver, the SPI's client and host
    static inline Samples kept_{};                          ///< the recording of a recorder let go of
    static inline VcdLines lines_{};
    static inline uint64_t longest_us_ = 0;
    static inline uint64_t reset_until_ = 0;
    static inline uint32_t sent_ = 0;
    static inline bool streaming_ = false;
    static inline bool cut_ = false;
    static inline bool struck_ = false;
    static inline bool seen_ = false;
    static inline bool resetting_ = false;
    static inline bool from_board_ = false;                 ///< the command in hand came over the board's console
};

} // namespace partner
