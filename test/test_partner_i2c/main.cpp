// The harness's partner at the ends of an I2C (test/partner/i2c.hpp), run on
// the PIO's model on the PC. Each role alone first: the target and the ear
// against a controller moved by hand on the board's pads, whose every bit and
// condition the test itself chose; the controller by the time of each edge it
// makes on the wire. Then against ST's block, version 2 and 3, under brio's
// own drivers, on wires that rise as slowly as each speed allows.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "host/sim_i2c_v2.hpp"
#include "test_partner/bench.hpp"

using namespace brio;
using namespace partner;

namespace {

using Kind = I2cEvent::Kind;
constexpr I2cEvent S{.kind = Kind::start};
constexpr I2cEvent E{.kind = Kind::stop};
constexpr I2cEvent S_cut(uint8_t bits) { return {.kind = Kind::start, .cut = bits}; }
constexpr I2cEvent E_cut(uint8_t bits) { return {.kind = Kind::stop, .cut = bits}; }
constexpr I2cEvent B(uint8_t v, bool acked = true) { return {.kind = Kind::byte, .value = v, .acked = acked}; }
using Story = std::vector<I2cEvent>;

std::string told(const Story& s) {
    constexpr char digits[] = "0123456789ABCDEF";
    std::string t;
    for (const I2cEvent& e : s) {
        if (e.kind == Kind::byte) {
            t += digits[e.value >> 4];
            t += digits[e.value & 15u];
            t += e.acked ? '+' : '-';
        } else {
            t += e.kind == Kind::start ? 'S' : 'P';
            if (e.cut != 0u) {
                t += std::to_string(e.cut);
            }
        }
        t += ' ';
    }
    return t;
}
Story ear() {
    Story s;
    IE::each([&](const I2cEvent& e) { s.push_back(e); });
    return s;
}

/// The harness's pull-ups on the two wires, which raise them at once.
void pull_ups() {
    for (const Net n : {Net::scl, Net::sda}) {
        const SimPadName pad{'R', number(n)};
        SimPads::join(SimPio::pad(pad_of(n)), pad);
        SimPads::configure(pad, SimPadMode::input, SimPull::up, false, 0);
    }
}

/// The pull-ups away: nothing of the partner's drives or pulls any net.
bool all_free() {
    for (const Net n : {Net::scl, Net::sda}) {
        SimPads::configure({'R', number(n)}, SimPadMode::analog, SimPull::none, false, 0);
        unboard(n);
    }
    return let_go();
}

/// A controller moved by hand: `half` cycles of the partner a half clock, sda
/// turned a fourth of the way into the low one.
struct Hand {
    uint32_t half = 187;                       // 400 kHz

    static void scl(bool high) { high ? unboard(Net::scl) : board(Net::scl, false); }
    static void sda(bool high) { high ? unboard(Net::sda) : board(Net::sda, false); }

    void start() const {
        sda(false);
        cycles(half);
    }
    void restart() const {
        scl(false);
        cycles(half / 4u);
        sda(true);
        cycles(half - half / 4u);
        scl(true);
        cycles(half);
        start();
    }
    void stop() const {
        scl(false);
        cycles(half / 4u);
        sda(false);
        cycles(half - half / 4u);
        scl(true);
        cycles(half);
        sda(true);
        cycles(2u * half);
    }
    bool bit(bool out) const {
        scl(false);
        cycles(half / 4u);
        sda(out);
        cycles(half - half / 4u);
        scl(true);
        cycles(half / 2u);
        const bool in = wire(Net::sda);
        cycles(half - half / 2u);
        return in;
    }
    /// The first `n` bits of a byte.
    void bits(uint8_t v, uint8_t n) const {
        for (uint8_t b = 0; b < n; ++b) {
            (void)bit((v & (0x80u >> b)) != 0u);
        }
    }
    bool send(uint8_t v) const {
        bits(v, 8);
        return !bit(true);
    }
    uint8_t take(bool ack) const {
        uint8_t v = 0;
        for (uint8_t b = 0; b < 8u; ++b) {
            v = static_cast<uint8_t>((v << 1) | (bit(true) ? 1u : 0u));
        }
        (void)bit(!ack);
        return v;
    }
};

std::vector<uint8_t> some_bytes(size_t n, uint32_t seed) {
    std::vector<uint8_t> v;
    for (uint32_t x = seed * 2654435761u + 0x9E37u; v.size() < n;) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        v.push_back(static_cast<uint8_t>(x >> 11));
    }
    return v;
}

} // namespace

// =============================================================================
// The ear
// =============================================================================

TEST_CASE("the ear: every byte, acknowledge, START and STOP in order, cut bytes with their bits") {
    for (const uint32_t half : {8u, 75u, 750u}) {                         // 9.4 MHz, 1 MHz, 100 kHz
        for (const uint32_t phase : {0u, 128u}) {
            power({.sys_hz = Board::sys_hz, .bus_hz = 16u * Board::sys_hz, .phase = phase});
            pull_ups();
            const Hand h{half};
            Story want;
            REQUIRE(IE::arm());
            for (const uint8_t v : {0x00, 0xFF, 0xA5, 0x01, 0x80}) {
                h.start();
                CHECK_FALSE(h.send(v));                                   // nobody acknowledges
                h.bits(static_cast<uint8_t>(~v), 8);
                (void)h.bit(false);                                       // a target that does
                h.stop();
                want.insert(want.end(), {S, B(v, false), B(static_cast<uint8_t>(~v)), E});
            }
            for (uint8_t n = 1; n < 9u; ++n) {
                h.start();
                h.bits(0x5A, n);
                h.restart();
                h.bits(0xC3, n);
                h.stop();
                want.insert(want.end(), {S, S_cut(n), E_cut(n)});
            }
            CAPTURE(half);
            CHECK(told(ear()) == told(want));
            CHECK(told(ear()) == told(want));                             // asking changes nothing
            h.start();
            h.stop();
            want.insert(want.end(), {S, E});
            CHECK(told(ear()) == told(want));
            CHECK_FALSE(IE::full());
            IE::release();
            CHECK(told(ear()) == told(want));                             // and it is kept
            clean();
        }
    }
}

TEST_CASE("the ear armed in the middle of a byte: nothing is a byte before a START") {
    power();
    pull_ups();
    const Hand h{};
    h.start();
    h.bits(0x10, 3);
    REQUIRE(IE::arm());
    h.bits(0xFF, 8);
    h.restart();
    (void)h.send(0x42);
    h.stop();
    CHECK(told(ear()) == told({S, B(0x42, false), E}));
    REQUIRE(IE::arm());                                                   // and from the start again
    CHECK(ear().empty());
}

TEST_CASE("the ear on a bus at rest: clocks after a STOP are no byte, and armed again it misses no START") {
    power();
    pull_ups();
    const Hand h{};
    REQUIRE(IE::arm());
    h.start();
    (void)h.send(0x42);
    h.stop();
    h.bits(0xFF, 8);
    (void)h.bit(true);
    (void)h.bit(true);                                                    // whose fall would end the byte
    cycles(200);
    CHECK(told(ear()) == told({S, B(0x42, false), E}));
    // The machine keeps in Y the levels it saw last, which are the bus's now.
    for (uint8_t again = 0; again < 3u; ++again) {
        REQUIRE(IE::arm());
        h.start();
        h.stop();
        CHECK(told(ear()) == told({S, E}));
    }
    clean();
}

TEST_CASE("the ear's memory full: what is in it is right, and it says so") {
    using One = I2cEar<Board, 0, 3, 1, 1>;                                // the first look and fifteen changes
    power();
    pull_ups();
    REQUIRE(One::arm());
    for (uint8_t i = 0; i < 15u; ++i) {
        CHECK_FALSE(One::full());
        Hand::scl(i % 2u != 0u);
        cycles(20);
    }
    CHECK(One::full());
    One::release();
    clean();
}

TEST_CASE("the ear's memory full, the bus going on: the bytes that found room are whole") {
    using Small = I2cEar<Board, 0, 3, 1, 4>;                              // 64 changes
    power();
    pull_ups();
    const Hand h{40};
    REQUIRE(Small::arm());
    h.start();
    for (uint8_t i = 0; i < 6u; ++i) {
        (void)h.send(0xAA);
    }
    CHECK(Small::full());
    Story s;
    Small::each([&](const I2cEvent& e) { s.push_back(e); });
    CHECK(told(s) == told({S, B(0xAA, false), B(0xAA, false)}));          // 1 + 27 changes a byte
    Small::release();
    CHECK(all_free());
}

// =============================================================================
// The target
// =============================================================================

TEST_CASE("the target acknowledges its own address and no other, in both directions") {
    for (const uint16_t own : {0x00, 0x42, 0x55, 0x7F}) {
        power();
        pull_ups();
        const Hand h{75};
        REQUIRE(IT::arm({.address = own}, {}));
        for (uint16_t a = 0; a < 0x80u; ++a) {
            for (const uint8_t read : {0, 1}) {
                h.start();
                const bool acked = h.send(static_cast<uint8_t>((a << 1) | read));
                h.stop();
                CAPTURE(own);
                CAPTURE(a);
                CHECK(acked == (a == own));
            }
        }
        clean();
    }
}

TEST_CASE("the target takes as many data bytes as it was told, and refuses the ones after") {
    for (uint32_t take = 0; take < 6u; ++take) {
        power();
        pull_ups();
        const Hand h{};
        REQUIRE(IE::arm());
        REQUIRE(IT::arm({.address = 0x31, .take = take}, {}));
        const auto bytes = some_bytes(6, take + 3u);
        Story want{S, B(0x62)};
        h.start();
        CHECK(h.send(0x62));
        for (uint32_t i = 0; i < 6u; ++i) {
            CAPTURE(take);
            CAPTURE(i);
            const bool more = h.send(bytes[i]);
            CHECK(more == (i < take));
            want.push_back(B(bytes[i], more));
        }
        h.stop();
        want.push_back(E);
        CHECK(told(ear()) == told(want));
        // The address is still its own, the count spent.
        h.start();
        CHECK(h.send(0x62));
        CHECK_FALSE(h.send(0x00));
        h.stop();
        clean();
    }
}

TEST_CASE("the target answers a read, on from where the last one stopped, then 0xFF") {
    const auto answers = some_bytes(7, 21);
    for (const uint32_t half : {75u, 187u, 750u}) {
        power();
        pull_ups();
        const Hand h{half};
        REQUIRE(IT::arm({.address = 0x42}, answers));
        size_t next = 0;
        for (const uint8_t n : {1, 3, 2, 4}) {
            h.start();
            CHECK(h.send(0x85));
            for (uint8_t i = 0; i < n; ++i, ++next) {
                CAPTURE(half);
                CAPTURE(next);
                CHECK(h.take(i + 1u < n) == (next < answers.size() ? answers[next] : 0xFFu));
            }
            CHECK(wire(Net::sda));                                        // refused: it let go
            h.stop();
        }
        clean();
    }
}

TEST_CASE("a write, a repeated START and a read: the register's way, over and over") {
    const auto answers = some_bytes(12, 5);
    power();
    pull_ups();
    const Hand h{75};
    REQUIRE(IE::arm());
    REQUIRE(IT::arm({.address = 0x50, .take = 100}, answers));
    Story want;
    for (uint8_t round = 0; round < 6u; ++round) {
        h.start();
        CHECK(h.send(0xA0));
        CHECK(h.send(round));
        h.restart();
        CHECK(h.send(0xA1));
        CHECK(h.take(true) == answers[2u * round]);
        CHECK(h.take(false) == answers[2u * round + 1u]);
        h.stop();
        want.insert(want.end(), {S, B(0xA0), B(round), S, B(0xA1), B(answers[2u * round]),
                                 B(answers[2u * round + 1u], false), E});
    }
    CHECK(told(ear()) == told(want));
    clean();
}

TEST_CASE("a second address: the general call, another one, the same one twice") {
    for (const uint8_t second : {0x00, 0x2A, 0x43, 0x42}) {
        power();
        pull_ups();
        const Hand h{75};
        REQUIRE(IT::arm({.address = 0x42, .second = second, .take = 1000}, {}));
        for (uint16_t a = 0; a < 0x80u; ++a) {
            CAPTURE(int(second));
            CAPTURE(a);
            h.start();
            const bool own = a == 0x42u || a == second;
            CHECK(h.send(static_cast<uint8_t>(a << 1)) == own);
            CHECK(h.send(0xA5) == own);
            CHECK(h.send(static_cast<uint8_t>(0x84)) == own);             // its address as a byte of data
            h.stop();
        }
        clean();
    }
}

TEST_CASE("a ten-bit address: two bytes acknowledged, the read after a repeated START") {
    const auto answers = some_bytes(3, 9);
    for (const uint16_t own : {0x000, 0x2A5, 0x3FF, 0x155}) {
        power();
        pull_ups();
        const Hand h{75};
        const uint8_t header = i2c_header(own);
        CHECK(header == (0xF0u | ((own >> 8) << 1)));
        REQUIRE(IE::arm());
        REQUIRE(IT::arm({.address = own, .ten = true, .take = 2}, answers));
        h.start();
        CHECK(h.send(header));
        CHECK(h.send(static_cast<uint8_t>(own)));
        CHECK(h.send(0x77));
        h.restart();
        CHECK(h.send(static_cast<uint8_t>(header | 1u)));
        CHECK(h.take(true) == answers[0]);
        CHECK(h.take(false) == answers[1]);
        h.stop();
        for (uint8_t other = 0; other < 4u; ++other) {
            h.start();
            CHECK(h.send(static_cast<uint8_t>(0xF0u | (other << 1))) == (other == (own >> 8)));
            h.stop();
        }
        CHECK(told(ear()).starts_with(told({S, B(header), B(static_cast<uint8_t>(own)), B(0x77), S,
                                            B(static_cast<uint8_t>(header | 1u)), B(answers[0]), B(answers[1], false), E})));
        clean();
    }
}

TEST_CASE("a ten-bit address's second byte is none of those it takes") {
    power();
    pull_ups();
    const Hand h{75};
    REQUIRE(IT::arm({.address = 0x2A5, .ten = true, .take = 1}, {}));
    h.start();
    CHECK(h.send(i2c_header(0x2A5)));
    CHECK(h.send(0xA5));
    CHECK(h.send(0x77));
    CHECK_FALSE(h.send(0x78));
    h.stop();
    IT::release();
    clean();
}

TEST_CASE("a START or a STOP in the middle of a byte: the target begins again") {
    const auto answers = some_bytes(40, 2);
    for (uint8_t n = 0; n < 9u; ++n) {
        for (const bool reading : {false, true}) {
            for (const bool stop : {false, true}) {
                CAPTURE(int(n));
                CAPTURE(reading);
                CAPTURE(stop);
                power();
                pull_ups();
                const Hand h{75};
                const std::vector<uint8_t> high(4, 0xFF);                 // a 0 sent would hold sda: no condition is there
                REQUIRE(IT::arm({.address = 0x42, .take = 1000}, high));
                h.start();
                CHECK(h.send(reading ? 0x85 : 0x84));
                if (!reading) {
                    CHECK(h.send(0x12));
                }
                h.bits(0xFF, n);
                if (stop) {
                    h.stop();
                    h.start();
                } else {
                    h.restart();
                }
                CHECK(h.send(0x84));
                CHECK(h.send(0x34));
                h.restart();
                CHECK_FALSE(h.send(0x86));
                h.stop();
                CHECK(wire(Net::sda));
                clean();
            }
        }
    }
}

TEST_CASE("the target's sda, edge by edge: turned `hold` and a few cycles after the clock's fall, still else") {
    for (const uint8_t hold : {0, 15, 31}) {
        for (const uint32_t phase : {0u, 100u, 200u}) {
            power({.sys_hz = Board::sys_hz, .bus_hz = 16u * Board::sys_hz, .phase = phase});
            pull_ups();
            const Hand h{100};
            const std::vector<uint8_t> answers{0xAA, 0x55, 0x00};
            REQUIRE(IT::arm({.address = 0x42, .hold = hold}, answers));
            // The address itself moves nothing of the target's.
            h.start();
            h.bits(0x85, 8);
            h.scl(false);
            uint64_t fell = SimBus::now();
            h.sda(true);
            double least = 1e9;
            double most = 0;
            const auto turns = [&](bool level) {
                const uint64_t t = when(Net::sda, level, 80);
                const double after = static_cast<double>(t - fell) / 16.0;
                least = std::min(least, after);
                most = std::max(most, after);
            };
            // The acknowledge, then 10101010: a turn at every clock.
            bool level = false;
            for (uint8_t b = 0; b < 9u; ++b) {
                turns(level);
                cycles(100);
                h.scl(true);
                cycles(100);
                CHECK(wire(Net::sda) == level);
                h.scl(false);
                fell = SimBus::now();
                level = b % 2u == 0u;
            }
            CAPTURE(int(hold));
            CAPTURE(phase);
            CAPTURE(least);
            CAPTURE(most);
            CHECK(least >= 4.0 + hold);
            CHECK(most <= 7.0 + hold);
            clean();
        }
    }
}

TEST_CASE("the fastest clock the target follows is the one its header states") {
    const auto answers = some_bytes(4, 31);
    // Both halves 20 cycles and the hold: right; nothing under it is promised.
    for (const uint8_t hold : {0, 15}) {
        power();
        pull_ups();
        const Hand h{20u + hold};
        REQUIRE(IT::arm({.address = 0x42, .take = 10, .hold = hold}, answers));
        h.start();
        CHECK(h.send(0x84));
        CHECK(h.send(0x01));
        h.restart();
        CHECK(h.send(0x85));
        for (uint8_t i = 0; i < 4u; ++i) {
            CHECK(h.take(i < 3u) == answers[i]);
        }
        h.stop();
        clean();
    }
}

TEST_CASE("the target let go of in the middle of a 0: no net is held, and the block is free") {
    power();
    pull_ups();
    const Hand h{};
    const std::vector<uint8_t> zeroes(4, 0);
    REQUIRE(IT::arm({.address = 0x42}, zeroes));
    CHECK(IT::armed());
    h.start();
    CHECK(h.send(0x85));
    (void)h.bit(true);
    REQUIRE_FALSE(wire(Net::sda));
    IT::release();
    CHECK(wire(Net::sda));
    CHECK_FALSE(IT::armed());
    IT::release();
    h.stop();
    REQUIRE(IH::arm({.address = 0x42}, {}));                              // the controller finds its room
    IH::release();
    // Armed again it starts with the first answer.
    const std::vector<uint8_t> others{0x3C, 0xC3};
    REQUIRE(IT::arm({.address = 0x42}, others));
    h.start();
    CHECK(h.send(0x85));
    CHECK(h.take(false) == 0x3Cu);
    h.stop();
    IT::release();
    CHECK(all_free());
    clean();
}

TEST_CASE("the target let go of at any cycle of its address's last clock: armed again it remembers nothing") {
    for (uint32_t k = 0; k < 24u; ++k) {
        power();
        pull_ups();
        const Hand h{};
        CAPTURE(k);
        REQUIRE(IT::arm({.address = 0x42, .second = 0x43}, {}));
        h.start();
        h.bits(0x85, 7);
        h.scl(false);
        cycles(h.half);
        h.sda(true);
        cycles(h.half);
        h.scl(true);
        cycles(k);
        IT::release();
        for (uint8_t sm = 0; sm < 4u; ++sm) {
            CHECK(((Board::Block<2>::enabled() >> sm) & 1u) == 0u);
        }
        h.stop();
        REQUIRE(IT::arm({.address = 0x42}, {}));
        h.start();
        CHECK_FALSE(h.send(0x86));                                        // another's address
        h.stop();
        h.start();
        CHECK(h.send(0x84));
        h.stop();
        IT::release();
        clean();
    }
}

TEST_CASE("what the target refuses") {
    power();
    const std::vector<uint8_t> many(257, 0);
    CHECK_FALSE(IT::arm({.address = 0x80}, {}));
    CHECK_FALSE(IT::arm({.address = 0x400, .ten = true}, {}));
    CHECK_FALSE(IT::arm({.address = 0x42, .second = 0x80}, {}));
    CHECK_FALSE(IT::arm({.address = 0x42, .hold = 32}, {}));
    CHECK_FALSE(IT::arm({.address = 0x42, .take = (1u << 28) - 1u}, {}));
    CHECK_FALSE(IT::arm({.address = 0x42}, many));
    CHECK_FALSE(IT::armed());
    REQUIRE(L::drive(Net::sda, false));
    CHECK_FALSE(IT::arm({.address = 0x42}, {}));
    CHECK_FALSE(IH::arm({.address = 0x42}, {}));
    CHECK_FALSE(wire(Net::sda));                                          // and the other role's net stays its
    L::release();
    REQUIRE(IH::arm({.address = 0x42}, {}));
    CHECK_FALSE(IT::arm({.address = 0x42}, {}));                          // the block is not empty
    IH::release();
    // An instruction of anybody's in the block, sda nobody's: refused, and sda
    // still nobody's.
    constexpr auto four = i2c_ear_program();
    const auto at = Board::Block<2>::add(four);
    REQUIRE(at);
    CHECK_FALSE(IT::arm({.address = 0x42}, {}));
    CHECK(Nets<Board>::free(Net::sda));
    Board::Block<2>::unload(*at, 4);
    REQUIRE(IT::arm({.address = 0x42}, std::span(many).first(256)));
    clean();
}

// =============================================================================
// The controller
// =============================================================================

namespace {

/// The two wires written down by themselves: each change at its bus cycle.
struct Lines {
    struct Change {
        double at;                             ///< in cycles of the partner, from the making
        bool scl, sda;
    };
    std::vector<Change> changes{};

    Lines() {
        begun_ = SimBus::now();
        for (uint8_t i = 0; i < 2u; ++i) {
            const SimPadName pad{'Q', i};
            SimPads::route(pad, 1, signal_[i]);
            signal_[i].seen = true;
            signal_[i].self = this;
            signal_[i].moved = [](void* self) { static_cast<Lines*>(self)->see(); };
            SimPads::join(SimPio::pad(pad_of(i == 0u ? Net::scl : Net::sda)), pad);
            SimPads::configure(pad, SimPadMode::function, SimPull::none, false, 1);
        }
        changes.clear();
    }
    ~Lines() { signal_[0].moved = signal_[1].moved = nullptr; }
    Lines(const Lines&) = delete;
    Lines& operator=(const Lines&) = delete;

    /// Each rise of scl, and how long the low half before it lasted.
    struct Clock {
        double rise, low;
    };
    std::vector<Clock> clocks() const {
        std::vector<Clock> v;
        bool scl = true;
        double fell = 0;
        for (const Change& c : changes) {
            if (scl && !c.scl) {
                fell = c.at;
            } else if (!scl && c.scl) {
                v.push_back({c.at, c.at - fell});
            }
            scl = c.scl;
        }
        return v;
    }

private:
    void see() {
        changes.push_back({static_cast<double>(SimBus::now() - begun_) / 16.0, wire(Net::scl), wire(Net::sda)});
    }
    static inline std::array<SimSignal, 2> signal_{};
    uint64_t begun_ = 0;
};

/// The controller waited for, `most` cycles.
bool over(uint32_t most = 4'000'000) {
    for (uint32_t t = 0; t < most && !IH::done(); t += 64u) {
        cycles(64);
    }
    return IH::done();
}
std::vector<uint8_t> read_bytes() {
    std::vector<uint8_t> v;
    IH::each_read([&](uint16_t i, uint8_t b) {
        CHECK(i == v.size());
        v.push_back(b);
    });
    return v;
}

// The rate is never above the one asked, and under it by less than the steps'
// quantum, five or six: one cycle of the machine each, plus the one the
// divider rounds.
constexpr bool paces_right() {
    for (const uint32_t hz : {458u, 1'000u, 9'999u, 50'000u, 99'999u, 100'000u, 123'456u, 400'000u, 434'783u, 1'000'000u,
                              1'700'000u, 2'200'000u, 2'272'727u}) {
        const auto p = i2c_pace(150'000'000, hz);
        if (!p) {
            return false;
        }
        const uint64_t made = p->clock();
        const uint64_t asked = (150'000'000ull + hz - 1u) / hz;
        if (p->high != (hz <= 100'000u ? 3u : 2u)) {
            return false;
        }
        if (made < asked || made > asked + (4ull + p->high) * p->divider || p->before < 3u || p->after < 3u || p->before > 31u ||
            p->after > 31u) {
            return false;
        }
    }
    return true;
}
static_assert(paces_right());
static_assert(!i2c_pace(150'000'000, 0) && !i2c_pace(150'000'000, 2'307'693));

} // namespace

TEST_CASE("the controller's clock on the wire: the rate it says, three steps low, sda still while scl is high") {
    for (const uint32_t hz : {2'200'000u, 1'000'000u, 400'000u, 100'000u, 20'000u}) {
        CAPTURE(hz);
        power(fine);
        pull_ups();
        REQUIRE(IH::arm({.hz = hz, .address = 0x35}, std::array<uint8_t, 2>{0xC5, 0x0F}));
        const Lines lines;
        CHECK_FALSE(IH::done());
        REQUIRE(over());
        const auto clocks = lines.clocks();
        REQUIRE(clocks.size() == 28u);                                    // three frames and the STOP's
        const double pace = static_cast<double>(i2c_pace(Board::sys_hz, hz)->clock());
        CHECK(IH::hz() == static_cast<uint32_t>(Board::sys_hz / pace));
        CHECK(IH::hz() <= hz);
        const double step = static_cast<double>(i2c_pace(Board::sys_hz, hz)->step());
        const double divider = static_cast<double>(i2c_pace(Board::sys_hz, hz)->divider);
        for (size_t i = 0; i < clocks.size(); ++i) {
            CAPTURE(i);
            CHECK(clocks[i].low == 3.0 * step);
            if (i != 0u) {
                const double period = clocks[i].rise - clocks[i - 1u].rise;
                CHECK(period >= pace);
                CHECK(period <= pace + divider);                          // a 1 sent has its look at sda
            }
        }
        // Only the first and the last change of sda come while scl is high;
        // the others a step after its fall, two before its rise.
        unsigned conditions = 0;
        double fell = 0;
        bool sda = true;
        bool scl = true;
        for (const Lines::Change& c : lines.changes) {
            if (c.sda != sda && c.scl && scl) {
                ++conditions;
            } else if (c.sda != sda) {
                CHECK(!c.scl);
                CHECK(c.at - fell == step);
            }
            if (scl && !c.scl) {
                fell = c.at;
            }
            sda = c.sda;
            scl = c.scl;
        }
        CHECK(conditions == 2u);
        const I2cOutcome o = IH::outcome();
        CHECK(o.refused == 0u);                                           // nobody is there
        CHECK(o.clocks == 27u);
        CHECK_FALSE(o.lost);
        CHECK(o.read == 0u);
        clean();
    }
}

// RM0481 53.4.9, the table of the I2C's timings: the least tHIGH, tLOW,
// tHD;STA, tSU;STA and tSU;STO of each mode, on wires that rise as slowly as
// the mode allows and on wires that rise at once. A line reads high when its
// rise is over, so a time counted from a rise is the whole of what is left.
TEST_CASE("the controller keeps the standard's least times, however slowly the wires rise") {
    struct Mode {
        uint32_t hz, rise_ns, high, low, start_hold, restart_setup, stop_setup;
    };
    constexpr Mode modes[]{{50'000, 1'000, 4'000, 4'700, 4'000, 4'700, 4'000},
                           {100'000, 1'000, 4'000, 4'700, 4'000, 4'700, 4'000},
                           {400'000, 300, 600, 1'300, 600, 600, 600},
                           {1'000'000, 120, 260, 500, 260, 260, 260}};
    for (const Mode& m : modes) {
        for (const uint32_t rise : {0u, m.rise_ns / 3u, m.rise_ns}) {
            CAPTURE(m.hz);
            CAPTURE(rise);
            power(fine);
            pull_ups();
            for (const Net n : {Net::scl, Net::sda}) {
                SimPads::slow(SimPio::pad(pad_of(n)), rise * 24u / 10u);  // 2.4 bus cycles a nanosecond
            }
            REQUIRE(IH::arm({.hz = m.hz, .address = 0x35, .read = 1}, std::array<uint8_t, 1>{0xA5}));
            const Lines lines;
            REQUIRE(over());
            const auto ns = [](double cycles) { return cycles * 1'000.0 / 150.0; };
            bool scl = true, sda = true;
            double scl_moved = 0, sda_moved = 0;
            unsigned starts = 0, stops = 0, highs = 0;
            for (const Lines::Change& c : lines.changes) {
                if (scl && c.scl && c.sda != sda) {
                    if (c.sda) {
                        CHECK(ns(c.at - scl_moved) >= m.stop_setup);
                        ++stops;
                    } else {
                        if (starts++ != 0u) {
                            CHECK(ns(c.at - scl_moved) >= m.restart_setup);
                        }
                    }
                }
                if (scl && !c.scl) {
                    // From a START the hold, else the clock's high half.
                    CHECK(ns(c.at - std::max(scl_moved, sda_moved)) >= (sda_moved > scl_moved ? m.start_hold : m.high));
                    ++highs;
                }
                if (!scl && c.scl) {
                    CHECK(ns(c.at - scl_moved) >= m.low);
                }
                scl_moved = c.scl != scl ? c.at : scl_moved;
                sda_moved = c.sda != sda ? c.at : sda_moved;
                scl = c.scl;
                sda = c.sda;
            }
            CHECK(starts == 2u);
            CHECK(stops == 1u);
            CHECK(highs == 38u);                                          // the START's, four frames, the repeated START's
            clean();
        }
    }
}

TEST_CASE("the controller's transfers as the ear hears them, and what a cut makes of them") {
    const std::array<uint8_t, 2> two{0x12, 0xF0};
    struct Case {
        I2cHostSettings s;
        size_t writes;
        Story want;
    };
    const Case whole[]{
        {{.address = 0x42}, 0, {S, B(0x84, false), E}},
        {{.address = 0x42}, 2, {S, B(0x84, false), B(0x12, false), B(0xF0, false), E}},
        {{.address = 0x42, .read = 2}, 0, {S, B(0x85, false), B(0xFF), B(0xFF, false), E}},
        {{.address = 0x7F, .read = 1}, 1, {S, B(0xFE, false), B(0x12, false), S, B(0xFF, false), B(0xFF, false), E}},
        {{.address = 0x2A5, .ten = true}, 1, {S, B(0xF4, false), B(0xA5, false), B(0x12, false), E}},
        {{.address = 0x2A5, .ten = true, .read = 1},
         0,
         {S, B(0xF4, false), B(0xA5, false), S, B(0xF5, false), B(0xFF, false), E}},
    };
    for (const Case& c : whole) {
        power();
        pull_ups();
        REQUIRE(IE::arm());
        I2cHostSettings s = c.s;
        s.hz = 1'000'000;
        REQUIRE(IH::arm(s, std::span(two).first(c.writes)));
        REQUIRE(over());
        CHECK(told(ear()) == told(c.want));
        CHECK(IH::outcome().read == s.read);
        CHECK(read_bytes() == std::vector<uint8_t>(s.read, 0xFF));
        CHECK(wire(Net::scl));
        CHECK(wire(Net::sda));
        clean();
    }
    // A STOP after every number of clocks, the repeated START's not counted.
    for (uint16_t n = 0; n <= 36u; ++n) {
        CAPTURE(n);
        power();
        pull_ups();
        REQUIRE(IE::arm());
        REQUIRE(IH::arm({.hz = 1'000'000, .address = 0x42, .read = 1, .cut = n}, std::span(two).first(1)));
        REQUIRE(over());
        Story want{S};
        const Story full{B(0x84, false), B(0x12, false), B(0x85, false), B(0xFF, false)};
        for (uint16_t f = 0; f < n / 9u; ++f) {
            if (f == 2u) {
                want.push_back(S);
            }
            want.push_back(full[f]);
        }
        if (n > 18u && n < 27u) {
            want.push_back(S);
        }
        want.push_back(E_cut(static_cast<uint8_t>(n % 9u)));
        CHECK(told(ear()) == told(want));
        CHECK(IH::outcome().clocks == n);
        CHECK(IH::outcome().refused == (n < 9u ? I2cOutcome::none : 0u));
        clean();
    }
    CHECK_FALSE(IH::arm({.address = 0x42, .cut = 28}, two));
    REQUIRE(IH::arm({.address = 0x42, .cut = 27}, two));
}

TEST_CASE("a START alone: sda low as long as asked, scl never") {
    for (const uint32_t length : {1'000u, 1'600u, 60'000u}) {
        power(fine);
        pull_ups();
        REQUIRE(IH::arm({.hz = 1'000'000, .address = 0x42, .alone = length}, {}));
        const Lines lines;
        REQUIRE(over());
        REQUIRE(lines.changes.size() == 2u);
        CHECK(lines.changes[0].scl);
        CHECK(lines.changes[1].scl);
        const double low = lines.changes[1].at - lines.changes[0].at;
        CHECK(low >= length);
        CHECK(low < length + i2c_pace(Board::sys_hz, 1'000'000)->step());
        CHECK(IH::outcome().clocks == 0u);
        clean();
    }
}

TEST_CASE("the controller waits for scl, however long another holds it, and the high half is whole after it") {
    for (const uint32_t length : {300u, 5'000u, 400'000u}) {
        power(fine);
        pull_ups();
        REQUIRE(IE::arm());
        REQUIRE(IH::arm({.hz = 400'000, .address = 0x42}, std::array<uint8_t, 2>{0x99, 0x66}));
        const Lines lines;
        run_until(200'000, [&] {
            SimBus::advance(1);
            return SimPads::falls(SimPio::pad(pad_of(Net::scl))) == i2c_fall(1, 4);
        });
        board(Net::scl, false);                                           // the board's target stretches it
        cycles(length);
        unboard(Net::scl);
        REQUIRE(over());
        CHECK(told(ear()) == told({S, B(0x84, false), B(0x99, false), B(0x66, false), E}));
        const auto clocks = lines.clocks();
        REQUIRE(clocks.size() == 28u);
        const I2cPace pace = *i2c_pace(Board::sys_hz, 400'000);
        const double step = pace.step();
        // After a hold the high half misses the delay before the look, spent
        // while scl was still low.
        const double least = 2.0 * step - pace.divider * (pace.before + 1.0);
        // Bit 4 of the first data byte is the 14th clock.
        for (size_t i = 0; i < clocks.size(); ++i) {
            CAPTURE(i);
            const bool held = i == 13u;
            CHECK(clocks[i].low >= (held ? length : 3.0 * step));
            CHECK(clocks[i].low <= (held ? std::max<double>(length + 4u, 3.0 * step) : 3.0 * step));
            if (i + 1u < clocks.size()) {
                CHECK(clocks[i + 1u].rise - clocks[i + 1u].low - clocks[i].rise >= (held ? least : 2.0 * step));
            }
        }
        clean();
    }
}

TEST_CASE("the clock held at the STOP: it is made all the same, when the clock is let go of") {
    power(fine);
    pull_ups();
    REQUIRE(IE::arm());
    REQUIRE(IH::arm({.hz = 400'000, .address = 0x42}, {}));
    run_until(200'000, [] {
        SimBus::advance(1);
        return SimPads::falls(SimPio::pad(pad_of(Net::scl))) == i2c_fall(1, 0);
    });
    board(Net::scl, false);
    cycles(10'000);                                                       // many bits long
    CHECK_FALSE(wire(Net::sda));
    CHECK_FALSE(IH::done());
    unboard(Net::scl);
    REQUIRE(over());
    CHECK(told(ear()) == told({S, B(0x84, false), E}));
    clean();
}

TEST_CASE("the arbitration lost at the first 1 that reads 0: both lines let go of, and which bit it was") {
    for (uint8_t zero = 0; zero < 16u; ++zero) {
        if (zero == 8u) {
            continue;                                                     // the acknowledge is not its own to lose
        }
        // Ones everywhere but the address's direction, and somebody pulls sda
        // low in the low half of clock `zero`.
        CAPTURE(int(zero));
        power(fine);
        pull_ups();
        REQUIRE(IH::arm({.hz = 400'000, .address = 0x7F}, std::array<uint8_t, 2>{0xFF, 0xFF}));
        const Lines lines;
        if (zero == 7u) {
            continue;                                                     // the direction it says is 0 itself
        }
        const uint32_t bit = i2c_fall(zero / 9u, zero % 9u);
        run_until(200'000, [&] {
            SimBus::advance(1);
            return SimPads::falls(SimPio::pad(pad_of(Net::scl))) == bit;
        });
        board(Net::sda, false);
        REQUIRE(over());
        const I2cOutcome o = IH::outcome();
        CHECK(o.lost);
        CHECK(o.clocks == zero + 1u);
        CHECK(o.refused == (zero > 8u ? 0u : I2cOutcome::none));
        CHECK(wire(Net::scl));
        unboard(Net::sda);
        cycles(3'000);
        CHECK(wire(Net::sda));
        CHECK(lines.clocks().size() == zero + 1u);                        // no clock more
        CHECK(IH::outcome().clocks == zero + 1u);
        IH::release();
        CHECK(IH::outcome().lost);
        CHECK(IH::outcome().clocks == zero + 1u);
        clean();
    }
}

TEST_CASE("the arbitration lost and the role let go of before anybody asked: what it saw is kept") {
    for (const uint8_t zero : {uint8_t{2}, uint8_t{12}}) {
        CAPTURE(int(zero));
        power(fine);
        pull_ups();
        REQUIRE(IH::arm({.hz = 400'000, .address = 0x7F}, std::array<uint8_t, 2>{0xFF, 0xFF}));
        const uint32_t bit = i2c_fall(zero / 9u, zero % 9u);
        run_until(200'000, [&] {
            SimBus::advance(1);
            return SimPads::falls(SimPio::pad(pad_of(Net::scl))) == bit;
        });
        board(Net::sda, false);
        REQUIRE(over());
        IH::release();
        CHECK(IH::outcome().lost);
        CHECK(IH::outcome().clocks == zero + 1u);
        unboard(Net::sda);
        clean();
    }
}

TEST_CASE("armed on an edge whose level stands already: it waits for the edge") {
    power(fine);
    pull_ups();
    board(Net::rdy, true);
    REQUIRE(IH::arm({.hz = 400'000, .address = 0x42, .after = Edge{Net::rdy, true}}, {}));
    cycles(20'000);
    CHECK(wire(Net::sda));
    board(Net::rdy, false);
    cycles(1'000);
    CHECK(wire(Net::sda));
    board(Net::rdy, true);
    (void)when(Net::sda, false, 400);
    REQUIRE(over());
    clean();
}

TEST_CASE("armed on an edge: sda falls so many cycles after it, and not before") {
    for (const uint32_t hz : {1'000'000u, 100'000u}) {
        for (const bool rising : {false, true}) {
            power(fine);
            pull_ups();
            board(Net::rdy, !rising);
            const uint32_t divider = i2c_pace(Board::sys_hz, hz)->divider;
            const I2cHostSettings s{.hz = hz, .address = 0x42, .after = Edge{Net::rdy, rising}};
            REQUIRE(IH::arm(s, {}));
            CHECK(IH::stays(s) == divider);
            cycles(20'000);
            CHECK(wire(Net::sda));
            CHECK_FALSE(IH::done());
            board(Net::rdy, rising);
            const uint64_t edge = SimBus::now();
            const double after = static_cast<double>(when(Net::sda, false, 400) - edge) / 16.0;
            CAPTURE(after);
            CHECK(after >= 2.0 + 1.0 * divider);
            CHECK(after <= 3.0 + 3.0 * divider);
            REQUIRE(over());
            clean();
        }
    }
}

TEST_CASE("the longest transfer fits its script at every rate, ten-bit addresses and a repeated START included") {
    const auto bytes = some_bytes(256, 5);
    for (const uint32_t hz : {100'000u, 400'000u}) {
        CAPTURE(hz);
        power();
        pull_ups();
        CHECK(IH::arm({.hz = hz, .address = 0x42}, bytes));
        CHECK(IH::arm({.hz = hz, .address = 0x142, .ten = true, .read = 1}, std::span{bytes}.first(255)));
        CHECK_FALSE(IH::arm({.hz = hz, .address = 0x142, .ten = true, .read = 1}, bytes));
        IH::release();
        clean();
    }
}

TEST_CASE("what the controller refuses") {
    power();
    pull_ups();
    const std::vector<uint8_t> many(256, 0x5A);
    CHECK_FALSE(IH::arm({.hz = 0}, {}));
    CHECK_FALSE(IH::arm({.hz = 3'000'000}, {}));
    CHECK_FALSE(IH::arm({.address = 0x80}, {}));
    CHECK_FALSE(IH::arm({.address = 0x400, .ten = true}, {}));
    CHECK_FALSE(IH::arm({.read = 1}, many));
    CHECK_FALSE(IH::arm({.hz = 1'000'000, .alone = 100'000'000}, {}));
    CHECK_FALSE(IH::done());
    REQUIRE(L::drive(Net::scl, false));
    CHECK_FALSE(IH::arm({}, {}));
    L::release();
    // The longest there is, every way.
    REQUIRE(IH::arm({.hz = 2'000'000, .address = 0x3FF, .ten = true, .read = 1}, std::span(many).first(255)));
    REQUIRE(over());
    CHECK(IH::outcome().clocks == 9u * (2u + 255u + 1u + 1u));
    IH::release();
    CHECK(all_free());
    clean();
}

// =============================================================================
// One end the partner's, the other brio's driver of ST's I2C, version 2 or 3
// =============================================================================

namespace {

constexpr StI2cPins<SimPinSel, SimPinSpeed> host_pins{.scl = {'B', 6, SimPinFunction::af4},
                                                      .sda = {'B', 7, SimPinFunction::af4}};
constexpr StI2cPins<SimPinSel, SimPinSpeed> client_pins{.scl = {'B', 10, SimPinFunction::af4},
                                                        .sda = {'B', 12, SimPinFunction::af4}};

/// A speed with the slowest rise and the highest rate its mode has (RM0444
/// 32.4.10's table of the standard's figures).
struct Speed {
    StI2cSpeed speed;
    uint32_t hz;
    uint32_t rise_ns;
};
constexpr Speed speeds[]{{StI2cSpeed::standard_100k, 100'000, 1'000},
                         {StI2cSpeed::fast_400k, 400'000, 300},
                         {StI2cSpeed::fast_plus_1m, 1'000'000, 120}};

template <typename R, SimI2cClock k = SimI2cClock::core>
struct St {
    using Chip = SimI2c<R>;
    using Host = I2cV2Host<Chip, 1, host_pins>;
    using Client = I2cV2Client<Chip, 2, client_pins>;
    static constexpr SimClock<Chip::core_hz> clock{};
    static constexpr StI2cSetup<Chip> setup{.kernel = k, .internal_pull_up = true};

    static inline unsigned ends = 0;
    static inline unsigned stops = 0;
    static inline std::vector<uint8_t> heard{};
    static inline std::vector<uint8_t> answers{};
    static inline size_t given = 0;
    static inline bool sending = false;
    static inline std::array<uint8_t, 32> out{}, in{};

    static void serve() {
        switch (Client::service()) {
            case StI2cClientEvent::addressed: sending = Client::host_reads_last(); break;
            case StI2cClientEvent::byte_received: heard.push_back(Client::take()); break;
            case StI2cClientEvent::byte_wanted:
                Client::give(given < answers.size() ? answers[given] : uint8_t{0xEE});
                ++given;
                if (!sending) {
                    Client::flush();
                    --given;
                }
                break;
            case StI2cClientEvent::nacked:
                Client::flush();
                sending = false;
                break;
            case StI2cClientEvent::stop:
                ++stops;
                Client::flush();
                sending = false;
                break;
            default: break;
        }
    }

    /// The partner beside a board with the host, the client or both on the
    /// two nets, which each pad's pull-up raises in `rise_ns` alone.
    static void board(const Speed& s, uint32_t phase, bool host, bool client) {
        Host::release();
        Client::release();
        const int32_t off = phase % 3u == 0u ? 0 : phase % 3u == 1u ? 3'000 : -3'000;
        power_with({.bus_hz = Chip::core_hz, .off_ppm = off, .phase = phase * 71u % 256u,
                    .pads_ps = pads_times[phase % 3u]},
                   [&] {
                       Chip::reset({.access = 4, .latency = 6}, {.beat = 2});
                       SimPads::join(SimPio::pad(pad_of(Net::scl)), {'B', 6});
                       SimPads::join(SimPio::pad(pad_of(Net::sda)), {'B', 7});
                       SimPads::join({'B', 6}, {'B', 10});
                       SimPads::join({'B', 7}, {'B', 12});
                       const uint32_t pulls = (host ? 1u : 0u) + (client ? 1u : 0u);
                       const uint32_t rise = s.rise_ns * (Chip::core_hz / 1'000'000u) / 1'000u * pulls;
                       SimPads::slow({'B', 6}, rise);
                       SimPads::slow({'B', 7}, rise);
                       SimBus::handler(I2cV2<Chip, 1>::event_irq, [] { ends += Host::isr(); });
                       if (!I2cV2<Chip, 1>::one_line) {
                           SimBus::handler(I2cV2<Chip, 1>::error_irq, [] { ends += Host::isr(); });
                           SimBus::handler(I2cV2<Chip, 2>::error_irq, &serve);
                       }
                       SimBus::handler(I2cV2<Chip, 2>::event_irq, &serve);
                   });
        if (host) {
            REQUIRE(Host::init(clock, setup));
        }
        if (client) {
            REQUIRE(Client::init(clock, {.own = 0x33}, s.speed, setup));
            Client::interrupt(StI2cInterrupt::all, true);
        }
        cycles(1'000);                                                    // the wires up
        heard.clear();
        answers.clear();
        given = 0;
        stops = ends = 0;
    }
    /// Both tasks down while their machine is still there.
    struct Away {
        ~Away() {
            Host::release();
            Client::release();
        }
    };
    /// Whether start() answered at once.
    static bool start(uint8_t to, const std::vector<uint8_t>& tx, uint8_t rx, StI2cSpeed speed) {
        std::copy(tx.begin(), tx.end(), out.begin());
        in.fill(0xEE);
        ends = 0;
        typename Host::Request r{};
        r.addr = to;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out.data()));
        r.tx_len = static_cast<uint8_t>(tx.size());
        r.rx = lend<Lease::reply>(in.data());
        r.rx_len = rx;
        r.speed = speed;
        return Host::start(r);
    }
    static bool ended() {
        for (unsigned i = 0; i < 4'000u && ends == 0u; ++i) {
            SimBus::advance(256);
        }
        cycles(3'000);
        return ends == 1u;
    }
    static uint8_t exchange(uint8_t to, const std::vector<uint8_t>& tx, uint8_t rx, StI2cSpeed speed) {
        CHECK_FALSE(start(to, tx, rx, speed));
        CHECK(ended());
        return Host::status();
    }
    static std::vector<uint8_t> got(size_t n) { return {in.begin(), in.begin() + static_cast<ptrdiff_t>(n)}; }
};

using V2 = St<I2cV2Regs>;
using V3 = St<I2cV3Regs>;
using V3slow = St<I2cV3Regs, SimI2cClock::fixed>;                         // 16 MHz: no 1 MHz

/// The story of a host's transfer to a client that acknowledges all of it.
Story story(uint8_t to, const std::vector<uint8_t>& tx, const std::vector<uint8_t>& rx) {
    Story s;
    if (!tx.empty() || rx.empty()) {
        s.insert(s.end(), {S, B(static_cast<uint8_t>(to << 1))});
        for (const uint8_t b : tx) {
            s.push_back(B(b));
        }
    }
    if (!rx.empty()) {
        s.insert(s.end(), {S, B(static_cast<uint8_t>((to << 1) | 1u))});
        for (size_t i = 0; i < rx.size(); ++i) {
            s.push_back(B(rx[i], i + 1u < rx.size()));
        }
    }
    s.push_back(E);
    return s;
}

struct Shape {
    uint8_t tx, rx;
};
constexpr Shape shapes[]{{0, 0}, {1, 0}, {6, 0}, {0, 1}, {0, 6}, {1, 2}, {3, 3}};

template <typename T>
void st_host_and_target() {
    const typename T::Away away{};
    uint32_t phase = 0;
    for (const Speed& s : speeds) {
        T::board(s, phase, true, false);
        if (!T::Host::speed_ok(s.speed)) {
            continue;
        }
        CAPTURE(s.hz);
        for (const Shape& shape : shapes) {
            ++phase;
            CAPTURE(phase);
            T::board(s, phase, true, false);
            const auto tx = some_bytes(shape.tx, phase);
            const auto answers = some_bytes(shape.rx, phase + 100u);
            REQUIRE(IE::arm());
            REQUIRE(IT::arm({.address = 0x42, .second = 0x13}, answers));
            CHECK(T::exchange(0x42, tx, shape.rx, s.speed) == i2c_ok);
            CHECK(T::got(shape.rx) == answers);
            Story want = story(0x42, tx, answers);
            CHECK(told(ear()) == told(want));
            // Somebody else's address, then the second of its own.
            CHECK(T::exchange(0x43, tx, 0, s.speed) == i2c_nack_addr);
            CHECK(T::exchange(0x13, tx, 0, s.speed) == i2c_ok);
            want.insert(want.end(), {S, B(0x86, false), E});
            const Story last = story(0x13, tx, {});
            want.insert(want.end(), last.begin(), last.end());
            CHECK(told(ear()) == told(want));
            clean();
        }
        // The acknowledge refused at each byte in turn.
        for (uint32_t n = 0; n < 5u; ++n) {
            ++phase;
            T::board(s, phase, true, false);
            const auto tx = some_bytes(5, phase);
            REQUIRE(IE::arm());
            REQUIRE(IT::arm({.address = 0x42, .take = n}, {}));
            CHECK(T::exchange(0x42, tx, 0, s.speed) == i2c_nack_data);
            Story want{S, B(0x84)};
            for (uint32_t i = 0; i <= n; ++i) {
                want.push_back(B(tx[i], i < n));
            }
            want.push_back(E);
            CHECK(told(ear()) == told(want));
            clean();
        }
    }
}

template <typename T>
void st_client_and_controller() {
    const typename T::Away away{};
    uint32_t phase = 0;
    for (const Speed& s : speeds) {
        T::board(s, phase, true, false);
        if (!T::Host::speed_ok(s.speed)) {
            continue;
        }
        CAPTURE(s.hz);
        for (const Shape& shape : shapes) {
            ++phase;
            CAPTURE(phase);
            T::board(s, phase, false, true);
            const auto tx = some_bytes(shape.tx, phase);
            T::answers = some_bytes(shape.rx, phase + 100u);
            REQUIRE(IE::arm());
            REQUIRE(IH::arm({.hz = s.hz, .address = 0x33, .read = shape.rx}, tx));
            REQUIRE(over());
            cycles(5'000);
            const I2cOutcome o = IH::outcome();
            CHECK(o.refused == I2cOutcome::none);
            CHECK_FALSE(o.lost);
            CHECK(o.read == shape.rx);
            CHECK(read_bytes() == T::answers);
            CHECK(T::heard == tx);
            CHECK(T::stops == 1u);
            CHECK(told(ear()) == told(story(0x33, tx, T::answers)));
            REQUIRE(IH::arm({.hz = s.hz, .address = 0x34}, tx));
            REQUIRE(over());
            CHECK(IH::outcome().refused == 0u);
            clean();
        }
        // A STOP inside a byte, a START with nothing behind it: the client
        // has the whole bytes before it, and the next transfer whole.
        for (const uint16_t cut : {0, 1, 5, 8, 9, 10, 13, 17, 18, 22}) {
            ++phase;
            CAPTURE(cut);
            T::board(s, phase, false, true);
            const auto tx = some_bytes(3, phase);
            REQUIRE(IH::arm({.hz = s.hz, .address = 0x33, .cut = cut}, tx));
            REQUIRE(over());
            cycles(5'000);
            const bool held = cut % 9u == 8u;
            const size_t whole = cut < 17u ? 0u : (cut + 1u) / 9u - 1u;
            CHECK(T::heard == std::vector<uint8_t>(tx.begin(), tx.begin() + static_cast<ptrdiff_t>(whole)));
            // On the ninth clock the client's acknowledge holds sda: no STOP.
            CHECK(wire(Net::sda) != held);
            if (held) {
                continue;
            }
            REQUIRE(IH::arm({.hz = s.hz, .address = 0x33, .alone = 1'000}, {}));
            REQUIRE(over());
            T::heard.clear();
            T::answers = {0x71, 0x17};
            T::given = 0;
            REQUIRE(IH::arm({.hz = s.hz, .address = 0x33, .read = 2}, tx));
            REQUIRE(over());
            cycles(5'000);
            CHECK(T::heard == tx);
            CHECK(read_bytes() == T::answers);
            CHECK(IH::outcome().refused == I2cOutcome::none);
            clean();
        }
    }
}

} // namespace

TEST_CASE("ST's I2C host and the partner's target: what one says the other hears, at the three speeds") {
    SUBCASE("version 2") { st_host_and_target<V2>(); }
    SUBCASE("version 3") { st_host_and_target<V3>(); }
    SUBCASE("version 3, a slow kernel clock") { st_host_and_target<V3slow>(); }
}

TEST_CASE("the partner's controller and ST's I2C client, cut transfers too, at the three speeds") {
    SUBCASE("version 2") { st_client_and_controller<V2>(); }
    SUBCASE("version 3") { st_client_and_controller<V3>(); }
    SUBCASE("version 3, a slow kernel clock") { st_client_and_controller<V3slow>(); }
}

TEST_CASE("the clock held between ST's host and the target, at any bit: longer, and all of it right") {
    const V2::Away away{};
    const auto answers = some_bytes(2, 77);
    const auto tx = some_bytes(2, 78);
    uint32_t phase = 0;
    for (const Speed& s : speeds) {
        uint64_t plain = 0;
        for (uint8_t bit = 0; bit < 10u; ++bit) {
            ++phase;
            V2::board(s, phase * 3u, true, false);
            REQUIRE(IE::arm());
            REQUIRE(IT::arm({.address = 0x42}, answers));
            constexpr uint32_t held = 30'000;                             // 200 us
            if (bit < 9u) {
                // In the write's second byte, and in the read's first: the
                // repeated START is one falling edge more.
                const uint32_t fall = phase % 2u == 0u ? i2c_fall(1, bit) : i2c_fall(4, bit) + 1u;
                REQUIRE(F::arm({.watch = {Net::scl, false}, .count = fall, .hold = Net::scl, .length = held}));
            }
            const uint64_t begun = SimBus::now();
            CHECK_FALSE(V2::start(0x42, tx, 2, s.speed));
            while (V2::ends == 0u && SimBus::now() - begun < 1'000'000u) {
                SimBus::advance(16);
            }
            const uint64_t took = SimBus::now() - begun;
            CAPTURE(s.hz);
            CAPTURE(int(bit));
            CHECK(V2::Host::status() == i2c_ok);
            CHECK(V2::got(2) == answers);
            cycles(3'000);
            CHECK(told(ear()) == told(story(0x42, tx, answers)));
            if (bit < 9u) {
                CHECK(F::done());
                plain = plain == 0u ? took : plain;
                // The same transfer, the hold wherever it is: a clock's time apart.
                CHECK(took > uint64_t{held} * V2::Chip::core_hz / Board::sys_hz);
                CHECK(took + V2::Chip::core_hz / s.hz > plain);
                CHECK(took < plain + V2::Chip::core_hz / s.hz);
            } else {
                CHECK(took + uint64_t{held} * V2::Chip::core_hz / Board::sys_hz > plain);
                CHECK(took < plain - (uint64_t{held} * V2::Chip::core_hz / Board::sys_hz) * 9u / 10u);
            }
            clean();
        }
    }
}

TEST_CASE("a line held down: ST's host refuses at once, and goes on when it is let go of") {
    const V2::Away away{};
    for (const Net n : {Net::scl, Net::sda}) {
        V2::board(speeds[1], 1, true, false);
        REQUIRE(L::drive(n, false));
        cycles(100);
        CHECK(V2::start(0x42, {1}, 0, StI2cSpeed::fast_400k));
        // sda falling alone is a START to the block, so the bus is another's.
        CHECK(V2::Host::status() == (n == Net::scl ? i2c_line_held : i2c_bus_busy));
        L::release();
        cycles(1'000);
        (void)V2::Host::recover();
        cycles(1'000);
        REQUIRE(IT::arm({.address = 0x42}, {}));
        CHECK(V2::exchange(0x42, {1}, 0, StI2cSpeed::fast_400k) == i2c_ok);
        clean();
    }
}

TEST_CASE("a second controller on ST's START: the bus is whose bit is the 0, and the winner's bytes are whole") {
    const V2::Away away{};
    // Both address ST's own client and say the same up to bit `bit` of byte
    // `frame`; there one says 0 and the other 1.
    uint32_t phase = 0;
    for (const Speed& s : speeds) {
        for (const uint8_t frame : {0, 1, 2}) {
            for (uint8_t bit = 0; bit < 8u; ++bit) {
                for (const bool wins : {true, false}) {
                    const uint8_t mask = static_cast<uint8_t>(0x80u >> bit);
                    // The address must be the client's for bytes to follow: a
                    // different one is the loser's, and one bit of 0x33 << 1
                    // decides who can be it.
                    const bool own_is_one = ((0x66u & mask) != 0u);
                    if (frame == 0u && (bit == 7u || own_is_one != wins)) {
                        continue;
                    }
                    ++phase;
                    CAPTURE(s.hz);
                    CAPTURE(int(frame));
                    CAPTURE(int(bit));
                    CAPTURE(wins);
                    V2::board(s, phase, true, true);
                    REQUIRE(IE::arm());
                    std::vector<uint8_t> st{0x5A, 0xC6, 0x39};
                    std::vector<uint8_t> partner = st;
                    uint8_t address = 0x33;
                    if (frame == 0u) {
                        address = static_cast<uint8_t>((0x66u ^ mask) >> 1);
                    } else {
                        uint8_t& a = st[frame - 1u];
                        uint8_t& b = partner[frame - 1u];
                        a = static_cast<uint8_t>(wins ? a | mask : a & ~mask);
                        b = static_cast<uint8_t>(a ^ mask);
                    }
                    REQUIRE(IH::arm({.hz = s.hz, .address = address, .after = Edge{Net::sda, false}}, partner));
                    CHECK_FALSE(V2::start(0x33, st, 0, s.speed));
                    REQUIRE(over());
                    CHECK(V2::ended());
                    const I2cOutcome o = IH::outcome();
                    CHECK(o.lost != wins);
                    const Story after = story(wins ? address : 0x33, wins ? partner : st, {});
                    if (wins) {
                        CHECK(V2::ends == 1u);
                        CHECK(V2::Host::status() == i2c_arb_lost);
                        if (frame != 0u) {
                            CHECK(V2::heard == partner);
                            CHECK(told(ear()) == told(after));
                        } else {
                            CHECK(o.refused == 0u);                       // nobody has that address
                        }
                    } else {
                        CHECK(o.clocks == 9u * frame + bit + 1u);
                        CHECK(V2::ends == 1u);
                        CHECK(V2::Host::status() == i2c_ok);
                        CHECK(V2::heard == st);
                        CHECK(told(ear()) == told(after));
                    }
                    clean();
                }
            }
        }
    }
}
