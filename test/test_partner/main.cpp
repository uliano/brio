// The partner's roles (test/partner/) on the model of their chip
// (brio/host/sim_pio.hpp): the harness's fixed board judged on a PC before
// there is one. First each role alone, against the definition of what it
// makes - a UART's frame, an SPI's four modes, an encoder's two lines - and
// against the cycles its comment promises, counted on the wire; then the
// same roles joined to the models of ST's peripherals and brio's drivers
// over them, one at each end of the wires, up to the rate each role claims
// and one step past it, where it must be seen to fail.
//
// Where a case counts cycles the bus runs sixteen times as fast as the
// partner, so that an edge can be put anywhere between two of its ticks.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "host/sim_i2c_v2.hpp"
#include "host/sim_spi_v3.hpp"
#include "host/sim_timer_v1.hpp"
#include "host/sim_usart_v4.hpp"
#include "partner/fault.hpp"
#include "partner/level.hpp"
#include "partner/recorder.hpp"
#include "partner/sim_chip.hpp"
#include "partner/spi.hpp"
#include "partner/uart.hpp"
#include "partner/partner.hpp"
#include "partner/vcd.hpp"
#include "partner/wave.hpp"

#include "../st/i2c_v2_suite.hpp"
#include "../st/sim_bench.hpp"
#include "bench.hpp"
#include "house.hpp"

using namespace brio;
using namespace partner;

namespace {
std::string vcd(const Samples& s, uint32_t sys_hz) {
    std::string t;
    Answer line;
    for (VcdLines v{s, sys_hz}; v.next(line);) {
        CHECK(line.whole());
        t += std::string(line.text()) + "\n";
    }
    return t;
}
} // namespace

// =============================================================================
// The nets, the blocks
// =============================================================================

TEST_CASE("the nets: ten pads in a row from GP2, claimed by one role at a time, let go of whole") {
    power();
    CHECK(pad_of(Net::sck) == 2);
    CHECK(pad_of(Net::cts_rts) == 11);
    CHECK(std::string(name_of(Net::tx_rx)) == "tx_rx");
    CHECK(let_go());
    REQUIRE(W::arm({.out = Net::sck, .pulses = 0}));
    CHECK(!F::arm({.watch = {Net::rdy, true}, .hold = Net::sck}));        // the wave has it
    CHECK(!L::drive(Net::sck, true));
    CHECK(!L::let_go(Net::sck));
    CHECK(L::drive(Net::rdy, true));
    CHECK(wire(Net::rdy));
    CHECK(!SH::arm({.after = Edge{Net::rdy, true}}, frames({1})));        // it wants sck
    CHECK(Nets<Board>::free(Net::mosi));                                  // and took nothing of the others
    W::release();
    CHECK(Nets<Board>::free(Net::sck));
    L::release();
    CHECK(let_go());
    clean();
}

TEST_CASE("the LEVEL: drives, pulls and lets go, at once") {
    power();
    for (const bool level : {true, false, true}) {
        REQUIRE(L::drive(Net::scl, level));
        CHECK(wire(Net::scl) == level);
        CHECK(L::read(Net::scl) == level);
    }
    REQUIRE(L::pull(Net::scl, false));
    CHECK(!wire(Net::scl));
    REQUIRE(L::pull(Net::scl, true));
    CHECK(wire(Net::scl));
    board(Net::scl, false);                                               // a pull gives way
    CHECK(!L::read(Net::scl));
    unboard(Net::scl);
    REQUIRE(L::let_go(Net::scl));
    CHECK(Nets<Board>::free(Net::scl));
    CHECK(let_go());
    clean();
}

TEST_CASE("the four instruments share a block, the four ends of a link another; a third stays free") {
    power();
    std::array<uint32_t, 4> memory{};
    REQUIRE(R::arm({.trigger = Edge{Net::rdy, true}}, memory));
    REQUIRE(F::arm({.watch = {Net::sck, true}, .hold = Net::nss}));
    REQUIRE(W::arm({.out = Net::cts_rts, .after = Edge{Net::rdy, true}}));
    REQUIRE(Q::arm({.a = Net::scl, .b = Net::sda, .after = Edge{Net::rdy, true}}));
    REQUIRE(UT::arm({.line = Net::rx_tx}, chars({1})));
    REQUIRE(UR::arm({.line = Net::tx_rx}, 1));
    REQUIRE(SC::arm({}, frames({1})));
    CHECK(__builtin_popcount(Board::Block<0>::used_slots()) == 29);
    CHECK(__builtin_popcount(Board::Block<1>::used_slots()) == 16);
    SC::release();
    F::release();                                                         // the select back for the host
    REQUIRE(SH::arm({.after = Edge{Net::rdy, true}}, frames({1})));
    CHECK(__builtin_popcount(Board::Block<1>::used_slots()) == 23);
    CHECK(Board::Block<2>::used_slots() == 0u);
    release_all();
    CHECK(Board::Block<0>::used_slots() == 0u);
    CHECK(Board::Block<1>::used_slots() == 0u);
    CHECK(let_go());
    clean();
}

// =============================================================================
// The recorder
// =============================================================================

TEST_CASE("the recorder's samples: three to a word, in order, one a cycle, from 1 to 2 cycles after the trigger") {
    for (uint32_t part = 0; part < 16; ++part) {
        power(fine);
        std::array<uint32_t, 40> memory{};
        const auto pattern = [](uint32_t i) { return ((i * i + i / 7u) & 2u) != 0u; };
        REQUIRE(R::arm({.trigger = Edge{Net::nss, false}}, memory));
        board(Net::nss, true);
        cycles(10);
        SimBus::advance(part + 1u);
        board(Net::nss, false);
        // One level of the pattern a cycle, beginning with the trigger.
        for (uint32_t i = 0; i < 130; ++i) {
            for (const Net n : {Net::sck, Net::cts_rts}) {
                board(n, pattern(i) != (n == Net::sck));
            }
            cycles(1);
        }
        CHECK(R::done());
        const Samples s = R::samples();
        REQUIRE(s.size() == 120u);
        // Sample k is the wire k + 1 to k + 2 cycles after the edge.
        uint32_t early = 0;
        uint32_t late = 0;
        for (uint32_t k = 0; k < s.size(); ++k) {
            CHECK(s.level(Net::nss, k) == false);
            CHECK(s.level(Net::sck, k) != s.level(Net::cts_rts, k));
            early += s.level(Net::cts_rts, k) == pattern(k + 1u) ? 1u : 0u;
            late += s.level(Net::cts_rts, k) == pattern(k + 2u) ? 1u : 0u;
        }
        CAPTURE(part);
        CHECK((early == s.size() || late == s.size()));
        clean();
    }
}

TEST_CASE("the recorder's triggers: an edge, a level already there or to come, none") {
    power();
    std::array<uint32_t, 2> memory{};
    SUBCASE("an edge: a level already there does not start it") {
        board(Net::rdy, true);
        REQUIRE(R::arm({.trigger = Edge{Net::rdy, true}}, memory));
        cycles(100);
        CHECK(R::samples().size() == 0u);
        board(Net::rdy, false);
        cycles(100);
        CHECK(R::samples().size() == 0u);
        board(Net::rdy, true);
    }
    SUBCASE("a level already there") {
        board(Net::rdy, true);
        cycles(5);
        REQUIRE(R::arm({.trigger = Edge{Net::rdy, true}, .level = true}, memory));
    }
    SUBCASE("a level to come") {
        board(Net::rdy, true);
        cycles(5);
        REQUIRE(R::arm({.trigger = Edge{Net::rdy, false}, .level = true}, memory));
        cycles(100);
        CHECK(R::samples().size() == 0u);
        board(Net::rdy, false);
    }
    SUBCASE("none") { REQUIRE(R::arm({}, memory)); }
    cycles(30);
    CHECK(R::done());
    CHECK(R::samples().size() == 6u);
    CHECK(!R::arm({}, {}));
    CHECK(!R::arm({.every = 0}, memory));
    clean();
}

TEST_CASE("the recorder at a divider: its first sample is 1 to 2 times `every` cycles after the trigger") {
    for (const uint16_t every : {uint16_t{5}, uint16_t{100}}) {
        // Of 20 places of the trigger in the machine's cycle, those whose first
        // sample shows a net that rose `after` sixteenths of a cycle later.
        const auto shown = [&](uint32_t after) {
            uint32_t n = 0;
            for (uint32_t part = 0; part < 20; ++part) {
                power(fine);
                std::array<uint32_t, 1> memory{};
                board(Net::sck, false);
                board(Net::nss, true);
                REQUIRE(R::arm({.trigger = Edge{Net::nss, false}, .every = every}, memory));
                cycles(3u * every);
                SimBus::advance(part * every * 16u / 20u + 1u);
                board(Net::nss, false);
                SimBus::advance(after);
                board(Net::sck, true);
                cycles(5u * every);
                REQUIRE(R::done());
                n += R::samples().level(Net::sck, 0) ? 1u : 0u;
                clean();
            }
            return n;
        };
        CAPTURE(every);
        CHECK(shown(every * 16u - 16u) == 20u);                           // a cycle for the synchronizer's grid
        CHECK(shown(every * 16u * 3u / 2u) > 0u);
        CHECK(shown(every * 16u * 3u / 2u) < 20u);
        CHECK(shown(every * 16u * 2u + 16u) == 0u);
    }
}

TEST_CASE("the recorder at full speed loses nothing while other channels run, and at a divider keeps its step") {
    power();
    std::vector<uint32_t> memory(1000);
    // A wave, and another channel busy beside.
    const auto wave = [](uint32_t low, uint32_t high) {
        REQUIRE(W::arm({.out = Net::sck, .low = low, .high = high, .pulses = 0}));
    };
    REQUIRE(UT::arm({.line = Net::rx_tx, .baud = 20'000'000}, std::vector<uint16_t>(200, 0x55)));
    SUBCASE("every cycle") {
        wave(7, 4);
        REQUIRE(R::arm({.trigger = Edge{Net::sck, true}}, memory));
        cycles(3100);
        REQUIRE(R::done());
        const Spread p = periods(R::samples(), Net::sck);
        CHECK(p.least == 11u);
        CHECK(p.greatest == 11u);
        CHECK(p.count >= 270u);
        CHECK(widths(R::samples(), Net::sck, true).least == 4u);
        CHECK(widths(R::samples(), Net::sck, true).greatest == 4u);
        CHECK(widths(R::samples(), Net::sck, false).greatest == 7u);
    }
    SUBCASE("every fifth") {
        wave(27, 20);
        REQUIRE(R::arm({.trigger = Edge{Net::sck, true}, .every = 5}, memory));
        cycles(15'200);
        REQUIRE(R::done());
        const Samples s = R::samples();
        CHECK(s.every == 5u);
        CHECK(std::abs(static_cast<double>(periods(s, Net::sck).mean_milli()) / 1000.0 * 5.0 - 47.0) < 0.05);
    }
    clean();
}

TEST_CASE("the readings: edges, periods, widths, delays, on samples written by hand; a VCD's text") {
    // sck: 0110 0111 0010; miso follows each fall of sck two samples later.
    const std::string sck = "011001110010";
    const std::string miso = "000001100110";
    std::array<uint32_t, 4> words{};
    for (uint32_t i = 0; i < 12; ++i) {
        const uint32_t nets = (sck[i] == '1' ? 1u : 0u) | (miso[i] == '1' ? 2u : 0u);
        words[i / 3u] |= nets << (2u + 10u * (i % 3u));
    }
    const Samples s{words, 3};
    CHECK(s.size() == 12u);
    CHECK(edges(s, {Net::sck, true}) == 3u);
    CHECK(edges(s, {Net::sck, false}) == 3u);
    CHECK(edges(s, {Net::sck, true}, 2, 10) == 1u);
    CHECK(edges(s, {Net::nss, true}) == 0u);
    CHECK(next_edge(s, {Net::sck, true}) == 1u);
    CHECK(next_edge(s, {Net::sck, true}, 2) == 5u);
    CHECK(!next_edge(s, {Net::sck, true}, 11));
    const Spread p = periods(s, Net::sck);                                // 1, 5, 10
    CHECK(p.least == 4u);
    CHECK(p.greatest == 5u);
    CHECK(p.mean_milli() == 4500u);
    const Spread high = widths(s, Net::sck, true);                        // 2, 3, 1
    CHECK(high.count == 3u);
    CHECK(high.least == 1u);
    CHECK(high.greatest == 3u);
    CHECK(high.mean_milli() == 2000u);
    CHECK(widths(s, Net::sck, false).count == 2u);
    const Spread d = delays(s, {Net::sck, false}, {Net::miso, true});     // from 3 to 5, from 8 to 9
    CHECK(d.count == 2u);
    CHECK(d.least == 1u);
    CHECK(d.greatest == 2u);
    // Two falls of sck (3, 8) and one rise of miso after both: the later counts.
    CHECK(delays(s, {Net::miso, true}, {Net::sck, false}).least == 2u);   // 5 to 8 is 3, 9 to 11 is 2
    CHECK(delays(s, {Net::sck, true}, {Net::miso, false}).count == 2u);
    // Nothing asked, nothing told; nothing recorded, nothing found.
    CHECK(figures(s.words, {}).rises == 0u);
    CHECK(figures(s.words, {.from = Edge{Net::sck, true}}).delays.count == 0u);
    CHECK(figures(std::span<const uint32_t>{}, {.net = Net::sck}).rises == 0u);

    const std::string t = vcd(s, 150'000'000);
    CHECK(t.find("$var wire 1 a sck $end\n$var wire 1 b miso $end\n") != std::string::npos);
    CHECK(t.starts_with("$timescale 1ps $end\n$scope module harness $end\n$var wire 1 a sck $end\n"));
    CHECK(t.find("$var wire 1 j cts_rts $end\n$upscope $end\n$enddefinitions $end\n#0\n") != std::string::npos);
    CHECK(t.find("#0\n0a\n0b\n") != std::string::npos);
    CHECK(t.find("#20000\n1a\n#60000\n0a\n#100000\n1a\n1b\n#140000\n0b\n") != std::string::npos);   // one sample is 20 ns

    // The longest a recorder can be asked for: the whole of the chip's 520 KB
    // at the slowest step, 175 s. One change, at the last sample.
    std::vector<uint32_t> whole(520u * 1024u / 4u);
    whole.back() = 1u << 22;
    const std::string far = vcd({whole, 65'535}, 150'000'000);
    const uint64_t last = whole.size() * 3u - 1u;
    CHECK(far.ends_with("#" + std::to_string(last * 65'535u * 20'000u / 3u) + "\n1a\n"));   // 20/3 ns a cycle
}

TEST_CASE("the figures of one pass are those of the functions that look at a sample at a time") {
    uint32_t x = 1;
    const auto random = [&x] {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        return x;
    };
    const auto same = [](const Spread& a, const Spread& b) {
        return a.count == b.count && a.sum == b.sum && a.least == b.least && a.greatest == b.greatest;
    };
    const auto edge = [&random] { return Edge{static_cast<Net>(random() % net_count), random() % 2u == 0u}; };
    for (uint32_t round = 0; round < 600u; ++round) {
        CAPTURE(round);
        // Nets that move at every sample, and nets that seldom do.
        const uint32_t quiet = round % 5u;
        std::vector<uint32_t> words(random() % 40u);
        uint32_t level = random() % 1024u;
        for (uint32_t& w : words) {
            w = random() % 4u;                                            // two bits that are no sample's
            for (uint32_t i = 0; i < samples_per_word; ++i) {
                uint32_t moves = random();
                for (uint32_t k = 0; k < quiet; ++k) {
                    moves &= random();
                }
                level = (level ^ moves) & 1023u;
                w |= level << (2u + net_count * i);
            }
        }
        const Samples s{words, 1};
        const Net net = static_cast<Net>(random() % net_count);
        const Edge from = edge();
        const Edge to = round % 3u == 0u ? Edge{from.net, random() % 2u == 0u} : edge();
        const Figures f = figures(s.words, {.net = net, .from = from, .to = to});
        CHECK(f.rises == edges(s, {net, true}));
        CHECK(f.falls == edges(s, {net, false}));
        CHECK(same(f.periods, periods(s, net)));
        CHECK(same(f.highs, widths(s, net, true)));
        CHECK(same(f.delays, delays(s, from, to)));
        const Figures alone = figures(s.words, {.net = net});
        CHECK((alone.rises == f.rises && same(alone.highs, f.highs) && alone.delays.count == 0u));
        const Figures way = figures(s.words, {.from = from, .to = to});
        CHECK((same(way.delays, f.delays) && way.rises + way.falls == 0u));
    }
}

// =============================================================================
// The fault
// =============================================================================

TEST_CASE("the fault strikes 3 to 4 cycles after the edge it counted, plus its wait, for the cycles it was told") {
    for (const uint32_t count : {1u, 2u, 3u, 9u}) {
        for (const uint32_t wait : {0u, 1u, 31u, 32u, 33u, 200u}) {
            for (const uint32_t length : {1u, 2u, 32u, 33u, 34u, 500u}) {
                power(fine);
                board(Net::scl, false);
                pulled(Net::nss, true);
                REQUIRE(F::arm({.watch = {Net::scl, true}, .count = count, .wait = wait, .hold = Net::nss,
                                .level = false, .length = length}));
                cycles(5);
                for (uint32_t k = 1; k < count; ++k) {
                    board(Net::scl, true);
                    cycles(4);
                    board(Net::scl, false);
                    cycles(4);
                    CHECK(wire(Net::nss));
                }
                CHECK(!F::struck());
                SimBus::advance((count * 5u + wait * 3u + length) % 16u);   // the edge anywhere in a cycle
                board(Net::scl, true);
                const uint64_t edge = SimBus::now();
                if (wait >= 31u) {
                    cycles(20);
                    CHECK(!F::struck());                                    // the edge seen, the hold not begun
                }
                const uint64_t down = when(Net::nss, false, wait + 20u);
                const uint64_t up = when(Net::nss, true, length + 20u);
                CAPTURE(count);
                CAPTURE(wait);
                CAPTURE(length);
                CHECK(down - edge > (3u + wait) * 16u - 1u);
                CHECK(down - edge <= (4u + wait) * 16u);
                CHECK(up - down == length * 16u);
                cycles(3);
                CHECK(F::struck());
                CHECK(F::done());
                board(Net::scl, false);
                cycles(10);
                board(Net::scl, true);
                cycles(20);
                CHECK(wire(Net::nss));                                      // once
                F::release();
                clean();
            }
        }
    }
}

TEST_CASE("the fault counted off in edges: let go 3 to 4 cycles after the last of them") {
    for (const uint32_t length : {1u, 2u, 5u}) {
        for (const bool level : {false, true}) {
            for (const bool rising : {false, true}) {
                power(fine);
                board(Net::sck, !rising);
                pulled(Net::mosi, !level);
                REQUIRE(F::arm({.watch = {Net::sck, rising}, .count = 2, .hold = Net::mosi, .level = level,
                                .by_edges = true, .length = length}));
                cycles(5);
                const auto beat = [&] {
                    board(Net::sck, rising);
                    const uint64_t at = SimBus::now();
                    cycles(6);
                    board(Net::sck, !rising);
                    cycles(6);
                    return at;
                };
                (void)beat();
                CHECK(wire(Net::mosi) == !level);
                (void)beat();
                CHECK(wire(Net::mosi) == level);
                for (uint32_t k = 1; k < length; ++k) {
                    (void)beat();
                    CHECK(wire(Net::mosi) == level);
                    CHECK(F::struck());
                    CHECK(!F::done());
                }
                board(Net::sck, rising);
                const uint64_t edge = SimBus::now();
                const uint64_t off = when(Net::mosi, !level, 20);
                CHECK(off - edge > 3u * 16u - 1u);
                CHECK(off - edge <= 4u * 16u);
                cycles(2);
                CHECK(F::done());
                clean();
            }
        }
    }
}

TEST_CASE("the fault counts an even clock to 50 MHz, and past it loses edges") {
    // A half period in bus cycles of 1/16 of the partner's: a period of
    // three cycles is counted from any place of the clock, one an eighth of a
    // cycle shorter is not.
    const auto counted = [](uint32_t half, uint32_t offset) {
        power(fine);
        board(Net::sck, false);
        pulled(Net::rdy, true);
        REQUIRE(F::arm({.watch = {Net::sck, true}, .count = 50, .hold = Net::rdy, .length = 5}));
        cycles(5);
        SimBus::advance(offset);
        for (uint32_t k = 0; k < 49; ++k) {
            board(Net::sck, true);
            SimBus::advance(half);
            board(Net::sck, false);
            SimBus::advance(half);
        }
        cycles(10);
        const bool early = SimPads::falls(SimPio::pad(pad_of(Net::rdy))) != 0u;
        board(Net::sck, true);
        cycles(10);
        return !early && SimPads::falls(SimPio::pad(pad_of(Net::rdy))) == 1u;
    };
    for (uint32_t offset = 0; offset < 16; ++offset) {
        CHECK(counted(24, offset));
        CHECK(counted(29, offset));
        CHECK(!counted(23, offset));
    }
}

TEST_CASE("the fault counted off in edges: an even clock to 37.5 MHz, to 50 when it is one edge") {
    // `half` in sixteenths of a cycle: the clock runs from arm() on, the hold
    // begins at its third edge and must end 3 to 4 cycles after the
    // `length`-th that follows, not one later.
    const auto right = [](uint32_t length, uint32_t half, uint32_t offset) {
        power(fine);
        board(Net::sck, false);
        pulled(Net::rdy, true);
        REQUIRE(F::arm({.watch = {Net::sck, true}, .count = 3, .hold = Net::rdy, .by_edges = true, .length = length}));
        cycles(5);
        SimBus::advance(offset);
        const Trace t(Net::rdy);
        std::vector<uint64_t> rises;
        for (uint32_t k = 0; k < 3u + length + 4u; ++k) {
            board(Net::sck, true);
            rises.push_back(SimBus::now());
            SimBus::advance(half);
            board(Net::sck, false);
            SimBus::advance(half);
        }
        cycles(10);
        clean();
        REQUIRE(t.at.size() == 2u);
        const uint64_t down = t.at[0] - rises[2];
        CHECK(down > 3u * 16u - 1u);
        CHECK(down <= 4u * 16u);
        const uint64_t due = rises[2u + length];
        return t.at[1] > due + 3u * 16u - 1u && t.at[1] <= due + 4u * 16u;
    };
    for (uint32_t offset = 0; offset < 16; ++offset) {
        CAPTURE(offset);
        for (const uint32_t length : {1u, 2u, 5u}) {
            CAPTURE(length);
            CHECK(right(length, 32, offset));                                 // four cycles a period
        }
        CHECK(right(1, 24, offset));                                          // three
        CHECK(!right(2, 24, offset));
        CHECK(!right(5, 24, offset));
    }
}

TEST_CASE("the fault's refusals") {
    power();
    CHECK(!F::arm({.count = 0}));
    CHECK(!F::arm({.length = 0}));
    CHECK(!F::arm({.watch = {Net::sck, true}, .hold = Net::sck, .by_edges = true}));
    CHECK(F::arm({.watch = {Net::sck, true}, .hold = Net::sck}));          // for a time it may: a clock held
    CHECK(!F::struck());
    F::release();
    CHECK(!F::done());
    CHECK(let_go());
    clean();
}

// =============================================================================
// The wave
// =============================================================================

TEST_CASE("the wave: every low and high to the cycle, exactly n pulses, idle after") {
    for (const bool inverted : {false, true}) {
        for (const auto& [low, high] : {std::pair{2u, 3u}, {5u, 3u}, {2u, 40u}, {100u, 17u}}) {
            for (const uint32_t pulses : {1u, 2u, 10u}) {
                power();
                pulled(Net::sck, inverted);
                std::string s;
                REQUIRE(W::arm({.out = Net::sck, .low = low, .high = high, .pulses = pulses, .inverted = inverted}));
                s = levels(Net::sck, pulses * (low + high) + low + 60u);
                const char idle = inverted ? '1' : '0';
                const char active = inverted ? '0' : '1';
                const size_t first = s.find(active);
                REQUIRE(first != std::string::npos);
                CHECK(first <= low + 2u);
                std::string want;
                for (uint32_t k = 0; k < pulses; ++k) {
                    want += std::string(high, active) + std::string(low, idle);
                }
                CAPTURE(low);
                CAPTURE(high);
                CHECK(s.substr(first, want.size()) == want);
                CHECK(s.find(active, first + want.size()) == std::string::npos);
                CHECK(W::done());
                clean();
            }
        }
    }
}

TEST_CASE("the wave after an edge: `low` + 3 to 4 cycles, once or after every edge") {
    for (const bool again : {false, true}) {
        for (uint32_t part = 0; part < 16; part += 5) {
            power(fine);
            board(Net::rdy, true);
            pulled(Net::cts_rts, true);
            REQUIRE(W::arm({.out = Net::cts_rts, .low = 9, .high = 6, .inverted = true, .after = Edge{Net::rdy, false},
                            .again = again}));
            cycles(30);
            CHECK(wire(Net::cts_rts));
            SimBus::advance(part);
            for (uint32_t k = 0; k < 3; ++k) {
                board(Net::rdy, false);
                const uint64_t edge = SimBus::now();
                if (k == 0u || again) {
                    const uint64_t down = when(Net::cts_rts, false, 40);
                    CHECK(down - edge > 12u * 16u - 1u);
                    CHECK(down - edge <= 13u * 16u);
                    CHECK(when(Net::cts_rts, true, 40) - down == 6u * 16u);
                }
                board(Net::rdy, true);
                cycles(4);                                                 // `low` + `high` + 4 after the edge, and more
            }
            CHECK(SimPads::falls(SimPio::pad(pad_of(Net::cts_rts))) == (again ? 3u : 1u));
            CHECK(W::done() == !again);
            clean();
        }
    }
}

TEST_CASE("a clock asked for in hertz: the nearest whole cycles, refused past the program") {
    CHECK(wave_of(Board::sys_hz, Net::sck, 1'000'000, 30, 10)->low == 105u);
    CHECK(wave_of(Board::sys_hz, Net::sck, 1'000'000, 30, 10)->high == 45u);
    CHECK(wave_of(Board::sys_hz, Net::sck, 1'100'000, 33, 1)->high == 45u);   // 44.9 of 136
    CHECK(wave_of(Board::sys_hz, Net::sck, 1'100'000, 33, 1)->low == 91u);
    CHECK(wave_of(Board::sys_hz, Net::sck, 30'000'000, 60, 1)->high == 3u);
    CHECK(!wave_of(Board::sys_hz, Net::sck, 37'500'000, 50, 1));
    CHECK(!wave_of(Board::sys_hz, Net::sck, 1'000'000, 1, 1));              // 1.5 cycles of pulse
    CHECK(!wave_of(Board::sys_hz, Net::sck, 0, 50, 1));
    CHECK(!wave_of(Board::sys_hz, Net::sck, 1'000'000, 100, 1));
    power();
    CHECK(!W::arm({.low = 1}));
    CHECK(!W::arm({.high = 2}));
    CHECK(!W::arm({.again = true}));
    CHECK(!W::arm({.pulses = 2, .after = Edge{Net::rdy, true}, .again = true}));
    CHECK(!W::arm({.out = Net::sck, .after = Edge{Net::sck, true}}));
    clean();
}

TEST_CASE("the quadrature: n steps either way from any phase, one line at a time, and it stays") {
    for (const auto& [a, b] : {std::pair{Net::miso, Net::mosi}, {Net::sda, Net::scl}}) {
        for (const bool forward : {true, false}) {
            for (uint8_t from = 0; from < 4; ++from) {
                for (const uint32_t steps : {1u, 2u, 15u, 16u, 17u, 100u}) {
                    power();
                    REQUIRE(Q::arm({.a = a, .b = b, .steps = steps, .forward = forward, .from = from, .step = 7}));
                    std::vector<uint8_t> seen;
                    std::vector<uint32_t> at;
                    for (uint32_t t = 0; t < (steps + 15u) / 16u * 16u * 7u + 10u; ++t) {
                        const uint8_t now = static_cast<uint8_t>((wire(a) ? 1u : 0u) | (wire(b) ? 2u : 0u));
                        if (seen.empty() || seen.back() != now) {
                            seen.push_back(now);
                            at.push_back(t);
                        }
                        cycles(1);
                    }
                    CAPTURE(steps);
                    CAPTURE(from);
                    REQUIRE(seen.size() == steps + 1u);
                    constexpr uint8_t around[4] = {0, 1, 3, 2};             // a first
                    for (uint32_t k = 0; k <= steps; ++k) {
                        CHECK(seen[k] == around[(forward ? from + k : from + 4u * steps - k) % 4u]);
                        if (k >= 2u) {
                            CHECK(at[k] - at[k - 1u] == 7u);
                        }
                    }
                    CHECK(around[Q::phase()] == seen.back());
                    CHECK(Q::done());
                    clean();
                }
            }
        }
    }
    power();
    CHECK(!Q::arm({.a = Net::sck, .b = Net::mosi}));
    CHECK(!Q::arm({.steps = 0}));
    CHECK(!Q::arm({.steps = Q::most_steps + 1u}));
    CHECK(!Q::arm({.step = 0}));
    REQUIRE(Q::arm({.steps = 3, .step = 2, .after = Edge{Net::rdy, true}}));
    cycles(200);
    CHECK(!Q::done());
    board(Net::rdy, false);
    cycles(5);
    board(Net::rdy, true);
    cycles(16 * 2 + 5);
    CHECK(Q::done());
    clean();
}

// =============================================================================
// The ends of a UART line
// =============================================================================

namespace {

/// A frame as a UART's definition has it, bit by bit, each with its length
/// in halves: the start low, the data from its lowest bit, a parity that makes
/// the count of ones even or odd, the stop high.
std::vector<std::pair<bool, uint32_t>> frame_of(const UartSettings& s, uint16_t value) {
    std::vector<std::pair<bool, uint32_t>> bits{{false, 2}};
    uint32_t ones = 0;
    for (uint32_t i = 0; i < s.bits; ++i) {
        const bool one = ((value >> i) & 1u) != 0u;
        ones += one ? 1u : 0u;
        bits.push_back({one, 2});
    }
    if (s.parity == Parity::even) {
        bits.push_back({ones % 2u == 1u, 2});
    } else if (s.parity == Parity::odd) {
        bits.push_back({ones % 2u == 0u, 2});
    }
    const uint32_t stop = s.stop == Stop::half ? 1u : s.stop == Stop::one ? 2u : s.stop == Stop::one_and_half ? 3u : 4u;
    bits.push_back({true, stop});
    return bits;
}
std::vector<UartSettings> formats(Net line, uint32_t baud) {
    std::vector<UartSettings> all;
    for (const bool inverted : {false, true}) {
        for (uint8_t bits = 5; bits <= 9u; ++bits) {
            for (const Parity p : {Parity::none, Parity::even, Parity::odd}) {
                for (const Stop st : {Stop::half, Stop::one, Stop::one_and_half, Stop::two}) {
                    all.push_back({.line = line, .baud = baud, .bits = bits, .parity = p, .stop = st, .inverted = inverted});
                }
            }
        }
    }
    return all;
}

/// The board's transmitter: `bits` on the line, a half bit `half` bus cycles
/// long.
void send(const UartSettings& s, const std::vector<std::pair<bool, uint32_t>>& bits, double half) {
    static double left = 0;                       // what the whole cycles have dropped
    for (const auto& [one, halves] : bits) {
        board(s.line, one != s.inverted);
        left += half * halves;
        const double whole = std::floor(left);
        SimBus::advance(static_cast<uint64_t>(whole));
        left -= whole;
    }
}

/// Whether what the transmitter puts on the line is `values` in this format,
/// frame on frame, each edge within a cycle of its place and the rounding of
/// the divider, 1/16 of a cycle each half bit at most.
void judge_tx(const UartSettings& s, const std::vector<uint16_t>& values) {
    const double half = static_cast<double>(Board::sys_hz) / (2.0 * s.baud * (1.0 + s.off_ppm / 1e6));
    std::vector<std::pair<bool, uint32_t>> bits;
    for (const uint16_t v : values) {
        for (const auto& b : frame_of(s, v)) {
            bits.push_back(b);
        }
    }
    uint32_t halves = 0;
    for (const auto& b : bits) {
        halves += b.second;
    }
    pulled(s.line, !s.inverted);
    const Trace t(s.line);
    REQUIRE(UT::arm(s, values));
    run_until(static_cast<uint32_t>((halves + 2u) * half) + 200u, [] { return UT::done(); });
    REQUIRE(!t.at.empty());
    CHECK(t.first == !s.inverted);
    const double start = static_cast<double>(t.at.front());
    double worst = 0;
    size_t edge = 0;
    uint32_t place = 0;
    bool level = t.first;
    for (const auto& [one, length] : bits) {
        const bool want = one != s.inverted;
        if (want != level) {
            REQUIRE(edge < t.at.size());
            const double off = std::abs(static_cast<double>(t.at[edge]) - start - place * half) - place / 16.0;
            worst = std::max(worst, off);
            ++edge;
            level = want;
        }
        place += length;
    }
    CHECK(edge == t.at.size());
    CHECK(worst <= 1.0);
    const double over = static_cast<double>(SimBus::now()) - start - place * half;
    CHECK(over >= -1.0 - place / 16.0);                                   // done() after the last stop bit
    CHECK(over <= place / 16.0 + half + 6.0);                             // and within a half bit of it
}

} // namespace

TEST_CASE("the UART's transmitter: every format, on the wire edge by edge") {
    for (const UartSettings& s : formats(Net::rx_tx, 3'000'000)) {
        power();
        CAPTURE(int(s.bits));
        CAPTURE(int(s.parity));
        CAPTURE(int(s.stop));
        CAPTURE(s.inverted);
        judge_tx(s, {0x0155, 0x00AA, 0x0100, 0x0000, 0x01FF});
        clean();
    }
}

TEST_CASE("the UART's transmitter: rates from 9600 to 75 Mbaud, right and wrong by a few per cent") {
    for (const uint32_t baud : {9'600u, 115'200u, 921'600u, 8'000'000u, 37'500'000u, 75'000'000u}) {
        for (const int32_t off : {0, 3'000, -3'000, 20'000, -45'000}) {
            if (baud == 75'000'000u && off > 0) {
                CHECK(!UT::arm({.baud = baud, .off_ppm = off}, chars({1})));
                continue;
            }
            power();
            CAPTURE(baud);
            CAPTURE(off);
            judge_tx({.line = Net::rx_tx, .baud = baud, .off_ppm = off}, {0x55, 0x00, 0xC3});
            clean();
        }
    }
    power();
    CHECK(UT::arm({.line = Net::rx_tx, .baud = 36}, chars({1})));
    CHECK(!UT::arm({.line = Net::rx_tx, .baud = 35}, chars({1})));
    CHECK(!UT::arm({.line = Net::rx_tx, .baud = 0}, chars({1})));
    CHECK(!UT::arm({.line = Net::rx_tx, .bits = 4}, chars({1})));
    CHECK(!UT::arm({.line = Net::rx_tx, .bits = 10}, chars({1})));
    CHECK(!UT::arm({.line = Net::rx_tx}, {}));
    CHECK(UR::arm({.line = Net::rx_tx, .baud = 72}, 1));
    CHECK(!UR::arm({.line = Net::rx_tx, .baud = 71}, 1));
    CHECK(UR::arm({.line = Net::rx_tx, .baud = 25'000'000}, 1));
    CHECK(!UR::arm({.line = Net::rx_tx, .baud = 25'100'000}, 1));
    CHECK(!UR::arm({.line = Net::rx_tx, .baud = 37'500'000}, 1));         // four cycles a bit
    CHECK(let_go());
    clean();
}

TEST_CASE("the UART's transmitter after an edge: the start bit 3 to 4 cycles later at a rate the clock divides by one") {
    for (uint32_t part = 0; part < 16; ++part) {
        power(fine);
        board(Net::cts_rts, true);
        REQUIRE(UT::arm({.line = Net::rx_tx, .baud = 5'000'000, .after = Edge{Net::cts_rts, false}}, chars({0x5A})));
        cycles(40);
        CHECK(wire(Net::rx_tx));                                          // idle, and driven
        SimBus::advance(part);
        board(Net::cts_rts, false);
        const uint64_t edge = SimBus::now();
        const uint64_t start = when(Net::rx_tx, false, 20);
        CHECK(start - edge > 3u * 16u - 1u);
        CHECK(start - edge <= 4u * 16u);
        clean();
    }
}

TEST_CASE("the UART's wrong frames: a parity turned, a break of so many bits") {
    for (const Parity p : {Parity::even, Parity::odd}) {
        for (const uint16_t v : {uint16_t{0x31}, uint16_t{0x77}}) {
            power();
            const UartSettings s{.line = Net::rx_tx, .baud = 1'000'000, .bits = 7, .parity = p};
            pulled(s.line, true);
            const Trace t(s.line);
            REQUIRE(UT::arm_wrong_parity(s, v));
            run_until(3000, [] { return UT::done(); });
            const auto right = frame_of(s, v);
            REQUIRE(!t.at.empty());
            for (uint32_t bit = 0; bit < right.size(); ++bit) {
                CHECK(t.level(static_cast<double>(t.at.front()) + 150.0 * bit + 75.0) == (right[bit].first != (bit == 8u)));
            }
            clean();
        }
    }
    CHECK(!UT::arm_wrong_parity({.line = Net::rx_tx}, 1));
    for (const uint32_t length : {1u, 9u, 10u, 11u, 13u, 20u, 100u}) {
        power();
        pulled(Net::rx_tx, true);
        const Trace t(Net::rx_tx);
        REQUIRE(UT::arm_break({.line = Net::rx_tx, .baud = 1'000'000}, length));
        run_until(40'000, [] { return UT::done(); });
        REQUIRE(t.at.size() == 2u);                                       // down once, up once
        CHECK(t.at[1] - t.at[0] == 150u * length);
        CHECK(wire(Net::rx_tx));
        clean();
    }
    CHECK(!UT::arm_break({.line = Net::rx_tx}, 0));
    CHECK(!UT::arm_break({.line = Net::rx_tx}, 3000));
}

TEST_CASE("the UART's receiver: every format, frame on frame, wherever its clock stands") {
    const std::vector<uint16_t> values = {0x0155, 0x00AA, 0x0100, 0x0000, 0x01FF, 0x0011};
    uint32_t part = 0;
    for (const UartSettings& s : formats(Net::tx_rx, 5'000'000)) {
        power(fine);
        board(s.line, !s.inverted);
        REQUIRE(UR::arm(s, static_cast<uint32_t>(values.size())));
        cycles(20);
        SimBus::advance(++part % 160u);
        for (const uint16_t v : values) {
            send(s, frame_of(s, v), 15.0 * 16.0);
        }
        cycles(40);
        CAPTURE(int(s.bits));
        CAPTURE(int(s.parity));
        CAPTURE(int(s.stop));
        CAPTURE(s.inverted);
        CHECK(UR::done());
        CHECK(UR::received() == values.size());
        for (uint32_t i = 0; i < values.size(); ++i) {
            const uint16_t kept = static_cast<uint16_t>(values[i] & ((1u << s.bits) - 1u));
            CHECK(UR::frame(i) == UartFrame{.value = kept, .started = true, .parity_right = true, .stopped = true});
        }
        clean();
    }
}

TEST_CASE("the UART's receiver says what was wrong: the parity, the stop, a false start, a break") {
    power(fine);
    const UartSettings s{.line = Net::tx_rx, .baud = 5'000'000, .parity = Parity::even, .stop = Stop::two};
    const double half = 15.0 * 16.0;
    board(s.line, true);
    REQUIRE(UR::arm(s, 6));
    cycles(20);
    const auto bad = [&](uint32_t bit) {
        auto f = frame_of(s, 0x53);
        f[bit].first = !f[bit].first;
        f.back().second = 2;                                              // the stops one by one
        f.push_back({true, 2});
        return f;
    };
    send(s, bad(9), half);
    auto short_stop = bad(9);
    short_stop[9].first = !short_stop[9].first;
    short_stop[11].first = false;                                         // the second stop low
    send(s, short_stop, half);
    send(s, {{true, 4}}, half);
    send(s, {{false, 0}}, half);
    SimBus::advance(8 * 16);                                              // low for 8 of 30 cycles
    send(s, {{true, 30}}, half);
    send(s, {{false, 2 * 200}, {true, 4}}, half);                         // one frame, however long
    send(s, frame_of(s, 0x99), half);
    CHECK(UR::received() == 5u);
    CHECK(!UR::done());
    CHECK(UR::frame(0) == UartFrame{.value = 0x53, .started = true, .parity_right = false, .stopped = true});
    CHECK(UR::frame(1) == UartFrame{.value = 0x53, .started = true, .parity_right = true, .stopped = false});
    CHECK(UR::frame(2).started == false);
    CHECK(UR::frame(3) == UartFrame{.value = 0, .started = true, .parity_right = true, .stopped = false, .broken = true});
    CHECK(UR::frame(4) == UartFrame{.value = 0x99, .started = true, .parity_right = true, .stopped = true});
    UR::release();
    CHECK(UR::received() == 5u);                                          // still readable
    CHECK(UR::frame(4).value == 0x99u);
    clean();
}

TEST_CASE("the UART's receiver forgives a rate 4 per cent fast and 5 per cent slow, and not one 6 per cent off") {
    const auto right = [](uint32_t baud, double off) {
        power();
        const UartSettings s{.line = Net::tx_rx, .baud = baud};
        const std::vector<uint16_t> values = {0x55, 0x00, 0xFF, 0x80, 0x01, 0xAA};
        board(s.line, true);
        REQUIRE(UR::arm(s, static_cast<uint32_t>(values.size())));
        cycles(static_cast<uint64_t>(Board::sys_hz) / baud / 8u + 5u);
        for (const uint16_t v : values) {
            send(s, frame_of(s, v), static_cast<double>(Board::sys_hz) / (2.0 * baud * (1.0 + off)));
        }
        board(s.line, true);
        cycles(5000);
        bool all = UR::received() == values.size();
        for (uint32_t i = 0; i < UR::received(); ++i) {
            all = all && UR::frame(i).good() && UR::frame(i).value == values[i];
        }
        clean();
        return all;
    };
    for (const uint32_t baud : {115'200u, 1'000'000u, 4'000'000u}) {
        CAPTURE(baud);
        CHECK(right(baud, 0));
        CHECK(right(baud, 0.04));
        CHECK(right(baud, -0.05));
        CHECK(!right(baud, 0.06));
        CHECK(!right(baud, -0.06));
    }
    CHECK(right(25'000'000, 0));                                          // six cycles a bit
    for (const double off : {-0.003, 0.0, 0.003}) {                       // ten and more, whatever the divider
        CAPTURE(off);
        for (const uint32_t baud : {15'000'000u, 14'500'000u, 13'100'000u, 10'625'000u}) {
            CAPTURE(baud);
            CHECK(right(baud, off));
        }
    }
}

TEST_CASE("the UART's two ends, one to the other: what one sends the other hears, right and wrong") {
    power();
    const UartSettings s{.line = Net::tx_rx, .baud = 2'000'000, .bits = 9, .parity = Parity::odd};
    std::vector<uint16_t> values(200);
    for (uint32_t i = 0; i < values.size(); ++i) {
        values[i] = static_cast<uint16_t>((i * 37u + 5u) & 0x1FFu);
    }
    REQUIRE(UR::arm(s, 202));
    REQUIRE(UT::arm(s, values));
    cycles(200 * 12 * 75 + 200);
    REQUIRE(UT::done());
    REQUIRE(UR::received() == 200u);
    for (uint32_t i = 0; i < 200u; ++i) {
        CHECK(UR::frame(i).good());
        CHECK(UR::frame(i).value == values[i]);
    }
    REQUIRE(UT::arm_wrong_parity(s, 0x1A5));
    cycles(12 * 75 + 100);
    REQUIRE(UR::received() == 201u);
    CHECK(!UR::frame(200).parity_right);
    CHECK(UR::frame(200).value == 0x1A5u);
    REQUIRE(UT::arm_break(s, 13));
    cycles(30 * 75);
    REQUIRE(UR::received() == 202u);
    CHECK(UR::frame(201).broken);
    clean();
}

// =============================================================================
// The ends of an SPI link, alone
// =============================================================================

namespace {

/// Frames of `bits` bits, every one different.
std::vector<uint32_t> some_frames(uint32_t count, uint8_t bits, uint32_t salt) {
    std::vector<uint32_t> v(count);
    uint32_t x = 0x9E3779B9u ^ (salt * 0x01000193u);
    for (uint32_t& f : v) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        f = bits == 32u ? x : x & ((1u << bits) - 1u);
    }
    return v;
}
/// Bit `k` of a frame in the order it goes on the wire.
bool wire_bit(const SpiFormat& f, uint32_t frame, uint32_t k) {
    return ((frame >> (f.lsb_first ? k : f.bits - 1u - k)) & 1u) != 0u;
}

/// The board as an SPI host, made of the definition of the four modes: with
/// CPHA 0 a bit is taken on the clock's edge away from rest and changes on the
/// edge back, with CPHA 1 the other way round. Half a period is `half` bus
/// cycles; it takes MISO on the very edge.
struct HandHost {
    SpiFormat f{};
    double half = 0;
    double left = 0;
    std::vector<uint64_t> shifts{};         ///< when each edge that moves MISO to a next bit fell
    std::vector<uint32_t> heard{};

    void wait() {
        left += half;
        const double whole = std::floor(left);
        SimBus::advance(static_cast<uint64_t>(whole));
        left -= whole;
    }
    void rest() {
        board(Net::sck, f.cpol());
        board(Net::nss, !f.select_high);
        board(Net::mosi, false);
    }
    void select(bool on) { board(Net::nss, on == f.select_high); }
    void frame(uint32_t value) {
        uint32_t in = 0;
        for (uint32_t k = 0; k < f.bits; ++k) {
            const auto take = [&] {
                if (wire(Net::miso)) {
                    in |= 1u << (f.lsb_first ? k : f.bits - 1u - k);
                }
            };
            if (!f.cpha()) {
                board(Net::mosi, wire_bit(f, value, k));
                wait();
                board(Net::sck, !f.cpol());
                take();
                wait();
                board(Net::sck, f.cpol());
                shifts.push_back(SimBus::now());
            } else {
                board(Net::sck, !f.cpol());
                shifts.push_back(SimBus::now());
                board(Net::mosi, wire_bit(f, value, k));
                wait();
                board(Net::sck, f.cpol());
                take();
                wait();
            }
        }
        heard.push_back(in);
    }
};

std::vector<SpiFormat> spi_formats() {
    std::vector<SpiFormat> all;
    for (uint8_t mode = 0; mode < 4u; ++mode) {
        for (const uint8_t bits : {4, 5, 8, 9, 16, 31, 32}) {
            for (const bool lsb : {false, true}) {
                all.push_back({.mode = mode, .bits = bits, .lsb_first = lsb, .select_high = bits == 9});
            }
        }
    }
    return all;
}

struct Answered {
    bool heard = true;       ///< the client heard every frame
    bool answered = true;    ///< the host did
};
/// Six frames between the hand's host and the partner's client, half a period
/// `half` bus cycles of a sixteenth of the partner's, begun `part` of them
/// after one of its ticks.
Answered hand_to_client(const SpiFormat& f, double half, uint32_t part, uint32_t pads_ps, bool pulsed = false) {
    auto pace = fine;
    pace.pads_ps = pads_ps;
    power(pace);
    HandHost h{.f = f, .half = half};
    h.rest();
    const auto answers = some_frames(6, f.bits, part);
    const auto values = some_frames(6, f.bits, part + 100u);
    REQUIRE(SC::arm(f, answers));
    cycles(60);
    SimBus::advance(part);
    h.select(true);
    SimBus::advance(16 * 12);
    for (const uint32_t v : values) {
        h.frame(v);
        if (pulsed) {
            SimBus::advance(16 * 4);
            h.select(false);
            SimBus::advance(16 * 12);
            h.select(true);
            SimBus::advance(16 * 12);
        }
    }
    cycles(20);
    h.select(false);
    Answered a;
    a.answered = h.heard == answers;
    a.heard = SC::done();
    for (uint32_t i = 0; i < SC::received(); ++i) {
        a.heard = a.heard && SC::frame(i) == values[i];
    }
    clean();
    return a;
}

} // namespace

TEST_CASE("the SPI's client: every mode, width and order, the select held or pulsed") {
    uint32_t part = 0;
    for (const SpiFormat& f : spi_formats()) {
        for (const bool pulsed : {false, true}) {
            CAPTURE(int(f.mode));
            CAPTURE(int(f.bits));
            CAPTURE(f.lsb_first);
            const Answered a = hand_to_client(f, 8 * 16 + 0.37, ++part % 16u, 0, pulsed);
            CHECK(a.heard);
            CHECK(a.answered);
        }
    }
    power();
    CHECK(!SC::arm({.mode = 4}, frames({1})));
    CHECK(!SC::arm({.bits = 3}, frames({1})));
    CHECK(!SC::arm({.bits = 33}, frames({1})));
    CHECK(!SC::arm({}, {}));
    clean();
}

TEST_CASE("the SPI's client by its cycles: MISO driven 3 to 4 after the select, each next bit 3 to 4 after its edge") {
    for (uint8_t mode = 0; mode < 4u; ++mode) {
        for (uint32_t part = 0; part < 16; ++part) {
            power(fine);
            HandHost h{.f = {.mode = mode, .bits = 8}, .half = 10 * 16};
            h.rest();
            pulled(Net::miso, true);
            REQUIRE(SC::arm(h.f, frames({0x55, 0x55})));              // a change at every bit, the first bit low
            cycles(50);
            CHECK(wire(Net::miso));                                   // let go of
            const Trace t(Net::miso);
            SimBus::advance(part);
            h.select(true);
            const uint64_t select = SimBus::now();
            SimBus::advance(16 * 12);
            h.frame(0);
            h.frame(0);
            cycles(10);
            std::vector<uint64_t> causes{select};
            // With CPHA 0 the edge after the last bit has no next one; with
            // CPHA 1 the first edge brings the bit the select already showed as
            // the line's rest, low.
            for (size_t k = mode % 2u != 0u ? 1u : 0u; k + (mode % 2u != 0u ? 0u : 1u) < h.shifts.size(); ++k) {
                causes.push_back(h.shifts[k]);
            }
            CAPTURE(int(mode));
            CAPTURE(part);
            REQUIRE(t.at.size() == causes.size());
            for (size_t k = 0; k < causes.size(); ++k) {
                CHECK(t.at[k] - causes[k] > 3u * 16u - 1u);
                CHECK(t.at[k] - causes[k] <= 4u * 16u);
            }
            clean();
        }
    }
}

TEST_CASE("the SPI's client about its ceilings: the answer right at 10 MHz and lost at 20, the ear to 37 MHz") {
    // The answer wants four cycles at most and three at least, 26.7 and 20
    // ns, and the pads' time: 42.7 ns at the longest of it, of the 50 that half
    // a period lasts at 10 MHz; 32 ns at the shortest, of the 25 at 20 MHz. The
    // ceiling, 12 MHz with 14 ns, lies between.
    for (const uint32_t pads : pads_times)
    for (uint8_t mode = 0; mode < 4u; ++mode) {
        const SpiFormat f{.mode = mode, .bits = 16};
        uint32_t good = 0;
        uint32_t deaf = 0;
        for (uint32_t part = 0; part < 16; ++part) {
            CAPTURE(int(mode));
            CAPTURE(part);
            CAPTURE(pads);
            const Answered at10 = hand_to_client(f, 7.5 * 16, part, pads);
            CHECK(at10.heard);
            CHECK(at10.answered);
            const Answered at20 = hand_to_client(f, 3.75 * 16, part, pads);
            CHECK(at20.heard);
            CHECK(!at20.answered);
            CHECK(hand_to_client(f, 2.03 * 16, part, pads).heard);
            const Answered at50 = hand_to_client(f, 1.5 * 16, part, pads);
            deaf += at50.heard ? 0u : 1u;
            good += at50.answered ? 1u : 0u;
        }
        CHECK(deaf == 16u);
        CHECK(good == 0u);
    }
}

TEST_CASE("the SPI's client counts clocks: a frame cut short leaves it out of step until it is armed again") {
    power(fine);
    HandHost h{.f = {.mode = 0, .bits = 8}, .half = 10 * 16};
    h.rest();
    REQUIRE(SC::arm(h.f, frames({0x11, 0x22, 0x33})));
    cycles(20);
    h.select(true);
    cycles(12);
    h.f.bits = 5;
    h.frame(0x1F);
    h.f.bits = 8;
    h.select(false);
    cycles(20);
    h.select(true);
    cycles(12);
    h.frame(0x00);
    cycles(10);
    CHECK(SC::received() == 1u);
    CHECK(SC::frame(0) == 0xF8u);                                     // five of one, three of the other
    h.select(false);
    REQUIRE(SC::arm(h.f, frames({0x44})));
    cycles(20);
    h.heard.clear();
    h.select(true);
    cycles(12);
    h.frame(0xA7);
    cycles(10);
    CHECK(SC::done());
    CHECK(SC::frame(0) == 0xA7u);
    CHECK(h.heard.front() == 0x44u);
    SC::release();
    CHECK(SC::received() == 1u);
    CHECK(SC::frame(0) == 0xA7u);
    clean();
}

namespace {

/// The board as an SPI client that answers at once, made of the same
/// definition: moved by the wires themselves.
struct HandClient {
    SpiFormat f{};
    std::vector<uint32_t> answers{};
    std::vector<uint32_t> heard{};
    std::vector<uint64_t> clocks{};         ///< every edge of the clock
    std::vector<uint64_t> selects{};        ///< every edge of the select
    uint32_t in = 0;
    uint32_t bit = 0;
    uint32_t frame = 0;
    bool on = false;
    static inline SimSignal sck{};
    static inline SimSignal nss{};
    static inline HandClient* self = nullptr;

    void attach() {
        self = this;
        SimPads::route({'K', 0}, 1, sck);
        SimPads::route({'K', 1}, 1, nss);
        SimPads::join(SimPio::pad(pad_of(Net::sck)), {'K', 0});
        SimPads::join(SimPio::pad(pad_of(Net::nss)), {'K', 1});
        for (const uint8_t pin : {0, 1}) {
            SimPads::configure({'K', pin}, SimPadMode::function, SimPull::none, false, 1);
        }
        sck.moved = [](void*) { self->clock(); };
        nss.moved = [](void*) { self->select(); };
        heard.clear();
        clocks.clear();
        selects.clear();
        on = false;
        bit = frame = in = 0;
    }
    ~HandClient() { sck.moved = nss.moved = nullptr; }

    void put() { board(Net::miso, frame < answers.size() && wire_bit(f, answers[frame], bit)); }
    void select() {
        selects.push_back(SimBus::now());
        on = nss.seen == f.select_high;
        if (on && !f.cpha()) {
            put();
        }
    }
    void clock() {
        clocks.push_back(SimBus::now());
        if (!on) {
            return;
        }
        const bool leading = sck.seen != f.cpol();
        if (leading != f.cpha()) {                                    // the sampling edge
            if (wire(Net::mosi)) {
                in |= 1u << (f.lsb_first ? bit : f.bits - 1u - bit);
            }
            if (++bit == f.bits) {
                heard.push_back(in);
                in = bit = 0;
                ++frame;
            }
        } else {
            put();
        }
    }
};

/// The host's frames to the hand's client and back; the client's own notes
/// stay for the caller.
bool host_to_hand(HandClient& c, const SpiHostSettings& s, uint32_t count, uint32_t pads_ps) {
    auto pace = fine;
    pace.pads_ps = pads_ps;
    power(pace);
    c.f = s.format;
    c.answers = some_frames(count, s.format.bits, s.hz);
    const auto values = some_frames(count, s.format.bits, s.hz + 1u);
    // The lines of a board at rest before the partner takes them, so that its
    // taking them is no edge.
    pulled(Net::sck, s.format.cpol());
    pulled(Net::nss, !s.format.select_high);
    cycles(1);
    c.attach();
    REQUIRE(SH::arm(s, values));
    run_until(count * (s.format.bits + 40u) * 2u * (Board::sys_hz / s.hz + 2u) + 100u, [] { return SH::done(); });
    cycles(4);
    bool right = c.heard == values;
    for (uint32_t i = 0; i < count; ++i) {
        right = right && SH::frame(i) == c.answers[i];
    }
    clean();
    return right;
}

} // namespace

TEST_CASE("the SPI's host: every mode, width and order, its clock even, its gaps as told") {
    for (const SpiFormat& f : spi_formats()) {
        for (const bool pulsed : {false, true}) {
            for (const uint8_t gap : {0, 1, 7, 32}) {
                CAPTURE(int(f.mode));
                CAPTURE(int(f.bits));
                CAPTURE(f.lsb_first);
                CAPTURE(pulsed);
                CAPTURE(int(gap));
                HandClient c;
                const uint32_t hz = 1'000'000u * (1u + f.bits % 5u);  // 5 MHz: a half period of 15 cycles; 1 MHz of 75
                CHECK(host_to_hand(c, {.format = f, .hz = hz, .pulsed = pulsed, .gap = gap}, 3, 0));
                const uint32_t half = (Board::sys_hz + 2u * hz - 1u) / (2u * hz);
                const uint32_t machine = (half + 15u) / 16u;          // its divider
                const uint32_t whole = (half + machine - 1u) / machine * machine;
                CHECK(SH::hz() == Board::sys_hz / (2u * whole));
                CHECK(SH::hz() <= hz);
                REQUIRE(c.clocks.size() == 6u * f.bits);
                for (size_t k = 1; k < c.clocks.size(); ++k) {
                    const uint64_t apart = c.clocks[k] - c.clocks[k - 1u];
                    if (k % (2u * f.bits) != 0u) {
                        CHECK(apart == whole * 16u);
                    } else if (!pulsed) {
                        CHECK(apart == (2u * whole + 2u * machine + (gap == 0u ? 0u : gap * whole + machine)) * 16u);
                    }
                }
                CHECK(c.selects.size() == (pulsed ? 6u : 2u));
                CHECK(c.clocks.front() - c.selects.front() >= whole * 16u);
                CHECK(c.selects.back() - c.clocks.back() >= (pulsed ? whole : 3u) * 16u);
            }
        }
    }
}

TEST_CASE("the SPI's host after an edge: the select 5 to 6 cycles later; its refusals") {
    for (uint32_t part = 0; part < 16; ++part) {
        power(fine);
        board(Net::rdy, false);
        REQUIRE(SH::arm({.hz = 10'000'000, .after = Edge{Net::rdy, true}}, frames({0xA5})));
        cycles(100);
        CHECK(wire(Net::nss));
        CHECK(!wire(Net::sck));
        SimBus::advance(part);
        board(Net::rdy, true);
        const uint64_t edge = SimBus::now();
        const uint64_t select = when(Net::nss, false, 20);
        CHECK(select - edge > 5u * 16u - 1u);
        CHECK(select - edge <= 6u * 16u);
        clean();
    }
    power();
    CHECK(!SH::arm({.hz = 0}, frames({1})));
    CHECK(!SH::arm({.hz = 71}, frames({1})));
    CHECK(SH::arm({.hz = 72}, frames({1})));
    CHECK(SH::arm({.hz = 37'500'000}, frames({1})));
    CHECK(SH::hz() == 37'500'000u);
    CHECK(SH::arm({.hz = 74'000'000}, frames({1})));                  // at or under it, never above
    CHECK(SH::hz() == 37'500'000u);
    CHECK(SH::arm({.hz = 1'530'612}, frames({1})));                   // 49 cycles of half period: 13 times 4
    CHECK(SH::hz() == 1'442'307u);
    CHECK(!SH::arm({.hz = 75'000'000}, frames({1})));
    CHECK(!SH::arm({.format = {.mode = 1}, .hz = 37'500'000}, frames({1})));
    CHECK(SH::arm({.format = {.mode = 1}, .hz = 25'000'000}, frames({1})));
    CHECK(!SH::arm({.gap = 33}, frames({1})));
    CHECK(!SH::arm({}, {}));
    clean();
}

TEST_CASE("the SPI's host about its ceiling: right a rate below it, wrong a rate above, the pads' time counted") {
    // MISO is taken three cycles before the edge a period later, four with
    // CPHA 1: 20 and 26.7 ns, and the pads' 12 to 16. CPHA 0, whose ceiling is
    // 25 MHz: right at 18.75 (36 ns of 53.3), wrong at 37.5 (32 of 26.7). CPHA 1,
    // 18.75 MHz: right at 15 (42.7 of 66.7); the program has one rate more, 25
    // MHz, and there a client that is not instant is lost (48.7 of 40).
    for (const uint32_t pads : pads_times)
    for (uint8_t mode = 0; mode < 4u; ++mode) {
        const SpiFormat f{.mode = mode, .bits = 16};
        const bool cpha = mode % 2u != 0u;
        HandClient c;
        CAPTURE(int(mode));
        CAPTURE(pads);
        CHECK(host_to_hand(c, {.format = f, .hz = 1'000'000}, 5, pads));
        CHECK(host_to_hand(c, {.format = f, .hz = cpha ? 15'000'000u : 18'750'000u}, 5, pads));
        CHECK(!host_to_hand(c, {.format = f, .hz = cpha ? 25'000'000u : 37'500'000u}, 5,
                            pads + (cpha ? slow_client_ps : 0u)));
    }
}

TEST_CASE("the SPI's two ends, one to the other") {
    for (const SpiFormat& f : spi_formats()) {
        power();
        const auto a = some_frames(40, f.bits, 3);
        const auto b = some_frames(40, f.bits, 4);
        REQUIRE(SH::arm({.format = f, .hz = 8'000'000, .after = Edge{Net::rdy, true}}, b));
        REQUIRE(SC::arm(f, a));
        board(Net::rdy, false);
        cycles(50);
        board(Net::rdy, true);
        run_until(50'000, [] { return SH::done(); });
        CHECK(SC::done());
        bool right = true;
        for (uint32_t i = 0; i < 40u; ++i) {
            right = right && SH::frame(i) == a[i] && SC::frame(i) == b[i];
        }
        CAPTURE(int(f.mode));
        CAPTURE(int(f.bits));
        CHECK(right);
        clean();
    }
}

// =============================================================================
// One end the partner's, the other brio's driver of ST's USART, version 4
// =============================================================================

namespace {

constexpr UsartV4Pins<SimPinSel> usart1_pins{.tx = {'A', 9, SimPinFunction::af7}, .rx = {'A', 10, SimPinFunction::af7}};
constexpr UsartV4Pins<SimPinSel> usart4_pins{.tx = {'C', 6, SimPinFunction::af7}, .rx = {'C', 7, SimPinFunction::af7}};
using Usart1 = UsartV4Uart<UsartV4<SimUsart, 1>, usart1_pins>;
using Usart4 = UsartV4Uart<UsartV4<SimUsart, 4>, usart4_pins>;

/// The partner beside a board whose first USART talks on tx_rx and hears
/// rx_tx; with `both`, another one stands at the other end.
struct UsartBoard {
    UsartBoard(const SimPioPace& pace, bool both = false) {
        power_with(pace, [&] {
            SimUsart::reset({.access = 1}, {.beat = 2});
            SimBus::handler(SimUsart::irq<1>(), [] { (void)Usart1::isr(); });
            SimBus::handler(SimUsart::irq<4>(), [] { (void)Usart4::isr(); });
        });
        SimPads::join(SimPio::pad(pad_of(Net::tx_rx)), usart1_pins.tx.name());
        SimPads::join(SimPio::pad(pad_of(Net::rx_tx)), usart1_pins.rx.name());
        if (both) {
            SimPads::join(SimPio::pad(pad_of(Net::tx_rx)), usart4_pins.rx.name());
            SimPads::join(SimPio::pad(pad_of(Net::rx_tx)), usart4_pins.tx.name());
        }
    }
};
constexpr UartParity st_parity(Parity p) {
    return p == Parity::none ? UartParity::none : p == Parity::even ? UartParity::even : UartParity::odd;
}
/// What the task holds, its ring emptied. The line has been still for the
/// receiver's time-out, which brings the last characters in.
template <typename Port>
std::vector<uint16_t> port_read() {
    std::vector<uint16_t> v;
    for (uint8_t b = 0; Port::read_byte(b);) {
        v.push_back(b);
    }
    return v;
}

template <uint32_t hz>
void usart_and_partner() {
    static constexpr SimClock<hz> clock{};
    // The fastest: the block's own, or 12.5 Mbaud where the partner's receiver
    // would have less than ten cycles a bit.
    constexpr uint32_t fastest = hz / 16u < 12'500'000u ? hz / 16u : 12'500'000u;
    for (const int32_t off : {0, 3'000, -3'000}) {
        for (const uint32_t baud : {38'400u, 115'200u, fastest}) {
            for (const uint8_t word : {7, 8, 9}) {
                for (const Parity p : {Parity::none, Parity::even, Parity::odd}) {
                    for (const uint8_t stops : {1, 2}) {
                        const uint8_t bits = static_cast<uint8_t>(word - (p != Parity::none ? 1u : 0u));
                        if (bits == 9u || (baud != fastest && (stops == 2u || p != Parity::none || off < 0))) {
                            continue;                                     // the task carries bytes; the slow rates less
                        }
                        UsartBoard st({.bus_hz = hz, .off_ppm = off, .phase = baud % 256u,
                                       .pads_ps = pads_times[word % 3u]});
                        CAPTURE(hz);
                        CAPTURE(baud);
                        CAPTURE(off);
                        CAPTURE(int(word));
                        CAPTURE(int(p));
                        REQUIRE(Usart1::init(clock, baud, {.bits = static_cast<UartBits>(word), .parity = st_parity(p),
                                                           .stop_bits = stops}));
                        const UartSettings hear{.line = Net::tx_rx, .baud = baud, .bits = bits, .parity = p,
                                                .stop = stops == 2u ? Stop::two : Stop::one};
                        UartSettings speak = hear;
                        speak.line = Net::rx_tx;
                        const std::vector<uint16_t> values{0x55, 0x00, 0x7F, 0x13, 0x80, 0xFF, 0x21};
                        std::vector<uint16_t> kept;
                        REQUIRE(UR::arm(hear, 7));
                        REQUIRE(UT::arm(speak, values));                  // both ways at once
                        cycles(uint64_t{Board::sys_hz} / baud / 8u + 5u);
                        for (const uint16_t v : values) {
                            CHECK(Usart1::write_byte(static_cast<uint8_t>(v)));
                            kept.push_back(static_cast<uint16_t>(v & ((1u << bits) - 1u)));
                        }
                        cycles(uint64_t{Board::sys_hz} / baud * (7u * (word + stops + 2u) + 12u) + 1000u);
                        CHECK(UT::done());
                        CHECK(UR::done());
                        for (uint32_t i = 0; i < UR::received(); ++i) {
                            CHECK(UR::frame(i).good());
                            CHECK(UR::frame(i).value == kept[i]);
                        }
                        CHECK(port_read<Usart1>() == kept);
                        CHECK(Usart1::frame_errors() == 0u);
                        CHECK(Usart1::parity_errors() == 0u);
                        CHECK(Usart1::noise_errors() == 0u);
                        clean();
                    }
                }
            }
        }
    }
}

} // namespace

TEST_CASE("an ST USART and the partner, both ways at once: every word it has, three clocks, 0.3 per cent off either way") {
    usart_and_partner<64'000'000>();
    usart_and_partner<170'000'000>();
    usart_and_partner<250'000'000>();
}

TEST_CASE("what the partner sends wrong an ST USART calls wrong: a parity, a break, a rate too far off") {
    static constexpr SimClock<64'000'000> clock{};
    const auto up = [](const UartFormat& format, uint32_t baud) {
        REQUIRE(Usart1::init(clock, baud, format));
        cycles(5000);                                                     // the idle frame an enable begins with
        Usart1::clear_errors();
    };
    for (const Parity p : {Parity::even, Parity::odd}) {
        UsartBoard st({.bus_hz = 64'000'000});
        up({.bits = UartBits::nine, .parity = st_parity(p)}, 1'000'000);
        const UartSettings s{.line = Net::rx_tx, .baud = 1'000'000, .parity = p};
        REQUIRE(UT::arm(s, chars({0x31})));
        cycles(5000);
        CHECK(port_read<Usart1>() == chars({0x31}));
        REQUIRE(UT::arm_wrong_parity(s, 0x32));
        cycles(5000);
        CHECK(port_read<Usart1>().empty());
        CHECK(Usart1::parity_errors() == 1u);
        CHECK(Usart1::frame_errors() == 0u);
        clean();
    }
    {
        UsartBoard st({.bus_hz = 64'000'000});
        up({}, 1'000'000);
        const UartSettings s{.line = Net::rx_tx, .baud = 1'000'000};
        REQUIRE(UT::arm_break(s, 9));                                     // a zero, no break: its stop is there
        cycles(5000);
        CHECK(Usart1::frame_errors() == 0u);
        CHECK(port_read<Usart1>() == chars({0}));
        REQUIRE(UT::arm_break(s, 10));
        cycles(5000);
        (void)port_read<Usart1>();
        CHECK(Usart1::frame_errors() == 1u);
        clean();
    }
    // RM0444 33.5.8: 3.75 % for a word of 8 bits at 16 samples.
    for (const int32_t off : {30'000, -30'000, 70'000, -70'000}) {
        UsartBoard st({.bus_hz = 64'000'000});
        up({}, 1'000'000);
        const std::vector<uint16_t> values{0x55, 0x00, 0xFF, 0x80, 0x01};
        REQUIRE(UT::arm({.line = Net::rx_tx, .baud = 1'000'000, .off_ppm = off}, values));
        cycles(14'000);
        CAPTURE(off);
        CHECK((port_read<Usart1>() == values && Usart1::frame_errors() == 0u) == (std::abs(off) == 30'000));
        clean();
    }
}

// =============================================================================
// One end the partner's, the other brio's driver of ST's SPI, version 3
// =============================================================================

namespace {

constexpr StSpiPins<SimPinSel> spi1_pins{.sck = {'A', 5, SimPinFunction::af5},
                                         .miso = {'A', 6, SimPinFunction::af5},
                                         .mosi = {'A', 7, SimPinFunction::af5},
                                         .nss = {'A', 4, SimPinFunction::af5}};
constexpr StSpiPins<SimPinSel> spi2_pins{.sck = {'B', 13, SimPinFunction::af5},
                                         .miso = {'B', 14, SimPinFunction::af5},
                                         .mosi = {'B', 15, SimPinFunction::af5},
                                         .nss = {'B', 12, SimPinFunction::af5}};
constexpr SimPinSel dc_pin{'C', 0};
using StHost = SpiV3Host<SimSpi, 1, spi1_pins, SimDmaTx<1, uint16_t>, SimDmaRx<2, uint16_t>>;
using StClient = SpiV3Client<SimSpi, 2, spi2_pins>;
using Select = SimPin<spi1_pins.nss>;
using Dc = SimPin<dc_pin>;

/// The host's vectors told the end of a request.
bool st_ended = false;

/// Where a net of the SPI ends on an instance's pads.
void join_spi(const StSpiPins<SimPinSel>& pins) {
    SimPads::join(SimPio::pad(pad_of(Net::sck)), pins.sck.name());
    SimPads::join(SimPio::pad(pad_of(Net::miso)), pins.miso.name());
    SimPads::join(SimPio::pad(pad_of(Net::mosi)), pins.mosi.name());
    SimPads::join(SimPio::pad(pad_of(Net::nss)), pins.nss.name());
}
/// The partner beside a board with SPI1, SPI2 or both on the nets, on a core
/// that takes `access` cycles for a register.
void spi_board(const SimPioPace& pace, bool host, bool client, uint32_t access = 1) {
    power_with(pace, [&] { SimSpi::reset({.access = access}, {.beat = 2}); });
    if (host) {
        join_spi(spi1_pins);
        SimBus::handler(SpiV3<SimSpi, 1>::irq(), [] { st_ended = StHost::error_isr() || st_ended; });
        for (const uint8_t channel : {1, 2}) {
            SimDma::wire(channel, static_cast<uint8_t>(8u + channel));
            SimBus::handler(static_cast<uint8_t>(8u + channel), [] { st_ended = StHost::dma_isr() || st_ended; });
        }
        Select::output(true);
    }
    if (client) {
        join_spi(spi2_pins);
    }
}
constexpr SpiMode st_mode(uint8_t mode) {
    return mode == 0u ? SpiMode::mode0 : mode == 1u ? SpiMode::mode1 : mode == 2u ? SpiMode::mode2 : SpiMode::mode3;
}
constexpr SpiDataSize st_bits(uint8_t bits) { return static_cast<SpiDataSize>(bits - 1u); }
static_assert(st_bits(4) == SpiDataSize::bits4 && st_bits(8) == SpiDataSize::bits8 && st_bits(16) == SpiDataSize::bits16);

/// Frames as the driver keeps them: a byte each up to eight bits, else two.
struct Buffer {
    alignas(2) std::array<uint8_t, 256> bytes{};
    void put(const std::vector<uint32_t>& v, uint8_t bits) {
        for (size_t i = 0; i < v.size(); ++i) {
            if (bits <= 8u) {
                bytes[i] = static_cast<uint8_t>(v[i]);
            } else {
                bytes[2u * i] = static_cast<uint8_t>(v[i]);
                bytes[2u * i + 1u] = static_cast<uint8_t>(v[i] >> 8);
            }
        }
    }
    std::vector<uint32_t> get(size_t count, uint8_t bits) const {
        std::vector<uint32_t> v(count);
        for (size_t i = 0; i < count; ++i) {
            v[i] = bits <= 8u ? bytes[i] : bytes[2u * i] | static_cast<uint32_t>(bytes[2u * i + 1u]) << 8;
        }
        return v;
    }
};
Buffer st_out;
Buffer st_in;

/// A request of the ST host, from start() to its end: what it heard.
std::vector<uint32_t> st_exchange(const std::vector<uint32_t>& values, uint8_t mode, uint8_t bits, SpiClock clock,
                                  SpiEngine engine) {
    st_out.put(values, bits);
    st_in.bytes.fill(0);
    StHost::Request r{};
    r.cs = Select::ref();
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(st_out.bytes.data()));
    r.rx = lend<Lease::reply>(st_in.bytes.data());
    r.len = static_cast<uint16_t>(values.size());
    r.clock = clock;
    r.mode = st_mode(mode);
    r.bits = st_bits(bits);
    r.cs_setup_us = 1;                    // MISO is there 4 cycles and the pads' time after the select
    r.engine = engine;
    st_ended = false;
    const SpiStart s = StHost::start(r);
    if (engine == SpiEngine::polled) {
        CHECK(s.ended);
    } else {
        CHECK(!s.ended);
        for (uint32_t i = 0; i < 100'000u && !st_ended; ++i) {
            SimBus::advance(1);
        }
        CHECK(st_ended);
    }
    CHECK(StHost::status() == spi_ok);
    return st_in.get(values.size(), bits);
}

/// What the ST host at PCLK over `divider` and the partner's client make of
/// eight frames.
template <uint32_t hz>
Answered st_to_client(uint8_t mode, uint8_t bits, SpiClock clock, SpiEngine engine, int32_t off, uint32_t phase,
                      uint32_t pads) {
    spi_board({.bus_hz = hz, .off_ppm = off, .phase = phase, .pads_ps = pads}, true, false);
    REQUIRE(StHost::init(SimClock<hz>{}));
    const auto answers = some_frames(8, bits, phase);
    const auto values = some_frames(8, bits, phase + 7u);
    // The clock's rest is the request's mode, and the pad takes it there: a
    // request before gives the client the right one from the start.
    (void)st_exchange({0}, mode, bits, clock, engine);
    REQUIRE(SC::arm({.mode = mode, .bits = bits}, answers));
    cycles(20);
    Answered a;
    a.answered = st_exchange(values, mode, bits, clock, engine) == answers;
    cycles(20);
    a.heard = SC::done();
    for (uint32_t i = 0; i < SC::received(); ++i) {
        a.heard = a.heard && SC::frame(i) == values[i];
    }
    StHost::release();
    clean();
    return a;
}

/// Every mode and width at the fastest rate the ST part has under the client's
/// 12 MHz; at two of its rates further, the answer lost and the frames still
/// heard. The longest answer takes 42.7 ns of the 47 half a period lasts at
/// 10.6 MHz; the shortest 32 ns of the 23.5 at 21.3 MHz.
template <uint32_t hz, SpiClock right, SpiClock wrong>
void st_host_and_client() {
    CAPTURE(hz);
    uint32_t phase = 0;
    for (const uint32_t pads : pads_times)
    for (const int32_t off : {0, 3'000, -3'000}) {
        for (uint8_t mode = 0; mode < 4u; ++mode) {
            CAPTURE(pads);
            CAPTURE(off);
            CAPTURE(int(mode));
            for (uint8_t bits = 4; bits <= 16u; ++bits) {
                CAPTURE(int(bits));
                phase += 37u;
                const SpiEngine engine = bits % 3u == 0u ? SpiEngine::polled : SpiEngine::dma;
                const Answered a = st_to_client<hz>(mode, bits, right, engine, off, phase % 256u, pads);
                CHECK(a.heard);
                CHECK(a.answered);
            }
            const Answered b = st_to_client<hz>(mode, 16, wrong, SpiEngine::dma, off, phase % 256u, pads);
            CHECK(b.heard);
            CHECK(!b.answered);
        }
    }
}

} // namespace

TEST_CASE("ST's SPI host and the partner's client: right under the client's ceiling, wrong well past it") {
    st_host_and_client<64'000'000, SpiClock::div8, SpiClock::div2>();     // 8 MHz, 32 MHz
    st_host_and_client<170'000'000, SpiClock::div16, SpiClock::div8>();   // 10.6, 21.3
    st_host_and_client<250'000'000, SpiClock::div32, SpiClock::div8>();   // 7.8, 31.3
}

namespace {

/// The partner's host and the ST client: eight frames either way.
template <uint32_t hz>
Answered host_to_st(uint8_t mode, uint8_t bits, uint32_t rate, int32_t off, uint32_t phase, bool pulsed,
                    uint32_t pads) {
    spi_board({.bus_hz = hz, .off_ppm = off, .phase = phase, .pads_ps = pads}, false, true);
    const auto answers = some_frames(8, bits, phase);
    const auto values = some_frames(8, bits, phase + 9u);
    pulled(Net::rdy, false);
    REQUIRE(SH::arm({.format = {.mode = mode, .bits = bits}, .hz = rate, .pulsed = pulsed, .gap = 2,
                     .after = Edge{Net::rdy, true}}, values));
    cycles(10);                                                           // the select high and the clock at rest
    REQUIRE(StClient::init(SimClock<hz>{}, {.mode = st_mode(mode), .bits = st_bits(bits)}));
    StClient::enable(static_cast<uint16_t>(answers[0]), static_cast<uint16_t>(answers[1]));
    size_t next = 2;
    std::vector<uint32_t> heard;
    REQUIRE(L::drive(Net::rdy, true));
    for (uint32_t turns = 0; turns < 20'000u && !SH::done(); ++turns) {
        if (const auto v = StClient::poll()) {
            heard.push_back(*v);
            if (next < answers.size()) {
                StClient::write(static_cast<uint16_t>(answers[next++]));
            }
        }
    }
    REQUIRE(SH::done());
    while (const auto v = StClient::poll()) {
        heard.push_back(*v);
    }
    Answered a;
    a.heard = heard == values;
    for (uint32_t i = 0; i < 8u; ++i) {
        a.answered = a.answered && SH::frame(i) == answers[i];
    }
    (void)StClient::disable();
    clean();
    return a;
}
/// The model's edges stand on the ST core's cycles, so its client is late by
/// up to one of them: 15.6 ns at 64 MHz, 5.9 and 4 at the others. With the
/// partner's three cycles (four with CPHA 1) and the pads' 16 ns at the most
/// that is 51.6, 41.9 and 40 ns (58.3, 48.6 and 46.7) of a period: right at 15
/// MHz (66.7 ns), and with CPHA 0 at 18.75 (53.3) but at 64 MHz, where it is
/// too near. Wrong at the program's fastest: with CPHA 0 26.7 ns, of which it
/// wants 32 at the least; with CPHA 1 40 ns, of which it wants 38.7, and 48.7
/// with a client that is not instant.
template <uint32_t hz>
void host_and_st_client() {
    CAPTURE(hz);
    constexpr bool slow = hz == 64'000'000u;
    uint32_t phase = 0;
    for (const uint32_t pads : pads_times)
    for (const int32_t off : {0, 3'000, -3'000}) {
        CAPTURE(pads);
        CAPTURE(off);
        for (uint8_t mode = 0; mode < 4u; ++mode) {
            CAPTURE(int(mode));
            const bool cpha = mode % 2u != 0u;
            const uint32_t fastest = cpha || slow ? 15'000'000u : 18'750'000u;
            for (uint8_t bits = 4; bits <= 16u; ++bits) {
                CAPTURE(int(bits));
                phase += 41u;
                for (const uint32_t rate : {1'000'000u, bits < 8u ? 9'000'000u : fastest}) {
                    if (rate == 1'000'000u && pads != pads_times[0]) {
                        continue;                                         // as far from a ceiling with one as with another
                    }
                    CAPTURE(rate);
                    const Answered a = host_to_st<hz>(mode, bits, rate, off, phase % 256u, bits % 2u != 0u, pads);
                    CHECK(a.heard);
                    CHECK(a.answered);
                }
            }
            const Answered b = host_to_st<hz>(mode, 16, cpha ? 25'000'000u : 37'500'000u, off, phase % 256u, false,
                                              pads + (cpha ? slow_client_ps : 0u));
            CHECK(b.heard);
            CHECK(!b.answered);
        }
    }
}

} // namespace

TEST_CASE("the partner's host and ST's SPI client: right under the ceiling of the client's answer, wrong past it") {
    host_and_st_client<64'000'000>();
    host_and_st_client<170'000'000>();
    host_and_st_client<250'000'000>();
}

// =============================================================================
// The instruments and ST's general timer
// =============================================================================

namespace {

using Timers = SimTimers<TimerV2Regs>;
using Tim3 = TimerV1<Timers, 3>;
constexpr SimPinSel tim3_1{'C', 6, SimPinFunction::af2};
constexpr SimPinSel tim3_2{'C', 7, SimPinFunction::af2};

/// The partner beside a board whose TIM3 has its channels 1 and 2 on miso and
/// mosi, inputs unless `drives`.
template <uint32_t hz>
void timer_board(int32_t off, uint32_t phase, bool drives = false) {
    power_with({.bus_hz = hz, .off_ppm = off, .phase = phase}, [] { Timers::reset({.access = 1}, {.beat = 2}); });
    auto& m = Timers::template model<3>();
    SimPads::route(tim3_1.name(), 2, m.ch[0]);
    SimPads::route(tim3_2.name(), 2, m.ch[1]);
    SimPads::join(SimPio::pad(pad_of(Net::miso)), tim3_1.name());
    SimPads::join(SimPio::pad(pad_of(Net::mosi)), tim3_2.name());
    Tim3::init();
    if (drives) {
        TimerV1Pad<Timers, tim3_1>::claim();
    } else {
        TimerV1Pad<Timers, tim3_1>::claim_input();
        TimerV1Pad<Timers, tim3_2>::claim_input();
    }
}

template <uint32_t hz>
void wave_into_a_timer() {
    CAPTURE(hz);
    for (const int32_t off : {0, 3'000, -3'000}) {
        CAPTURE(off);
        const double ticks = static_cast<double>(hz) / (Board::sys_hz * (1.0 + off / 1e6));   // of the timer, a cycle of the partner
        for (const auto& [low, high] : {std::pair{300u, 100u}, {37u, 211u}, {5000u, 7u * 40u}}) {
            timer_board<hz>(off, 77);
            REQUIRE(TimPeriodMeter<Tim3>::setup());
            REQUIRE(W::arm({.out = Net::miso, .low = low, .high = high, .pulses = 0}));
            for (uint32_t k = 1; k < 6u; ++k) {
                cycles(low + high);
                if (k > 2u) {                                             // two edges make a period
                    // The reset passes the slave controller and the count reads
                    // up to three clocks short; one more is the wire's place
                    // between two ticks.
                    const double period = TimPeriodMeter<Tim3>::period_ticks() - (low + high) * ticks;
                    const double width = TimPeriodMeter<Tim3>::width_ticks() - high * ticks;
                    CHECK(period >= -4.0);
                    CHECK(period <= 1.0);
                    CHECK(width >= -4.0);
                    CHECK(width <= 1.0);
                }
            }
            clean();
        }
        // Exactly so many: counted by the timer's clock being the wire.
        for (const uint32_t pulses : {1u, 2u, 999u}) {
            timer_board<hz>(off, 201);
            REQUIRE(Tim3::capture_channel(0, {}));
            REQUIRE(TimEventCounter<Tim3>::setup(TimTrigger::ti1));
            pulled(Net::rdy, false);
            REQUIRE(W::arm({.out = Net::miso, .low = 8, .high = 8, .pulses = pulses, .after = Edge{Net::rdy, true}}));
            cycles(50);
            CHECK(Tim3::count() == 0u);
            REQUIRE(L::drive(Net::rdy, true));
            cycles(16 * pulses + 100);
            CHECK(W::done());
            CHECK(Tim3::count() == pulses);
            clean();
        }
        // An encoder's two lines: every step a count, up, down and up again.
        timer_board<hz>(off, 13);
        REQUIRE(TimEncoder<Tim3>::setup());
        Tim3::set_count(1000);
        int32_t expected = 1000;
        uint8_t phase = 0;
        for (const auto& [steps, forward] : {std::pair{1u, true}, {402u, true}, {77u, false}, {1024u, false}, {3u, true}}) {
            if (steps > 700u) {
                Tim3::set_count(3000);
                expected = 3000;
            }
            REQUIRE(Q::arm({.a = Net::miso, .b = Net::mosi, .steps = steps, .forward = forward, .from = phase, .step = 12}));
            run_until((steps + 40u) * 12u, [] { return Q::done(); });
            cycles(20);
            expected += forward ? static_cast<int32_t>(steps) : -static_cast<int32_t>(steps);
            phase = Q::phase();
            CAPTURE(steps);
            CHECK(static_cast<int32_t>(Tim3::count()) == expected);
            CHECK(TimEncoder<Tim3>::reversing() == !forward);
        }
        clean();
        // And the other way: the timer's own PWM under the recorder.
        timer_board<hz>(off, 0, true);
        using Pwm = TimPwm<Tim3, 0, 199>;
        REQUIRE(Pwm::setup());
        Pwm::duty(60);
        cycles(2000);
        std::vector<uint32_t> memory(2000);
        REQUIRE(R::arm({.trigger = Edge{Net::miso, true}}, memory));
        cycles(7000);
        REQUIRE(R::done());
        const Spread period = periods(R::samples(), Net::miso);
        CHECK(period.count >= 10u);
        CHECK(std::abs(static_cast<double>(period.mean_milli()) / 1000.0 - 200.0 / ticks) <= 1.0 / period.count + 0.001);
        CHECK(period.greatest - period.least <= 1u);
        const Spread high = widths(R::samples(), Net::miso, true);
        CHECK(std::abs(high.least - 60.0 / ticks) <= 1.0);
        CHECK(std::abs(high.greatest - 60.0 / ticks) <= 1.0);
        clean();
    }
}

} // namespace

TEST_CASE("the wave and the quadrature counted and measured by an ST timer, and its PWM by the recorder") {
    wave_into_a_timer<64'000'000>();
    wave_into_a_timer<170'000'000>();
    wave_into_a_timer<250'000'000>();
}

// =============================================================================
// The fault between two instances of the board, the recorder reading
// =============================================================================

namespace {

/// What ST's client on SPI2 heard of one request of the host on SPI1, both
/// on the nets, the host's outputs behind the harness's resistors.
struct Loop {
    std::vector<uint32_t> values{};
    std::vector<uint32_t> heard{};
    std::vector<uint32_t> memory{};
    uint32_t cut = 0;                     ///< frames the client's block threw away half done
};
template <uint32_t hz>
Loop st_loop(uint8_t mode, SpiClock clock, const std::optional<FaultSettings>& fault, uint32_t samples, uint32_t pads) {
    spi_board({.bus_hz = hz, .pads_ps = pads}, true, true);
    for (const SimPinSel& p : {spi1_pins.sck, spi1_pins.mosi, spi1_pins.nss}) {
        SimPads::through_resistor(p.name());
    }
    REQUIRE(StHost::init(SimClock<hz>{}));
    (void)st_exchange({0}, mode, 8, clock, SpiEngine::polled);            // the clock's rest is the mode's
    REQUIRE(StClient::init(SimClock<hz>{}, {.mode = st_mode(mode)}));
    StClient::enable(0x11, 0x22);
    const uint32_t cut = SimSpi::model<2>().counts().broken;
    Loop l;
    l.memory.resize(samples / 3u);
    REQUIRE(R::arm({.trigger = Edge{Net::nss, false}}, l.memory));
    if (fault) {
        REQUIRE(F::arm(*fault));
    }
    cycles(20);
    l.values = {0x5A, 0xC3, 0x0F};
    (void)st_exchange(l.values, mode, 8, clock, SpiEngine::dma);
    while (const auto v = StClient::poll()) {
        l.heard.push_back(*v);
    }
    run_until(samples + 100u, [] { return R::done(); });
    l.cut = SimSpi::model<2>().counts().broken - cut;
    CHECK(F::done() == fault.has_value());
    (void)StClient::disable();
    StHost::release();
    clean();
    return l;
}

} // namespace

TEST_CASE("the fault on a loop of two ST SPIs: a select cut, a clock held, a bit turned, and the recorder saw it") {
    constexpr uint32_t hz = 64'000'000;                                   // the clock 1 MHz: 150 cycles of the partner
    for (const uint32_t pads : pads_times) {
    CAPTURE(pads);
    {
        const Loop l = st_loop<hz>(1, SpiClock::div64, {}, 4200, pads);
        CHECK(l.heard == l.values);
        CHECK(l.cut == 0u);
        const Samples s = R::samples();
        CHECK(edges(s, {Net::sck, true}) == 24u);
        CHECK(edges(s, {Net::nss, false}) + edges(s, {Net::nss, true}) == 1u);   // its rise: the fall is before the first sample
        CHECK(periods(s, Net::sck).least >= 149u);
        CHECK(widths(s, Net::sck, true).greatest <= 76u);
    }
    {
        // The select high for a clock and a half from the twelfth clock on, in
        // the middle of the second frame.
        const Loop l = st_loop<hz>(1, SpiClock::div64,
                                   FaultSettings{.watch = {Net::sck, true}, .count = 12, .hold = Net::nss, .level = true, .length = 225},
                                   4200, pads);
        // Of the clocks that follow the thirteenth passes unheard, the next
        // eight are a frame and the last three are cut by the host's own end.
        CHECK(l.cut == 2u);
        REQUIRE(l.heard.size() == 2u);
        CHECK(l.heard[0] == l.values[0]);
        CHECK(l.heard[1] == (((l.values[1] << 8 | l.values[2]) >> 3) & 0xFFu));
        const Samples s = R::samples();
        const auto up = next_edge(s, {Net::nss, true});
        REQUIRE(up);
        const auto down = next_edge(s, {Net::nss, false}, *up);
        REQUIRE(down);
        // The model puts an edge of the partner on the wire at the ST core's
        // next cycle, 2.4 of the partner's, and up to 2.4 later for the pads.
        CHECK(std::abs(static_cast<int>(*down - *up) - 225) <= 3);
        CHECK(edges(s, {Net::sck, true}, 0, *up) == 12u);
        CHECK(delays(s, {Net::sck, true}, {Net::nss, true}).least >= 3u);
        CHECK(delays(s, {Net::sck, true}, {Net::nss, true}).least <= 9u);
    }
    {
        // The clock held high through the ninth and tenth: a bit and more
        // gone, everything after it out of step.
        const Loop l = st_loop<hz>(1, SpiClock::div64,
                                   FaultSettings{.watch = {Net::sck, true}, .count = 9, .hold = Net::sck, .level = true, .length = 300},
                                   4200, pads);
        REQUIRE(!l.heard.empty());
        CHECK(l.heard[0] == l.values[0]);
        CHECK(l.heard.size() == 2u);
        CHECK(l.heard[1] != l.values[1]);
        const Samples s = R::samples();
        CHECK(edges(s, {Net::sck, true}) == 22u);
        CHECK(widths(s, Net::sck, true).greatest >= 303u);
        CHECK(widths(s, Net::sck, true).greatest <= 380u);
    }
    for (const uint32_t bit : {1u, 11u, 16u, 24u}) {
        // One bit of MOSI turned: with CPHA 1 it stands from one rise of the
        // clock to the next, and the block takes it at the fall.
        const std::vector<uint32_t> values{0x5A, 0xC3, 0x0F};
        const uint32_t frame = (bit - 1u) / 8u;
        const uint32_t mask = 0x80u >> ((bit - 1u) % 8u);
        CAPTURE(bit);
        const Loop l = st_loop<hz>(1, SpiClock::div64,
                                   FaultSettings{.watch = {Net::sck, true}, .count = bit, .hold = Net::mosi,
                                                 .level = (values[frame] & mask) == 0u, .length = 140},
                                   4200, pads);
        std::vector<uint32_t> turned = values;
        turned[frame] ^= mask;
        CHECK(l.heard == turned);
        CHECK(l.cut == 0u);
    }
    }
}

TEST_CASE("the fault on a line of two ST USARTs: a glitch too short for a start bit, one long enough, a bit held") {
    static constexpr SimClock<64'000'000> clock{};
    const auto run = [](uint32_t length, bool in_a_frame) {
        UsartBoard st({.bus_hz = 64'000'000}, true);
        SimPads::through_resistor(usart1_pins.tx.name());
        REQUIRE(Usart1::init(clock, 500'000));
        REQUIRE(Usart4::init(clock, 500'000));
        cycles(30 * 300);                                                 // the idle frame an enable sends, and more
        Usart4::clear_errors();
        pulled(Net::rdy, false);
        cycles(1000);
        // A bit is 300 cycles. Idle: struck by an edge of rdy. In a frame: at
        // the fall of its start bit, and 450 later, bit 0 at its middle.
        const Edge from = in_a_frame ? Edge{Net::tx_rx, false} : Edge{Net::rdy, true};
        REQUIRE(F::arm({.watch = from, .wait = in_a_frame ? 340u : 0u, .hold = Net::tx_rx, .level = false, .length = length}));
        cycles(100);
        REQUIRE(L::drive(Net::rdy, true));
        cycles(in_a_frame ? 0 : 5000);
        CHECK(Usart1::write_byte(0x55));
        cycles(8000);
        CHECK(F::done());
        clean();
        return port_read<Usart4>();
    };
    // The start bit is judged by samples 8 to 10 of sixteen: 140 cycles from
    // its edge on, two of three low make one.
    CHECK(run(100, false) == chars({0x55}));
    CHECK(run(200, false) == chars({0xFF, 0x55}));
    CHECK(run(220, true) == chars({0x54}));
    CHECK(Usart4::frame_errors() == 0u);
}

// =============================================================================
// Every role stopped in the middle
// =============================================================================

TEST_CASE("released at any moment, a role lets every net go, gives its room back and starts afresh") {
    const auto four = frames({0x12, 0x34, 0x56, 0x78});
    const std::vector<uint16_t> text{0x12, 0x34, 0x56, 0x78};
    for (uint32_t after = 0; after < 400; after += 13) {
        CAPTURE(after);
        power();
        std::vector<uint32_t> memory(300);
        REQUIRE(R::arm({}, memory));
        REQUIRE(W::arm({.out = Net::rdy, .low = 5, .high = 9, .pulses = 0}));
        REQUIRE(F::arm({.watch = {Net::rdy, true}, .count = 3, .hold = Net::cts_rts, .level = true, .length = 90}));
        REQUIRE(Q::arm({.a = Net::sda, .b = Net::scl, .steps = 100, .step = 9}));
        REQUIRE(UT::arm({.line = Net::tx_rx, .baud = 10'000'000}, text));
        REQUIRE(UR::arm({.line = Net::tx_rx, .baud = 10'000'000}, 4));
        REQUIRE(SC::arm({.mode = 1}, four));
        REQUIRE(SH::arm({.format = {.mode = 1}, .hz = 9'000'000}, four));
        cycles(after);
        release_all();
        CHECK(let_go());
        for (uint8_t i = 0; i < net_count; ++i) {
            CHECK(Nets<Board>::free(static_cast<Net>(i)));
        }
        CHECK(Board::Block<0>::used_slots() == 0u);
        CHECK(Board::Block<1>::used_slots() == 0u);
        CHECK(!R::done());
        CHECK(!F::done());
        CHECK(!W::done());
        CHECK(!Q::done());
        CHECK(!UT::done());
        CHECK(!UR::done());
        CHECK(!SC::done());
        CHECK(!SH::done());
        // The same machines, their FIFOs and shift registers full of the rest.
        pulled(Net::nss, true);
        pulled(Net::tx_rx, true);
        cycles(5);
        REQUIRE(UR::arm({.line = Net::tx_rx, .baud = 10'000'000}, 4));
        cycles(10);
        REQUIRE(UT::arm({.line = Net::tx_rx, .baud = 10'000'000}, text));
        REQUIRE(SC::arm({.mode = 1}, four));
        REQUIRE(SH::arm({.format = {.mode = 1}, .hz = 9'000'000}, four));
        run_until(2000, [] { return SH::done() && UT::done() && UR::done(); });
        CHECK(SC::done());
        for (uint32_t i = 0; i < 4u; ++i) {
            CHECK(SC::frame(i) == four[i]);
            CHECK(SH::frame(i) == four[i]);
            CHECK(UR::frame(i).good());
            CHECK(UR::frame(i).value == text[i]);
        }
        clean();
    }
}

TEST_CASE("the quadrature at slow steps, the machine divided: the steps' mean exact, each within a cycle") {
    for (const uint32_t step : {33u, 150u, 1000u}) {
        power();
        const Trace a(Net::miso);
        REQUIRE(Q::arm({.steps = 65, .step = step}));
        run_until(82 * step, [] { return Q::done(); });
        REQUIRE(a.at.size() == 33u);                                      // every other step moves a line
        CAPTURE(step);
        for (size_t k = 1; k < a.at.size(); ++k) {
            CHECK(std::abs(static_cast<double>(a.at[k] - a.at[0]) - 2.0 * step * k) <= 1.0 + k * 2.0 / 16.0);
        }
        clean();
    }
}

TEST_CASE("armed again after its end, a role is not over before it began") {
    power();
    const auto v = frames({0x35, 0xCA});
    for (uint32_t turn = 0; turn < 3; ++turn) {
        CAPTURE(turn);
        REQUIRE(Q::arm({.a = Net::scl, .b = Net::sda, .steps = 16, .step = 20}));
        REQUIRE(UT::arm({.line = Net::rx_tx, .baud = 5'000'000}, chars({0x35})));
        REQUIRE(SC::arm({}, v));
        REQUIRE(SH::arm({.hz = 5'000'000}, v));
        CHECK(!Q::done());
        CHECK(!UT::done());
        CHECK(!SH::done());
        CHECK(!SC::done());
        cycles(1000);
        CHECK(Q::done());
        CHECK(UT::done());
        CHECK(SH::done());
        CHECK(SC::done());
        CHECK(SH::frame(1) == v[1]);
        CHECK(SC::frame(1) == v[1]);
    }
    clean();
}

TEST_CASE("the edge a divided machine waits for: each level for one of its cycles is enough, less may pass unseen") {
    // Every place of the pulse in the machine's cycle, a cycle of clk_sys
    // apart; how many of them start the role.
    const auto started = [](uint32_t cycle, uint32_t pulse, auto arm, auto began) {
        uint32_t n = 0;
        for (uint32_t part = 0; part < cycle; ++part) {
            power({.bus_hz = 2u * Board::sys_hz});
            board(Net::rdy, true);
            REQUIRE(arm());
            cycles(3u * cycle + part);
            SimBus::advance(part % 2u);
            board(Net::rdy, false);                                       // the other level just as long
            SimBus::advance(2u * pulse);
            board(Net::rdy, true);
            SimBus::advance(2u * pulse);
            board(Net::rdy, false);
            cycles(12u * cycle);
            n += began() ? 1u : 0u;
            clean();
        }
        return n;
    };
    const Edge rise{Net::rdy, true};
    // The three figures of the headers: 47 cycles for a host at 100 kHz, 21 for
    // a transmitter at 115200 baud, 5 for a step of 1 us.
    const auto host = [&] { return SH::arm({.hz = 100'000, .after = rise}, frames({1})); };
    const auto selected = [] { return !wire(Net::nss); };
    CHECK(started(47, 47, host, selected) == 47u);
    CHECK(started(47, 46, host, selected) < 47u);
    const auto uart = [&] { return UT::arm({.line = Net::rx_tx, .baud = 115'200, .after = rise}, chars({0})); };
    const auto low = [] { return !wire(Net::rx_tx); };
    CHECK(started(21, 21, uart, low) == 21u);
    CHECK(started(21, 18, uart, low) < 21u);
    const auto encoder = [&] { return Q::arm({.steps = 1, .step = 150, .after = rise}); };
    const auto stepped = [] { return wire(Net::miso); };
    CHECK(started(5, 5, encoder, stepped) == 5u);
    CHECK(started(5, 3, encoder, stepped) < 5u);
}

TEST_CASE("a refused arm() releases the role: what it was doing is over") {
    power();
    std::array<uint32_t, 100> memory{};
    REQUIRE(R::arm({}, memory));
    REQUIRE(W::arm({.out = Net::sck, .low = 5, .high = 5, .pulses = 0}));
    REQUIRE(F::arm({.watch = {Net::rdy, true}, .hold = Net::nss}));
    cycles(50);
    CHECK(!R::arm({.every = 0}, memory));
    CHECK(!W::arm({.out = Net::sck, .low = 1}));
    CHECK(!F::arm({.count = 0}));
    CHECK(Board::Block<0>::used_slots() == 0u);
    CHECK(R::samples().size() == 0u);
    CHECK(Nets<Board>::free(Net::sck));
    CHECK(Nets<Board>::free(Net::nss));
    CHECK(let_go());
    clean();
}

TEST_CASE("the wires: an output behind a series resistor wins over a pull off the chip, and gives way to a bare output") {
    SimBus::reset();
    SimPads::reset();
    constexpr SimPadName dut{'A', 0};
    constexpr SimPadName tap{'B', 0};
    SimPads::join(dut, tap);
    SimPads::through_resistor(dut);
    SimPads::configure(tap, SimPadMode::input, SimPull::none, false, 0);
    for (const bool level : {false, true}) {
        SimPads::lean(tap, level ? SimPull::down : SimPull::up);
        CHECK(SimPads::level(tap) != level);                              // the pull alone
        SimPads::output_level(dut, level);
        SimPads::configure(dut, SimPadMode::output, SimPull::none, false, 0);
        CHECK(SimPads::level(tap) == level);
        SimPads::drive(tap, !level);
        CHECK(SimPads::level(tap) != level);
        SimPads::drive(tap, level);
        CHECK(SimPads::level(tap) == level);
        SimPads::let_go(tap);
        CHECK(SimPads::level(tap) == level);
        SimPads::configure(dut, SimPadMode::output, SimPull::none, true, 0);   // an open drain never says high
        CHECK(!SimPads::level(tap));
        SimPads::configure(dut, SimPadMode::input, SimPull::none, false, 0);
        CHECK(SimPads::level(tap) != level);
    }
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a block without room refuses a role, and the role keeps no net") {
    power();
    PioProgram<30> filler{};
    filler.code.fill(pio_nop());
    REQUIRE(Board::Block<0>::add(filler));
    CHECK(!W::arm({.out = Net::rdy}));
    CHECK(!F::arm({}));
    CHECK(!Q::arm({}));
    CHECK(let_go());
    for (uint8_t i = 0; i < net_count; ++i) {
        CHECK(Nets<Board>::free(static_cast<Net>(i)));
    }
    clean();
}

TEST_CASE("the quadrature after an edge: the first step 3 to 4 cycles later") {
    for (uint32_t part = 0; part < 16; ++part) {
        power(fine);
        board(Net::rdy, true);
        REQUIRE(Q::arm({.a = Net::sda, .b = Net::scl, .steps = 2, .step = 6, .after = Edge{Net::rdy, false}}));
        cycles(20);
        SimBus::advance(part);
        board(Net::rdy, false);
        const uint64_t edge = SimBus::now();
        const uint64_t first = when(Net::sda, true, 20);
        CHECK(first - edge > 3u * 16u - 1u);
        CHECK(first - edge <= 4u * 16u);
        CHECK(when(Net::scl, true, 20) - first == 6u * 16u);
        clean();
    }
}

// =============================================================================
// The whole chain: a suite's letter, its lines, the engine, the PIO's model,
// ST's model
// =============================================================================

namespace {

using Engine = partner::Partner<Board, SimHouse, 1024>;

/// The board's console with the partner behind it. An answer comes back at the
/// pace of 115200 baud, two milliseconds after its question; a partner that is
/// `silent` never answers, and one that is `shut` is a PC's `@no` in its place.
struct PartnerConsole {
    static inline std::string text{};
    static inline bool silent = false;
    static inline bool shut = false;

    static bool write_byte(uint8_t b) {
        text += static_cast<char>(b);
        if (Answer a{}; !silent && Engine::take(keeper_, b, a, true)) {
            if (shut) {
                a.no("the partner's port does not open");
            }
            back_ = "the board's own echo\r\n" + std::string(a.text()) + "\r\n";
            text += "      " + std::string(a.text()) + "\n";
            taken_ = 0;
            from_ = SimBus::now() + 128'000u;
        }
        return true;
    }
    static bool read_byte(uint8_t& b) {
        if (taken_ == back_.size() || SimBus::now() < from_ + taken_ * 5'555u) {
            return false;
        }
        b = static_cast<uint8_t>(back_[taken_++]);
        return true;
    }
    static void reset() {
        text.clear();
        back_.clear();
        taken_ = 0;
        silent = shut = false;
        keeper_ = {};
    }

private:
    static inline LineKeeper keeper_{};
    static inline std::string back_{};
    static inline size_t taken_ = 0;
    static inline uint64_t from_ = 0;
};

/// A board with two instances of the I2C on the harness's two nets.
template <typename R>
struct HarnessDesk {
    using Chip = SimI2c<R>;
    using Clock = SimClock<Chip::core_hz>;
    static constexpr Clock clock{};
    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr StI2cPins<SimPinSel, SimPinSpeed> host_pins{.scl = {'B', 6, SimPinFunction::af4},
                                                                 .sda = {'B', 7, SimPinFunction::af4}};
    static constexpr StI2cPins<SimPinSel, SimPinSpeed> client_pins{.scl = {'B', 10, SimPinFunction::af4},
                                                                   .sda = {'B', 12, SimPinFunction::af4}};
    static constexpr StI2cSetup<Chip> setup{.kernel = SimI2cClock::core, .internal_pull_up = true};
    static constexpr StI2cSpeed fastest = StI2cSpeed::fast_plus_1m;
    using HostTx = SimNoEngine;
    using HostRx = SimNoEngine;

    static inline uint32_t slept = 0;
    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()) + slept; }
    static void idle() {
        Engine::poll();
        SimBus::advance(16);
        slept += PartnerConsole::silent ? 64'000u : 0u;               // a second in which nothing happens is not simulated
    }
    using Console = PartnerConsole;
    static inline SimBench bench{};
};

/// The suite's letter `key` on that board, the partner beside it.
template <typename R>
SimScore letter_with_partner(char key, uint32_t phase, uint32_t rise_ns, bool silent, bool shut = false) {
    using Desk = HarnessDesk<R>;
    using Suite = I2cV2Suite<Desk>;
    using Chip = typename Desk::Chip;
    power_with({.bus_hz = Chip::core_hz, .off_ppm = phase % 2u == 0u ? 3'000 : -3'000, .phase = phase,
                .pads_ps = pads_times[phase % 3u]},
               [&] {
                   Chip::reset({.access = 4, .latency = 6}, {.beat = 2});
                   SimPads::join({'B', 6}, {'B', 10});
                   SimPads::join({'B', 7}, {'B', 12});
                   SimPads::join({'B', 6}, SimPio::pad(pad_of(Net::scl)));
                   SimPads::join({'B', 7}, SimPio::pad(pad_of(Net::sda)));
                   SimPads::slow({'B', 6}, rise_ns * 64u / 1'000u);
                   SimPads::slow({'B', 7}, rise_ns * 64u / 1'000u);
                   SimBus::handler(I2cV2<Chip, 1>::event_irq, &Suite::host_isr);
                   SimBus::handler(I2cV2<Chip, 2>::event_irq, &Suite::client_isr);
                   if (!I2cV2<Chip, 1>::one_line) {
                       SimBus::handler(I2cV2<Chip, 1>::error_irq, &Suite::host_error_isr);
                       SimBus::handler(I2cV2<Chip, 2>::error_irq, &Suite::client_error_isr);
                   }
               });
    SimHouse::reset();
    Engine::begin();
    PartnerConsole::reset();
    PartnerConsole::silent = silent;
    PartnerConsole::shut = shut;
    if (Desk::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        if (l.key == key) {
            const SimScore s = Desk::bench.run(l);
            INFO(PartnerConsole::text);
            CHECK(s.fail == (shut ? 1u : 0u));
            CHECK_FALSE(Engine::armed());
            clean();
            return s;
        }
    }
    FAIL("no such letter");
    return {};
}

} // namespace

TEST_CASE("a suite's letter with the partner at the other end, from its lines to the wires and back") {
    uint32_t phase = 0;
    for (const uint32_t rise_ns : {0u, 300u, 1'000u}) {
        for (uint32_t k = 0; k < 3u; ++k) {
            phase += 43u;
            CAPTURE(rise_ns);
            CAPTURE(phase);
            CHECK(letter_with_partner<I2cV2Regs>('s', phase, rise_ns, false).pass == 7u);
            CHECK(letter_with_partner<I2cV3Regs>('s', phase, rise_ns, false).pass == 7u);
        }
    }
}

TEST_CASE("the same letter where nobody answers: skipped after a second, nothing on the wires") {
    const SimScore s = letter_with_partner<I2cV2Regs>('s', 0, 0, true);
    CHECK(s.skipped == 1u);
    CHECK(s.pass == 0u);
    CHECK(PartnerConsole::text == "\r\n@ping\r\n");
    CHECK(SimPads::falls({'B', 6}) == 0u);
}

TEST_CASE("the same letter where the partner should be and is not: failed, and the answer on the console") {
    const SimScore s = letter_with_partner<I2cV2Regs>('s', 0, 0, false, true);
    CHECK(s.skipped == 0u);
    CHECK(s.pass == 0u);
    CHECK(s.fail == 1u);
    CHECK(PartnerConsole::text.ends_with("\n    @no the partner's port does not open\r\n"));
    CHECK(SimPads::falls({'B', 6}) == 0u);
}
