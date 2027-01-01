// The suite that checks a board's wires (test/st/harness_suite.hpp), on the
// model of ST's GPIO (brio/host/sim_gpio_v2.hpp) and a table of wires that has
// what the boards' tables have: nets of two pads and of more, a net the board
// has no use for, two that are one wire, a resistor of the board's, a wire of
// its own that stands and two that are put in for one suite.
//
// First with every jumper in place, on cores of four speeds, each letter
// twice. Then what the suite is for: a jumper missing, two wires shorted, a
// pad somebody holds, a pull-up missing - each must fail, name the pads of the
// board, and drive no pad into another output on the way (the model lists such
// a fight as a breach, SimBus::breaches()).

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <string>
#include <vector>

#include "host/sim_gpio_v2.hpp"
#include "../st/harness_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

struct SimNets {
    static constexpr const char* board = "the PC's board";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        net_of(Net::sck, {'B', 3}, {'B', 13}),
        net_of(Net::miso, {'B', 4}, {'B', 14}, {'C', 8}),
        net_of(Net::mosi, {'B', 5}, {'B', 15}),
        net_of(Net::nss, {'A', 15}, {'B', 12}),
        pulled_by_board(BoardPull::down, net_of(Net::rdy, {'A', 8}, {'C', 0})),
        net_of(Net::scl, {'B', 6}, {'B', 10}),
        joined_to(Net::nss, net_of(Net::sda, {'B', 7}, {'B', 12})),
        net_of(Net::tx_rx, {'A', 2}, {'C', 7}, {'A', 7}, {'A', 1}),
        net_of(Net::rx_tx, {'A', 3}),
        no_net(Net::cts_rts, "PA0 is the key"),
    }};
    static constexpr std::array<HarnessWire, 3> own{{
        {.name = "wave", .suite = "the timers", .pads = {{{'A', 6}, {'C', 10}}}, .standing = true},
        {.name = "alert", .suite = "the I2C", .pads = {{{'B', 5}, {'C', 1}}}},
        {.name = "bus", .suite = "the CAN", .pads = {{{'C', 2}, {'C', 3}, {'C', 4}, {'H', 0}}}},
    }};
    static constexpr std::array<HarnessBare, 5> bare{{
        {{'B', 0}, "the SPI's D/C line"},
        {{'B', 8}, "the CAN's receive pad"},
        {{'A', 4}, "the DAC's first output"},    // as the STM32H562's table has them
        {{'A', 5}, "the DAC's second output"},
        {{'A', 10}, "a pad with an LED", true},
    }};
    static constexpr std::array<HarnessFixed, 2> fixed{{{{'A', 0}, "the key"}, {{'A', 9}, "the console"}}};
};
/// The same board with pull-ups of its own on its I2C, and on one net more.
struct PulledNets : SimNets {
    static constexpr std::array<HarnessNet, partner::net_count> nets = [] {
        auto n = SimNets::nets;
        n[partner::number(Net::scl)].board = BoardPull::up;
        n[partner::number(Net::sda)].board = BoardPull::up;
        n[partner::number(Net::mosi)].board = BoardPull::up;
        return n;
    }();
};
/// And one with no I2C, and nothing put in for one suite.
struct PlainNets {
    static constexpr const char* board = "a board with one wire";
    static constexpr std::array<HarnessNet, partner::net_count> nets{{
        net_of(Net::sck, {'B', 3}, {'B', 13}), no_net(Net::miso, "none"), no_net(Net::mosi, "none"),
        no_net(Net::nss, "none"), no_net(Net::rdy, "none"), no_net(Net::scl, "none"), no_net(Net::sda, "none"),
        no_net(Net::tx_rx, "none"), no_net(Net::rx_tx, "none"), no_net(Net::cts_rts, "none")}};
    static constexpr std::array<HarnessWire, 0> own{};
    static constexpr std::array<HarnessBare, 0> bare{};
    static constexpr std::array<HarnessFixed, 0> fixed{};
};

/// And one with a resistor on the first of two nets that are one wire.
struct JoinedNets : PlainNets {
    static constexpr std::array<HarnessNet, partner::net_count> nets = [] {
        auto n = PlainNets::nets;
        n[partner::number(Net::sck)].board = BoardPull::down;
        n[partner::number(Net::cts_rts)] = joined_to(Net::sck, net_of(Net::cts_rts, {'B', 13}, {'A', 1}));
        return n;
    }();
};

template <typename Table, SimGpioKind kind>
struct SimDesk {
    using Chip = SimGpio<kind>;
    using Nets = Harness<Table, Chip>;
    using Clock = SimClock<64'000'000>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    using Console = SimConsole;
    static inline SimBench bench{};

    /// The machine at time zero, the jumpers of the table on it, with the wire
    /// of each pad slow under a pull.
    static void power(const SimPace& pace, HarnessPad without = {}) {
        Chip::reset(pace);
        const auto put_in = [without](const HarnessPads& pads) {
            HarnessPad first{};
            for (const HarnessPad& p : pads) {
                if (!p.valid() || p == without) continue;
                if (first.valid()) SimPads::join(name(first), name(p));
                first = first.valid() ? first : p;
            }
        };
        for (const HarnessNet& r : Table::nets) {
            put_in(r.pads);
            if (r.present() && r.board == BoardPull::down) SimPads::lean(name(r.pads[0]), SimPull::down);
            if (r.present() && r.board == BoardPull::up) SimPads::lean(name(r.pads[0]), SimPull::up);
        }
        for (const HarnessWire& w : Table::own) {
            if (w.standing) put_in(w.pads);
        }
    }
    static constexpr SimPadName name(HarnessPad p) { return {p.port, p.pin}; }
};
using Analog = SimDesk<SimNets, sim_gpio_analog>;
using Input = SimDesk<SimNets, sim_gpio_input>;
using Pulled = SimDesk<PulledNets, sim_gpio_analog>;
using Plain = SimDesk<PlainNets, sim_gpio_analog>;
using Joined = SimDesk<JoinedNets, sim_gpio_analog>;

struct Core {
    const char* name;
    SimPace pace;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}},
    {"very slow", {.access = 200, .jitter = 50, .seed = 3}},
};

template <typename Desk>
SimScore run(char key) {
    if (Desk::bench.letters().empty()) HarnessSuite<Desk>::letters();
    for (const SimLetter& l : Desk::bench.letters()) {
        if (l.key == key) return Desk::bench.run(l);
    }
    return {};
}

/// No two outputs against each other, and no rule of the block broken.
void clean() {
    std::string all;
    for (const std::string& b : SimBus::take_breaches()) all += "  " + b + "\n";
    INFO("breaches:\n" << all);
    CHECK(all.empty());
}

/// Every pad as a letter leaves it: analog, no pull.
template <typename Table>
void released() {
    for (const HarnessNet& r : Table::nets) {
        for (const HarnessPad& p : r.pads) {
            if (p.valid()) CHECK(SimPads::mode({p.port, p.pin}) == SimPadMode::analog);
        }
    }
    for (const HarnessBare& b : Table::bare) CHECK(SimPads::mode({b.pad.port, b.pad.pin}) == SimPadMode::analog);
    for (const HarnessWire& w : Table::own) {
        for (const HarnessPad& p : w.pads) {
            if (p.valid()) CHECK(SimPads::mode({p.port, p.pin}) == SimPadMode::analog);
        }
    }
}

bool says(const SimScore& s, const char* what) { return s.text.find(what) != std::string::npos; }

} // namespace

TEST_CASE_TEMPLATE("every jumper in place: every letter passes, twice, on every core", Desk, Analog, Input) {
    struct Row {
        char key;
        unsigned pass, skipped;
    };
    // Nine wires (nss and sda are one), and the bare pads in a and in c, and a
    // last verdict in c; the net of one pad has no jumper to walk.
    constexpr Row rows[] = {{'a', 10, 0}, {'b', 8, 0}, {'c', 11, 0}, {'d', 0, 1}, {'e', 2, 0}};
    for (const Core& core : cores) {
        SUBCASE(core.name) {
            Desk::power(core.pace);
            Desk::Nets::rest();
            for (const Row* r = std::end(rows); r-- != std::begin(rows);) {   // from the last, none needs another
                for (int turn = 0; turn < 2; ++turn) {
                    const SimScore s = run<Desk>(r->key);
                    INFO(r->key << "\n" << s.text);
                    CHECK(s.fail == 0u);
                    CHECK(s.pass == r->pass);
                    CHECK(s.skipped == r->skipped);
                    released<SimNets>();
                    clean();
                }
            }
        }
    }
}

TEST_CASE("the wires are slow under a pull, as on a board") {
    Analog::power({.access = 8});
    for (const HarnessNet& r : SimNets::nets) {
        if (r.present()) SimPads::slow({r.pads[0].port, r.pads[0].pin}, 64u * 17u * 2u);   // twice 17 us
    }
    for (const char key : {'a', 'b', 'c'}) {
        const SimScore s = run<Analog>(key);
        INFO(s.text);
        CHECK(s.fail == 0u);
        clean();
    }
}

TEST_CASE("both levels are walked, and on the I2C the low alone") {
    Analog::power({});
    const uint32_t plain = SimPads::rises({'B', 3}), bus = SimPads::rises({'B', 6});
    CHECK(run<Analog>('b').fail == 0u);
    // Each of a wire's two pads raises it once more at least, where it drives it high.
    CHECK(SimPads::rises({'B', 3}) - plain >= SimPads::rises({'B', 6}) - bus + 2u);
}

TEST_CASE("the table is told: what the board has not got, and why") {
    Analog::power({});
    CHECK(says(run<Analog>('a'), "no cts_rts here: PA0 is the key"));
}

TEST_CASE("a jumper missing: its wire fails in b alone, and the pads are named") {
    SUBCASE("of two pads") {
        Analog::power({}, {'B', 13});
        const SimScore s = run<Analog>('b');
        INFO(s.text);
        CHECK(s.fail == 1u);
        CHECK(says(s, "FAIL  sck: PB3 PB13"));
        CHECK(says(s, "one end: PB3\r\n"));
        CHECK(says(s, "apart from it: PB13\r\n"));
    }
    SUBCASE("the third pad of three") {
        Analog::power({}, {'C', 8});
        const SimScore s = run<Analog>('b');
        INFO(s.text);
        CHECK(s.fail == 1u);
        CHECK(says(s, "FAIL  miso: PB4 PB14 PC8"));
        CHECK(says(s, "one end: PB4 PB14\r\n"));
        CHECK(!says(s, "apart from it: PB4"));   // a part is named once, whichever of its pads was walked
        CHECK(says(s, "apart from it: PC8\r\n"));
    }
    SUBCASE("the third pad of four") {
        Analog::power({}, {'A', 7});
        const SimScore s = run<Analog>('b');
        INFO(s.text);
        CHECK(s.fail == 1u);
        CHECK(says(s, "one end: PA2 PC7 PA1\r\n"));
        CHECK(says(s, "apart from it: PA7\r\n"));
    }
    SUBCASE("on the wire of two nets") {
        Analog::power({}, {'B', 7});
        const SimScore s = run<Analog>('b');
        INFO(s.text);
        CHECK(s.fail == 1u);
        CHECK(says(s, "FAIL  nss and sda: PA15 PB12 PB7"));
        CHECK(says(s, "apart from it: PB7\r\n"));
    }
    SUBCASE("on the wire the board holds low") {
        Analog::power({}, {'C', 0});
        const SimScore s = run<Analog>('b');
        INFO(s.text);
        CHECK(s.fail == 1u);
        CHECK(says(s, "FAIL  rdy: PA8 PC0"));
        CHECK(says(s, "not on the wire the board holds low: PC0\r\n"));
    }
    SUBCASE("of the board's own") {
        Analog::power({}, {'C', 10});
        const SimScore s = run<Analog>('b');
        INFO(s.text);
        CHECK(s.fail == 1u);
        CHECK(says(s, "FAIL  wave: PA6 PC10"));
    }
    // Nobody holds a pad, and no wire reaches another.
    CHECK(run<Analog>('a').fail == 0u);
    CHECK(run<Analog>('c').fail == 0u);
    clean();
}

TEST_CASE("the wire the board holds low: what letter b cannot tell, it says") {
    Analog::power({});
    SimPads::drive({'C', 0}, false);   // a short to ground
    const SimScore s = run<Analog>('b');
    INFO(s.text);
    CHECK(s.fail == 0u);
    CHECK(says(s, "a short to ground reads the same"));
    clean();
}

TEST_CASE("the board's resistor not there: its wire is walked as any other") {
    Analog::power({});
    SimPads::lean({'A', 8}, SimPull::none);
    CHECK(run<Analog>('a').fail == 0u);
    CHECK(run<Analog>('b').fail == 0u);
    CHECK(run<Analog>('c').fail == 0u);
    clean();
}

TEST_CASE("two wires shorted: c says which pads, from either side") {
    SUBCASE("two nets") {
        Analog::power({});
        SimPads::join({'B', 14}, {'B', 15});
        const SimScore s = run<Analog>('c');
        INFO(s.text);
        CHECK(s.fail == 2u);
        CHECK(says(s, "PB4 reaches PB5, on mosi"));
        CHECK(says(s, "PB15 reaches PC8, on miso"));
        CHECK(says(s, "FAIL  miso"));
        CHECK(says(s, "FAIL  mosi"));
        CHECK(run<Analog>('b').fail == 0u);
    }
    SUBCASE("the clock and the data of the I2C, both pulled up") {
        Analog::power({});
        SimPads::join({'B', 6}, {'B', 7});
        SimPads::lean({'B', 6}, SimPull::up);
        const SimScore s = run<Analog>('c');
        INFO(s.text);
        CHECK(s.fail == 2u);
        CHECK(says(s, "PB6 reaches PB7, on nss and sda"));
    }
    SUBCASE("at one pad of a wire whose jumper is out too") {
        Analog::power({}, {'B', 4});
        SimPads::join({'B', 4}, {'B', 5});
        const SimScore s = run<Analog>('c');
        INFO(s.text);
        CHECK(s.fail == 2u);
        CHECK(says(s, "FAIL  miso"));
        CHECK(says(s, "FAIL  mosi"));
    }
    SUBCASE("a wire on a pad that is to be bare") {
        Analog::power({});
        SimPads::join({'A', 3}, {'B', 8});
        const SimScore s = run<Analog>('c');
        INFO(s.text);
        CHECK(s.fail == 1u);
        CHECK(says(s, "PA3 reaches PB8, which is to be bare"));
    }
    SUBCASE("two pads that are to be bare") {
        Analog::power({});
        SimPads::join({'A', 4}, {'A', 5});
        const SimScore s = run<Analog>('c');
        INFO(s.text);
        CHECK(s.fail == 1u);
        CHECK(says(s, "to be bare, and it touches: PA4 PA5"));
        CHECK(says(s, "FAIL  the pads that are to be bare"));
        Analog::power({});
        SimPads::join({'B', 0}, {'B', 8});   // and where the pads after them are well
        CHECK(run<Analog>('c').fail == 1u);
    }
    SUBCASE("the board's own wire") {
        Analog::power({});
        SimPads::join({'A', 6}, {'B', 3});
        const SimScore s = run<Analog>('c');
        INFO(s.text);
        CHECK(s.fail == 2u);
        CHECK(says(s, "PB3 reaches PA6, on wave"));
    }
    SUBCASE("a net that is pulled up with one that is not") {
        Analog::power({});
        SimPads::lean({'B', 6}, SimPull::up);
        SimPads::join({'B', 6}, {'B', 3});
        const SimScore s = run<Analog>('c');
        INFO(s.text);
        CHECK(s.fail == 2u);
        CHECK(says(s, "PB6 reaches PB3, on sck"));
        CHECK(says(s, "held high, so not walked: PB3"));
        CHECK(says(run<Analog>('a'), "held high: PB3 PB13"));
    }
    clean();
}

TEST_CASE("a pad held by the board: named, and never driven against") {
    SUBCASE("high") {
        Analog::power({});
        Analog::Nets::rest();   // the model's Type-C pull-down is off PB13 first
        SimPads::drive({'B', 3}, true);
        const SimScore a = run<Analog>('a');
        INFO(a.text);
        CHECK(a.fail == 1u);
        CHECK(says(a, "held high: PB3 PB13"));
        const SimScore b = run<Analog>('b');
        INFO(b.text);
        CHECK(b.fail == 1u);
        CHECK(says(b, "held, so not walked: PB3 PB13"));
        CHECK(run<Analog>('c').fail == 1u);
    }
    SUBCASE("low") {
        Analog::power({});
        SimPads::drive({'B', 15}, false);
        const SimScore a = run<Analog>('a');
        INFO(a.text);
        CHECK(a.fail == 1u);
        CHECK(says(a, "held low: PB5 PB15"));
        CHECK(run<Analog>('b').fail == 1u);
        const SimScore c = run<Analog>('c');
        INFO(c.text);
        CHECK(c.fail == 1u);
        CHECK(says(c, "goes unseen: PB5 PB15"));
    }
    SUBCASE("low, the clock of the I2C") {
        Analog::power({});
        SimPads::drive({'B', 10}, false);
        const SimScore a = run<Analog>('a');
        INFO(a.text);
        CHECK(a.fail == 1u);
        CHECK(says(a, "held low: PB6 PB10"));
        CHECK(run<Analog>('b').fail == 1u);
    }
    SUBCASE("one end alone, its jumper missing") {
        Analog::power({}, {'B', 15});
        SimPads::drive({'B', 15}, false);
        const SimScore a = run<Analog>('a');
        INFO(a.text);
        CHECK(a.fail == 1u);
        CHECK(says(a, "held low: PB15\r\n"));
        CHECK(run<Analog>('b').fail == 1u);
    }
    SUBCASE("a pad that is to be bare, either way") {
        for (const bool high : {true, false}) {
            Analog::power({});
            SimPads::drive({'B', 0}, high);
            CHECK(run<Analog>('a').fail == 1u);
        }
    }
    SUBCASE("two pads that are to be bare") {
        Analog::power({});
        SimPads::drive({'B', 0}, true);
        SimPads::drive({'B', 8}, false);
        const SimScore a = run<Analog>('a');
        INFO(a.text);
        CHECK(a.fail == 1u);
        CHECK(says(a, "held high, and to be bare: PB0\r\n"));
        CHECK(says(a, "held low, and to be bare: PB8\r\n"));
        const SimScore c = run<Analog>('c');
        INFO(c.text);
        CHECK(c.fail == 1u);
        CHECK(says(c, "goes unseen: PB8\r\n"));
    }
    SUBCASE("a pad a part of the board hangs on: nobody's fault") {
        Analog::power({});
        SimPads::drive({'A', 10}, false);
        CHECK(run<Analog>('a').fail == 0u);
        CHECK(run<Analog>('c').fail == 0u);
    }
    clean();
}

TEST_CASE("the I2C's clock on the supply, and not through a pull-up: a pad that cannot bring it down says so") {
    Analog::power({});
    Analog::Nets::rest();
    // What the pads drive is the weaker of the two: it is how the model says
    // that a low does not win, and no fight.
    SimPads::through_resistor({'B', 6});
    SimPads::through_resistor({'B', 10});
    SimPads::join({'B', 6}, {'H', 1});
    SimPads::drive({'H', 1}, true);
    SimScore s = run<Analog>('b');
    INFO(s.text);
    CHECK(s.fail == 1u);
    CHECK(says(s, "held high, more than a pull-up holds: PB6\r\n"));
    CHECK(says(s, "held high, more than a pull-up holds: PB10\r\n"));
    s = run<Analog>('c');
    CHECK(s.fail == 1u);
    CHECK(says(s, "FAIL  scl"));
    clean();
}

TEST_CASE("the pull-ups of the I2C: both, none, one") {
    SUBCASE("both") {
        Analog::power({});
        SimPads::lean({'B', 6}, SimPull::up);
        SimPads::lean({'B', 7}, SimPull::up);
        for (const char key : {'a', 'b', 'c', 'd'}) {
            const SimScore s = run<Analog>(key);
            INFO(s.text);
            CHECK(s.fail == 0u);
            CHECK(s.pass != 0u);
        }
        const SimScore s = run<Analog>('d');
        CHECK(s.pass == 2u);
        CHECK(says(s, "scl: a pull-up holds it"));
        CHECK(says(s, "sda: a pull-up holds it"));
    }
    SUBCASE("none: said, and no fault") {
        Analog::power({});
        const SimScore s = run<Analog>('d');
        CHECK(s.skipped == 1u);
        CHECK(s.pass + s.fail == 0u);
        CHECK(says(s, "scl: no pull-up but the pads' own"));
    }
    SUBCASE("the data's missing") {
        Analog::power({});
        SimPads::lean({'B', 6}, SimPull::up);
        const SimScore s = run<Analog>('d');
        INFO(s.text);
        CHECK(s.fail == 1u);
        CHECK(says(s, "sda: no pull-up but the pads' own"));
        CHECK(says(s, "FAIL    and on sda"));
    }
    SUBCASE("the clock's missing") {
        Analog::power({});
        SimPads::lean({'B', 7}, SimPull::up);
        const SimScore s = run<Analog>('d');
        INFO(s.text);
        CHECK(s.fail == 1u);
        CHECK(says(s, "FAIL  a pull-up on scl"));
    }
    SUBCASE("those of the board's table not there") {
        Pulled::power({});
        CHECK(run<Pulled>('d').pass == 2u);
        SimPads::lean({'B', 6}, SimPull::none);
        SimPads::lean({'B', 7}, SimPull::none);
        CHECK(run<Pulled>('d').fail == 2u);
    }
    clean();
}

TEST_CASE("a resistor of the board's: up on a net that is no I2C, down on two nets that are one wire") {
    Pulled::power({});
    for (const char key : {'a', 'b', 'c'}) {
        const SimScore s = run<Pulled>(key);
        INFO(s.text);
        CHECK(s.fail == 0u);
    }
    Joined::power({});
    for (const char key : {'a', 'b', 'c'}) {
        const SimScore s = run<Joined>(key);
        INFO(s.text);
        CHECK(s.fail == 0u);
        CHECK(s.pass != 0u);
    }
    clean();
}

TEST_CASE("the wire the board holds low, held high") {
    Analog::power({});
    SimPads::drive({'C', 0}, true);
    const SimScore s = run<Analog>('a');
    INFO(s.text);
    CHECK(s.fail == 1u);
    CHECK(says(s, "held high: PA8 PC0"));
    CHECK(run<Analog>('b').fail == 1u);
    CHECK(run<Analog>('c').fail == 1u);
    clean();
}

TEST_CASE("the jumpers of one suite: in, out, in part") {
    Analog::power({});
    SimScore s = run<Analog>('e');
    INFO(s.text);
    CHECK(s.pass == 2u);
    CHECK(says(s, "for the I2C, alert: PB5 PC1, out"));
    CHECK(says(s, "for the CAN, bus: PC2 PC3 PC4 PH0, out"));
    SimPads::join({'B', 5}, {'C', 1});
    SimPads::join({'C', 2}, {'C', 3});
    SimPads::join({'C', 2}, {'C', 4});
    s = run<Analog>('e');
    CHECK(s.pass == 1u);
    CHECK(s.fail == 1u);
    CHECK(says(s, "for the I2C, alert: PB5 PC1, in\r\n"));
    CHECK(says(s, "PH0, in part"));
    SimPads::join({'C', 2}, {'H', 0});
    s = run<Analog>('e');
    CHECK(s.pass == 2u);
    CHECK(says(s, "PH0, in\r\n"));
    // Held high by something else, a pad is named and not pulled against it, the
    // jumper in or out. The model lists a fight as a breach.
    for (const bool in : {false, true}) {
        for (const HarnessPad held : {HarnessPad{'C', 1}, HarnessPad{'B', 5}}) {
            CAPTURE(in);
            Analog::power({});
            if (in) SimPads::join({'B', 5}, {'C', 1});
            SimPads::drive({held.port, held.pin}, true);
            s = run<Analog>('e');
            INFO(s.text);
            const bool reached = in || held.port == 'C';   // the near end is only listened to
            CHECK(s.fail == (reached ? 1u : 0u));
            CHECK(says(s, "held high, so not pulled low: PC1") == reached);
            clean();
        }
    }
    // Held low, the far end proves nothing.
    Analog::power({});
    SimPads::drive({'B', 5}, false);
    CHECK(says(run<Analog>('e'), "PB5 PC1, out"));
    clean();
    released<SimNets>();
}

TEST_CASE("a board with one wire, no I2C and nothing of its own") {
    Plain::power({});
    CHECK(run<Plain>('a').fail == 0u);
    CHECK(run<Plain>('b').pass == 1u);
    CHECK(run<Plain>('c').fail == 0u);
    CHECK(run<Plain>('d').skipped == 1u);
    CHECK(run<Plain>('e').skipped == 1u);
    clean();
}

TEST_CASE("rest(): every pad of every standing wire released, and no other touched") {
    Input::power({});
    using Gpio = Input::Chip;
    for (const HarnessPads* w : {&SimNets::nets[0].pads, &SimNets::nets[7].pads, &SimNets::own[0].pads}) {
        for (const HarnessPad& p : *w) {
            if (p.valid()) SimPads::configure({p.port, p.pin}, SimPadMode::output, SimPull::up, false, 0);
        }
    }
    GpioV2Pin<Gpio, 'B', 0>::input(PinPull::up);
    GpioV2Pin<Gpio, 'B', 5>::output(true);
    GpioV2Pin<Gpio, 'A', 1>::input(PinPull::up);
    GpioV2Pin<Gpio, 'C', 1>::input(PinPull::up);   // of a wire put in for one suite
    Input::Nets::rest();
    for (const HarnessNet& r : SimNets::nets) {
        for (const HarnessPad& p : r.pads) {
            if (p.valid()) CHECK(SimPads::mode({p.port, p.pin}) == SimPadMode::analog);
        }
    }
    CHECK(SimPads::mode({'A', 6}) == SimPadMode::analog);
    CHECK(SimPads::mode({'C', 10}) == SimPadMode::analog);
    CHECK(SimPads::mode({'B', 0}) == SimPadMode::input);
    CHECK(SimPads::mode({'C', 1}) == SimPadMode::input);
    clean();
}

// =============================================================================
// The table's rules, each broken once
// =============================================================================

namespace {

template <typename Change>
struct Broken {
    static constexpr const char* board = "broken";
    static constexpr std::array<HarnessNet, partner::net_count> nets = [] {
        auto n = SimNets::nets;
        if constexpr (requires { Change::nets(n); }) Change::nets(n);
        return n;
    }();
    static constexpr std::array<HarnessWire, 3> own = [] {
        auto w = SimNets::own;
        if constexpr (requires { Change::own(w); }) Change::own(w);
        return w;
    }();
    static constexpr std::array<HarnessBare, 5> bare = [] {
        auto b = SimNets::bare;
        if constexpr (requires { Change::bare(b); }) Change::bare(b);
        return b;
    }();
    static constexpr auto fixed = SimNets::fixed;
};
template <typename Change>
using RulesOf = HarnessRules<Broken<Change>>;
constexpr auto& at(auto& nets, Net n) { return nets[partner::number(n)]; }
using Chip = SimGpio<sim_gpio_analog>;

struct Nothing {};
struct Silent { static constexpr void nets(auto& n) { at(n, Net::cts_rts).absent = nullptr; } };
struct Both { static constexpr void nets(auto& n) { at(n, Net::sck).absent = "why"; } };
struct Swapped { static constexpr void nets(auto& n) { std::swap(n[0], n[2]); } };
struct Hole { static constexpr void nets(auto& n) { at(n, Net::tx_rx).pads[2] = {}; } };
struct Twice { static constexpr void nets(auto& n) { at(n, Net::tx_rx).pads[3] = {'A', 2}; } };
struct NoPort { static constexpr void nets(auto& n) { at(n, Net::sck).pads[1] = {'G', 2}; } };
struct NoPad { static constexpr void bare(auto& b) { b[0].pad = {'H', 7}; } };
struct Unsaid { static constexpr void nets(auto& n) { at(n, Net::sda).joined = Net::sda; } };
struct SaidInVain { static constexpr void nets(auto& n) { at(n, Net::scl).joined = Net::sck; } };
struct OnANet { static constexpr void own(auto& w) { w[0].pads[1] = {'B', 3}; } };
struct ClockIsData {
    static constexpr void nets(auto& n) { at(n, Net::mosi).pads[1] = {'B', 14}; at(n, Net::mosi).joined = Net::miso; }
};
struct Loopback {
    static constexpr void nets(auto& n) { at(n, Net::rx_tx).pads[1] = {'A', 2}; at(n, Net::rx_tx).joined = Net::tx_rx; }
};
struct Bus {
    static constexpr void nets(auto& n) { at(n, Net::sda) = joined_to(Net::scl, net_of(Net::sda, {'B', 7}, {'B', 10})); }
};
struct OnTheKey { static constexpr void nets(auto& n) { at(n, Net::rx_tx).pads[1] = {'A', 0}; } };
struct NotBare { static constexpr void bare(auto& b) { b[1].pad = {'C', 10}; } };
struct BareTwice { static constexpr void bare(auto& b) { b[1].pad = b[0].pad; } };
struct BareKey { static constexpr void bare(auto& b) { b[1].pad = {'A', 9}; } };
struct ApartOnTheKey { static constexpr void own(auto& w) { w[1].pads[1] = {'A', 0}; } };

template <typename C>
constexpr bool sound = RulesOf<C>::every_net_is_said() && RulesOf<C>::wires_are_whole() &&
                       RulesOf<C>::template pads_are_bonded<Chip>() && RulesOf<C>::joins_are_said() &&
                       RulesOf<C>::lines_are_apart() && RulesOf<C>::fixed_pads_are_left_alone() &&
                       RulesOf<C>::bare_pads_are_bare();

static_assert(sound<Nothing>);
static_assert(!RulesOf<Silent>::every_net_is_said());
static_assert(!RulesOf<Both>::every_net_is_said());
static_assert(!RulesOf<Swapped>::every_net_is_said());
static_assert(!RulesOf<Hole>::wires_are_whole());
static_assert(!RulesOf<Twice>::wires_are_whole());
static_assert(!RulesOf<NoPort>::pads_are_bonded<Chip>());
static_assert(!RulesOf<NoPad>::pads_are_bonded<Chip>());
static_assert(!RulesOf<Unsaid>::joins_are_said());
static_assert(!RulesOf<SaidInVain>::joins_are_said());
static_assert(!RulesOf<OnANet>::joins_are_said());
static_assert(RulesOf<ClockIsData>::joins_are_said() && !RulesOf<ClockIsData>::lines_are_apart());
static_assert(RulesOf<Loopback>::joins_are_said() && !RulesOf<Loopback>::lines_are_apart());
static_assert(RulesOf<Bus>::joins_are_said() && !RulesOf<Bus>::lines_are_apart());
static_assert(!RulesOf<OnTheKey>::fixed_pads_are_left_alone());
static_assert(!RulesOf<NotBare>::bare_pads_are_bare());
static_assert(!RulesOf<BareTwice>::bare_pads_are_bare());
static_assert(!RulesOf<BareKey>::bare_pads_are_bare());
static_assert(sound<ApartOnTheKey>);   // what is put in for one suite may take a pad of the board's

using Ends = Analog::Nets;
static_assert(Ends::near(Net::tx_rx).port == 'A' && Ends::near(Net::tx_rx).pin == 2);
static_assert(Ends::far(Net::tx_rx).port == 'C' && Ends::far(Net::tx_rx).pin == 7);
static_assert(Ends::third(Net::tx_rx).pin == 7 && Ends::fourth(Net::tx_rx).pin == 1);
static_assert(Ends::near(Net::sck, PinFunction::af5).function == PinFunction::af5);
static_assert(Ends::own("alert", WireEnd::far).port == 'C' && Ends::own("wave", WireEnd::near).pin == 6);
static_assert(Ends::bare('B', 8, PinFunction::af9).pin == 8 && !Ends::bare_or_none('C', 9).valid());
static_assert(!Ends::pad_or_none(Net::cts_rts, WireEnd::near).valid() && Ends::pad_or_none(Net::rdy, WireEnd::far).pin == 0);
static_assert(Ends::has(Net::rdy) && !Ends::has(Net::cts_rts));

} // namespace
