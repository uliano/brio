// The suite of ST's bxCAN (test/st/bxcan_suite.hpp), on the block's model
// (brio/host/sim_bxcan.hpp): the letters a board runs, on two machines - a
// pair that shares 28 filter banks, its four pads one wire, and a single
// instance with 14 banks - under cores from one that polls a register in a
// cycle to one that takes two hundred. A letter must pass on all of them,
// and the driver must break no rule of the manual on the way: the model
// lists each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage: letters run in an order and
// twice over without a reset between, a node that sends its frame wrong, a
// disturbance at every bit of a frame, a receiver that meets only errors.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>
#include <vector>

#include "host/sim_bxcan.hpp"
#include "../st/bxcan_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

template <typename Table, uint32_t pair_hz>
struct SimDesk {
    using Chip = Table;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    static constexpr uint32_t can_hz = 32'000'000;
    static constexpr SimPinSel rx{'A', 11, SimPinFunction::af7};
    static constexpr SimPinSel tx{'A', 12, SimPinFunction::af7};
    static constexpr SimPinSel second_rx{'B', 5, SimPinFunction::af7};
    static constexpr SimPinSel second_tx{'B', 6, SimPinFunction::af7};
    static constexpr uint32_t bus_hz = pair_hz;
    static constexpr SimPull pull_up = SimPull::up;
    static constexpr SimPull pull_down = SimPull::down;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }

    using Console = SimConsole;
    static inline SimBench bench{};

    /// The machine at time zero, the pads joined where there are two nodes,
    /// the vectors bound.
    static void power(const SimPace& pace, bool rotate, bool rx_stands = false) {
        using Suite = BxcanSuite<SimDesk>;
        Table::reset(pace);
        Table::template model<1>().rotate = rotate;
        Table::template model<1>().rx_stands = rx_stands;
        if constexpr (pair_hz != 0u) {
            Table::template model<2>().rx_stands = rx_stands;
            SimPads::join({'A', 11}, {'A', 12});
            SimPads::join({'A', 11}, {'B', 5});
            SimPads::join({'A', 11}, {'B', 6});
        }
        SimBus::handler(Table::template tx_irq<1>(), [] { Suite::on_tx(); });
        SimBus::handler(Table::template rx_irq<1>(0), [] { Suite::on_rx(0); });
        SimBus::handler(Table::template rx_irq<1>(1), [] { Suite::on_rx(1); });
        SimBus::handler(Table::template sce_irq<1>(), [] { Suite::on_sce(); });
    }
};
using Pair = SimDesk<SimCan, 500'000>;
using Single = SimDesk<SimCanSingle, 0>;

struct Core {
    const char* name;
    SimPace pace;
    bool rotate;      // CODE goes round the free mailboxes
    bool rx_stands;   // MSR.RX stands still while the block sleeps
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}, false, false},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, true, true},
    {"the same, another seed", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}, false, false},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, true, false},
    {"a register a bit", {.access = 64, .seed = 9}, false, true},
    {"slower than the wire", {.access = 200, .jitter = 50, .seed = 3}, true, true},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename Desk>
void judge(const SimLetter& l) {
    const SimScore s = Desk::bench.run(l);
    INFO(s.text);
    CHECK(s.fail == 0u);
    CHECK(s.pass > 0u);
    CHECK(s.skipped == 0u);
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

template <typename Desk>
void whole_suite() {
    if (Desk::bench.letters().empty()) {
        BxcanSuite<Desk>::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                Desk::power(core.pace, core.rotate, core.rx_stands);
                judge<Desk>(l);
            }
        }
    }
}

} // namespace

TEST_CASE("the suite of the bxCAN on the model: a pair") { whole_suite<Pair>(); }
TEST_CASE("the suite of the bxCAN on the model: a single instance with fourteen banks") { whole_suite<Single>(); }

TEST_CASE("no letter needs the machine as the power left it") {
    if (Pair::bench.letters().empty()) {
        BxcanSuite<Pair>::letters();
    }
    const auto& letters = Pair::bench.letters();
    for (const bool rx_stands : {false, true}) {
        Pair::power(cores[1].pace, true, rx_stands);
        for (size_t i = letters.size(); i-- > 0u;) {
            INFO("letter ", letters[i].key, " after the one behind it");
            judge<Pair>(letters[i]);
            INFO("letter ", letters[i].key, " again");
            judge<Pair>(letters[i]);
        }
    }
}

// ---- what no board can stage ---------------------------------------------------

namespace {

using Left = Bxcan<SimCan, 1>;
using Right = Bxcan<SimCan, 2>;
SimBxcan& left_model() { return SimCan::model<1>(); }

constexpr SimPadName wire{'A', 11};
constexpr CanTiming rate = can_timing_for(32'000'000, 500'000);
constexpr uint32_t bit = 64'000'000 / 500'000;

/// Two nodes on one wire of open drains, both on the bus.
void two(const CanOptions& left = {}, const SimPace& pace = {.access = 4}) {
    Pair::power(pace, false);
    SimPin<Pair::rx>::function(Pair::rx.function, {.pull = SimPull::up});
    SimPin<Pair::second_rx>::function(Pair::second_rx.function, {.pull = SimPull::up});
    SimPin<Pair::tx>::function(Pair::tx.function, {.open_drain = true});
    SimPin<Pair::second_tx>::function(Pair::second_tx.function, {.open_drain = true});
    Left::clock(true);
    Right::clock(true);
    Left::reset_block();
    Right::reset_block();
    REQUIRE(Left::init_mode(true));
    REQUIRE(Left::options(left));
    REQUIRE(Left::timing(rate));
    REQUIRE(Right::init_mode(true));
    REQUIRE(Right::timing(rate));
    REQUIRE(Left::filter(can_filter_accept_all(0)));
    REQUIRE(Right::filter(can_filter_accept_all(14)));
    REQUIRE(Left::filter_init(false));
    REQUIRE(Left::start());
    REQUIRE(Right::start());
    SimBus::advance(20u * bit);
}
CanFrame frame(uint32_t id, bool extended = false) {
    CanFrame f{};
    f.id = id;
    f.extended = extended;
    f.length = 8;
    for (uint8_t i = 2; i < 8u; ++i) {   // two bytes of zeros: stuff bits for certain
        f.data[i] = static_cast<uint8_t>(id * 31u + i * 73u + 5u);
    }
    return f;
}
bool whole(const std::optional<CanFrame>& got, const CanFrame& f) {
    bool ok = got && got->id == f.id && got->extended == f.extended && got->length == f.length;
    for (uint8_t i = 0; ok && i < f.length; ++i) {
        ok = got->data[i] == f.data[i];
    }
    return ok;
}
bool quiet() {
    return !Left::transmitting() && !Left::receiving() && !Right::transmitting() && !Right::receiving();
}

} // namespace

TEST_CASE("a frame sent wrong is refused by its receiver, named, and sent again") {
    struct Wrong {
        const char* name;
        SimBxcanSpoil spoil;
        CanError receiver;
    };
    for (const Wrong w : {Wrong{"a wrong checksum", SimBxcanSpoil::checksum, CanError::crc},
                          Wrong{"a wrong stuff bit", SimBxcanSpoil::stuff, CanError::stuff},
                          Wrong{"a dominant CRC delimiter", SimBxcanSpoil::delimiter, CanError::form}}) {
        SUBCASE(w.name) {
            two();
            left_model().spoil = w.spoil;
            const CanFrame f = frame(0x155);
            const auto mb = Left::transmit(f);
            REQUIRE(mb);
            uint32_t guard = 0;
            while (Right::last_error() == CanError::none && ++guard < 100'000u) {
            }
            CHECK(Right::last_error() == w.receiver);
            CHECK(Right::pending(0) == 0u);
            CHECK(Right::error_counters().receive >= 1u);
            CHECK(!Left::result(*mb).completed);
            SimBus::advance(400u * bit);
            CHECK(Left::result(*mb).ok);
            CHECK(Right::pending(0) == 1u);
            CHECK(whole(Right::receive(0), f));
            CHECK(Left::error_counters().transmit == 7u);   // eight for the error, one back for the success
            CHECK(SimBus::take_breaches().empty());
        }
    }
}

TEST_CASE("a disturbance at any bit of a frame: the frame arrives whole, and both nodes go on") {
    for (const bool extended : {false, true}) {
        for (uint32_t at = 1; at < 150u; ++at) {
            two();
            const CanFrame f = frame(0x2AA, extended);
            const auto mb = Left::transmit(f);
            REQUIRE(mb);
            SimBus::advance(at * bit);
            SimPads::drive(wire, false);
            SimBus::advance(bit);
            SimPads::let_go(wire);
            SimBus::advance(700u * bit);
            INFO("disturbed after ", at, " bit times, extended ", extended);
            CHECK(Left::result(*mb).ok);
            CHECK(whole(Right::receive(0), f));
            CHECK(quiet());
            CHECK(Left::tec() <= 16u);
            const CanFrame back = frame(0x2AB, !extended);
            REQUIRE(Right::transmit(back));
            SimBus::advance(200u * bit);
            CHECK(whole(Left::receive(0), back));
            CHECK(SimBus::take_breaches().empty());
        }
    }
}

TEST_CASE("a receiver that meets only errors turns passive, and one good frame brings it back") {
    two({.auto_bus_off = true, .no_retransmit = true});
    bool warned = false;
    uint32_t rounds = 0;
    while (!Right::error_passive() && ++rounds < 400u) {
        CHECK(Right::error_warning() == (Right::rec() >= 96u));
        CHECK(Right::error_state() == (Right::rec() >= 96u ? CanErrorState::warning : CanErrorState::active));
        warned = warned || Right::error_warning();
        left_model().spoil = SimBxcanSpoil::stuff;
        (void)Left::transmit(frame(0));
        SimBus::advance(80u * bit);
        if (Left::bus_off()) {
            SimBus::advance(1500u * bit);
        }
    }
    CHECK(warned);
    CHECK(Right::error_state() == CanErrorState::passive);
    CHECK(Right::rec() > 127u);
    SimBus::advance(2000u * bit);
    while (Right::receive(0)) {
    }
    left_model().spoil = SimBxcanSpoil::nothing;
    const uint8_t before = Right::rec();
    REQUIRE(before > 127u);
    REQUIRE(Left::transmit(frame(1)));
    SimBus::advance(200u * bit);
    // ESR's REC: "decremented by 1 or reset to 120 if its value was higher than 128".
    CHECK(Right::rec() == (before > 128u ? 120u : before - 1u));
    CHECK(Right::error_state() == CanErrorState::warning);
    CHECK(Right::last_error() == CanError::none);
}

TEST_CASE("every wait ends, and says so") {
    Pair::power({.access = 1}, false);
    SimPin<Pair::rx>::function(Pair::rx.function, {.pull = SimPull::down});
    Left::clock(true);
    Left::reset_block();
    REQUIRE(Left::init_mode(true));
    REQUIRE(Left::timing(rate));
    const uint64_t from = SimBus::accesses();
    CHECK(!Left::start());
    CHECK(SimBus::accesses() - from <= Left::ack_spins + 10u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the two ends run by their interrupts lose nothing, on a core slower than a FIFO is deep") {
    static uint32_t sent;
    static uint32_t got;
    static bool ordered;
    for (const uint32_t access : {8u, 60u, 151u}) {
        two({.tx_fifo_priority = true}, {.access = access, .jitter = 9, .latency = 30, .seed = access});
        sent = got = 0;
        ordered = true;
        const auto refill = [] {
            while (sent < 60u && Left::transmit(frame(sent + 1u))) {
                ++sent;
            }
        };
        SimBus::handler(SimCan::tx_irq<1>(), [] {
            const auto e = Left::tx_isr();
            for (const CanTxResult& r : e.mailbox) {
                ordered = ordered && (!r.completed || r.ok);
            }
            while (sent < 60u && Left::transmit(frame(sent + 1u))) {
                ++sent;
            }
        });
        SimBus::handler(SimCan::rx_irq<2>(0), [] {
            const auto e = Right::rx_isr(0);
            ordered = ordered && !e.overrun;
            for (uint8_t i = 0; i < e.pending; ++i) {
                ordered = whole(Right::receive(0), frame(++got)) && ordered;
            }
        });
        Left::interrupt(CanInterrupt::tx_mailbox_empty, true);
        Right::interrupt(CanInterrupt::fifo0_pending, true);
        SimCan::Interrupts::enable(SimCan::rx_irq<2>(0));
        refill();
        SimCan::Interrupts::enable(SimCan::tx_irq<1>());
        for (uint32_t i = 0; i < 100u && got < 60u; ++i) {
            SimBus::advance(170u * bit);
        }
        INFO("a register every ", access, " cycles");
        CHECK(got == 60u);
        CHECK(ordered);
        CHECK(SimBus::take_breaches().empty());
    }
}

TEST_CASE("what happens while a handler's body runs is not lost") {
    // The body reads a register and then clears what it saw. The block is made
    // to add something at every moment around that.
    constexpr uint32_t access = 60;
    uint32_t between = 0;
    uint32_t before = 0;
    for (uint32_t late = 0; late < 40u; ++late) {
        two({.tx_fifo_priority = true}, {.access = access});
        REQUIRE(Left::transmit(frame(1)));
        REQUIRE(Left::transmit(frame(2)));
        const uint64_t from = SimBus::now();
        while (Left::free_mailboxes() != 3u) {
            REQUIRE(SimBus::now() - from < 400u * bit);
        }
        const uint64_t second = SimBus::now() - from;   // a read or two after it
        two({.tx_fifo_priority = true}, {.access = access});
        REQUIRE(Left::transmit(frame(1)));
        REQUIRE(Left::transmit(frame(2)));
        SimBus::advance(static_cast<uint32_t>(second) - 400u + 20u * late);
        uint32_t told = 0;
        for (uint32_t i = 0; i < 2u; ++i) {
            const auto e = Left::tx_isr();
            uint32_t here = 0;
            for (const CanTxResult& r : e.mailbox) {
                here += r.completed ? 1u : 0u;
            }
            told += here;
            between += i == 0u && here == 1u ? 1u : 0u;
            SimBus::advance(4u * bit);
        }
        INFO("the body called ", 20u * late, " cycles after the first moment");
        CHECK(told == 2u);

        // The same with the frame that finds a FIFO full.
        two({}, {.access = access});
        for (uint32_t i = 1; i <= 3u; ++i) {
            REQUIRE(Left::transmit(frame(i)));
        }
        SimBus::advance(500u * bit);
        REQUIRE(Right::pending(0) == 3u);
        const uint64_t asked = SimBus::now();
        REQUIRE(Left::transmit(frame(4)));
        while (!Right::overrun(0)) {
            REQUIRE(SimBus::now() - asked < 400u * bit);
        }
        const uint64_t fourth = SimBus::now() - asked;
        two({}, {.access = access});
        for (uint32_t i = 1; i <= 3u; ++i) {
            REQUIRE(Left::transmit(frame(i)));
        }
        SimBus::advance(500u * bit);
        REQUIRE(Right::pending(0) == 3u);   // the same accesses as before, for the same instants
        REQUIRE(Left::transmit(frame(4)));
        SimBus::advance(static_cast<uint32_t>(fourth) - 400u + 20u * late);
        bool full = false;
        bool overrun = false;
        for (uint32_t i = 0; i < 2u; ++i) {
            const auto e = Right::rx_isr(0);
            full = full || e.full;
            overrun = overrun || e.overrun;
            before += i == 0u && !e.overrun ? 1u : 0u;
            SimBus::advance(4u * bit);
        }
        CHECK(full);
        CHECK(overrun);
    }
    CHECK(between > 0u);    // the sweep did meet the moment before
    CHECK(between < 40u);   // and the moment after
    CHECK(before > 0u);
    CHECK(before < 40u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the second node's frames need the first one's clock, and the filters keep it") {
    two();
    Left::release_instance();
    CHECK(!Left::clock());
    // Nobody acknowledges a node alone: the first is asleep, so the second
    // hears itself in loop-back.
    Left::clock(true);
    REQUIRE(Right::init_mode(true));
    REQUIRE(Right::timing(rate, true, true));
    REQUIRE(Right::start());
    Left::clock(false);
    REQUIRE(Right::transmit(frame(5)));
    SimBus::advance(200u * bit);
    CHECK(Right::pending(0) == 0u);
    CHECK(!SimBus::take_breaches().empty());
    Right::filter_clock(true);
    REQUIRE(Right::transmit(frame(6)));
    SimBus::advance(200u * bit);
    CHECK(whole(Right::receive(0), frame(6)));
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the model reports what the manual forbids") {
    using R = BxcanRegs;
    const auto reported = [](const char* what) {
        const auto lines = SimBus::take_breaches();
        INFO("asked for: ", what, "\nreported:\n", joined(lines));
        CHECK(lines.size() == 1u);
        return lines.size() == 1u && lines[0].find(what) != std::string::npos;
    };
    two();
    auto& r = Left::regs();
    CHECK(SimBus::take_breaches().empty());
    r.FMR = r.FMR | R::Fmr::can2sb.of(9);
    CHECK(reported("CAN2SB moved with FINIT clear"));
    CHECK(Left::start_bank() == 14u);
    r.bank[0].FR1 = 1;
    CHECK(reported("while it is active"));
    r.ESR = 0;
    CHECK(reported("LEC"));
    r.MCR = R::Mcr::inrq | R::Mcr::sleep;
    CHECK(reported("SLEEP not cleared"));
    REQUIRE(Left::init_mode(true));
    REQUIRE(Left::options({}));
    REQUIRE(Left::transmit(frame(1)));
    for (uint8_t mb = 0; mb < 3u; ++mb) {
        if (!Left::mailbox_empty(mb)) {
            r.tx[mb].TDLR = 0;
        }
    }
    CHECK(reported("written while it is not empty"));
    r.MCR = R::Mcr::inrq | R::Mcr::ttcm;
    CHECK(reported("time-triggered"));
    const uint32_t foreign = Right::regs().FMR;
    CHECK(foreign == 0u);
    CHECK(reported("filter register read"));
    Left::clock(false);
    r.IER = 0;
    CHECK(reported("with the clock gate closed"));
}
