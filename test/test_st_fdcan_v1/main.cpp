// The suite of ST's FDCAN, version 1 (test/st/fdcan_v1_suite.hpp), on the
// block's model (brio/host/sim_fdcan_v1.hpp): the letters a board runs, on a
// machine of three instances, one with nothing on its pads and two on one
// wire, under cores from one that polls a register in a cycle to one that
// takes two hundred. A letter must pass on all of them, and the driver must
// break no rule of the manual on the way: the model lists each one broken
// (SimBus::breaches()).
//
// After the suite, what no board can stage: a node that sends its frame
// wrong, a disturbance at every bit of a frame, a message RAM that does not
// answer, a kernel clock that does not run, a FIFO overwritten while it is
// read, a secondary sample point outside its bit, a Tx scan that lasts.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <optional>
#include <string>

#include "host/sim_fdcan_v1.hpp"
#include "../st/fdcan_v1_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

struct SimDesk {
    using Chip = SimFdcan;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    static constexpr uint8_t node = 1;
    static constexpr SimPinSel rx{'A', 11, SimPinFunction::af3};
    static constexpr SimPinSel tx{'A', 12, SimPinFunction::af3};
    static constexpr SimFdcanClock kernel = SimFdcanClock::half;
    static constexpr uint32_t kernel_hz = 32'000'000;
    static constexpr uint8_t left = 2;
    static constexpr uint8_t right = 3;
    static constexpr SimPinSel left_rx{'B', 0, SimPinFunction::af3};
    static constexpr SimPinSel left_tx{'B', 1, SimPinFunction::af3};
    static constexpr SimPinSel right_rx{'C', 2, SimPinFunction::af3};
    static constexpr SimPinSel right_tx{'C', 3, SimPinFunction::af3};
    static constexpr uint32_t bus_hz = 500'000;
    static constexpr SimPull pull_up = SimPull::up;
    static constexpr SimPull pull_down = SimPull::down;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    using Console = SimConsole;
    static inline SimBench bench{};

    /// The machine at time zero, the wire of two nodes on it and the vectors
    /// bound.
    static void power(const SimPace& pace);
};

using Suite = FdcanV1Suite<SimDesk>;

void SimDesk::power(const SimPace& pace) {
    SimFdcan::reset(pace);
    SimPads::join({'B', 0}, {'B', 1});
    SimPads::join({'B', 0}, {'C', 2});
    SimPads::join({'B', 0}, {'C', 3});
    SimBus::handler(SimFdcan::irq<node>(0), [] { Suite::isr(0); });
    SimBus::handler(SimFdcan::irq<node>(1), [] { Suite::isr(1); });
}

struct Core {
    const char* name;
    SimPace pace;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}},
    {"the same, another seed", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}},
    {"a register a bit", {.access = 64, .seed = 9}},
    {"slower than the wire", {.access = 200, .jitter = 50, .seed = 3}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

} // namespace

TEST_CASE("the suite of the FDCAN, version 1, on the model") {
    if (SimDesk::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimLetter& l : SimDesk::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                SimDesk::power(core.pace);
                const SimScore s = SimDesk::bench.run(l);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass + s.skipped > 0u);
                const auto broken = SimBus::take_breaches();
                INFO("breaches:\n" << joined(broken));
                CHECK(broken.empty());
            }
        }
    }
}

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using Left = FdcanV1<SimFdcan, 2>;
using Right = FdcanV1<SimFdcan, 3>;
SimFdcanV1& left_model() { return SimFdcan::model<2>(); }

constexpr SimPadName wire{'B', 0};
constexpr uint32_t bit = 64'000'000 / 500'000;

FdcanConfig node() {
    FdcanConfig c{};
    c.nominal = *fdcan_bit_timing_for(64'000'000, 500'000, 875);
    c.data = *fdcan_data_timing_for(64'000'000, 2'000'000, 875);
    c.fd = FdcanFd::on_with_bit_rate_switch;
    return c;
}
bool idle() {
    return Left::status().activity == FdcanActivity::idle && Right::status().activity == FdcanActivity::idle;
}
/// Two nodes on one wire of open drains, both on the bus.
void two(const FdcanConfig& left, const FdcanConfig& right, const SimPace& pace = {.access = 4}) {
    SimDesk::power(pace);
    using LeftRx = SimPin<SimDesk::left_rx>;
    using LeftTx = SimPin<SimDesk::left_tx>;
    using RightRx = SimPin<SimDesk::right_rx>;
    using RightTx = SimPin<SimDesk::right_tx>;
    LeftRx::function(SimPinFunction::af3, {.pull = SimPull::up});
    RightRx::function(SimPinFunction::af3, {.pull = SimPull::up});
    LeftTx::function(SimPinFunction::af3, {.open_drain = true});
    RightTx::function(SimPinFunction::af3, {.open_drain = true});
    Left::bus_clock(true);
    Left::reset();
    REQUIRE(Left::enter(left));
    REQUIRE(Right::enter(right));
    REQUIRE(Left::start());
    REQUIRE(Right::start());
    SimBus::advance(20u * bit);
    REQUIRE(idle());
}
/// A frame whose data say which one it is.
FdcanFrame frame(uint32_t id, uint8_t length, bool fd) {
    FdcanFrame f{};
    f.id = id;
    f.length = length;
    f.fd = f.bit_rate_switch = fd;
    for (uint8_t i = 0; i < length; ++i) {
        f.data[i] = static_cast<uint8_t>(id * 31u + i * 73u + 5u);
    }
    return f;
}
bool whole(const FdcanFrame& got) {
    const FdcanFrame f = frame(got.id, got.length, got.fd);
    bool ok = got.length == 8u || got.length == 64u;
    for (uint8_t i = 0; i < got.length; ++i) {
        ok = ok && got.data[i] == f.data[i];
    }
    return ok;
}

} // namespace

TEST_CASE("a frame sent wrong is refused by its receiver, named, and sent again") {
    struct Wrong {
        const char* name;
        SimCanSpoil spoil;
        bool fd;
        FdcanError receiver;
        bool in_data;   // the switched part of the frame, whose errors DLEC names
    };
    for (const Wrong w : {Wrong{"a wrong classic checksum", SimCanSpoil::checksum, false, FdcanError::crc, false},
                          Wrong{"a wrong FD checksum", SimCanSpoil::checksum, true, FdcanError::crc, true},
                          Wrong{"a wrong stuff bit", SimCanSpoil::stuff, false, FdcanError::stuff, false},
                          Wrong{"a dominant CRC delimiter", SimCanSpoil::delimiter, false, FdcanError::form, false},
                          Wrong{"the same in an FD frame", SimCanSpoil::delimiter, true, FdcanError::form, true}}) {
        SUBCASE(w.name) {
            two(node(), node());
            left_model().spoil = w.spoil;
            FdcanFrame f = frame(0x155, 8, w.fd);
            f.data[0] = f.data[1] = 0;   // stuff bits for certain
            REQUIRE(Left::tx_put(f).has_value());
            FdcanFrame got{};
            uint32_t guard = 0;
            while ((Right::flags() & (FdcanFlag::protocol_error_arbitration | FdcanFlag::protocol_error_data)) == 0u &&
                   ++guard < 100'000u) {
            }
            const FdcanStatus s = Right::status();
            CHECK((w.in_data ? s.data_last_error : s.last_error) == w.receiver);
            CHECK(((Right::flags() & FdcanFlag::protocol_error_data) != 0u) == w.in_data);
            CHECK(Right::rx_available(0) == 0u);
            CHECK(Right::error_counters().receive >= 1u);
            SimBus::advance(400u * bit);
            CHECK(Left::tx_occurred() == 1u);
            CHECK(Right::rx_available(0) == 1u);
            CHECK(Right::rx_read(0, got));
            CHECK(got.data[7] == f.data[7]);
            CHECK(Left::error_counters().transmit == 7u);   // eight for the error, one back for the success
            CHECK(SimBus::take_breaches().empty());
        }
    }
}

TEST_CASE("the format of the future: a silent wait, or an error where the program asks for one") {
    for (const bool disabled : {false, true}) {
        FdcanConfig right = node();
        right.protocol_exception_disable = disabled;
        two(node(), right);
        left_model().spoil = SimCanSpoil::reserved_bit;
        REQUIRE(Left::tx_put(frame(0x155, 8, true)).has_value());
        SimBus::advance(30u * bit);
        const FdcanStatus s = Right::status();
        CHECK(s.protocol_exception == !disabled);
        CHECK((s.last_error == FdcanError::form) == disabled);
        CHECK(!Right::status().protocol_exception);   // read once
        CHECK((Right::error_counters().receive != 0u) == disabled);
        SimBus::advance(800u * bit);
        CHECK(Right::rx_available(0) == 1u);
        CHECK(SimBus::take_breaches().empty());
    }
}

TEST_CASE("a disturbance at any bit of a frame: the frame arrives whole, and both nodes go on") {
    for (const bool fd : {false, true}) {
        for (uint32_t at = 1; at < 130u; ++at) {
            two(node(), node());
            REQUIRE(Left::tx_put(frame(0x2AA, 8, fd)).has_value());
            SimBus::advance(at * bit);
            SimPads::drive(wire, false);
            SimBus::advance(bit);
            SimPads::let_go(wire);
            SimBus::advance(600u * bit);
            INFO("disturbed after ", at, " bit times, FD ", fd);
            CHECK(Left::tx_occurred() == 1u);
            FdcanFrame got{};
            CHECK(Right::rx_read(0, got));
            CHECK(whole(got));
            CHECK(got.id == 0x2AAu);
            CHECK(idle());
            CHECK(Left::error_counters().transmit <= 16u);
            REQUIRE(Right::tx_put(frame(0x2AB, 8, fd)).has_value());
            SimBus::advance(200u * bit);
            CHECK(Left::rx_available(0) == 1u);
            CHECK(SimBus::take_breaches().empty());
        }
    }
}

TEST_CASE("a receiver that meets only errors turns passive, and one good frame brings it back") {
    two(node(), node());
    // The left node is told to send wrong, again and again; its own counter
    // would take it off the bus first, so it is taken off and brought back.
    uint32_t rounds = 0;
    bool warned = false;
    for (FdcanStatus s = Right::status(); !s.error_passive && ++rounds < 400u; s = Right::status()) {
        const uint8_t counted = Right::error_counters().receive;
        CHECK(s.warning == (counted >= 96u));   // the warning's limit, below the passive one
        warned = warned || s.warning;
        left_model().spoil = SimCanSpoil::stuff;
        FdcanFrame f = frame(0, 8, false);
        if (Left::in_init()) {
            REQUIRE(Left::start());
        }
        (void)Left::tx_put(f);
        // Every attempt is spoiled, wherever in the round it starts.
        for (uint32_t b = 0; b < 60u; ++b) {
            SimBus::advance(bit);
            left_model().spoil = SimCanSpoil::stuff;
        }
    }
    left_model().spoil = SimCanSpoil::nothing;
    CHECK(warned);
    const FdcanErrorCounters e = Right::error_counters();
    CHECK(e.receive_passive);
    CHECK(e.receive == 127u);   // seven bits hold no more
    CHECK((Right::flags() & FdcanFlag::error_passive) != 0u);
    if (Left::in_init()) {
        REQUIRE(Left::start());
    }
    SimBus::advance(4000u * bit);
    const FdcanErrorCounters after = Right::error_counters();
    CHECK(!after.receive_passive);
    CHECK(after.receive < 128u);
    CHECK(!Right::status().error_passive);
}

TEST_CASE("a message RAM that does not answer: restricted operation, until the program leaves it") {
    FdcanConfig c = node();
    c.ram_watchdog = 20;
    two(c, node());
    left_model().ram_stalls = true;
    REQUIRE(Left::tx_put(frame(1, 8, false)).has_value());
    SimBus::advance(200u * bit);
    CHECK((Left::flags() & (FdcanFlag::ram_access_failure | FdcanFlag::watchdog)) ==
          (FdcanFlag::ram_access_failure | FdcanFlag::watchdog));
    CHECK(Left::restricted());
    CHECK(Left::tx_pending() == 1u);
    CHECK(Left::ram_watchdog() == 20u);
    CHECK(Left::ram_watchdog_value() == 0u);   // it ran down, waiting
    left_model().ram_stalls = false;
    SimBus::advance(200u * bit);
    CHECK(Left::tx_pending() == 1u);
    CHECK(Left::restricted(false));
    SimBus::advance(200u * bit);
    CHECK(Left::tx_occurred() == 1u);
    CHECK(Right::rx_available(0) == 1u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a kernel clock that does not run: every wait ends, and says so") {
    SimDesk::power({.access = 1});
    using Can = FdcanV1<SimFdcan, 1>;
    Can::bus_clock(true);
    Can::reset();
    CHECK(Can::kernel_clock(SimFdcanClock::half));
    CHECK(!Can::kernel_clock(SimFdcanClock::stopped));
    CHECK(Can::kernel_clock() == static_cast<uint8_t>(SimFdcanClock::half));
    SimFdcan::model<1>().kernel_dead = true;
    REQUIRE(Can::configuration(true));
    const uint64_t from = SimBus::accesses();
    CHECK(!Can::start());
    CHECK(SimBus::accesses() - from <= Can::sync_spins + 10u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a pad given back lets go of the wire") {
    two(node(), node());
    using Pad = FdcanV1Pad<SimFdcan, SimDesk::left_tx>;
    Pad::claim_tx();
    REQUIRE(Left::stop());
    REQUIRE(Left::configuration(true));
    REQUIRE(Left::test_mode(true));
    REQUIRE(Left::tx_pin(FdcanTxPin::dominant));
    SimBus::advance(bit);
    CHECK(!Right::rx_pin());
    Pad::release();
    SimBus::advance(bit);
    CHECK(Right::rx_pin());
}

TEST_CASE("the external timestamp is TIM3's counter, and a write does not move it") {
    FdcanConfig c = node();
    c.timestamp = FdcanTimestamp::external_tim3;
    two(c, node());
    left_model().tim3 = 0xBEEF;
    CHECK(Left::timestamp_value() == 0xBEEFu);
    Left::reset_timestamp();
    CHECK(Left::timestamp_value() == 0xBEEFu);
    REQUIRE(Right::tx_put(frame(1, 8, false)).has_value());
    SimBus::advance(200u * bit);
    FdcanFrame got{};
    REQUIRE(Left::rx_read(0, got));
    CHECK(got.timestamp == 0xBEEFu);
}

TEST_CASE("a FIFO read while frames arrive, overwriting or not: no frame comes out in two halves, or twice") {
    FdcanConfig c = node();
    for (const uint32_t access : {8u, 60u, 150u, 9u, 61u, 151u}) {
        c.rx_fifo0_overwrite = (access & 1u) == 0u;
        two(c, node(), {.access = access, .jitter = 9, .seed = access});
        uint32_t next = 1;
        uint32_t last = 0;
        uint32_t read = 0;
        bool ok = true;
        bool ahead = true;
        while (next < 300u) {
            if (!Right::tx_full()) {
                REQUIRE(Right::tx_put(frame(next, 64, true)).has_value());
                ++next;
            }
            FdcanFrame got{};
            // A reader that comes and goes, and where the FIFO stays full is
            // late by any part of a frame, so that some frame ends under its hands.
            if (next % 7u < 3u && !c.rx_fifo0_overwrite) {
                SimBus::advance((read * 37u % 181u) * bit);
            }
            if (next % 7u < 3u && (c.rx_fifo0_overwrite ? Left::rx_read_overwrite(0, got) : Left::rx_read(0, got))) {
                ++read;
                ok = ok && whole(got);
                ahead = ahead && got.id > last;
                last = got.id;
            }
        }
        INFO("a register every ", access, " cycles, frames read ", read);
        CHECK(ok);
        CHECK(ahead);
        CHECK(read > 50u);
    }
}

TEST_CASE("the delay compensated: a point outside the bit that arrives is a bit error, and the frame never leaves") {
    using Can = FdcanV1<SimFdcan, 1>;
    FdcanConfig c = node();
    c.mode = FdcanMode::internal_loop_back;
    c.transmitter_delay_compensation = true;
    const uint8_t data_bit = static_cast<uint8_t>(c.data.clocks_per_bit());
    struct Point {
        uint8_t offset;
        uint8_t filter;
        bool inside;
    };
    // The way round is two quanta and a little: the bit is there from the
    // third to the last of its length after them.
    for (const Point p : {Point{1, 0, true}, Point{static_cast<uint8_t>(data_bit / 2u), 0, true}, Point{data_bit, 0, true},
                          Point{0, 0, false}, Point{static_cast<uint8_t>(data_bit + 1u), 0, false},
                          Point{4, static_cast<uint8_t>(data_bit + 2u), true},
                          Point{4, static_cast<uint8_t>(data_bit + 3u), false}, Point{4, 127, false}}) {
        INFO("offset ", +p.offset, ", filter window ", +p.filter, ", a data bit ", +data_bit);
        SimDesk::power({.access = 4});
        c.tdc_offset = p.offset;
        c.tdc_filter = p.filter;
        REQUIRE(Can::enter(c));
        REQUIRE(Can::start());
        REQUIRE(Can::tx_put(frame(0x155, 64, true)).has_value());
        SimBus::advance(1000u * bit);
        const FdcanStatus s = Can::status();
        CHECK((Can::tx_occurred() == 1u) == p.inside);
        CHECK((Can::rx_available(0) == 1u) == p.inside);
        CHECK(((Can::flags() & FdcanFlag::protocol_error_data) == 0u) == p.inside);
        CHECK((s.bus_off || s.error_passive || s.warning || Can::error_counters().transmit != 0u) == !p.inside);
        CHECK(SimBus::take_breaches().empty());
    }
}

TEST_CASE("a request or a cancellation written during a Tx scan waits for its end, and its register says so") {
    using Can = FdcanV1<SimFdcan, 1>;
    SimDesk::power({.access = 4});
    FdcanConfig c = node();
    c.mode = FdcanMode::internal_loop_back;
    c.tx_queue = true;
    REQUIRE(Can::enter(c));
    REQUIRE(Can::start());
    SimBus::advance(20u * bit);
    SimFdcan::model<1>().tx_scan = 500;
    for (uint8_t b = 0; b < 3u; ++b) {
        REQUIRE(Can::tx_put_buffer(b, frame(b + 1u, 8, false)));
    }
    REQUIRE(Can::tx_request(1));   // none runs: taken at once, and it starts one
    CHECK(Can::regs().TXBAR == 0u);
    CHECK(Can::tx_pending() == 1u);
    REQUIRE(Can::tx_request(6));
    REQUIRE(Can::tx_cancel(4));
    CHECK(Can::regs().TXBAR == 6u);
    CHECK(Can::tx_cancel_requested() == 4u);
    CHECK(Can::tx_pending() == 1u);
    SimBus::advance(600);
    CHECK(Can::regs().TXBAR == 0u);
    CHECK(Can::tx_cancel_requested() == 0u);
    CHECK(Can::tx_pending() == 3u);
    CHECK(Can::tx_cancelled() == 4u);
    SimBus::advance(400u * bit);
    CHECK(Can::tx_occurred() == 3u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("frames put one after the other during a Tx scan: none is written over another") {
    using Can = FdcanV1<SimFdcan, 1>;
    for (const bool queue : {false, true}) {
        INFO("queue ", queue);
        SimDesk::power({.access = 4});
        FdcanConfig c = node();
        c.mode = FdcanMode::internal_loop_back;
        c.tx_queue = queue;
        REQUIRE(Can::enter(c));
        REQUIRE(Can::start());
        SimBus::advance(20u * bit);
        SimFdcan::model<1>().tx_scan = 500;
        uint32_t refused = 0;
        uint8_t used = 0;
        for (uint32_t id = 1; id <= 3u; ++id) {
            std::optional<uint8_t> at;
            while (!(at = Can::tx_put(frame(id, 8, false)))) {
                REQUIRE(++refused < 1000u);
            }
            used = static_cast<uint8_t>(used | 1u << *at);
        }
        CHECK(used == 7u);
        CHECK(refused > 0u);
        for (uint32_t id = 1; id <= 3u; ++id) {
            SimBus::advance(300u * bit);
            FdcanFrame got{};
            REQUIRE(Can::rx_read(0, got));
            CHECK(got.id == id);
            CHECK(whole(got));
        }
        const auto broken = SimBus::take_breaches();
        INFO("breaches:\n" << joined(broken));
        CHECK(broken.empty());
    }
}

TEST_CASE("an extended filter replaced while frames arrive: no frame meets half of each") {
    using Can = FdcanV1<SimFdcan, 1>;
    using Type = FdcanExtFilterType;
    using Action = FdcanFilterAction;
    // The range 0x100 to 0x200 becomes the two identifiers 0x50 and 0x60. The
    // frame's 0x80 is in neither, and is in the range from 0x50 to 0x200.
    FdcanConfig c = node();
    c.mode = FdcanMode::internal_loop_back;
    c.non_matching_extended = FdcanNonMatching::reject;
    c.extended_filters = 1;
    uint32_t stored = 0;
    uint32_t sent = 0;
    // A register every eight bits: what an interrupt between two stores does
    // to them. The frame is under 100 bits long.
    for (uint32_t at = 0; at < 120u; ++at) {
        SimDesk::power({.access = 4});
        REQUIRE(Can::enter(c));
        REQUIRE(Can::extended_filter(0, {Type::range, Action::store_fifo0, 0x100, 0x200}));
        REQUIRE(Can::start());
        SimBus::advance(20u * bit);
        FdcanFrame f = frame(0x80, 0, false);
        f.extended = true;
        REQUIRE(Can::tx_put(f).has_value());
        SimBus::advance(at * bit);
        SimBus::pace({.access = 8u * bit});
        REQUIRE(Can::extended_filter(0, {Type::dual, Action::store_fifo0, 0x50, 0x60}));
        SimBus::advance(200u * bit);
        sent += Can::tx_occurred();
        stored += Can::rx_available(0);
    }
    CHECK(sent == 120u);
    CHECK(stored == 0u);
}

TEST_CASE("the overwrite mode's read: the frame that fills the FIFO under its hands costs none") {
    using Can = FdcanV1<SimFdcan, 1>;
    FdcanConfig c = node();
    c.mode = FdcanMode::internal_loop_back;
    c.rx_fifo0_overwrite = true;
    // Two frames wait and the third arrives at every instant of the read: the
    // first round measures how long it takes, the others start to read a little
    // later each. The last of them starts 220 cycles before it, more than the
    // one access that reads the status: no read finds the FIFO full, so none
    // may skip a frame.
    uint32_t arrives = 0;
    for (uint32_t at = 0; at <= 1380u; at += 20u) {
        INFO("the read starts ", 1600u - at, " cycles before the third frame is there");
        SimDesk::power({.access = 4});
        REQUIRE(Can::enter(c));
        REQUIRE(Can::start());
        SimBus::advance(20u * bit);
        for (uint32_t id = 1; id <= 2u; ++id) {
            REQUIRE(Can::tx_put(frame(id, 8, false)).has_value());
            SimBus::advance(300u * bit);
        }
        REQUIRE(Can::tx_put(frame(3, 8, false)).has_value());
        if (arrives == 0u) {
            const uint64_t from = SimBus::now();
            while (Can::rx_available(0) != 3u) {
            }
            arrives = static_cast<uint32_t>(SimBus::now() - from);
            continue;
        }
        SimBus::advance(arrives - 1600u + at);
        SimBus::pace({.access = 200});
        for (uint32_t id = 1; id <= 3u; ++id) {
            if (id == 3u) {
                SimBus::advance(3000);   // by now the third is there, whenever the read began
            }
            FdcanFrame got{};
            REQUIRE(Can::rx_read_overwrite(0, got));
            CHECK(got.id == id);
            CHECK(whole(got));
        }
    }
}

TEST_CASE("the model reports what the manual forbids") {
    using Can = FdcanV1<SimFdcan, 1>;
    const auto said = [](const char* what) {
        const std::string all = joined(SimBus::take_breaches());
        INFO(all);
        CHECK(all.find(what) != std::string::npos);
    };
    const auto up = [] {
        SimDesk::power({.access = 1});
        FdcanConfig c = node();
        c.mode = FdcanMode::internal_loop_back;
        Can::bus_clock(true);
        REQUIRE(Can::enter(c));
        REQUIRE(Can::start());
        REQUIRE(SimBus::take_breaches().empty());
    };
    up();
    Can::regs().NBTP = 0;
    said("changed with INIT+CCE clear");
    CHECK(Can::regs().NBTP != 0u);
    Can::regs().CCCR = 0x83u | FdcanV1Regs::Cccr::asm_;
    said("ASM set outside");
    up();
    Can::regs().CCCR = Can::regs().CCCR | FdcanV1Regs::Cccr::init;
    Can::regs().CCCR = Can::regs().CCCR & ~FdcanV1Regs::Cccr::init;
    said("before the value written last was read back");
    up();
    CHECK(Can::tx_put(frame(1, 8, false)).has_value());
    CHECK(Can::tx_put_buffer(0, frame(2, 8, false)));
    said("written while its request is pending");
    Can::regs().TXBAR = 1;
    said("already pending");
    CHECK(Can::rx_acknowledge(0, 1));
    said("which it does not hold");
    Can::bus_clock(false);
    (void)Can::flags();
    said("with the clock gate closed");
    CHECK(Can::ram_word(0) == 0u);
    said("with the clock gate closed");
}
