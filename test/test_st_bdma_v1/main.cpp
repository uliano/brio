// The suite of ST's basic DMA controller, version 1
// (test/st/bdma_v1_suite.hpp), on the block's model
// (brio/host/sim_bdma_v1.hpp): the letters a board runs, on a chip of two
// controllers behind a multiplexer, under cores from one that reads a
// register in a cycle to one that takes two hundred. A letter must pass on
// all of them, and the driver must break no rule of the manual on the way:
// the model lists each one broken (SimBus::breaches()).

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <array>
#include <span>
#include <string>

#include "host/sim_dmamux_v1.hpp"
#include "../st/bdma_v1_suite.hpp"
#include "../st/sim_bench.hpp"
#include "../st/sim_echo.hpp"

using namespace brio;

namespace {

struct SimDesk {
    using Chip = SimDmaChip;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    using Port = SimEchoPort;
    static volatile void* reserved() { return reinterpret_cast<volatile void*>(SimAddresses::hole); }

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }
    /// The rules `f` breaks on purpose leave the list as it was.
    template <typename F>
    static void against_the_rules(F f) {
        const auto before = SimBus::take_breaches();
        f();
        (void)SimBus::take_breaches();
        for (const std::string& b : before) {
            SimBus::breach(b);
        }
    }

    using Console = SimConsole;
    static inline SimBench bench{};
};
using Suite = BdmaV1Suite<SimDesk>;

void power(const SimPace& pace, const SimDmaPace& dma, void (*body)()) {
    SimDmaChip::reset(pace, dma);
    SimEchoPort::attach();
    for (const uint8_t line : {SimDmaChip::line_first, SimDmaChip::line_pair, SimDmaChip::line_rest}) {
        SimBus::handler(line, body);
    }
}

struct Core {
    const char* name;
    SimPace pace;
    SimDmaPace dma;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}, {.beat = 2}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, {.beat = 4}},
    {"the same, another seed", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}, {.beat = 4, .jitter = 3}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.beat = 4}},
    {"slower than a frame", {.access = 200, .jitter = 50, .seed = 3}, {.beat = 4}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

} // namespace

TEST_CASE("the suite of the basic DMA, version 1, on the model") {
    if (SimDesk::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimLetter& l : SimDesk::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                power(core.pace, core.dma, &Suite::isr);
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
// What only a simulator can stage: an interrupt at every instant of a verb
// =============================================================================

namespace {

using Tx = BdmaV1TxEngine<SimDmaChip, 1, 2>;
using TxCh = BdmaV1Channel<SimDmaChip, 1, 2>;
using Pong = BdmaV1PingPongEngine<SimDmaChip, 1, 3>;
using Rx = BdmaV1RxEngine<SimDmaChip, 1, 3>;
using Copy = BdmaV1CopyEngine<SimDmaChip, 1, 8>;
using One = BdmaV1Channel<SimDmaChip, 1, 1>;

unsigned ends = 0;
unsigned items = 0;
std::array<uint8_t, 64> out, in, other;

void prepare(void (*body)(), const SimPace& pace = {.access = 3}) {
    power(pace, {.beat = 2}, body);
    ends = 0;
    items = 0;
    for (size_t i = 0; i < out.size(); ++i) {
        out[i] = static_cast<uint8_t>(i * 29u + 3u);
        in[i] = other[i] = 0;
    }
}
void tx_body() {
    if ((Tx::service() & Tx::flag_complete) != 0u) {
        const uint16_t n = Tx::complete();
        ends += n != 0u;
        items += n;
    }
}
void loop_back(bool receive) {
    SimEchoPort::open(16);
    if (receive) {
        SimEchoPort::ask_rx(true);
    }
    SimEchoPort::ask_tx(true);
}

/// A block of three bytes ends some two frames after it began: every instant
/// from the start to well past it.
constexpr uint32_t instants = 420;

} // namespace

TEST_CASE("abandon() against the completion, at every instant: one end each") {
    unsigned given_up = 0;
    for (uint32_t at = 0; at < instants; ++at) {
        prepare(&tx_body);
        Tx::arm(SimEchoPort::tx(), SimEchoPort::tx_request());
        loop_back(false);
        Tx::clear_faults();
        REQUIRE(Tx::start(std::span<const uint8_t>(out).first(3)));
        SimBus::advance(at);
        const bool taken = Tx::abandon();
        given_up += taken;
        CHECK_MESSAGE(ends + (taken ? 1u : 0u) == 1u, "at ", at);
        CHECK(items == (taken ? 0u : 3u));
        CHECK(Tx::faults() == (taken ? 1u : 0u));
        CHECK(!Tx::busy());
        CHECK(TxCh::enabled() == !taken);
        SimBus::advance(600);
        CHECK(ends == (taken ? 0u : 1u));   // nothing pended fires late
        CHECK(joined(SimBus::take_breaches()) == "");
    }
    CHECK(given_up > 0u);
    CHECK(given_up < instants);
}

TEST_CASE("stop() against the completion, at every instant: no end after it") {
    for (uint32_t at = 0; at < instants; ++at) {
        prepare(&tx_body);
        Tx::arm(SimEchoPort::tx(), SimEchoPort::tx_request());
        loop_back(false);
        Tx::clear_faults();
        REQUIRE(Tx::start(std::span<const uint8_t>(out).first(3)));
        SimBus::advance(at);
        const unsigned before = ends;
        Tx::stop();
        CHECK_MESSAGE((!Tx::busy() && !TxCh::enabled() && Tx::faults() == 0u), "at ", at);
        CHECK_MESSAGE(ends == before, "at ", at);   // one that comes while it stops is dropped
        const unsigned after = ends;
        SimBus::advance(600);
        CHECK(ends == after);
        // The engine is whole: the next block runs to its end.
        ends = 0;
        REQUIRE(Tx::start(std::span<const uint8_t>(out).first(2)));
        SimBus::advance(600);
        CHECK(ends == 1u);
        CHECK(joined(SimBus::take_breaches()) == "");
    }
}

TEST_CASE("release() against the block that ends, at every instant: no block lost, none torn") {
    unsigned stalls = 0;
    for (uint32_t at = 0; at < 9u * 160u; at += 3u) {
        prepare([] {
            tx_body();
            if ((Pong::service() & Pong::flag_complete) != 0u) {
                (void)Pong::complete();
            }
        });
        Pong::arm(SimEchoPort::rx(), SimEchoPort::rx_request());
        Tx::arm(SimEchoPort::tx(), SimEchoPort::tx_request());
        loop_back(true);
        REQUIRE(Pong::start(in.data(), other.data(), 4));
        REQUIRE(Tx::start(std::span<const uint8_t>(out).first(16)));
        while (Pong::ready() == nullptr) {
            SimBus::idle();
        }
        SimBus::advance(at);   // up to twice a block of four frames
        for (unsigned block = 0; block < 4u; ++block) {
            for (unsigned i = 0; i < 4'000u && Pong::ready() == nullptr; ++i) {
                SimBus::idle();
            }
            const volatile uint8_t* const b = Pong::ready();
            REQUIRE_MESSAGE((b == (block % 2u == 0u ? in.data() : other.data())), "at ", at, " block ", block);
            for (unsigned i = 0; i < 4u && Pong::overruns() == 0u; ++i) {
                CHECK_MESSAGE(b[i] == out[4u * block + i], "at ", at, " block ", block);
            }
            if (Pong::overruns() != 0u) {
                break;   // both were held: what arrived meanwhile is the requester's to tell
            }
            CHECK(Pong::release());
        }
        stalls += Pong::overruns();
        if (Pong::overruns() != 0u) {
            // The stream goes on from whichever side of the end release() came.
            while (Pong::pending() != 0u) {
                CHECK(Pong::release());
            }
            CHECK(Pong::running());
            CHECK_FALSE(Pong::stalled());
        }
        CHECK(joined(SimBus::take_breaches()) == "");
    }
    CHECK(stalls > 0u);
}

namespace {

using Play = BdmaV1LoopEngine<SimDmaChip, 1, 2>;
using PongCh = BdmaV1Channel<SimDmaChip, 1, 3>;
using CopyCh = BdmaV1Channel<SimDmaChip, 1, 8>;

/// Two buffers of four being filled, a frame after the other.
void pong_starts() {
    prepare([] {
        if ((Pong::service() & Pong::flag_complete) != 0u) {
            (void)Pong::complete();
        }
        tx_body();
    });
    Pong::arm(SimEchoPort::rx(), SimEchoPort::rx_request());
    Tx::arm(SimEchoPort::tx(), SimEchoPort::tx_request());
    loop_back(true);
    REQUIRE(Pong::start(in.data(), other.data(), 4));
    REQUIRE(Tx::start(std::span<const uint8_t>(out).first(32)));
}

} // namespace

TEST_CASE("the two buffers' stop() against the completion, at every instant: no block started after it") {
    unsigned alive = 0;
    uint32_t first = 0;
    for (uint32_t at = 0; at < 1'200u; ++at) {   // the first block ends after some 640
        pong_starts();
        SimBus::advance(at);
        Pong::stop();
        if ((PongCh::enabled() || Pong::running() || Pong::pending() != 0u) && alive++ == 0u) {
            first = at;
        }
        CHECK(joined(SimBus::take_breaches()) == "");
    }
    CHECK_MESSAGE(alive == 0u, "left running at ", alive, " instants, the first ", first);
}

TEST_CASE("the two buffers' abandon() against the completion, at every instant: never into a buffer held") {
    unsigned torn = 0;
    unsigned stalls = 0;
    unsigned given_up = 0;
    uint32_t first = 0;
    for (uint32_t at = 0; at < 2'400u; ++at) {
        pong_starts();
        while (Pong::ready() == nullptr) {
            SimBus::idle();
        }
        SimBus::advance(at);   // one buffer held, the other filling, or full too
        given_up += Pong::abandon();
        if (Pong::pending() == 2u) {
            ++stalls;
            if ((PongCh::count() != 0u || Pong::running()) && torn++ == 0u) {
                first = at;
            }
        }
        CHECK(joined(SimBus::take_breaches()) == "");
    }
    CHECK_MESSAGE(torn == 0u, "both held and the channel running at ", torn, " instants, the first ", first);
    CHECK(stalls > 0u);
    CHECK(given_up > 0u);
}

TEST_CASE("the receive engine's abandon() under a handler that chains the next run, at every instant: stopped after it") {
    unsigned alive = 0;
    unsigned chained_runs = 0;
    uint32_t first = 0;
    for (uint32_t at = 0; at < 800u; ++at) {
        prepare([] {
            if ((Rx::service() & Rx::flag_complete) != 0u) {
                ends += Rx::start(std::span<uint8_t>(other).first(5));
            }
            tx_body();
        }, {.access = 3, .latency = 6});   // an entry begun under the store that disarms still comes
        Rx::arm(SimEchoPort::rx(), SimEchoPort::rx_request());
        Tx::arm(SimEchoPort::tx(), SimEchoPort::tx_request());
        loop_back(true);
        Rx::clear_faults();
        REQUIRE(Rx::start(std::span<uint8_t>(in).first(3)));
        REQUIRE(Tx::start(std::span<const uint8_t>(out).first(16)));
        SimBus::advance(at);
        CHECK(Rx::abandon());
        if ((PongCh::enabled() || Rx::capacity() != 0u) && alive++ == 0u) {
            first = at;
        }
        CHECK(Rx::faults() == 1u);
        chained_runs += ends != 0u;
        CHECK(joined(SimBus::take_breaches()) == "");
    }
    CHECK_MESSAGE(alive == 0u, "left running at ", alive, " instants, the first ", first);
    CHECK(chained_runs > 0u);
}

TEST_CASE("the copy's abandon() against the completion, at every instant: one end each") {
    unsigned given_up = 0;
    constexpr uint32_t moments = 120;   // eight items of two cycles, and the verbs around them
    for (uint32_t at = 0; at < moments; ++at) {
        prepare([] {
            if ((Copy::service() & Copy::flag_complete) != 0u) {
                ends += Copy::complete() != 0u;
            }
        });
        Copy::arm();
        Copy::clear_faults();
        REQUIRE(Copy::copy(in.data(), static_cast<const uint8_t*>(out.data()), 8));
        SimBus::advance(at);
        const bool taken = Copy::abandon();
        given_up += taken;
        CHECK_MESSAGE(ends + (taken ? 1u : 0u) == 1u, "at ", at);
        CHECK(Copy::faults() == (taken ? 1u : 0u));
        CHECK(!Copy::busy());
        CHECK(CopyCh::enabled() == !taken);
        CHECK(joined(SimBus::take_breaches()) == "");
    }
    CHECK(given_up > 0u);
    CHECK(given_up < moments);
}

TEST_CASE("the player's abandon() against an error, at every instant: the stream it starts is running()") {
    unsigned errors = 0;
    for (uint32_t at = 0; at < 100u; ++at) {
        prepare([] {
            if ((Play::service() & Play::flag_error) != 0u) {
                Play::fail();
                ++ends;
            }
        });
        SimDmaChip::dma_pace({.beat = 60});   // a transfer, and its error, 60 cycles after the start
        Play::arm(SimEchoPort::tx(), SimEchoPort::tx_request());
        loop_back(false);
        REQUIRE(Play::start(static_cast<const volatile uint8_t*>(SimDesk::reserved()), 8));
        SimBus::advance(at);
        CHECK(Play::abandon());
        errors += ends;
        CHECK_MESSAGE((TxCh::enabled() && Play::running()), "at ", at);
        CHECK(joined(SimBus::take_breaches()) == "");
    }
    CHECK(errors > 0u);
    CHECK(errors < 100u);
}

TEST_CASE("arm() against a handler that writes the same register: neither loses its bit") {
    static uint32_t ended;
    for (uint32_t latency = 0; latency < 40u; ++latency) {
        // The channel is down with its half mark standing: arming it raises
        // the line, whose handler disarms it while the program arms the error.
        prepare([] {
            if ((One::flags() & One::armed() & DmaFlag::half) != 0u) {
                One::arm(DmaFlag::half, false);
                ++ended;
            }
        }, {.access = 3, .latency = latency});
        ended = 0;
        BdmaV1<SimDmaChip, 1>::bus_clock(true);
        SimBus::enable(SimDmaChip::line_first);
        REQUIRE(One::load({.peripheral = out.data(), .memory = in.data(), .count = 8,
                           .config = {.memory_to_memory = true, .peripheral_increment = true}}));
        SimBus::advance(100);
        (void)One::enable(false);
        One::arm(DmaFlag::half, true);
        One::arm(DmaFlag::error, true);
        SimBus::advance(100);
        CHECK_MESSAGE(ended == 1u, "latency ", latency);
        CHECK_MESSAGE(One::armed() == DmaFlag::error, "latency ", latency);
        CHECK(joined(SimBus::take_breaches()) == "");
    }
}

TEST_CASE("what the interrupts are masked for: a register's change, and a restart in release()") {
    constexpr uint32_t access = 10;
    prepare(&tx_body, {.access = access});
    Tx::arm(SimEchoPort::tx(), SimEchoPort::tx_request());
    loop_back(false);
    REQUIRE(Tx::start(std::span<const uint8_t>(out).first(16)));
    REQUIRE(Tx::abandon());
    REQUIRE(Tx::start(std::span<const uint8_t>(out).first(16)));
    Tx::stop();
    CHECK(SimBus::masked_most() <= 2u * access);
}

// =============================================================================
// The model itself: that it reports what it says it reports
// =============================================================================

TEST_CASE("the model reports the rules broken by hand") {
    using Ccr = BdmaV1Regs::Ccr;
    prepare([] {});
    auto& r = One::regs();
    const auto broken = [] { return !SimBus::take_breaches().empty(); };
    (void)static_cast<uint32_t>(r.CCR);
    CHECK(broken());   // the gate is closed
    BdmaV1<SimDmaChip, 1>::bus_clock(true);
    CHECK_FALSE(broken());

    r.CPAR = SimDmaChip::dma_address(out.data());
    r.CMAR = SimDmaChip::dma_address(in.data());
    r.CNDTR = 8;
    r.CCR = Ccr::minc | Ccr::pinc | Ccr::en;   // no request: it waits
    CHECK_FALSE(broken());
    r.CNDTR = 4;
    CHECK(broken());
    CHECK(static_cast<uint32_t>(r.CNDTR) == 8u);
    r.CMAR = SimDmaChip::dma_address(other.data());
    CHECK(broken());
    r.CCR = Ccr::minc | Ccr::en | Ccr::circ;
    CHECK(broken());
    r.CCR = Ccr::minc | Ccr::pinc;
    CHECK_FALSE(broken());
    r.CCR = Ccr::minc | Ccr::pinc | Ccr::en;   // resumed in mid-block
    CHECK(broken());
    r.CCR = Ccr::minc | Ccr::pinc;
    r.CNDTR = 8;
    r.CCR = Ccr::circ | Ccr::mem2mem | Ccr::en;
    CHECK(broken());
    r.CCR = 0;
    r.CNDTR = 8;
    (void)SimBus::take_breaches();
    r.CCR = Ccr::psize.of(3) | Ccr::en;
    CHECK(broken());
    r.CCR = 0;
    r.CNDTR = 8;
    r.CMAR = SimDmaChip::dma_address(in.data() + 1);
    (void)SimBus::take_breaches();
    r.CCR = Ccr::msize.of(1) | Ccr::en;
    CHECK(broken());
}
