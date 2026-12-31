// The suite of ST's DMA request multiplexer, version 1
// (test/st/dmamux_v1_suite.hpp), on the block's model
// (brio/host/sim_dmamux_v1.hpp): the letters a board runs, on a chip of
// twelve channels numbered with a hole, under cores from one that reads a
// register in a cycle to one that takes two hundred. A letter must pass on
// all of them, and the driver must break no rule of the manual on the way:
// the model lists each one broken (SimBus::breaches()). The whole suite runs
// again on a part with two inputs less and no level to hold on one, and the
// letters that need no event to synchronize a channel in a block where none
// does.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>
#include <type_traits>

#include "host/sim_dmamux_v1.hpp"
#include "../st/dmamux_v1_suite.hpp"
#include "../st/sim_bench.hpp"
#include "../st/sim_echo.hpp"

using namespace brio;

namespace {

/// A part of the STM32G4's shape: 21 inputs (RM0440 tables 94 and 95).
struct FewInputs : SimDmaChip {
    static constexpr uint8_t dmamux_input_count = 21;
};

template <typename Part, bool level>
struct SimDesk {
    using Chip = Part;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    using Port = SimEchoPort;
    template <uint8_t n, uint8_t ch>
    static constexpr uint8_t mux_channel = SimDmaChip::mux_channel<n, ch>();
    static constexpr uint8_t overrun_line = SimDmaChip::line_rest;
    struct Held {
        static constexpr bool present = true;
        static constexpr uint8_t input = 22;
        static bool open() {
            set(false);
            return true;
        }
        static void set(bool high) { SimDmaChip::mux().input(input, high); }
        static void close() { set(false); }
    };
    using Level = std::conditional_t<level, Held, DmamuxNoLevel>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }

    using Console = SimConsole;
    static inline SimBench bench{};
};
using Suite = DmamuxV1Suite<SimDesk<SimDmaChip, true>>;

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

/// Every letter of a desk's suite but `without`, on every core; `ready` is
/// called on the machine just powered.
template <typename Desk>
void run_suite(const char* where, void (*ready)(), const std::string& without = "") {
    using S = DmamuxV1Suite<Desk>;
    if (Desk::bench.letters().empty()) {
        S::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        if (without.find(l.key) != std::string::npos) {
            continue;
        }
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + where + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                power(core.pace, core.dma, &S::overrun_isr);
                ready();
                const SimScore s = Desk::bench.run(l);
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

} // namespace

TEST_CASE("the suite of the DMA multiplexer, version 1, on the model") {
    run_suite<SimDesk<SimDmaChip, true>>("", [] {});
}

TEST_CASE("the suite again, on a part with 21 inputs and no level") {
    run_suite<SimDesk<FewInputs, false>>(", 21 inputs", [] { SimDmaChip::mux().inputs(FewInputs::dmamux_input_count); });
}

TEST_CASE("only letter e asks an event to synchronize a channel, where there is a level") {
    run_suite<SimDesk<SimDmaChip, true>>(", events that synchronize nothing",
                                         [] { SimDmaChip::mux().events_synchronize(false); }, "e");
}

TEST_CASE("the model wants a level held: an edge is seen when it has lasted more than two cycles") {
    using Dma = BdmaV1<SimDmaChip, 1>;
    using Edge = DmamuxV1Generator<SimDmaChip, 0>;
    for (const uint32_t held : {1u, 2u, 3u, 4u}) {
        power({}, {}, &Suite::overrun_isr);
        Dma::bus_clock(true);
        REQUIRE(Edge::configure(5, DmaMuxEdge::rising));
        Edge::enable(true);
        SimBus::advance(10);
        for (unsigned i = 0; i < 2u; ++i) {   // the second edge finds the first one's request standing
            SimDmaChip::mux().input(5, true);
            SimBus::advance(held);
            SimDmaChip::mux().input(5, false);
            SimBus::advance(10);
        }
        CHECK_MESSAGE(Edge::overrun() == (held > 2u), "held for ", held);
        CHECK(joined(SimBus::take_breaches()) == "");
    }
}

TEST_CASE("the model reports the rules broken by hand") {
    using Ccr = DmamuxV1Regs::Ccr;
    using Rgcr = DmamuxV1Regs::Rgcr;
    using Dma = BdmaV1<SimDmaChip, 1>;
    power({}, {}, &Suite::overrun_isr);
    auto& r = DmamuxV1<SimDmaChip>::regs();
    const auto broken = [] { return !SimBus::take_breaches().empty(); };
    (void)static_cast<uint32_t>(r.CCR[0]);
    CHECK(broken());   // no controller is clocked, so neither is it
    Dma::bus_clock(true);
    r.CCR[0] = Ccr::dmareq_id.of(1);
    CHECK_FALSE(broken());
    r.CCR[0] = Ccr::dmareq_id.of(99);
    CHECK(broken());   // nothing makes request 99
    r.CCR[0] = Ccr::dmareq_id.of(1) | Ccr::spol.of(1);
    CHECK(broken());
    r.CCR[0] = Ccr::dmareq_id.of(1) | Ccr::spol.of(1) | Ccr::se;
    CHECK_FALSE(broken());
    r.CCR[0] = Ccr::dmareq_id.of(1) | Ccr::spol.of(1) | Ccr::se | Ccr::nbreq.of(4);
    CHECK(broken());
    r.CCR[8] = 0;   // the hole in this part's numbering
    CHECK(broken());
    r.RGCR[0] = Rgcr::gnbreq.of(3) | Rgcr::ge;
    CHECK_FALSE(broken());
    r.RGCR[0] = Rgcr::gnbreq.of(4) | Rgcr::ge;
    CHECK(broken());

    // One request on two channels that are enabled together.
    static uint8_t cell[2];
    r.CCR[0] = 0;
    r.CCR[0] = Ccr::dmareq_id.of(2);
    r.CCR[1] = Ccr::dmareq_id.of(2);
    (void)SimBus::take_breaches();
    using One = BdmaV1Channel<SimDmaChip, 1, 1>;
    using Two = BdmaV1Channel<SimDmaChip, 1, 2>;
    CHECK(One::load({.peripheral = &cell[0], .memory = &cell[1], .count = 1}));
    CHECK_FALSE(broken());
    CHECK(Two::load({.peripheral = &cell[0], .memory = &cell[1], .count = 1}));
    CHECK(broken());
    r.CCR[1] = Ccr::dmareq_id.of(3);
    CHECK(broken());   // its DMA channel is enabled
}
