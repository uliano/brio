// The suite of ST's system window watchdog, versions 1 and 2
// (test/st/wwdg_v1_suite.hpp), on the block's model
// (brio/host/sim_wwdg_v1.hpp): the letters a board runs, the ones that reset
// it included, for each version, on cores of several speeds, with the bus
// clock at the core's rate and at a quarter of it, and with the prescaler
// found anywhere in its division. A letter must pass on all of them, and the
// driver must break no rule of the manual on the way: the model lists each
// one broken (SimBus::breaches()).
//
// After the suite, what no board can count: the register accesses of each
// verb.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>
#include <vector>

#include "host/sim_wwdg_v1.hpp"
#include "../st/sim_orders.hpp"
#include "../st/sim_reboot.hpp"
#include "../st/wwdg_v1_suite.hpp"

using namespace brio;

namespace {

template <typename Regs, uint32_t divider, bool gate_closes = true, bool stands = false>
struct Desk {
    using Chip = SimWwdg<Regs, gate_closes, stands>;
    using Clock = SimClock<64'000'000>;
    static constexpr uint32_t bus_divider = divider;
    static constexpr uint32_t bus_hz = Clock::hz / divider;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static void drain() {}
    static void enable(uint8_t line) { SimBus::enable(line); }
    static void disable(uint8_t line) { SimBus::disable(line); }

    using Console = SimConsole;
    static inline SimRebootBench bench{};
    static volatile RebootToken& token() { return SimReboot::token; }
    static StReset ended_by() { return SimReboot::ended_by(); }
};

struct Core {
    const char* name;
    SimPace pace;
    SimWwdgPace watchdog;
};
constexpr Core cores[] = {
    {"a register every 4 cycles", {.access = 4}, {}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, {.phase = 300'000}},
    {"the same, and a divider that finishes its last turn", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567},
     {.phase = 13'000, .finishes = true}},
    {"slow", {.access = 60, .jitter = 20, .latency = 40, .seed = 5}, {.phase = 4095}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename D>
void suite() {
    using Suite = WwdgV1Suite<D>;
    using Chip = typename D::Chip;
    if (D::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimLetter& l : D::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                SimWwdgPace watchdog = core.watchdog;
                watchdog.bus_divider = D::bus_divider;
                Chip::reset(core.pace, watchdog);
                Chip::block.on_reset = [](const SimWwdgReset&) { SimReboot::bite(StReset::window); };
                SimBus::handler(Chip::irq(), &Suite::isr);
                const SimScore s = SimReboot::run_letter(D::bench, l, &Suite::resume);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass > 0u);
                CHECK(s.skipped == 0u);
                CHECK(SimReboot::resets == (l.key == 't' ? 2u : l.key == 'w' || l.key == 'f' ? 1u : 0u));
                const auto broken = SimBus::take_breaches();
                INFO("breaches:\n" << joined(broken));
                CHECK(broken.empty());
            }
        }
    }
}

} // namespace

TEST_CASE("the suite on the model of version 1, its bus at a quarter of the core's clock") { suite<Desk<WwdgV1Regs, 4>>(); }
TEST_CASE("the suite on the model of version 2") { suite<Desk<WwdgV2Regs, 1>>(); }
TEST_CASE("the suite on the model of version 2, its clock gate closed by a reset alone") {
    suite<Desk<WwdgV2Regs, 1, false>>();
}

TEST_CASE("the suite on the model of version 1 as WCH builds it: the counter waits for the start") {
    suite<Desk<WwdgV1Regs, 1, true, true>>();
}
TEST_CASE("the same, its bus at half the core's clock") { suite<Desk<WwdgV1Regs, 2, true, true>>(); }

namespace {
/// A chip whose table says that software closes the gate, where silicon lets a
/// reset alone do it.
struct WrongTable : SimWwdg<WwdgV2Regs, false> {
    static constexpr bool gate_closes = true;
};
struct WrongDesk : Desk<WwdgV2Regs, 1, false> {
    using Chip = WrongTable;
    static inline SimRebootBench bench{};
};
} // namespace

TEST_CASE("a table wrong about its clock gate fails letters a and b") {
    using Suite = WwdgV1Suite<WrongDesk>;
    Suite::letters();
    for (const size_t at : {size_t{0}, size_t{1}}) {
        WrongTable::reset(cores[1].pace, cores[1].watchdog);
        const SimScore s = SimReboot::run_letter(WrongDesk::bench, WrongDesk::bench.letters().at(at), &Suite::resume);
        INFO(s.text);
        CHECK(s.fail == 1u);
        CHECK(s.text.contains(at == 0u ? "FAIL  the gate closes" : "FAIL  a refused one leaves it closed"));
    }
}

TEST_CASE("the letters of z in every order, on a counter that runs and on one that waits for the start") {
    const auto orders = []<typename D>(D) {
        using Suite = WwdgV1Suite<D>;
        if (D::bench.letters().empty()) {
            Suite::letters();
        }
        return letter_orders(
            D::bench,
            [] {
                SimWwdgPace watchdog = cores[1].watchdog;
                watchdog.bus_divider = D::bus_divider;
                D::Chip::reset(cores[1].pace, watchdog);
                D::Chip::block.on_reset = [](const SimWwdgReset&) { SimBus::breach("the board was reset"); };
                SimBus::handler(D::Chip::irq(), &Suite::isr);
                Suite::resume();
            },
            "twf");
    };
    CHECK(orders(Desk<WwdgV2Regs, 1>{}) == "");
    CHECK(orders(Desk<WwdgV1Regs, 2, true, true>{}) == "");
}

TEST_CASE("the letters as a board is given them, z twice, with no power cycle in between") {
    using D = Desk<WwdgV2Regs, 1, false>;
    using Suite = WwdgV1Suite<D>;
    if (D::bench.letters().empty()) {
        Suite::letters();
    }
    D::Chip::reset(cores[1].pace, cores[1].watchdog);
    D::Chip::block.on_reset = [](const SimWwdgReset&) { SimReboot::bite(StReset::window); };
    SimBus::handler(D::Chip::irq(), &Suite::isr);
    SimBoot found = SimBoot::fresh;
    unsigned skipped = 0;
    for (const char key : std::string("abcdeghabcdeghtwf")) {
        for (const SimLetter& l : D::bench.letters()) {
            if (l.key == key) {
                const SimScore s = SimReboot::run_letter(D::bench, l, &Suite::resume, found);
                found = SimBoot::running;
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass > 0u);
                skipped += s.skipped;
            }
        }
    }
    CHECK(skipped == 1u);   // the reset values, by the second letter a
    CHECK(SimBus::take_breaches().empty());
}

// =============================================================================
// What no board shows
// =============================================================================

namespace {

template <typename R>
struct Machine {
    using Chip = SimWwdg<R>;
    using Wdg = WwdgV1<Chip>;
    static void power() {
        Chip::reset({.access = 8});
        Chip::block.gate(true);
    }
    static uint64_t accesses(void (*fn)()) {
        const uint64_t before = SimBus::accesses();
        fn();
        return SimBus::accesses() - before;
    }
};
using V1 = Machine<WwdgV1Regs>;
using V2 = Machine<WwdgV2Regs>;

} // namespace

TEST_CASE_TEMPLATE("the verbs of a program's loop are one store each, and a refused setting none", M, V1, V2) {
    M::power();
    CHECK(M::accesses([] { M::Wdg::refresh(); }) == 1u);
    CHECK(M::accesses([] { M::Wdg::clear_flag(); }) == 1u);
    CHECK(M::accesses([] { CHECK_FALSE(M::Wdg::isr()); }) == 1u);
    CHECK(M::accesses([] { CHECK(M::Wdg::template configure<typename M::Wdg::Config{.window = 0x50}>()); }) == 1u);
    CHECK(M::accesses([] { CHECK_FALSE(M::Wdg::configure({.window = 0x20})); }) == 0u);
    CHECK(M::accesses([] { M::Wdg::start(0x7F); }) == 1u);
    CHECK(M::Wdg::window() == 0x50u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE_TEMPLATE("each way to the reset is told apart", M, V1, V2) {
    M::power();
    M::Wdg::force_reset();
    REQUIRE(M::Chip::block.resets().size() == 1u);
    CHECK(M::Chip::block.resets().front().cause == SimWwdgCause::asked);

    M::power();
    CHECK(M::Wdg::configure({.window = 0x50}));
    M::Wdg::start();
    M::Wdg::refresh();
    REQUIRE(M::Chip::block.resets().size() == 1u);
    CHECK(M::Chip::block.resets().front().cause == SimWwdgCause::window);

    M::power();
    M::Wdg::start();
    SimBus::advance(65u * 4096u);
    REQUIRE(M::Chip::block.resets().size() == 1u);
    CHECK(M::Chip::block.resets().front().cause == SimWwdgCause::timeout);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the clock gate: closed by software where the table says so, and by a reset everywhere") {
    using Open = SimWwdg<WwdgV2Regs, false>;
    V2::power();
    V2::Wdg::bus_clock(false);
    CHECK_FALSE(V2::Wdg::bus_clock());
    Open::reset({});
    WwdgV1<Open>::bus_clock(true);
    WwdgV1<Open>::bus_clock(false);
    CHECK(WwdgV1<Open>::bus_clock());
    WwdgV1<Open>::force_reset();
    CHECK_FALSE(WwdgV1<Open>::bus_clock());
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE_TEMPLATE("configure() and start() open the clock gate, and a refused setting does not", Table, SimWwdg<WwdgV1Regs>,
                   SimWwdg<WwdgV2Regs>, SimWwdg<WwdgV2Regs, false>, SimWwdg<WwdgV1Regs, true, true>) {
    using Wdg = WwdgV1<Table>;
    Table::reset({});
    CHECK_FALSE(Wdg::configure({.window = 0x20}));
    CHECK_FALSE(Wdg::bus_clock());
    CHECK(Wdg::configure({.window = 0x50}));
    CHECK(Wdg::bus_clock());
    CHECK(Wdg::window() == 0x50u);
    // Nothing but start(): the reset setting, and a watchdog that bites.
    Table::reset({});
    Wdg::start();
    CHECK(Wdg::bus_clock());
    CHECK(Wdg::enabled());
    SimBus::advance(65u * 4096u);
    REQUIRE(Table::block.resets().size() == 1u);
    CHECK(Table::block.resets().front().cause == SimWwdgCause::timeout);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE_TEMPLATE("an access through the closed gate is reported", M, V1, V2) {
    M::Chip::reset({});
    CHECK_FALSE(M::Wdg::enabled());
    CHECK(SimBus::take_breaches().size() == 1u);
    M::Wdg::force_reset();
    CHECK(SimBus::take_breaches().size() == 1u);
    CHECK(M::Chip::block.resets().empty());
}
