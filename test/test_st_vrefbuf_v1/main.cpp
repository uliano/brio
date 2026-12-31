// The suite of ST's voltage reference buffer, versions 1, 2b and 2a2
// (test/st/vrefbuf_v1_suite.hpp), on the block's model
// (brio/host/sim_vrefbuf_v1.hpp): the letters a board runs, under cores of
// several speeds, once for each form of the registers, on a board that leaves
// VREF+ free and on one that ties it. The driver must break no rule of the
// manual on the way: the model lists each one broken (SimBus::breaches()), a
// buffer turned on where the pin is tied first of all.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <array>
#include <string>

#include "host/sim_vrefbuf_v1.hpp"
#include "st/regs/vrefbuf_v2a2.hpp"
#include "st/regs/vrefbuf_v2b.hpp"
#include "../st/sim_bench.hpp"
#include "../st/sim_orders.hpp"
#include "../st/vrefbuf_v1_suite.hpp"

using namespace brio;

namespace {

template <typename R, VrefPlus board_pin>
struct Desk {
    using Chip = SimVrefbufOf<R>;
    using Unit = VrefbufV1<Chip>;
    using Clock = SimClock<Chip::hclk_hz>;

    static constexpr VrefPlus vref_plus = board_pin;
    static bool enable(typename Unit::Scale s) { return Unit::template enable<vref_plus>(s); }
    static void hold() { Unit::template hold<vref_plus>(); }
    static constexpr uint32_t start_us = 540;   // the model's 500, and nine accesses of the slowest core, 250 cycles each

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    using Console = SimConsole;
    static inline SimBench bench{};
};

constexpr std::array<SimPace, 4> paces{{{.access = 1},
                                        {.access = 8, .jitter = 3, .latency = 6, .seed = 11},
                                        {.access = 24, .jitter = 12, .latency = 40, .seed = 5},
                                        {.access = 200, .jitter = 50, .seed = 3}}};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename D>
void suite() {
    constexpr bool tied = D::vref_plus == VrefPlus::tied_to_vdda;
    if (D::bench.letters().empty()) {
        VrefbufV1Suite<D>::letters();
    }
    for (const SimLetter& l : D::bench.letters()) {
        for (const SimPace& pace : paces) {
            const std::string name =
                std::string("[") + l.key + "] " + l.title + ", " + std::to_string(pace.access) + " cycles an access";
            SUBCASE(name.c_str()) {
                D::Chip::power(pace);
                D::Chip::model().tied(tied);
                const SimScore s = D::bench.run(l);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.skipped == (tied && l.key != 'a' ? 1u : 0u));
                CHECK(s.pass + s.skipped > 0u);
                const auto broken = SimBus::take_breaches();
                INFO("breaches:\n" << joined(broken));
                CHECK(broken.empty());
            }
        }
    }
}

template <typename D>
void run_orders() {
    if (D::bench.letters().empty()) {
        VrefbufV1Suite<D>::letters();
    }
    CHECK(letter_orders(D::bench, [] {
        D::Chip::power(paces[1]);
        D::Chip::model().tied(D::vref_plus == VrefPlus::tied_to_vdda);
    }) == "");
}

template <typename R>
void levels() {
    using D = Desk<R, VrefPlus::free>;
    using Unit = typename D::Unit;
    using Scale = typename Unit::Scale;
    auto& m = D::Chip::model();
    D::Chip::power({.access = 2});
    CHECK(!Unit::bus_clock());
    Unit::init();
    CHECK(Unit::bus_clock());
    CHECK(Unit::trim() == 0x1D);
    CHECK(Unit::select_scale(Scale::second));
    CHECK(Unit::trim() == (R::Csr::vrs.lock != nullptr ? 0x22 : 0x1D));   // 23.3 and 31.4; the STM32G0's says reset alone
    CHECK(D::enable(Scale::second));
    CHECK(m.pin_mv() == 2500u);
    D::hold();
    CHECK(m.pin_mv() == 2500u);
    // The output is there: no read of VRR cannot see it, one can.
    CHECK(!Unit::template enable<VrefPlus::free>(Scale::second, 0));
    CHECK(Unit::template enable<VrefPlus::free>(Scale::second, 1));
    Unit::disable();
    CHECK(m.pin_mv() == 0u);
    // A code past the last level turns nothing on.
    CHECK(!Unit::template enable<VrefPlus::free>(static_cast<Scale>(D::Chip::scales), 50));
    CHECK(!Unit::enabled());
    struct ByField : Unit {   // the verb of a family whose board gives its word to enable() alone
        static bool hold() { return Unit::let_go_if_on(); }
    };
    const uint32_t off = Unit::regs().CSR;
    CHECK(!ByField::hold());
    CHECK(Unit::regs().CSR == off);
    CHECK(D::enable(Scale::second));
    CHECK(ByField::hold());
    CHECK(Unit::enabled());
    CHECK(Unit::high_impedance());
    Unit::disable();
    D::hold();   // from off too: ENVR and HIZ both
    CHECK(Unit::enabled());
    CHECK(Unit::high_impedance());
    Unit::disable();

    // An output that never gets there: false, still driving, and disable().
    m.never_ready(true);
    CHECK(!Unit::template enable<VrefPlus::free>(Scale::first, 50));
    CHECK(Unit::enabled());
    CHECK(!Unit::ready());
    Unit::disable();
    CHECK(Unit::external());

    // The wait is counted in reads.
    const uint64_t before = SimBus::accesses();
    CHECK(!Unit::template enable<VrefPlus::free>(Scale::first, 50));
    const uint64_t fifty = SimBus::accesses() - before;
    Unit::disable();
    const uint64_t again = SimBus::accesses();
    CHECK(!Unit::template enable<VrefPlus::free>(Scale::first, 51));
    CHECK(SimBus::accesses() - again == fifty + 1u);
    Unit::disable();
    CHECK(SimBus::take_breaches().empty());

    // Off and not an input: no verb leaves it so and the model lists the store,
    // but the read-backs tell it and select_scale() makes the pin an input.
    Unit::regs().CSR = 0u;
    CHECK(!Unit::external());
    CHECK(static_cast<uint8_t>(Unit::reference()) == 0u);
    (void)SimBus::take_breaches();
    CHECK(Unit::select_scale(Scale::first));
    CHECK(Unit::external());
    CHECK(SimBus::take_breaches().empty());
}

} // namespace

TEST_CASE("the suite of the VREFBUF, version 1") { suite<Desk<VrefbufV1Regs, VrefPlus::free>>(); }
TEST_CASE("the suite of the VREFBUF, version 2b") { suite<Desk<VrefbufV2bRegs, VrefPlus::free>>(); }
TEST_CASE("the suite of the VREFBUF, version 2a2") { suite<Desk<VrefbufV2a2Regs, VrefPlus::free>>(); }
TEST_CASE("a board that ties VREF+: the buffer stays off, version 1") {
    suite<Desk<VrefbufV1Regs, VrefPlus::tied_to_vdda>>();
}
TEST_CASE("a board that ties VREF+: the buffer stays off, version 2a2") {
    suite<Desk<VrefbufV2a2Regs, VrefPlus::tied_to_vdda>>();
}

TEST_CASE("the letters in any order, version 1") { run_orders<Desk<VrefbufV1Regs, VrefPlus::free>>(); }
TEST_CASE("the letters in any order, version 2b") { run_orders<Desk<VrefbufV2bRegs, VrefPlus::free>>(); }
TEST_CASE("the letters in any order, version 2a2") { run_orders<Desk<VrefbufV2a2Regs, VrefPlus::free>>(); }
TEST_CASE("the letters in any order, a board that ties VREF+") {
    run_orders<Desk<VrefbufV2a2Regs, VrefPlus::tied_to_vdda>>();
}

TEST_CASE("the levels on the pin and the trims, version 1") { levels<VrefbufV1Regs>(); }
TEST_CASE("the levels on the pin and the trims, version 2b") { levels<VrefbufV2bRegs>(); }
TEST_CASE("the levels on the pin and the trims, version 2a2") { levels<VrefbufV2a2Regs>(); }

TEST_CASE("the model sees a buffer turned on against the supply") {
    using D = Desk<VrefbufV2a2Regs, VrefPlus::free>;   // the board's word is wrong
    D::Chip::power({.access = 2});
    D::Chip::model().tied(true);
    D::Unit::init();
    (void)D::enable(D::Unit::Scale::first);
    CHECK(!SimBus::take_breaches().empty());
}
