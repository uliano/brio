// The suite of ST's CRC calculation unit, version 1
// (test/st/crc_v1_suite.hpp), on the unit's model (brio/host/sim_crc_v1.hpp):
// the letters a board runs, under cores of several speeds. The driver must
// break no rule of the manual on the way: the model lists each one broken
// (SimBus::breaches()).
//
// After the suite, what no board can stage: a reset that never lands.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <array>
#include <string>

#include "host/sim_crc_v1.hpp"
#include "../st/crc_v1_suite.hpp"
#include "../st/sim_bench.hpp"
#include "../st/sim_orders.hpp"

using namespace brio;

namespace {

template <typename Table>
struct Desk {
    using Chip = Table;
    using Clock = SimClock<64'000'000>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    using Console = SimConsole;
    static inline SimBench bench{};
};
using Unit = CrcV1<SimCrcFixed>;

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

} // namespace

TEST_CASE_TEMPLATE("the suite of the CRC, version 1, on the model", Table, SimCrcFixed, SimCrcNoLine) {
    using D = Desk<Table>;
    if (D::bench.letters().empty()) {
        CrcV1Suite<D>::letters();
    }
    for (const SimLetter& l : D::bench.letters()) {
        for (const SimPace& pace : paces) {
            const std::string name =
                std::string("[") + l.key + "] " + l.title + ", " + std::to_string(pace.access) + " cycles an access";
            SUBCASE(name.c_str()) {
                Table::power(pace);
                const SimScore s = D::bench.run(l);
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

TEST_CASE_TEMPLATE("the letters in any order", Table, SimCrcFixed, SimCrcNoLine) {
    using D = Desk<Table>;
    if (D::bench.letters().empty()) {
        CrcV1Suite<D>::letters();
    }
    CHECK(letter_orders(D::bench, [] { Table::power(paces[1]); }) == "");
}

TEST_CASE("compute_bytes() is the checksum of the bytes, whatever stood before") {
    SimCrcFixed::power({.access = 1});
    Unit::init();
    Unit::feed(0x1234'5678u);
    static constexpr uint8_t bytes[8] = {0x31, 0x00, 0xFF, 0x80, 0x01, 0x7E, 0xA5, 0x5A};
    CHECK(Unit::compute_bytes(bytes) == crc32_ethernet_bytes(bytes, 8));
}

TEST_CASE("reset() counts the reads it waited, and gives up at its bound") {
    // One cycle an access: the store at t, the reads at t + 1, t + 2 and on.
    // A reset that lands at t + n shows at the n-th read, after n - 1 extra ones.
    for (uint8_t landing = 1; landing <= 12u; ++landing) {
        SimCrcFixed::power({.access = 1});
        Unit::init();
        Unit::feed(0x1234'5678u);
        SimCrcFixed::model().landing = landing;
        const uint8_t expected = landing <= Unit::reset_spins ? static_cast<uint8_t>(landing - 1u) : Unit::reset_spins;
        CHECK(Unit::reset() == expected);
    }
}

TEST_CASE("the model objects to what the manual forbids") {
    SimCrcFixed::power({.access = 1});
    auto& r = Unit::regs();
    const auto one_breach = [] { return SimBus::take_breaches().size() == 1u; };

    r.DR = 1u;
    CHECK(one_breach());   // the gate is closed
    Unit::init();
    store8(r.DR, 1u);
    CHECK(one_breach());   // narrower than a word
    r.CR = CrcV1Regs::Cr::reset;
    r.DR = 1u;
    CHECK(one_breach());   // fed while the reset lands
    r.CR = 2u;
    CHECK(one_breach());   // a reserved bit
}
