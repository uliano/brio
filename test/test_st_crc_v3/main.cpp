// The suite of ST's CRC calculation unit, version 3
// (test/st/crc_v3_suite.hpp), on the unit's model (brio/host/sim_crc_v3.hpp):
// the letters a board runs, under cores of several speeds, on a part without
// the swaps and on one with them. The driver must break no rule of the manual
// on the way: the model lists each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage: how many accesses a stream takes,
// and that the model itself objects to what the manual forbids.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <string>

#include "host/sim_crc_v3.hpp"
#include "../st/crc_v3_suite.hpp"
#include "../st/sim_bench.hpp"
#include "../st/sim_orders.hpp"
#include "util/crc.hpp"

using namespace brio;

namespace {

template <bool swaps>
struct SimDesk {
    using Chip = SimCrc<swaps>;
    using Clock = SimClock<64'000'000>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    using Console = SimConsole;
    static inline SimBench bench{};

    static void power(const SimPace& pace) { Chip::power(pace); }
    /// A copy channel, two cycles a beat, beside the core.
    static bool feed_by_dma(volatile void* to, const void* from, uint32_t bytes, uint8_t beat) {
        const auto* p = static_cast<const uint8_t*>(from);
        for (uint32_t at = 0; at < bytes; at += beat) {
            uint32_t value = 0;
            std::memcpy(&value, p + at, beat);
            SimBus::advance(2);
            SimBus::dma_write(to, value, beat, at + beat == bytes);
        }
        return true;
    }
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

template <bool swaps>
void run_suite() {
    using Desk = SimDesk<swaps>;
    if (Desk::bench.letters().empty()) {
        CrcV3Suite<Desk>::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        for (const SimPace& pace : paces) {
            const std::string name =
                std::string("[") + l.key + "] " + l.title + ", " + std::to_string(pace.access) + " cycles an access";
            SUBCASE(name.c_str()) {
                Desk::power(pace);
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

using Desk = SimDesk<false>;
using Unit = CrcV3<Desk::Chip>;

template <bool swaps>
void run_orders() {
    using D = SimDesk<swaps>;
    if (D::bench.letters().empty()) {
        CrcV3Suite<D>::letters();
    }
    CHECK(letter_orders(D::bench, [] { D::power(paces[1]); }) == "");
}

/// The example of docs/st/crc_v3.md, "How to use it": a little-endian run
/// that does not end on a word.
uint32_t run_and_rest(std::span<const uint32_t> words, std::span<const uint8_t> last_bytes) {
    using Crc = Unit;
    (void)Crc::configure({.reverse_in = CrcReverse::word});
    Crc::feed(words);
    CrcConfig rest = crc32_ieee_config;
    rest.init = Crc::value();
    (void)Crc::configure(rest);
    (void)Crc::feed(last_bytes);
    return crc32_ieee_finish(Crc::value());
}

uint32_t mirrored(uint32_t v, int bits) {
    uint32_t out = 0;
    for (int i = 0; i < bits; ++i) {
        out |= ((v >> i) & 1u) << (bits - 1 - i);
    }
    return out;
}

} // namespace

TEST_CASE("the suite of the CRC, version 3, on a part without the swaps") { run_suite<false>(); }
TEST_CASE("the suite of the CRC, version 3, on a part with them") { run_suite<true>(); }

TEST_CASE("the letters in any order, without the swaps") { run_orders<false>(); }
TEST_CASE("the letters in any order, with them") { run_orders<true>(); }

TEST_CASE("a run of little-endian words and its last bytes: the reflected CRC-32 of the stream") {
    alignas(4) std::array<uint8_t, 43> bytes{};
    for (size_t i = 0; i < bytes.size(); ++i) {
        bytes[i] = static_cast<uint8_t>(37u * i + 11u);
    }
    for (size_t n = 0; n <= bytes.size(); ++n) {
        std::array<uint32_t, 10> words{};
        std::memcpy(words.data(), bytes.data(), n / 4u * 4u);
        // util/crc.hpp's bitwise CRC-32 is not reflected: each byte is mirrored
        // on the way in and the result on the way out.
        uint32_t want = crc32_ethernet_init;
        for (size_t i = 0; i < n; ++i) {
            want = crc32_ethernet_byte(want, static_cast<uint8_t>(mirrored(bytes[i], 8)));
        }
        Desk::power({.access = 2});
        Unit::init();
        CHECK(run_and_rest(std::span(words).first(n / 4u), std::span<const uint8_t>(bytes).subspan(n / 4u * 4u, n % 4u)) ==
              (mirrored(want, 32) ^ 0xFFFF'FFFFu));
        CHECK(SimBus::take_breaches().empty());
    }
}

TEST_CASE("a stream takes the fewest stores its alignment allows (19.4.3)") {
    alignas(4) static std::array<uint8_t, 64> bytes{};
    for (size_t at = 0; at < 4u; ++at) {
        for (size_t n = 0; n <= 48u; ++n) {
            Desk::power({});
            Unit::init();
            const uint64_t before = SimBus::accesses();
            REQUIRE(Unit::feed(std::span<const uint8_t>(bytes.data() + at, n)));
            const size_t head = std::min((4u - at) % 4u, n);
            const auto& c = SimCrc<false>::model().counts();
            CHECK(c.words == (n - head) / 4u);
            CHECK(c.halves == 0u);
            CHECK(c.bytes == head + (n - head) % 4u);
            CHECK(SimBus::accesses() - before == c.words + c.bytes);   // and touches nothing else
        }
    }
}

TEST_CASE("the model objects to what the manual forbids") {
    Desk::power({});
    auto& r = Unit::regs();
    const auto one_breach = [] { return SimBus::take_breaches().size() == 1u; };

    r.DR = 1u;
    CHECK(one_breach());   // the gate is closed
    Unit::init();
    r.POL = 0x04C1'1DB6u;
    r.DR = 1u;
    CHECK(one_breach());   // an even polynomial
    r.POL = 0x04C1'1DB7u;
    CHECK(one_breach());   // moved during the calculation that store began
    r.DR = 1u;
    r.CR = CrcV3Regs::Cr::polysize.of(1);
    CHECK(one_breach());   // its size moved during one
    touch(r.DR);
    r.DR = 1u;
    CHECK(one_breach());   // wider than its size
    touch(r.DR);
    r.CR = CrcV3Regs::Cr::rtype_in;
    CHECK(one_breach());   // a bit this part has not got
    r.CR = CrcV3Regs::Cr::rev_in.of(2);
    store8(r.DR, 1u);
    CHECK(one_breach());   // narrower than the reversal
    store8(r.IDR, 1u);
    CHECK(one_breach());   // a narrow access to another register
}
