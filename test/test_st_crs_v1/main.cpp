// The suite of ST's clock recovery system, version 1
// (test/st/crs_v1_suite.hpp), on the block's model
// (brio/host/sim_crs_v1.hpp): the letters a board runs, under cores of several
// speeds and with oscillators at the edges of their data sheets, once for each
// width of TRIM. The driver must break no rule of the manual on the way: the
// model lists each one broken (SimBus::breaches()).

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <array>
#include <string>

#include "host/sim_crs_v1.hpp"
#include "st/regs/crs_v1t6.hpp"
#include "../st/crs_v1_suite.hpp"
#include "../st/sim_bench.hpp"
#include "../st/sim_orders.hpp"

using namespace brio;

namespace {

using SimCrsT6 = SimCrsOf<CrsV1t6Regs, 2500>;

template <typename C>
struct Desk {
    using Chip = C;
    using Clock = SimClock<Chip::hclk_hz>;

    static constexpr CrsSync source = CrsSync::lse;
    static constexpr uint32_t source_hz = 32'768;
    static constexpr uint8_t source_divider = 5;
    static inline bool has_source = true;
    static bool start_source() {
        Chip::model().reference(source, has_source ? source_hz : 0);
        return has_source;
    }
    static bool oscillator(bool on) {
        Chip::model().oscillator(on);
        return true;
    }
    static constexpr uint32_t oscillator_ppm = 45'000;
    /// The boards': 64 steps of the seven-bit TRIM cover 6 % at least (DS13560
    /// table 45), 32 of the six-bit one 4.70 % (DS14258 table 44).
    static constexpr uint32_t step_min_ppm = CrsV1<Chip>::trim_max == 63u ? 1468 : 937;
    static constexpr uint32_t hclk_ppm = 0;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::advance(64); }   // a microsecond: the letters wait for milliseconds

    using Console = SimConsole;
    static inline SimBench bench{};
};

/// An oscillator, and the core that watches it.
struct Case {
    const char* name;
    double error_ppm;
    double step_ppm;   // of the largest the chip may have
    uint32_t wobble;
    SimPace pace;
};
constexpr std::array<Case, 5> cases{{
    {"exact", 0, 0.6, 0, {.access = 1}},
    {"slow, small steps", -44'500, 0.62, 28, {.access = 8, .jitter = 3, .seed = 11}},
    {"fast, large steps", 44'500, 1.0, 28, {.access = 24, .jitter = 12, .seed = 5}},
    {"a little slow", -3'100, 0.7, 30, {.access = 200, .jitter = 50, .seed = 3}},
    {"a little fast", 6'200, 0.8, 0, {.access = 2}},
}};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename C>
void power(const Case& c) {
    C::power(c.pace);
    C::model().error_ppm(c.error_ppm);
    C::model().step_ppm(c.step_ppm * C::trim_step_max_ppm);
    C::model().wobble(c.wobble);
}

template <typename C>
void suite() {
    using D = Desk<C>;
    if (D::bench.letters().empty()) {
        CrsV1Suite<D>::letters();
    }
    for (const SimLetter& l : D::bench.letters()) {
        for (const Case& c : cases) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", " + c.name;
            SUBCASE(name.c_str()) {
                power<C>(c);
                const SimScore s = D::bench.run(l);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass > 0u);
                CHECK(s.skipped == 0u);
                const auto broken = SimBus::take_breaches();
                INFO("breaches:\n" << joined(broken));
                CHECK(broken.empty());
            }
        }
    }
}

template <typename C>
void run_orders() {
    using D = Desk<C>;
    if (D::bench.letters().empty()) {
        CrsV1Suite<D>::letters();
    }
    CHECK(letter_orders(D::bench, [] { power<C>(cases[1]); }) == "");
}

/// Letter `d` with the smallest step the desk allows for, from oscillators all
/// over the data sheet's range, so that the loop stops at every distance from
/// the reference.
template <typename C>
void least_step() {
    using D = Desk<C>;
    if (D::bench.letters().empty()) {
        CrsV1Suite<D>::letters();
    }
    for (int32_t error = -44'750; error <= 44'750; error += 5'000) {
        for (const uint32_t wobble : {0u, crs_usb_noise_ticks}) {
            C::power({.access = 8, .jitter = 3, .seed = 7});
            C::model().error_ppm(error);
            C::model().step_ppm(D::step_min_ppm);
            C::model().wobble(wobble);
            const SimScore s = D::bench.run(D::bench.letters().at(3));
            INFO("oscillator " << error << " ppm off, wobble " << wobble << "\n" << s.text);
            CHECK(s.fail == 0u);
            CHECK(SimBus::take_breaches().empty());
        }
    }
}

} // namespace

TEST_CASE("the letters in any order") { run_orders<SimCrs>(); }
TEST_CASE("the letters in any order, TRIM of six bits") { run_orders<SimCrsT6>(); }
TEST_CASE("the loop with the smallest steps") { least_step<SimCrs>(); }
TEST_CASE("the loop with the smallest steps, TRIM of six bits") { least_step<SimCrsT6>(); }

TEST_CASE("the suite of the CRS, version 1") { suite<SimCrs>(); }
TEST_CASE("the suite of the CRS, version 1, TRIM of six bits") { suite<SimCrsT6>(); }

TEST_CASE("no reference: the letters that need it skip themselves") {
    using D = Desk<SimCrs>;
    if (D::bench.letters().empty()) {
        CrsV1Suite<D>::letters();
    }
    D::has_source = false;
    uint32_t skipped = 0;
    for (const SimLetter& l : D::bench.letters()) {
        power<SimCrs>(cases[0]);
        const SimScore s = D::bench.run(l);
        CHECK(s.fail == 0u);
        skipped += s.skipped;
    }
    D::has_source = true;
    CHECK(skipped == 4u);
    (void)SimBus::take_breaches();
}

TEST_CASE("start({}) and a USB host: from the worst oscillator to full speed's quarter of a per cent") {
    using Crs = CrsV1<SimCrs>;
    for (const double error : {-44'000.0, 44'000.0}) {
        SimCrs::power({.access = 2});
        auto& m = SimCrs::model();
        m.oscillator(true);
        m.error_ppm(error);
        m.reference(CrsSync::usb_sof, 1000);
        REQUIRE(Crs::start({}));
        for (uint32_t ms = 0; ms < 60u; ++ms) {   // 40 steps of 0.11 %, one or two a frame
            SimBus::advance(SimCrs::hclk_hz / 1000u);
            if (ms == 50u) {
                Crs::clear();
            }
        }
        CHECK(m.hz() > 48e6 * 0.9975);
        CHECK(m.hz() < 48e6 * 1.0025);
        CHECK(Crs::status().sync_ok);
        CHECK(!Crs::status().error);
        CHECK(Crs::error_ppm() == doctest::Approx((m.hz() / 48e6 - 1.0) * 1e6).epsilon(0.05));
        CHECK(SimBus::take_breaches().empty());
    }
}

TEST_CASE("the numbers of 12.4.6") {
    CHECK(crs_reload_for(1000) == 47'999);
    CHECK(crs_reload_for(1024) == 46'874);
    CHECK(crs_reload_for(32'768) == 1464);
    CHECK(crs_felim_for(48'000, 1400) == 34);   // the reset value's step, 0.14 %
    CHECK(crs_felim_for(48'000, 1750) == 42);
    CHECK(crs_usb_felim_for(2500) == 90);
    CHECK(crs_usb_felim_for(1800) == 74);
}

TEST_CASE("SYNCSRC's codes, and an error past 32 bits of millionths of a tick") {
    CHECK(static_cast<uint32_t>(CrsSync::pad) == 0u);
    CHECK(static_cast<uint32_t>(CrsSync::lse) == 1u);
    CHECK(static_cast<uint32_t>(CrsSync::usb_sof) == 2u);
    using Crs = CrsV1<SimCrs>;
    SimCrs::power({.access = 2});
    auto& m = SimCrs::model();
    m.oscillator(true);
    m.reference(CrsSync::usb_sof, 1000);
    REQUIRE(Crs::start({.reload = 39'999, .autotrim = false}));   // 48000 ticks come where 40000 are asked for
    SimBus::advance(SimCrs::hclk_hz / 100u);
    CHECK(Crs::status().sync_warn);
    CHECK(Crs::error_ppm(40'000) == doctest::Approx((m.hz() / 40e6 - 1.0) * 1e6).epsilon(0.001));
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a clean clear: no other flag than what came after it") {
    using Crs = CrsV1<SimCrs>;
    SimCrs::power({.access = 2});
    auto& m = SimCrs::model();
    m.oscillator(true);
    m.reference(CrsSync::usb_sof, 1000);
    REQUIRE(Crs::start({}));
    SimBus::advance(SimCrs::hclk_hz / 100u);
    Crs::clear();
    const CrsStatus s = Crs::status();
    CHECK(!s.sync_ok);
    CHECK(!s.expected);
    CHECK(SimBus::take_breaches().empty());
}
