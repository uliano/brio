// The suite of ST's random number generator, version 3
// (test/st/rng_v3_suite.hpp), on the generator's model
// (brio/host/sim_rng_v3.hpp): the letters a board runs, under cores of several
// speeds. The driver must break no rule of the manual on the way: the model
// lists each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage: a zero word, a seed error at every
// instant of a program that reads, one raised between the handler's read of
// the status and its store, a CONDRST that never falls, a clock that does not
// start.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <array>
#include <span>
#include <string>

#include "host/sim_rng_v3.hpp"
#include "../st/rng_v3_suite.hpp"
#include "../st/sim_bench.hpp"
#include "../st/sim_orders.hpp"

using namespace brio;

namespace {

struct Desk {
    using Chip = SimRng;
    using Clock = SimClock<64'000'000>;
    static constexpr uint32_t rng_hz = 12'800'000;   // five cycles of HCLK
    static constexpr uint32_t rng_tolerance = 0;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    static void slow_clock(bool on) { (void)Chip::kernel_clock(on ? Chip::Source::slow : Chip::Source::usual); }

    using Console = SimConsole;
    static inline SimBench bench{};
};

using Suite = RngV3Suite<Desk>;
using Rng = RngV3<SimRng>;
using Source = SimRng::Source;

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

constexpr SimClock<64'000'000> clock_64;

} // namespace

TEST_CASE("the suite of the RNG, version 3") {
    if (Desk::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        for (const SimPace& pace : paces) {
            const std::string name =
                std::string("[") + l.key + "] " + l.title + ", " + std::to_string(pace.access) + " cycles an access";
            SUBCASE(name.c_str()) {
                SimRng::power(pace);
                SimBus::handler(SimRng::line, [] { Suite::isr(); });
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

TEST_CASE("the letters in any order") {
    if (Desk::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimPace& pace : {paces[0], paces[2]}) {
        CHECK(letter_orders(Desk::bench, [&pace] {
            SimRng::power(pace);
            SimBus::handler(SimRng::line, [] { Suite::isr(); });
        }) == "");
    }
}

TEST_CASE("what the manual leaves open: one more set after the stop, SECS falling with SEIS") {
    if (Desk::bench.letters().empty()) {
        Suite::letters();
    }
    for (const bool other : {false, true}) {
        SimRng::power({.access = 8});
        SimRng::model().raw_bits_left(other);
        const SimScore d = Desk::bench.run(Desk::bench.letters().at(3));
        INFO(d.text);
        CHECK(d.fail == 0u);
        CHECK(d.text.contains(other ? "12 words came" : "8 words came"));
        SimRng::power({.access = 8});
        SimBus::handler(SimRng::line, [] { Suite::isr(); });
        SimRng::model().secs_falls_with_seis(other);
        const SimScore g = Desk::bench.run(Desk::bench.letters().at(6));
        INFO(g.text);
        CHECK(g.fail == 0u);
        CHECK(g.text.contains(other ? "SECS has fallen" : "SECS stands"));
        CHECK(SimBus::take_breaches().empty());
    }
}

TEST_CASE("a clock error that is over: CEIS rises once more at some times and not at others, and letter f takes both") {
    if (Desk::bench.letters().empty()) {
        Suite::letters();
    }
    for (const bool again : {false, true}) {
        for (const SimPace& pace : paces) {
            CAPTURE(again);
            CAPTURE(pace.access);
            SimRng::power(pace);
            SimBus::handler(SimRng::line, [] { Suite::isr(); });
            SimRng::model().clock_error_again(again);
            const SimScore f = Desk::bench.run(Desk::bench.letters().at(5));
            INFO(f.text);
            CHECK(f.fail == 0u);
            CHECK(f.text.contains(again ? "CEIS rose once more" : "CEIS stayed down once cleared"));
            CHECK(SimBus::take_breaches().empty());
        }
    }
}

TEST_CASE("after a clock error: clear_clock_error() twice at most, and recover() once") {
    for (const bool again : {false, true}) {
        for (const bool whole : {false, true}) {
            SimRng::power({.access = 4});
            REQUIRE(Rng::init(clock_64));
            SimRng::model().clock_error_again(again);
            std::array<uint32_t, 16> w{};
            (void)SimRng::kernel_clock(Source::slow);
            while (!Rng::clock_error()) {
                (void)Rng::read();
            }
            (void)SimRng::kernel_clock(Source::usual);
            CHECK(!Rng::clock_error());
            CHECK(Rng::fill_blocking(std::span(w).first(4)) < 4u);   // latched: no new set is begun
            CHECK(Rng::last_error() == RngError::clock_error);
            uint32_t refused = 0;
            if (whole) {
                CHECK(Rng::recover());
            } else {
                Rng::clear_clock_error();
            }
            while (Rng::fill_blocking(w) != w.size() && refused < 3u) {
                CHECK(Rng::last_error() == RngError::clock_error);
                CHECK(!Rng::clock_error());
                Rng::clear_clock_error();
                ++refused;
            }
            CHECK(refused == (again && !whole ? 1u : 0u));
            CHECK(SimBus::take_breaches().empty());
        }
    }
}

TEST_CASE("without the RNG clock CONDRST does not fall: configure() answers false, and right once the clock runs") {
    SimRng::power({.access = 4});
    Rng::bus_clock(true);
    CHECK(!Rng::configure(RngConfig::ais31, false, true, 0, 2'000));
    CHECK((Rng::regs().CR & RngV3Regs::Cr::condrst) != 0u);
    CHECK(!Rng::enabled());
    CHECK(!Rng::recover(2'000));
    CHECK(SimRng::start_source<Source::usual, void>());
    SimBus::advance(2u + 2u * 5u);
    CHECK((Rng::regs().CR & RngV3Regs::Cr::condrst) == 0u);
    CHECK(Rng::configure(RngConfig::ais31));
    CHECK(Rng::wait_ready());
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("a zero word is a seed error, and the run stops at it") {
    SimRng::power({.access = 2});
    REQUIRE(Rng::init(clock_64));
    std::array<uint32_t, 8> w{};
    REQUIRE(Rng::fill(std::span(w).first(2)) == 2u);
    SimRng::model().fail_between();
    CHECK(Rng::fill(w) == 0u);
    CHECK(Rng::last_error() == RngError::seed_error);
    CHECK(!Rng::read().has_value());   // the zero ended its set: SEIS is looked at again
    CHECK(Rng::last_error() == RngError::seed_error);
    CHECK(Rng::recover());
    CHECK(Rng::fill_blocking(w) == 8u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("after a seed error no word of the condemned buffers but the rest of the set") {
    uint32_t recovered = 0;
    for (uint32_t at = 0; at < 300u; ++at) {
        SimRng::power({.access = 3, .jitter = 2, .seed = at});
        REQUIRE(Rng::init(clock_64));
        const uint64_t bad = SimBus::now() + 37u * at;
        uint32_t condemned = 0;
        uint32_t since = 0;
        for (uint32_t taken = 0; taken < 60u;) {
            SimRng::model().bad_noise(SimBus::now() >= bad && SimBus::now() < bad + 4000u);
            if (const auto v = Rng::read()) {
                ++taken;
                if (SimRng::model().tainted(*v)) {
                    ++condemned;
                }
                CHECK(condemned <= 3u);   // no status read before them: 36.3.5's four to a status
            } else if (Rng::last_error() == RngError::seed_error) {
                since += Rng::recover(4'000) ? 1u : 0u;
            }
        }
        recovered += since;
    }
    CHECK(recovered >= 200u);
}

TEST_CASE("isr() clears what it reports and no more") {
    bool late = false;
    for (uint64_t at = 0; at < 24u; ++at) {
        // The clock error stands latched; the noise fails at some instant of the
        // handler's body. Whatever isr() did not report must still be there.
        SimRng::power({.access = 4});
        REQUIRE(Rng::init(clock_64));
        std::array<uint32_t, 8> w{};
        SimRng::model().bad_noise(true);
        (void)SimRng::kernel_clock(Source::slow);
        while (!Rng::clock_error()) {
            (void)Rng::read();
        }
        (void)SimRng::kernel_clock(Source::usual);
        SimBus::advance(1280u - 8u - at);   // a period, less the handler's first steps
        const auto e = Rng::isr();
        CHECK(e.clock_error);
        CHECK(!Rng::clock_error_flag());
        SimBus::advance(60);
        CHECK(Rng::seed_error_flag() != e.seed_error);
        late = late || !e.seed_error;
        (void)w;
    }
    CHECK(late);
}

TEST_CASE("SECS alone, and SEIS alone after the generator got over a seed error by itself, are refused") {
    SimRng::power({.access = 4});
    REQUIRE(Rng::init(clock_64));
    std::array<uint32_t, 8> w{};
    REQUIRE(Rng::fill_blocking(w) == 8u);
    SimRng::model().bad_noise(true);
    while (!Rng::seed_error()) {
        SimBus::advance(1'000);
        (void)Rng::fill(w);   // room, or nothing samples the noise
    }
    Rng::clear_seed_error();   // SECS alone, until the next startup test fails
    CHECK(Rng::seed_error());
    CHECK(!Rng::seed_error_flag());
    CHECK(Rng::fill(w) == 0u);
    CHECK(Rng::last_error() == RngError::seed_error);
    while (!Rng::seed_error_flag()) {
        SimBus::advance(1'000);
    }
    SimRng::model().bad_noise(false);
    while (Rng::seed_error() || !Rng::ready()) {
        SimBus::advance(1'000);
    }
    CHECK(Rng::seed_error_flag());
    CHECK(Rng::fill(w) == 0u);
    CHECK(Rng::last_error() == RngError::seed_error);
    CHECK(Rng::isr().seed_error);
    CHECK(!Rng::seed_error_flag());
    CHECK(Rng::fill(std::span<uint32_t>(w).first(4)) == 4u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("init() says when the generator does not come up") {
    SimRng::power({.access = 4});
    SimRng::source_starts = false;
    CHECK(!Rng::init(clock_64));
    CHECK(!Rng::bus_clock());   // nothing touched
    SimRng::source_starts = true;
    SimRng::model().bad_noise(true);
    CHECK(!Rng::init(clock_64, RngConfig::nist, 2'000));
    SimRng::model().bad_noise(false);
    SimRng::model().condrst_sticks(true);
    CHECK(!Rng::init(clock_64, RngConfig::nist, 2'000));
    CHECK(!Rng::configure(RngConfig::fast, false, true, 0, 2'000));
    CHECK(!Rng::recover(2'000));
    SimRng::model().condrst_sticks(false);
    CHECK(Rng::init(clock_64));
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the sampling clock is the one init() is asked for") {
    SimRng::power({.access = 4});
    REQUIRE(Rng::init<Source::other>(clock_64));
    CHECK(SimRng::kernel_clock() == Source::other);
    CHECK(Rng::kernel_clock() == Source::other);
    CHECK(Rng::kernel_clock(Source::usual));
    CHECK(SimRng::kernel_clock() == Source::usual);
}

TEST_CASE("the chapter's arithmetic") {
    CHECK(!rng_clock_ratio_ok(2'000'000, 64'000'000));   // 36.3.6: above it, not at it
    CHECK(rng_clock_ratio_ok(2'000'001, 64'000'000));
    CHECK(rng_clock_ratio_ok(300'000'000, 4'000'000'000));   // past 32 bits
    // 36.5 at 250 MHz and 48 MHz, and on both sides of its thresholds.
    CHECK(rng_cycles_per_four(RngConfig::nist, 250'000'000, 48'000'000) == 1333u);
    CHECK(rng_cycles_per_four(RngConfig::ais31, 76'799'999, 48'000'000) == 406u);
    CHECK(rng_cycles_per_four(RngConfig::ais31, 76'800'000, 48'000'000) == 409u);
    CHECK(rng_cycles_per_four(RngConfig::fast, 250'000'000, 48'000'000) == 203u);
    CHECK(rng_cycles_per_four(RngConfig::fast, 260'000'000, 40'000'000) == 208u);
}

TEST_CASE("a set costs one status read") {
    SimRng::power({.access = 1});
    REQUIRE(Rng::init(clock_64));
    SimBus::advance(20'000);
    std::array<uint32_t, 8> w{};
    const uint64_t t0 = SimBus::now();
    REQUIRE(Rng::fill(w) == 8u);
    CHECK(SimBus::now() - t0 == 10u);   // two status reads and eight data reads
}

TEST_CASE("the configurations are table 360's, bit by bit as 36.7.1 places them") {
    constexpr RngRegisters chip{1u, 2u, 3u};
    const auto is = [&](RngConfig c, uint32_t cr, uint32_t htcr) {
        const RngRegisters v = rng_registers(c, chip);
        return v.cr == cr && v.nscr == RngV3Regs::Nscr::reg.reset && v.htcr == htcr;
    };
    CHECK(is(RngConfig::fast, (0x18u << 20) | (1u << 12), 0xAAC7u));    // B, its HTCR C's
    CHECK(is(RngConfig::ais31, (0x0Fu << 20) | (0xDu << 8), 0xAAC7u));   // C
    CHECK(is(RngConfig::reset, 0x0080'0D00u, 0x0000'72ACu));
    const RngRegisters a = rng_registers(RngConfig::nist, chip);
    CHECK((a.cr == 1u && a.nscr == 2u && a.htcr == 3u));   // A is the chip's table's
}

TEST_CASE("the model objects to what the manual forbids") {
    SimRng::power({.access = 1});
    CHECK(SimRng::start_source<Source::usual, void>());
    const auto one_breach = [] { return SimBus::take_breaches().size() == 1u; };
    using Cr = RngV3Regs::Cr;
    auto& r = Rng::regs();
    (void)static_cast<uint32_t>(r.CR);
    CHECK(one_breach());   // the gate is closed
    Rng::bus_clock(true);
    r.CR = Cr::reg.reset | Cr::ced;
    CHECK(one_breach());   // the configuration without CONDRST
    CHECK(r.CR == Cr::reg.reset);
    r.NSCR = 0u;
    CHECK(one_breach());
    CHECK(r.NSCR == RngV3Regs::Nscr::reg.reset);
    r.CR = Cr::reg.reset | Cr::condrst;
    r.HTCR = 0u;
    CHECK(one_breach());   // not a recommended value
    r.HTCR = 0xAAC7u;
    r.CR = Cr::reg.reset;
    SimBus::advance(100);
    CHECK(r.CR == Cr::reg.reset);
    r.CR = Cr::reg.reset | Cr::rngen;
    (void)static_cast<uint32_t>(r.DR);
    CHECK(one_breach());   // no status read allows it
    r.CR = Cr::reg.reset | Cr::rngen | Cr::condrst | Cr::ced;
    CHECK(one_breach());   // CED under RNGEN
    r.CR = Cr::reg.reset | Cr::rngen | Cr::condrst | Cr::ced | Cr::configlock;
    r.CR = Cr::reg.reset | Cr::rngen | Cr::condrst;
    CHECK(one_breach());   // under the lock
    CHECK(SimBus::take_breaches().empty());
}
