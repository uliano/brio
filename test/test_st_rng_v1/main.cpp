// The suite of ST's random number generator, version 1
// (test/st/rng_v1_suite.hpp), on the generator's model
// (brio/host/sim_rng_v1.hpp): the letters a board runs, for the design with a
// conditioning stage and for the one without, under cores of several speeds.
// The driver must break no rule of the manuals on the way: the model lists
// each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage: a word repeated, a zero word, an
// error at every instant of a program that reads, one raised between the
// handler's read of the status and its store, an RNG clock that does not
// start.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <array>
#include <string>

#include "host/sim_rng_v1.hpp"
#include "../st/rng_v1_suite.hpp"
#include "../st/sim_bench.hpp"
#include "../st/sim_orders.hpp"

using namespace brio;

namespace {

template <bool conditions, bool wch = false>
struct Desk {
    using Chip = SimRng<conditions, wch>;
    using Clock = SimClock<64'000'000>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    static void slow_clock(bool on) { Chip::model().rng_clock(on ? 40 : 4); }
    static void bad_noise(bool on) { Chip::model().bad_noise(on); }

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

template <bool conditions, bool wch = false>
void run_suite() {
    using D = Desk<conditions, wch>;
    if (D::bench.letters().empty()) {
        RngV1Suite<D>::letters();
    }
    for (const SimLetter& l : D::bench.letters()) {
        for (const SimPace& pace : paces) {
            const std::string name =
                std::string("[") + l.key + "] " + l.title + ", " + std::to_string(pace.access) + " cycles an access";
            SUBCASE(name.c_str()) {
                D::Chip::power(pace);
                SimBus::handler(D::Chip::line, [] { RngV1Suite<D>::isr(); });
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

template <bool conditions, bool wch = false>
void run_orders() {
    using D = Desk<conditions, wch>;
    if (D::bench.letters().empty()) {
        RngV1Suite<D>::letters();
    }
    for (const SimPace& pace : {paces[0], paces[2]}) {
        CHECK(letter_orders(D::bench, [&pace] {
            D::Chip::power(pace);
            SimBus::handler(D::Chip::line, [] { RngV1Suite<D>::isr(); });
        }) == "");
    }
}

constexpr SimClock<64'000'000> clock_64;

} // namespace

TEST_CASE("the suite of the RNG, version 1, with a conditioning stage") { run_suite<true>(); }
TEST_CASE("the suite of the RNG, version 1, a word at a time") { run_suite<false>(); }
TEST_CASE("the suite of the RNG, version 1, a word at a time as WCH builds it") { run_suite<false, true>(); }
TEST_CASE("the letters in any order, as WCH builds it") { run_orders<false, true>(); }
TEST_CASE("the letters in any order, with a conditioning stage") { run_orders<true>(); }
TEST_CASE("the letters in any order, a word at a time") { run_orders<false>(); }

TEST_CASE("the letter of the stopped generator, whether or not it had the raw bits of one more set") {
    using D = Desk<true>;
    if (D::bench.letters().empty()) {
        RngV1Suite<D>::letters();
    }
    for (const bool left : {false, true}) {
        D::Chip::power({.access = 8});
        D::Chip::model().raw_bits_left(left);
        const SimScore s = D::bench.run(D::bench.letters().at(2));
        INFO(s.text);
        CHECK(s.fail == 0u);
        // init() took the first word of the first set.
        CHECK(s.text.contains(left ? "11 words came" : "7 words came"));
        CHECK(SimBus::take_breaches().empty());
    }
}

TEST_CASE_TEMPLATE("a repeated word is told and not handed out", Table, SimRng<true>, SimRng<false>) {
    using Rng = RngV1<Table>;
    Table::power({.access = 4});
    REQUIRE(Rng::init(clock_64));
    const auto first = Rng::read_blocking();
    REQUIRE(first.has_value());
    Table::model().repeat_next();
    while (!Rng::ready()) {
    }
    CHECK(!Rng::read().has_value());
    CHECK(Rng::last_error() == RngError::repeated);
    Table::model().repeat_next();
    const auto next = Rng::read_blocking();   // goes past a repeated word
    REQUIRE(next.has_value());
    CHECK(*next != *first);
    // The discarded first word is the comparison's too.
    Table::power({.access = 4});
    REQUIRE(Rng::init(clock_64));
    Table::model().repeat_next();
    while (!Rng::ready()) {
    }
    CHECK(!Rng::read().has_value());
    CHECK(Rng::last_error() == RngError::repeated);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE_TEMPLATE("a zero word is a seed error", Table, SimRng<true>, SimRng<false>) {
    using Rng = RngV1<Table>;
    Table::power({.access = 4});
    REQUIRE(Rng::init(clock_64));
    while (!Rng::ready()) {
    }
    Table::model().fail_between();
    CHECK(!Rng::read().has_value());
    CHECK(Rng::last_error() == RngError::seed_error);
    CHECK(Rng::recover());
    CHECK(Rng::read_blocking().has_value());
}

TEST_CASE_TEMPLATE("no word made of bad noise is handed out, whenever the noise fails", Table, SimRng<true>,
                   SimRng<false>, SimRngWch) {
    using Rng = RngV1<Table>;
    uint32_t recovered = 0;
    for (uint32_t at = 0; at < 400u; ++at) {
        Table::power({.access = 3, .jitter = 2, .seed = at});
        REQUIRE(Rng::init(clock_64));
        const uint64_t bad = SimBus::now() + 7u * at;
        bool failed = false;
        bool good = false;
        for (uint32_t taken = 0; taken < 40u;) {
            if (!failed && SimBus::now() >= bad) {
                Table::model().bad_noise(true);
                failed = true;
            }
            if (failed && !good && SimBus::now() >= bad + 90u) {
                Table::model().bad_noise(false);
                good = true;
            }
            if (const auto v = Rng::read()) {
                CHECK(!Table::model().tainted(*v));
                ++taken;
            } else if (Rng::last_error() == RngError::seed_error) {
                recovered += Rng::recover() ? 1u : 0u;
            }
        }
    }
    CHECK(recovered >= 200u);
}

TEST_CASE("the words made before a passed seed error are thrown away") {
    // One faulty sequence and a good one after it: SECS has fallen, SEIS stands,
    // and the buffers hold what the manual says not to use.
    using Table = SimRng<true>;
    using Rng = RngV1<Table>;
    Table::power({.access = 3});
    REQUIRE(Rng::init(clock_64));
    Table::model().bad_noise(true);
    Table::model().bad_noise(false);
    SimBus::advance(2'000);
    REQUIRE(!Rng::seed_error());
    REQUIRE(Rng::seed_error_flag());
    CHECK(!Rng::read().has_value());
    REQUIRE(Rng::recover());
    for (uint8_t i = 0; i < 12u; ++i) {
        const auto v = Rng::read_blocking();
        REQUIRE(v.has_value());
        CHECK(!Table::model().tainted(*v));
    }
}

TEST_CASE("recover() says when the pipeline was not cleaned") {
    using Table = SimRng<true>;
    using Rng = RngV1<Table>;
    Table::power({.access = 3});
    REQUIRE(Rng::init(clock_64));
    // The clock too slow beside a seed error: nothing is cleared, and read()
    // keeps its reason when the clock is right again.
    Table::model().bad_noise(true);
    Table::model().bad_noise(false);
    SimBus::advance(2'000);
    Table::model().rng_clock(40);
    CHECK(!Rng::recover());
    CHECK(Rng::seed_error_flag());
    Table::model().rng_clock(4);
    CHECK(!Rng::read().has_value());
    CHECK(Rng::last_error() == RngError::seed_error);
    CHECK(Rng::recover());
    // The generator stopped: eight words stand and the ninth does not come.
    SimBus::advance(2'000);
    Rng::enable(false);
    CHECK(!Rng::recover());
    CHECK(!Rng::ready());
    Rng::enable(true);
    CHECK(Rng::recover());
    // Twelve words exactly, and the one kept for the comparison.
    SimBus::advance(2'000);
    const uint32_t before = Table::model().words();
    CHECK(Rng::recover());
    CHECK(Table::model().words() == before + 13u);
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("recover() stops at an error that comes while it cleans the pipeline") {
    // Eight words stand and two sets of 213 cycles make up the twelve: with an
    // access of three cycles all of it takes under a thousand, where a wait for
    // words that no longer come lasts `default_spins` status reads.
    using Table = SimRng<true>;
    using Rng = RngV1<Table>;
    using What = void (*)(SimRngV1&);
    for (const What what : {What{[](SimRngV1& m) { m.bad_noise(true); }}, What{[](SimRngV1& m) { m.rng_clock(40); }}}) {
        for (uint32_t word = 1; word < 12u; ++word) {
            Table::power({.access = 3});
            REQUIRE(Rng::init(clock_64));
            SimBus::advance(2'000);
            Table::model().after(word, what);
            const uint64_t t0 = SimBus::now();
            CHECK(!Rng::recover());
            CHECK(SimBus::now() - t0 < 1'000u);
            CHECK(SimBus::take_breaches().empty());
        }
    }
}

TEST_CASE("with no reset line a restart hands out neither the word that stood nor the zeros after the enable") {
    using Table = SimRngWch;
    using Rng = RngV1<Table>;
    for (uint32_t wait = 0; wait < 400u; wait += 7u) {
        for (const bool by_recover : {false, true}) {
            Table::power({.access = 3});
            REQUIRE(Rng::init(clock_64));     // over the error the power-up latched
            CHECK(!Rng::seed_error_flag());
            SimBus::advance(wait);            // a word stands, or is still being made
            CHECK((by_recover ? Rng::recover() : Rng::init(clock_64)));
            CHECK(Rng::read_blocking().has_value());
            CHECK(SimBus::take_breaches().empty());
        }
    }
}

TEST_CASE_TEMPLATE("init() leaves no word of an earlier use behind", Table, SimRng<true>, SimRng<false>, SimRngWch) {
    using Rng = RngV1<Table>;
    Table::power({.access = 3});
    REQUIRE(Rng::init(clock_64));
    SimBus::advance(20'000);   // whatever it can hold, it holds
    Table::model().bad_noise(true);
    Table::model().bad_noise(false);
    REQUIRE(Rng::init(clock_64));
    for (uint8_t i = 0; i < 12u; ++i) {
        const auto v = Rng::read_blocking();
        REQUIRE(v.has_value());
        CHECK(!Table::model().tainted(*v));
    }
}

TEST_CASE("isr() clears what it reports and no more") {
    using Table = SimRng<true>;
    using Rng = RngV1<Table>;
    for (uint64_t at = 0; at < 24u; ++at) {
        // The clock error stands latched; the noise fails at some instant of the
        // handler's body. Whatever isr() did not report must still be there.
        Table::power({.access = 4});
        REQUIRE(Rng::init(clock_64));
        Table::model().rng_clock(40);
        Table::model().rng_clock(4);
        struct Fault {
            uint64_t due;
            uint32_t read(uint32_t, uint8_t) { return 0; }
            void write(uint32_t, uint32_t, uint8_t) {}
            uint64_t next() const { return due; }
            void run() {
                due = SimBus::never;
                Table::model().bad_noise(true);
            }
        };
        static Fault fault;
        fault.due = SimBus::now() + at;
        SimBus::attach(fault);
        const auto e = Rng::isr();
        CHECK(e.clock_error);
        CHECK(!Rng::clock_error_flag());
        SimBus::advance(40);
        CHECK(Rng::seed_error_flag() != e.seed_error);
    }
}

TEST_CASE("an error that stands refuses though its latched flag is cleared, and one that passed is still told") {
    {   // The older design: SECS stands until the restart, and SEIS is software's to clear.
        using Table = SimRng<false>;
        using Rng = RngV1<Table>;
        Table::power({.access = 4});
        REQUIRE(Rng::init(clock_64));
        while (!Rng::ready()) {
        }
        Table::model().bad_noise(true);
        Rng::clear_seed_error();
        REQUIRE(Rng::seed_error());
        REQUIRE(!Rng::seed_error_flag());
        CHECK(!Rng::read().has_value());
        CHECK(Rng::last_error() == RngError::seed_error);
        // The wait ends at the error: a read of the status and a few cycles,
        // where its count alone would be `default_spins` of them.
        const uint64_t t0 = SimBus::now();
        CHECK(!Rng::read_blocking().has_value());
        CHECK(SimBus::now() - t0 < 100u);
    }
    {   // The later one: SECS has fallen, SEIS stands, and words are waiting.
        using Table = SimRng<true>;
        using Rng = RngV1<Table>;
        Table::power({.access = 4});
        REQUIRE(Rng::init(clock_64));
        Table::model().bad_noise(true);
        Table::model().bad_noise(false);
        SimBus::advance(2'000);
        REQUIRE(!Rng::seed_error());
        REQUIRE(Rng::ready());
        CHECK(!Rng::discard_first());
        CHECK(Rng::isr().seed_error);
        CHECK(!Rng::seed_error_flag());
        CHECK(!Rng::isr().seed_error);
    }
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("init() says when the generator does not come up") {
    using Table = SimRng<true>;
    using Rng = RngV1<Table>;
    Table::power({.access = 4});
    Table::source_starts = false;
    CHECK(!Rng::init(clock_64));
    CHECK(!Rng::clock());   // nothing touched
    Table::source_starts = true;
    Table::model().rng_clock(0);
    CHECK(!Rng::init(clock_64));
    Table::model().rng_clock(4);
    CHECK(Rng::init(clock_64));
    CHECK(SimBus::take_breaches().empty());
}

TEST_CASE("the ratio's arithmetic, both sides of the bar") {
    CHECK(rng_clock_ratio_ok(11'250'000, 180'000'000, 16));
    CHECK(!rng_clock_ratio_ok(11'249'999, 180'000'000, 16));
    CHECK(rng_clock_ratio_ok(300'000'000, 4'000'000'000, 32));   // past 32 bits
    CHECK(!rng_clock_ratio_ok(0, 0, 32));
}

TEST_CASE("the model objects to what the manual forbids") {
    using Table = SimRng<false>;
    using Rng = RngV1<Table>;
    Table::power({.access = 1});
    const auto one_breach = [] { return SimBus::take_breaches().size() == 1u; };
    auto& r = Rng::regs();
    (void)static_cast<uint32_t>(r.CR);
    CHECK(one_breach());   // the gate is closed
    Rng::clock(true);
    (void)static_cast<uint32_t>(r.DR);
    CHECK(one_breach());   // no word there
    r.CR = 1u;
    CHECK(one_breach());   // a reserved bit
    r.CR = RngV1Regs::Cr::rngen;
    SimBus::advance(1000);
    Table::model().bad_noise(true);
    (void)static_cast<uint32_t>(r.DR);
    CHECK(one_breach());   // a word of bad noise
    r.CR = RngV1Regs::Cr::rngen | RngV1Regs::Cr::ced;
    CHECK(one_breach());   // CED under RNGEN
}
