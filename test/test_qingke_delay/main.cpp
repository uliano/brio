// Host tests for qingke/delay.hpp's wait under a rate that moves while it
// runs: the dynamic form's loop driven against a model of the QingKe cores'
// system counter (STK) - an UP counter that returns to zero on the cycle
// after it equals its compare (STRE), stands still while STE is clear, and
// is zeroed and given a new compare by the tick's commit - and of a dynamic
// clock that counts the writes of its rate record (rate_changes()). A
// "handler" (the crystal's failure body from the non-maskable interrupt, or
// a clock round of a higher-priority dispatch under the preemptive kernel)
// lands before ANY ONE of the wait's register and record reads, swept over
// every read of a run: it holds the counter (the ticker's hold(), STE
// cleared, for a round), moves the core rate, writes the record and commits
// the tick as qingke/ticker.hpp's BasicTicker::commit() does (the count
// zeroed, the new compare, STE set). The wait is judged in WALL time, each
// cycle worth 1 / the rate it ran at: at least the time asked, and at most
// the time asked at each of the two rates (each rounded up as delay_rate()
// rounds it) plus the handler and the wait's own reads around the move. A
// move that lands inside the entry's reading makes a wait begun after it,
// refused or taken by the state it left. A wait that BEGINS while the
// record names a rate the core is not running, or with the counter held,
// is refused with no time spent.
//
// The two widths of the counter are two binaries of this one source: the
// QingKe V4's sixty-four bits here, the V2's thirty-two in
// test_qingke_delay_v2, which defines BRIO_TEST_STK32 and includes this file.
// Run with: ctest --preset host (or ctest --preset host -R test_qingke_delay)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <cstdint>
#include <utility>

// ---- the counter's registers, as a QingKe family's device header names them -----------
//
// qingke/delay.hpp reads STK's CTLR, the count's low word and the compare's
// and nothing else of the core; each read here is a proxy that counts as one
// access of the wait (the handler's landing points) and spends the cycles
// of one.

namespace sim {

constexpr uint32_t ste = 1u;

/// The machine: the core rate, STK's count and compare, the wall clock in
/// microseconds, and the handler armed to land before access number
/// `land_at` (0: never).
struct Machine {
    uint32_t hz = 0;
    uint32_t cmp = 0;
    uint32_t cnt = 0;
    bool counting = true;
    double wall_us = 0.0;
    uint32_t accesses = 0;
    uint32_t land_at = 0;
    bool landed = false;
    // what the handler does
    uint32_t to_hz = 0;
    uint8_t to_index = 0;
    bool hold_first = false;   ///< the ticker's hold(): a round's, not the failure body's
    uint32_t handler_cycles = 0;
    // the clock's record
    uint8_t index = 0;
    uint32_t changes = 0;
    bool settled = true;
    /// Cycles one access of the wait costs (a load and its share of the
    /// loop): large enough to keep the sweep short, far under a period.
    uint32_t access_cycles = 20;

    /// `c` cycles at the rate in force: the counter counts up, equals the
    /// compare, and is zero on the next cycle. Held, it stands.
    void run(uint32_t c) {
        wall_us += static_cast<double>(c) * 1e6 / static_cast<double>(hz);
        if (counting) {
            cnt = static_cast<uint32_t>((static_cast<uint64_t>(cnt) + c) % (static_cast<uint64_t>(cmp) + 1u));
        }
    }

    void handler() {
        landed = true;
        if (hold_first) {
            counting = false;
        }
        run(handler_cycles / 2u);   // before the hardware moves
        hz = to_hz;
        index = to_index;
        changes = changes + 1u;
        cnt = 0u;                   // BasicTicker::commit()
        cmp = to_hz / 1000u - 1u;
        counting = true;
        run(handler_cycles - handler_cycles / 2u);
    }

    void access() {
        ++accesses;
        if (accesses == land_at) {
            handler();
        }
        run(access_cycles);
    }
};

inline Machine m;

struct Ctlr {
    operator uint32_t() const {
        m.access();
        return m.counting ? ste : 0u;
    }
};
struct Count {
    operator uint32_t() const {
        m.access();
        return m.cnt;
    }
};
struct Compare {
    operator uint32_t() const {
        m.access();
        return m.cmp;
    }
};

}   // namespace sim

namespace brio {
#if defined(BRIO_TEST_STK32)
struct StkRegs {
    sim::Ctlr CTLR;
    sim::Count CNT;
    sim::Compare CMP;
};
#else
/// The high words are the concept's (qingke/stk.hpp's Stk64) and never the
/// wait's: reading one does not compile into a number.
struct Untouched {};
struct StkRegs {
    sim::Ctlr CTLR;
    sim::Count CNTL;
    Untouched CNTH;
    sim::Compare CMPLR;
    Untouched CMPHR;
};
#endif
inline StkRegs stk_model;
inline StkRegs* stk() { return &stk_model; }
inline constexpr uint32_t stk_ste = sim::ste;
}   // namespace brio

#include "qingke/delay.hpp"

#if defined(BRIO_TEST_STK32)
static_assert(!brio::Stk64<brio::StkRegs>);
#else
static_assert(brio::Stk64<brio::StkRegs>);
#endif

namespace {

/// A dynamic clock over the rates Hz..., its record the machine's: the
/// discrete-rate surface delay_us() dispatches on, and the count of the
/// record's writes it watches.
template <uint32_t... Hz>
struct Clock {
    static constexpr bool is_static = false;
    static constexpr uint8_t rate_count = sizeof...(Hz);
    static constexpr uint32_t rates[rate_count] = {Hz...};
    static constexpr uint32_t rate_hz(uint8_t i) { return rates[i]; }
    static uint8_t rate_index() {
        sim::m.access();
        return sim::m.index;
    }
    static uint32_t rate_changes() {
        sim::m.access();
        return sim::m.changes;
    }
    static bool rate_settled() {
        sim::m.access();
        return sim::m.settled;
    }
};

/// The same clock without the count: a dynamic clock that answers no
/// rate_changes() takes the plain wait.
template <uint32_t... Hz>
struct PlainClock {
    static constexpr bool is_static = false;
    static constexpr uint8_t rate_count = sizeof...(Hz);
    static constexpr uint32_t rates[rate_count] = {Hz...};
    static constexpr uint32_t rate_hz(uint8_t i) { return rates[i]; }
    static uint8_t rate_index() { return sim::m.index; }
};

static_assert(brio::RateChangesCounted<Clock<6'000'000>>);
static_assert(!brio::RateChangesCounted<PlainClock<6'000'000>>);

/// The reads of the watched wait's entry, in order: CTLR, the clock's
/// count, the settled state, the index, the compare, the clock's count again.
constexpr uint32_t entry_reads = 6;

struct Move {
    uint8_t from_index;
    uint32_t from_hz;
    uint8_t to_index;
    uint32_t to_hz;
    bool hold_first;
};

struct Run {
    bool served;
    bool landed;
    double span_us;
    uint32_t accesses;
};

/// One wait of `us` at the move's first rate, the handler landing before
/// access `land_at` (0: no handler), the counter at `phase` cycles into its
/// period when the wait is called.
template <typename C>
Run one(const Move& mv, uint32_t us, uint32_t land_at, uint32_t phase) {
    sim::m = sim::Machine{};
    sim::m.hz = mv.from_hz;
    sim::m.cmp = mv.from_hz / 1000u - 1u;
    sim::m.cnt = phase % (sim::m.cmp + 1u);
    sim::m.index = mv.from_index;
    sim::m.changes = 7u;
    sim::m.land_at = land_at;
    sim::m.to_hz = mv.to_hz;
    sim::m.to_index = mv.to_index;
    sim::m.hold_first = mv.hold_first;
    sim::m.handler_cycles = 300u;
    const double t0 = sim::m.wall_us;
    const bool served = brio::delay_us(C{}, us);
    return {served, sim::m.landed, sim::m.wall_us - t0, sim::m.accesses};
}

/// Every landing point of the wait, at three phases of the counter: each
/// run served (or, landing inside the entry's reading, refused only where
/// the state the move left refuses), at least `us` of wall time, and at
/// most `us` at each rate (rounded up as delay_rate() does) plus the
/// handler and the wait's own reads at the slower rate.
template <typename C>
void sweep(const Move& mv, uint32_t us) {
    const double slow_hz = static_cast<double>(mv.from_hz < mv.to_hz ? mv.from_hz : mv.to_hz);
    const double handler_us = 300.0 * 1e6 / slow_hz;
    // The factor rounded up (delay_rate()): each side serves up to that much
    // more than its microseconds.
    auto late = [](uint32_t hz) {
        return static_cast<double>((hz + 999'999u) / 1'000'000u) * 1e6 / static_cast<double>(hz);
    };
    // The wait's own reads around the move - the entry's, the restart's,
    // the last poll's and the exit - are a few accesses, 16 bounds them.
    const double reads_us = 16.0 * 20.0 * 1e6 / slow_hz;
    const double most = us * late(mv.from_hz) + handler_us + us * late(mv.to_hz) + reads_us;
    // A move that lands inside the entry's reading makes a wait begun
    // after it: refused when the state it left refuses the request (the
    // cap against the period the compare then holds).
    const uint32_t period_after = mv.to_hz / 1000u;
    const bool taken_after = us * ((mv.to_hz + 999'999u) / 1'000'000u) < period_after;
    for (uint32_t phase : {0u, mv.from_hz / 2000u, mv.from_hz / 1000u - 1u}) {
        const Run quiet = one<C>(mv, us, 0u, phase);
        REQUIRE(quiet.served);
        uint32_t landed = 0;
        for (uint32_t k = 1; k <= quiet.accesses + 2u; ++k) {
            const Run r = one<C>(mv, us, k, phase);
            CAPTURE(k);
            CAPTURE(phase);
            CAPTURE(r.span_us);
            if (k <= entry_reads) {
                CHECK((r.served || !taken_after));
            } else {
                CHECK(r.served);
            }
            if (r.served) {
                CHECK(r.span_us >= static_cast<double>(us));
                CHECK(r.span_us <= most);
            }
            landed += r.landed ? 1u : 0u;
        }
        CHECK(landed >= quiet.accesses);   // the sweep did land at every read
    }
}

}   // namespace

TEST_CASE("no move: the wait serves at least the time asked, within its own reads") {
    using C = Clock<144'000'000, 8'000'000>;
    for (uint32_t us : {1u, 10u, 500u, 999u}) {
        for (uint32_t phase : {0u, 1234u, 143'999u}) {
            const Run r = one<C>({0, 144'000'000, 0, 144'000'000, false}, us, 0u, phase);
            CHECK(r.served);
            CHECK(r.span_us >= static_cast<double>(us));
            CHECK(r.span_us <= static_cast<double>(us) + 16.0 * 20.0 / 144.0);   // the reads, as sweep() bounds them
        }
    }
    // The cap and the gate spend nothing past the entry's reads.
    for (uint32_t us : {1000u, 70'000u}) {
        const Run r = one<C>({0, 144'000'000, 0, 144'000'000, false}, us, 0u, 0u);
        CHECK_FALSE(r.served);
        CHECK(r.accesses <= entry_reads);
    }
}

TEST_CASE("a fall to a slower clock, the tick committed: 144 MHz to the 8 MHz HSI") {
    sweep<Clock<144'000'000, 8'000'000>>({0, 144'000'000, 1, 8'000'000, false}, 500u);
}

TEST_CASE("a fall to a FASTER clock, the tick committed: a bare 4 MHz crystal to the 8 MHz HSI") {
    sweep<Clock<4'000'000, 8'000'000>>({0, 4'000'000, 1, 8'000'000, false}, 500u);
}

TEST_CASE("a fall that keeps the rate index: twin 8 MHz rates, the tick committed") {
    sweep<Clock<8'000'000, 8'000'000>>({0, 8'000'000, 0, 8'000'000, false}, 500u);
}

TEST_CASE("a move from a round under a preemptive kernel, the counter held first, both ways: 48 <-> 6 MHz, 144 <-> 48") {
    sweep<Clock<48'000'000, 6'000'000>>({0, 48'000'000, 1, 6'000'000, true}, 300u);
    sweep<Clock<48'000'000, 6'000'000>>({1, 6'000'000, 0, 48'000'000, true}, 300u);
    sweep<Clock<144'000'000, 48'000'000>>({0, 144'000'000, 1, 48'000'000, true}, 700u);
    sweep<Clock<144'000'000, 48'000'000>>({1, 48'000'000, 0, 144'000'000, true}, 700u);
}

TEST_CASE("a restart at a rate whose period the request no longer fits is still served") {
    // 500 us at 48 MHz is 24000 cycles, under the 48000 of the period:
    // taken. At 187.5 kHz the factor is 1 (rounded up from 0.1875), 500
    // cycles over a period of 187: past the cap, served across two wraps.
    sweep<Clock<48'000'000, 187'500>>({0, 48'000'000, 1, 187'500, true}, 500u);
}

TEST_CASE("a fall whose record keeps the failed root's factor: 48 MHz to 24, the index standing") {
    // The CH32V00x's fall (ch32v00x/clock.hpp): the core goes from a 24 MHz
    // crystal times two to the 24 MHz HSI, the record's index stays the
    // root's and so does its 48 cycles a microsecond - never early, at most
    // the part served, then twice the request, the handler and the reads.
    using C = Clock<48'000'000>;
    constexpr uint32_t us = 400u;
    const double most = us + 2.0 * us + 300.0 / 24.0 + 16.0 * 20.0 / 24.0;
    const Move mv{0, 48'000'000, 0, 24'000'000, false};
    const Run quiet = one<C>(mv, us, 0u, 0u);
    for (uint32_t k = entry_reads + 1u; k <= quiet.accesses; ++k) {
        const Run r = one<C>(mv, us, k, 0u);
        CAPTURE(k);
        CHECK(r.served);
        CHECK(r.span_us >= static_cast<double>(us));
        CHECK(r.span_us <= most);
    }
    // And a request whose cycles at that factor pass the halved period is
    // refused once the fall has been: 500 us x 48 = 24000, the period itself.
    sim::m = sim::Machine{};
    sim::m.hz = 24'000'000;
    sim::m.cmp = 23'999u;
    CHECK_FALSE(brio::delay_us(C{}, 500u));
    CHECK(brio::delay_us(C{}, 499u));
}

TEST_CASE("the plain wait of a clock with no count is what a commit cuts short (the reason for the count)") {
    // A fall from 144 MHz committing the tick, landing in the middle of a
    // 500 us wait: the plain loop reads the zeroed count as a restart at the
    // compare, a period gone by.
    using P = PlainClock<144'000'000, 8'000'000>;
    const Run quiet = one<P>({0, 144'000'000, 1, 8'000'000, false}, 500u, 0u, 0u);
    const Run r = one<P>({0, 144'000'000, 1, 8'000'000, false}, 500u, quiet.accesses / 2u, 0u);
    CHECK(r.landed);
    CHECK(r.span_us < 500.0);
}

/// A wait begun while the record names one rate and the core runs another,
/// with nothing moving after it begins: the record at `record_hz` (index
/// 0), the core at `core_hz`, the compare the record's.
template <typename C>
Run unsettled_wait(uint32_t record_hz, uint32_t core_hz, bool settled, uint32_t us) {
    sim::m = sim::Machine{};
    sim::m.hz = core_hz;
    sim::m.cmp = record_hz / 1000u - 1u;
    sim::m.index = 0;
    sim::m.changes = 3u;
    sim::m.settled = settled;
    const double t0 = sim::m.wall_us;
    const bool served = brio::delay_us(C{}, us);
    return {served, sim::m.landed, sim::m.wall_us - t0, sim::m.accesses};
}

TEST_CASE("a wait begun inside a switch is refused, no time spent past the entry") {
    // A switch from 48 MHz to 6: a handler's wait between the record's write
    // and the divider's. Settled, the wait would count 6 cycles a microsecond
    // on a 48 MHz core and end at an eighth of the time asked.
    using C = Clock<6'000'000, 48'000'000>;
    const Run early = unsettled_wait<C>(6'000'000, 48'000'000, true, 100u);
    CHECK(early.served);
    CHECK(early.span_us < 100.0);   // the hazard the refusal closes
    const Run r = unsettled_wait<C>(6'000'000, 48'000'000, false, 100u);
    CHECK_FALSE(r.served);
    CHECK(r.accesses == entry_reads);
    CHECK(r.span_us <= static_cast<double>(entry_reads) * 20.0 / 48.0 + 1e-9);
}

TEST_CASE("a wait begun in a deep sleep's wake window is refused, no time spent past the entry") {
    // The record at a bare 4 MHz crystal's rate, the core on the 8 MHz HSI
    // the wake left, restore() not yet run. Settled, the wait would end at
    // half the time asked.
    using C = Clock<4'000'000, 8'000'000>;
    const Run early = unsettled_wait<C>(4'000'000, 8'000'000, true, 500u);
    CHECK(early.served);
    CHECK(early.span_us < 500.0);
    const Run r = unsettled_wait<C>(4'000'000, 8'000'000, false, 500u);
    CHECK_FALSE(r.served);
    CHECK(r.accesses == entry_reads);
    // And once restore() has settled it, at the rate the record names again:
    const Run back = unsettled_wait<C>(4'000'000, 4'000'000, true, 500u);
    CHECK(back.served);
    CHECK(back.span_us >= 500.0);
}

TEST_CASE("the counter held by a switch: a wait begun then is refused at the first read") {
    // The ticker's hold() clears STE before the hardware moves, so a wait a
    // handler begins between it and the commit would read a count that stands.
    using C = Clock<48'000'000, 6'000'000>;
    sim::m = sim::Machine{};
    sim::m.hz = 48'000'000;
    sim::m.cmp = 47'999u;
    sim::m.counting = false;
    CHECK_FALSE(brio::delay_us(C{}, 100u));
    CHECK(sim::m.accesses == 1u);
}

// ---- the judge and the binding a driver's init() makes -----------------------------------
//
// delay_admits(clock, us) answers what delay_us(clock, us) would answer
// NOW, with no time spent: a driver asks it before it moves what the wait
// is the setup of (a select, a pad), so that a refused wait refuses the
// work instead. delay_bound<Clock>(us, serve) is what init() stores: serve
// true is the wait, false the judge. delay_unbound refuses both.

namespace {

/// A static clock: its rate a constant, the tick's period the machine's.
template <uint32_t Hz>
struct StaticClock {
    static constexpr bool is_static = true;
    static constexpr uint32_t hz = Hz;
};

/// The machine at `hz` with the tick's period, the record settled at index
/// 0, nothing armed.
void quiet_machine(uint32_t hz) {
    sim::m = sim::Machine{};
    sim::m.hz = hz;
    sim::m.cmp = hz / 1000u - 1u;
    sim::m.cnt = sim::m.cmp / 2u;
    sim::m.index = 0;
    sim::m.changes = 5u;
}

/// The judge's answer and the time it spent.
template <typename C>
std::pair<bool, double> judged(uint32_t us) {
    const double t0 = sim::m.wall_us;
    const bool a = brio::delay_admits(C{}, us);
    return {a, sim::m.wall_us - t0};
}

}   // namespace

TEST_CASE("the judge agrees with the wait on every refusal and on every serve, and spends no time past its reads") {
    using D = Clock<48'000'000, 6'000'000>;
    using S = StaticClock<48'000'000>;
    // The judge's reads: CTLR, then the clock's count, the settled state, the
    // index, the compare, the clock's count again - the watched entry's six - at 20 cycles each.
    const double reads_us = static_cast<double>(entry_reads) * 20.0 / 48.0;
    for (uint32_t us : {1u, 100u, 255u, 999u, 1000u, 70'000u}) {
        CAPTURE(us);
        quiet_machine(48'000'000);
        const auto [admits, spent] = judged<D>(us);
        CHECK(spent <= reads_us + 1e-9);
        quiet_machine(48'000'000);
        CHECK(admits == brio::delay_us(D{}, us));
        quiet_machine(48'000'000);
        const auto [s_admits, s_spent] = judged<S>(us);
        CHECK(s_spent <= reads_us + 1e-9);
        quiet_machine(48'000'000);
        CHECK(s_admits == brio::delay_us(S{}, us));
    }
    // The counter stopped: both forms refuse, the judge after one read.
    quiet_machine(48'000'000);
    sim::m.counting = false;
    CHECK_FALSE(brio::delay_admits(D{}, 100u));
    CHECK(sim::m.accesses == 1u);
    quiet_machine(48'000'000);
    sim::m.counting = false;
    CHECK_FALSE(brio::delay_admits(S{}, 100u));
    // A rate not settled: the dynamic judge refuses, as the wait does.
    quiet_machine(48'000'000);
    sim::m.settled = false;
    CHECK_FALSE(brio::delay_admits(D{}, 100u));
    quiet_machine(48'000'000);
    sim::m.settled = false;
    CHECK_FALSE(brio::delay_us(D{}, 100u));
}

TEST_CASE("the judge reads one consistent state: a move landing inside its reading is judged after the move") {
    // A move from 48 MHz to 6, the tick committed at 6, landing before each
    // of the judge's reads in turn. 900 us is 43200 cycles at 48 MHz (under
    // its 48000 period: admitted) and 5400 at 6 MHz (under 6000: admitted);
    // 1500 us is past both periods. The answer must be one
    // of the two states', never a rate paired with the other's period.
    using D = Clock<48'000'000, 6'000'000>;
    for (uint32_t land = 1; land <= entry_reads + 2u; ++land) {
        CAPTURE(land);
        for (uint32_t us : {900u, 1500u}) {
            quiet_machine(48'000'000);
            sim::m.land_at = land;
            sim::m.to_hz = 6'000'000;
            sim::m.to_index = 1;
            const bool a = brio::delay_admits(D{}, us);
            CHECK(a == (us == 900u));
        }
    }
    // The pairing the consistent reading prevents: the 48 MHz factor read
    // before the move, the 6 MHz period after it - 900 us at 48 cycles is
    // 43200, past 6000: a reading that mixed them would refuse 900 us.
}

TEST_CASE("the binding: serve is the wait, judge is delay_admits, unbound refuses both") {
    using D = Clock<48'000'000, 6'000'000>;
    const brio::DelayBound bound = &brio::delay_bound<D>;
    quiet_machine(48'000'000);
    const double t0 = sim::m.wall_us;
    CHECK(bound(100u, true));
    CHECK(sim::m.wall_us - t0 >= 100.0);
    quiet_machine(48'000'000);
    CHECK(bound(100u, false));
    CHECK(sim::m.wall_us <= static_cast<double>(entry_reads) * 20.0 / 48.0 + 1e-9);
    quiet_machine(48'000'000);
    sim::m.counting = false;
    CHECK_FALSE(bound(100u, true));
    CHECK_FALSE(bound(100u, false));
    const brio::DelayBound none = &brio::delay_unbound;
    quiet_machine(48'000'000);
    CHECK_FALSE(none(100u, true));
    CHECK_FALSE(none(100u, false));
    CHECK(sim::m.accesses == 0u);
}

namespace {
/// A dynamic clock with a failure body: its fallback the rate at index 1.
struct FallingClock : Clock<4'000'000, 8'000'000> {
    static constexpr uint8_t fallback_index() { return 1u; }
};
}   // namespace

TEST_CASE("the floor of a time-out through a fall: the fallback's cycles per microsecond, 0 where no fall exists") {
    static_assert(brio::delay_fall_per_us<FallingClock>() == 8u);
    static_assert(brio::delay_fall_per_us<Clock<48'000'000, 6'000'000>>() == 0u);   // no failure body
    static_assert(brio::delay_fall_per_us<StaticClock<48'000'000>>() == 0u);
    CHECK(true);
}
