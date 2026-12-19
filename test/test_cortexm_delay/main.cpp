// Host tests for cortexm/delay.hpp's wait under a rate that moves while it
// runs: the dynamic form's loop driven against a model of SysTick - a
// 24-bit down-counter that reloads LOAD on the cycle after it reaches
// zero, VAL cleared by a write - and of a dynamic clock that counts the
// writes of its rate record (rate_changes()). A "handler" (the crystal's
// failure body from the non-maskable interrupt, or a clock round of a
// higher-priority dispatch) lands before ANY ONE of the wait's register
// and record reads, swept over every read of a run: it moves the core
// rate, writes the record, and does or does not restart the counter as
// the tick's commit does (cortexm/ticker.hpp's BasicTicker::commit(): a
// new LOAD and VAL cleared; SysTickCounter is no tick user and is not
// committed from the handler). The wait is judged in WALL time, each
// cycle worth 1 / the rate it ran at: at least the time asked, and at
// most the time asked at each of the two rates (each rounded up as
// delay_rate() rounds it) plus the handler and the wait's own reads
// around the move. A move that lands inside the entry's reading makes a
// wait begun after it, refused or taken by the state it left. A wait
// that BEGINS while the record names a rate the core is not running -
// inside a switch, or in a Stop's wake window before restore() - is
// refused with no time spent (the clock's rate_settled()).
// Run with: ctest --preset host (or ctest --preset host -R test_cortexm_delay)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <cstdint>
#include <utility>

// ---- the core's registers, as CMSIS-Core names them ------------------------------------
//
// cortexm/delay.hpp reads SysTick->CTRL, ->LOAD and ->VAL and nothing else
// of the core; each read here is a proxy that counts as one access of the
// wait (the handler's landing points) and spends the cycles of one.

#define __CM4_REV 0x0001U
#define SysTick_CTRL_ENABLE_Msk 1u

namespace sim {

/// The machine: the core rate, SysTick's LOAD and VAL, the wall clock in
/// microseconds, and the handler armed to land before access number
/// `land_at` (0: never).
struct Machine {
    uint32_t hz = 0;
    uint32_t load = 0;
    uint32_t val = 0;
    bool enabled = true;
    double wall_us = 0.0;
    uint32_t accesses = 0;
    uint32_t land_at = 0;
    bool landed = false;
    // what the handler does
    uint32_t to_hz = 0;
    uint8_t to_index = 0;
    bool commit_tick = true;
    uint32_t handler_cycles = 0;
    // the clock's record
    uint8_t index = 0;
    uint32_t changes = 0;
    bool settled = true;
    /// Cycles one access of the wait costs (a load and its share of the
    /// loop): large enough to keep the sweep short, far under a period.
    uint32_t access_cycles = 20;

    /// `c` cycles at the rate in force: the counter counts down, reaches
    /// zero, and reloads LOAD on the next cycle.
    void run(uint32_t c) {
        wall_us += static_cast<double>(c) * 1e6 / static_cast<double>(hz);
        if (!enabled) {
            return;
        }
        if (c <= val) {
            val -= c;
            return;
        }
        c -= val + 1u;   // down to zero, then the reload's cycle
        const uint32_t period = load + 1u;
        c %= period;
        val = load - c;
    }

    void handler() {
        landed = true;
        hz = to_hz;
        index = to_index;
        changes = changes + 1u;
        if (commit_tick) {
            load = to_hz / 1000u - 1u;
            val = 0u;   // the write clears the counter; the next cycle reloads
        }
        run(handler_cycles);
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

struct Ctrl {
    operator uint32_t() const {
        m.access();
        return m.enabled ? SysTick_CTRL_ENABLE_Msk : 0u;
    }
};
struct Load {
    operator uint32_t() const {
        m.access();
        return m.load;
    }
};
struct Val {
    operator uint32_t() const {
        m.access();
        return m.val;
    }
};
struct SysTickRegs {
    Ctrl CTRL;
    Load LOAD;
    Val VAL;
};
inline SysTickRegs regs;

}   // namespace sim

#define SysTick (&sim::regs)

#include "cortexm/delay.hpp"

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

static_assert(brio::RateChangesCounted<Clock<16'000'000>>);
static_assert(!brio::RateChangesCounted<PlainClock<16'000'000>>);

/// The reads of the watched wait's entry, in order: CTRL, the count, the
/// settled state, the index, LOAD, the count again.
constexpr uint32_t entry_reads = 6;

struct Move {
    uint8_t from_index;
    uint32_t from_hz;
    uint8_t to_index;
    uint32_t to_hz;
    bool commit_tick;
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
    sim::m.load = mv.from_hz / 1000u - 1u;
    sim::m.val = sim::m.load - (phase % (sim::m.load + 1u));
    sim::m.index = mv.from_index;
    sim::m.changes = 7u;
    sim::m.land_at = land_at;
    sim::m.to_hz = mv.to_hz;
    sim::m.to_index = mv.to_index;
    sim::m.commit_tick = mv.commit_tick;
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
    const double handler_us = 300.0 * 1e6 / static_cast<double>(mv.to_hz);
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
    // cap against the period LOAD then holds).
    const uint32_t period_after = (mv.commit_tick ? mv.to_hz : mv.from_hz) / 1000u;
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
    using C = Clock<170'000'000, 16'000'000>;
    for (uint32_t us : {1u, 10u, 500u, 999u}) {
        const Run r = one<C>({0, 170'000'000, 0, 170'000'000, true}, us, 0u, 1234u);
        CHECK(r.served);
        CHECK(r.span_us >= static_cast<double>(us));
        CHECK(r.span_us <= static_cast<double>(us) + 16.0 * 20.0 / 170.0);   // the reads, as sweep() bounds them
    }
    // The cap and the refusals spend nothing past the entry's reads.
    CHECK_FALSE(one<C>({0, 170'000'000, 0, 170'000'000, true}, 1000u, 0u, 0u).served);
    CHECK_FALSE(one<C>({0, 170'000'000, 0, 170'000'000, true}, 70'000u, 0u, 0u).served);
}

TEST_CASE("a fall to a slower clock, the tick restarted: 170 MHz to the 16 MHz RC") {
    sweep<Clock<170'000'000, 16'000'000>>({0, 170'000'000, 1, 16'000'000, true}, 500u);
}

TEST_CASE("a fall to a FASTER clock, the tick restarted: a bare 8 MHz crystal to the 16 MHz RC") {
    sweep<Clock<8'000'000, 16'000'000>>({0, 8'000'000, 1, 16'000'000, true}, 500u);
}

TEST_CASE("a fall to a faster clock with the counter not restarted (SysTickCounter, no tick user)") {
    sweep<Clock<8'000'000, 16'000'000>>({0, 8'000'000, 1, 16'000'000, false}, 500u);
}

TEST_CASE("a fall that keeps the rate index: twin 16 MHz rates, the tick restarted") {
    sweep<Clock<16'000'000, 16'000'000>>({0, 16'000'000, 0, 16'000'000, true}, 500u);
}

TEST_CASE("a move from a round under a preemptive kernel, both ways: 170 <-> 64 MHz") {
    sweep<Clock<170'000'000, 64'000'000>>({0, 170'000'000, 1, 64'000'000, true}, 300u);
    sweep<Clock<170'000'000, 64'000'000>>({1, 64'000'000, 0, 170'000'000, true}, 300u);
}

TEST_CASE("a restart at a rate whose period the request no longer fits is still served") {
    // 950 us at 16 MHz is 15200 cycles, under the 16000 of the period: taken.
    // At 7.3728 MHz the factor is 8 (ceil), 7600 cycles over a period of
    // 7372: past the cap, served across two wraps.
    sweep<Clock<16'000'000, 7'372'800>>({0, 16'000'000, 1, 7'372'800, true}, 950u);
}

TEST_CASE("the plain wait of a clock with no count is what a move cuts short (the reason for the count)") {
    // A fall from 170 MHz restarting the tick, landing in the middle of a
    // 500 us wait: the plain loop reads the cleared VAL as a period gone by.
    using P = PlainClock<170'000'000, 16'000'000>;
    const Run quiet = one<P>({0, 170'000'000, 1, 16'000'000, true}, 500u, 0u, 0u);
    const Run r = one<P>({0, 170'000'000, 1, 16'000'000, true}, 500u, quiet.accesses / 2u, 0u);
    CHECK(r.landed);
    CHECK(r.span_us < 500.0);
}

/// A wait begun while the record names one rate and the core runs another,
/// with nothing moving after it begins: the record at `record_hz` (index
/// 0), the core at `core_hz`, SysTick's period the core's (the counter
/// counts on: a SysTickCounter, or a tick already committed).
template <typename C>
Run unsettled_wait(uint32_t record_hz, uint32_t core_hz, bool settled, uint32_t us) {
    sim::m = sim::Machine{};
    sim::m.hz = core_hz;
    sim::m.load = record_hz / 1000u - 1u;   // the period the record's rate set, still counting
    sim::m.val = sim::m.load;
    sim::m.index = 0;
    sim::m.changes = 3u;
    sim::m.settled = settled;
    const double t0 = sim::m.wall_us;
    const bool served = brio::delay_us(C{}, us);
    return {served, sim::m.landed, sim::m.wall_us - t0, sim::m.accesses};
}

TEST_CASE("a wait begun inside a switch is refused, no time spent past the entry") {
    // A round from 250 MHz to the bare 8 MHz crystal in main context: the
    // record already names 8 MHz, the core still runs 250 (a handler's wait
    // before the park). Settled, the wait would count 8 cycles a microsecond
    // on a 250 MHz core and end at 3.2 us of the 100 asked.
    using C = Clock<8'000'000, 250'000'000>;
    const Run early = unsettled_wait<C>(8'000'000, 250'000'000, true, 100u);
    CHECK(early.served);
    CHECK(early.span_us < 100.0);   // the hazard the refusal closes
    const Run r = unsettled_wait<C>(8'000'000, 250'000'000, false, 100u);
    CHECK_FALSE(r.served);
    CHECK(r.accesses == entry_reads);
    CHECK(r.span_us <= static_cast<double>(entry_reads) * 20.0 * 1e6 / 250e6 + 1e-9);
}

TEST_CASE("a wait begun in a Stop's wake window is refused, no time spent past the entry") {
    // The record at the bare 8 MHz crystal's rate, the core on the 16 MHz
    // HSI the wake left, restore() not yet run. Settled, the wait would end
    // at half the time asked.
    using C = Clock<8'000'000, 16'000'000>;
    const Run early = unsettled_wait<C>(8'000'000, 16'000'000, true, 500u);
    CHECK(early.served);
    CHECK(early.span_us < 500.0);
    const Run r = unsettled_wait<C>(8'000'000, 16'000'000, false, 500u);
    CHECK_FALSE(r.served);
    CHECK(r.accesses == entry_reads);
    // And once restore() has settled it, at the rate the record names again:
    const Run back = unsettled_wait<C>(8'000'000, 8'000'000, true, 500u);
    CHECK(back.served);
    CHECK(back.span_us >= 500.0);
}

// ---- the judge and the binding a driver's init() makes -----------------------------------
//
// delay_admits(clock, us) answers what delay_us(clock, us) would answer
// NOW, with no time spent: a driver asks it before it moves what the wait
// is the setup of (a select, a pad), so that a refused wait refuses the
// work instead. delay_bound<Clock>(us, serve) is what init() stores: serve
// true is the wait, false the judge. delay_unbound refuses both.

namespace {

/// A static clock: its rate a constant, SysTick's period the machine's.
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
    sim::m.load = hz / 1000u - 1u;
    sim::m.val = sim::m.load / 2u;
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
    using D = Clock<64'000'000, 16'000'000>;
    using S = StaticClock<64'000'000>;
    // The judge's reads: CTRL, then the count, the settled state, the index,
    // LOAD, the count again - the watched entry's six - at 20 cycles each.
    const double reads_us = static_cast<double>(entry_reads) * 20.0 / 64.0;
    for (uint32_t us : {1u, 100u, 255u, 999u, 1000u, 70'000u}) {
        CAPTURE(us);
        quiet_machine(64'000'000);
        const auto [admits, spent] = judged<D>(us);
        CHECK(spent <= reads_us + 1e-9);
        quiet_machine(64'000'000);
        CHECK(admits == brio::delay_us(D{}, us));
        quiet_machine(64'000'000);
        const auto [s_admits, s_spent] = judged<S>(us);
        CHECK(s_spent <= reads_us + 1e-9);
        quiet_machine(64'000'000);
        CHECK(s_admits == brio::delay_us(S{}, us));
    }
    // SysTick off: both forms refuse, the judge after one read.
    quiet_machine(64'000'000);
    sim::m.enabled = false;
    CHECK_FALSE(brio::delay_admits(D{}, 100u));
    CHECK(sim::m.accesses == 1u);
    quiet_machine(64'000'000);
    sim::m.enabled = false;
    CHECK_FALSE(brio::delay_admits(S{}, 100u));
    // A rate not settled: the dynamic judge refuses, as the wait does.
    quiet_machine(64'000'000);
    sim::m.settled = false;
    CHECK_FALSE(brio::delay_admits(D{}, 100u));
    quiet_machine(64'000'000);
    sim::m.settled = false;
    CHECK_FALSE(brio::delay_us(D{}, 100u));
}

TEST_CASE("the judge reads one consistent state: a move landing inside its reading is judged after the move") {
    // A fall from 64 MHz to 16 MHz, the tick restarted at 16 MHz, landing
    // before each of the judge's reads in turn. 900 us is 57600 cycles at
    // 64 MHz (under its 64000 period: admitted) and 14400 at 16 MHz (under
    // 16000: admitted); 1500 us is past both periods. The answer must be one
    // of the two states', never a rate paired with the other's period.
    using D = Clock<64'000'000, 16'000'000>;
    for (uint32_t land = 1; land <= entry_reads + 2u; ++land) {
        CAPTURE(land);
        for (uint32_t us : {900u, 1500u}) {
            quiet_machine(64'000'000);
            sim::m.land_at = land;
            sim::m.to_hz = 16'000'000;
            sim::m.to_index = 1;
            sim::m.commit_tick = true;
            const bool a = brio::delay_admits(D{}, us);
            CHECK(a == (us == 900u));
        }
    }
    // The pairing the consistent reading prevents: the 64 MHz factor read
    // before the move, the 16 MHz period after it - 900 us at 64 cycles is
    // 57600, past 16000: a reading that mixed them would refuse 900 us.
}

TEST_CASE("the binding: serve is the wait, judge is delay_admits, unbound refuses both") {
    using D = Clock<64'000'000, 16'000'000>;
    const brio::DelayBound bound = &brio::delay_bound<D>;
    quiet_machine(64'000'000);
    const double t0 = sim::m.wall_us;
    CHECK(bound(100u, true));
    CHECK(sim::m.wall_us - t0 >= 100.0);
    quiet_machine(64'000'000);
    CHECK(bound(100u, false));
    CHECK(sim::m.wall_us <= static_cast<double>(entry_reads) * 20.0 / 64.0 + 1e-9);
    quiet_machine(64'000'000);
    sim::m.enabled = false;
    CHECK_FALSE(bound(100u, true));
    CHECK_FALSE(bound(100u, false));
    const brio::DelayBound none = &brio::delay_unbound;
    quiet_machine(64'000'000);
    CHECK_FALSE(none(100u, true));
    CHECK_FALSE(none(100u, false));
    CHECK(sim::m.accesses == 0u);
}

namespace {
/// A dynamic clock with a failure body: its fallback the rate at index 1.
struct FallingClock : Clock<250'000'000, 32'000'000, 8'000'000> {
    static constexpr uint8_t fallback_index() { return 1u; }
};
}   // namespace

TEST_CASE("the floor of a time-out through a fall: the fallback's cycles per microsecond, 0 where no fall exists") {
    static_assert(brio::delay_fall_per_us<FallingClock>() == 32u);
    static_assert(brio::delay_fall_per_us<Clock<64'000'000, 16'000'000>>() == 0u);   // no failure body
    static_assert(brio::delay_fall_per_us<StaticClock<64'000'000>>() == 0u);
    CHECK(true);
}
