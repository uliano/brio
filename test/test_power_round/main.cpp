// Host tests for the commitment (util/power.hpp's declared machine and
// util/bus_master.hpp's hold): a program whose platform type declares a
// dynamic clock in its managed platform type (Managed) and a deep sleep site, its power
// manager's clock round and sleep round over a real Tenuto pack, a bus
// object on a scripted engine and a voter that answers as the test says.
// Every case is a run the design names (docs/design/power.md, "A vote is
// a commitment"): a late request during a round, a clock round with one
// user busy then ready, the deadline, a release whose post finds a full
// queue, new work while holding in a sleep round, the forced commit
// during a round; and the start call, the shallow idle armed with no
// round, one round at a time.
// Run with: ctest --preset host (or ctest --preset host -R <suite name>)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "host/platform.hpp"
#include "host/sim_clock.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time_event.hpp"
#include "util/bus_master.hpp"
#include "util/power.hpp"
#include "util/test_rate.hpp"

namespace {

using brio::BusDone;
using brio::ClockReady;
using brio::ClockState;
using brio::HostPlatform;
using brio::PrepareRate;
using brio::PrepareSleep;
using brio::RateChange;
using brio::RateOutcome;
using brio::RateRequested;
using brio::RateResult;
using brio::Resume;
using brio::SleepDepth;
using brio::SleepRequested;
using brio::SleepVote;
using brio::TransferDone;

/// The order things happened in, one line per fact, for the cases that
/// judge an order (a request started only after the Resume, the site
/// disarmed before a held transfer starts).
std::vector<std::string> trace;

/// A transmitter as a clock user: busy while bytes are left in it.
struct FakeUart {
    static inline uint16_t bytes_left = 0;
    static inline uint32_t committed_hz = 0;
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return bytes_left != 0u ? ClockReady::busy : ClockReady::ready; }
    static void commit(uint32_t hz) {
        committed_hz = hz;
        trace.emplace_back("switch");
    }
    static void reset() {
        bytes_left = 0;
        committed_hz = 0;
    }
};

/// The scripted engine, a clock user too: a transfer stays in flight until
/// the test posts its TransferDone; fail_over() cuts it and raises the
/// clock_lost() edge, as the families' hosts do.
struct FakeBus {
    struct Request {
        uint8_t id;
        brio::ReplyTo<BusDone> reply;
    };
    static inline std::vector<uint8_t> started;
    static inline bool in_flight = false;
    static inline bool lost = false;
    static inline bool synchronous = false;   ///< start() ends the transfer inside itself

    static bool start(const Request& r) {
        started.push_back(r.id);
        trace.emplace_back("start " + std::to_string(r.id));
        in_flight = !synchronous;
        return synchronous;
    }
    static uint8_t status() { return brio::bus_ok; }
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return in_flight ? ClockReady::busy : ClockReady::ready; }
    static void commit(uint32_t) {}
    static bool fail_over(uint32_t) {
        if (in_flight) {
            in_flight = false;
            lost = true;
        }
        return true;
    }
    static bool clock_lost() {
        const bool l = lost;
        lost = false;
        return l;
    }
    static void reset() {
        started.clear();
        in_flight = false;
        lost = false;
        synchronous = false;
    }
};

using Clock = brio::SimDynamicClock<brio::SimRates<48'000'000, 24'000'000, 8'000'000>, FakeUart, FakeBus>;

/// A site that remembers, with every rung.
struct Site {
    static inline uint16_t arms = 0;
    static inline SleepDepth state = SleepDepth::none;
    static bool arm(SleepDepth d) {
        ++arms;
        state = d;
        trace.emplace_back("arm");
        return true;
    }
    static void disarm() {
        if (state != SleepDepth::none) {
            trace.emplace_back("disarm");
        }
        state = SleepDepth::none;
    }
    static SleepDepth armed() { return state; }
    static void reset() {
        arms = 0;
        state = SleepDepth::none;
    }
};

/// The host platform with a place to land an interrupt: the queues call
/// interleave_point() between their shared accesses, and the shared words
/// at every access (kernel/platform.hpp's host members), so a case can run
/// the failure's handler there.
struct ExploringHost : HostPlatform {
    static inline void (*hook)() = nullptr;
    static void interleave_point() {
        if (hook != nullptr) {
            hook();
        }
    }
};

using DP = brio::Managed<ExploringHost, Clock>;
using TE = brio::TimeEvents<DP>;

static_assert(brio::votes_commit<DP>());
static_assert(brio::declares_dynamic_clock<DP>());
static_assert(!brio::votes_commit<HostPlatform>());

struct Requester;
struct Probe;
using Bus = brio::BusMaster<FakeBus, DP, 2>;
constexpr brio::PowerConfig config{.min_deep_ticks = 2, .rate_deadline_ticks = 10};
using Pm = brio::PowerManager<DP, Site, config, Bus, Probe>;

/// Whoever asks: records each outcome.
struct Requester : brio::Fsm<Requester, RateOutcome, SleepVote, BusDone> {
    using Base = brio::Fsm<Requester, RateOutcome, SleepVote, BusDone>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline brio::EventQueue<Event, 16, DP> queue;
    static inline std::vector<RateResult> rates;
    static inline std::vector<bool> sleeps;
    static inline std::vector<uint8_t> done;
    static void init() { Base::start(&only); }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return Base::handled(); },
            [](brio::Exit) { return Base::handled(); },
            [](RateOutcome o) {
                rates.push_back(o.result);
                trace.emplace_back("outcome");
                return Base::handled();
            },
            [](SleepVote v) {
                sleeps.push_back(v.ok);
                return Base::handled();
            },
            [](BusDone d) {
                done.push_back(d.status);
                trace.emplace_back("done " + std::to_string(d.status));
                return Base::handled();
            });
    }
    static void reset() {
        rates.clear();
        sleeps.clear();
        done.clear();
    }
};

/// A voter of the test's own: answers at once with `answer`, or withholds
/// its answer (`withhold`) until the test calls answer_now(); counts its
/// Resumes. A small queue, so a test can fill it.
struct Junk {};
struct Probe : brio::Fsm<Probe, PrepareSleep, PrepareRate, Resume, Junk> {
    using Base = brio::Fsm<Probe, PrepareSleep, PrepareRate, Resume, Junk>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline brio::EventQueue<Event, 2, DP> queue;
    static inline bool answer = true;
    static inline bool withhold = false;
    static inline brio::ReplyTo<SleepVote> kept{};
    static inline uint16_t resumes = 0;
    static inline uint16_t asked = 0;
    static void init() { Base::start(&only); }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static void take(brio::ReplyTo<SleepVote> r) {
        ++asked;
        if (withhold) {
            kept = r;
        } else {
            r.send(SleepVote{answer});
        }
    }
    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return Base::handled(); },
            [](brio::Exit) { return Base::handled(); },
            [](const PrepareSleep& p) {
                take(p.reply);
                return Base::handled();
            },
            [](const PrepareRate& p) {
                take(p.reply);
                return Base::handled();
            },
            [](Resume) {
                ++resumes;
                trace.emplace_back("resume probe");
                return Base::handled();
            },
            [](Junk) { return Base::handled(); });
    }
    static void answer_now(bool ok) {
        withhold = false;
        kept.send(SleepVote{ok});
        kept = brio::ReplyTo<SleepVote>{};
    }
    static void reset() {
        answer = true;
        withhold = false;
        kept = brio::ReplyTo<SleepVote>{};
        resumes = 0;
        asked = 0;
    }
};

using K = brio::Tenuto<DP, Requester, Probe, Bus, Pm>;

void drain() {
    while (K::step()) {
    }
}

/// One tick of the virtual clock, then every matured time event, then
/// every queue drained.
void tick(uint32_t n = 1) {
    for (uint32_t i = 0; i < n; ++i) {
        HostPlatform::ticks = HostPlatform::ticks + 1u;
        (void)TE::process();
        drain();
    }
}

void fresh() {
    HostPlatform::reset();
    ExploringHost::hook = nullptr;
    TE::clear_all();
    trace.clear();
    FakeUart::reset();
    FakeBus::reset();
    Site::reset();
    Requester::reset();
    Probe::reset();
    brio::SimClockBench::reset();
    (void)Clock::init();
    K::init_all();
    drain();
}

void request_rate(uint8_t index) {
    REQUIRE(brio::post<Pm>(RateRequested{Clock::rate_hz(index), brio::reply_to<Requester, RateOutcome>()}));
}

void request_sleep(SleepDepth d) {
    REQUIRE(brio::post<Pm>(SleepRequested{d, brio::reply_to<Requester, SleepVote>()}));
}

void request_bus(uint8_t id) {
    REQUIRE(brio::post<Bus>(FakeBus::Request{id, brio::reply_to<Requester, BusDone>()}));
}

void complete_bus() {
    FakeBus::in_flight = false;
    REQUIRE(brio::post<Bus>(TransferDone{brio::bus_ok}));
}

size_t at(const std::string& what) {
    for (size_t i = 0; i < trace.size(); ++i) {
        if (trace[i] == what) {
            return i;
        }
    }
    return trace.size();
}

} // namespace

TEST_CASE("the start call puts the declared clock in its running state; a direct set is refused") {
    fresh();
    CHECK(Clock::state() == ClockState::running);
    CHECK(brio::SimClockBench::set<Clock>(24'000'000) == RateChange::refused);
    CHECK(Clock::hz() == 48'000'000u);
}

TEST_CASE("a clock round with every voter quiet: the switch, then one Resume each") {
    fresh();
    request_rate(1);
    drain();
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::done);
    CHECK(Clock::hz() == 24'000'000u);
    CHECK(Probe::asked == 1);
    CHECK(Probe::resumes == 1);
    CHECK(at("switch") < at("resume probe"));
    CHECK(Pm::releases_owed() == 0u);
}

TEST_CASE("a clock round with one user busy, then ready: the voters held, the switch at the next tick") {
    fresh();
    FakeUart::bytes_left = 3;
    request_rate(2);
    drain();
    CHECK(Requester::rates.empty());   // the transmitter is not drained
    CHECK(Probe::resumes == 0);        // every voter still holding
    tick(2);
    CHECK(Requester::rates.empty());
    FakeUart::bytes_left = 0;          // the ring ran dry
    tick();
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::done);
    CHECK(Clock::hz() == 8'000'000u);
    CHECK(FakeUart::committed_hz == 8'000'000u);
    CHECK(Probe::resumes == 1);
}

TEST_CASE("a RoundRetry posted at the drain edge tries the switch before the tick") {
    fresh();
    FakeUart::bytes_left = 1;
    request_rate(1);
    drain();
    CHECK(Requester::rates.empty());
    FakeUart::bytes_left = 0;
    REQUIRE(brio::post<Pm>(brio::RoundRetry{}));
    drain();
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::done);
}

TEST_CASE("a late request during a clock round is held, then served after the Resume") {
    fresh();
    Probe::withhold = true;            // the round stays open
    request_rate(1);
    drain();
    request_bus(7);                    // the bus said ok: it holds
    drain();
    CHECK(FakeBus::started.empty());
    Probe::answer_now(true);
    drain();
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::done);
    REQUIRE(FakeBus::started.size() == 1);
    CHECK(at("switch") < at("start 7"));
}

TEST_CASE("a bus asked with a transfer in flight finishes it, says ok at its end, and holds the rest") {
    fresh();
    request_bus(1);
    drain();
    REQUIRE(FakeBus::in_flight);
    request_rate(1);
    drain();
    request_bus(2);                    // waits behind the finishing tenure
    drain();
    CHECK(Requester::rates.empty());
    complete_bus();                    // the tenure ends: ok, hold
    drain();
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::done);
    REQUIRE(FakeBus::started.size() == 2);
    CHECK(at("done 0") < at("switch"));
    CHECK(at("switch") < at("start 2"));
}

TEST_CASE("the deadline: Resume to all, the requester told, the late answer closes the accounts") {
    fresh();
    Probe::withhold = true;
    request_rate(1);
    drain();
    tick(9);
    CHECK(Requester::rates.empty());
    tick(1);
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::deadline);
    CHECK(Clock::hz() == 48'000'000u);
    CHECK(Probe::resumes == 1);
    request_rate(1);                   // the probe's answer is still owed
    drain();
    REQUIRE(Requester::rates.size() == 2);
    CHECK(Requester::rates[1] == RateResult::busy);
    Probe::answer_now(true);           // counted only to close the accounts
    drain();
    request_rate(1);
    drain();
    REQUIRE(Requester::rates.size() == 3);
    CHECK(Requester::rates[2] == RateResult::done);
}

TEST_CASE("the deadline with a driver still busy") {
    fresh();
    FakeUart::bytes_left = 100;
    request_rate(1);
    drain();
    tick(10);
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::deadline);
    CHECK(Clock::hz() == 48'000'000u);
    CHECK(Probe::resumes == 1);
}

TEST_CASE("a voter's no ends a clock round refused") {
    fresh();
    Probe::answer = false;
    request_rate(1);
    drain();
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::refused);
    CHECK(Probe::resumes == 1);
    CHECK(Clock::hz() == 48'000'000u);
}

TEST_CASE("a release whose post finds a full queue is owed, retried, and holds off the next round") {
    fresh();
    Probe::withhold = true;
    request_rate(1);
    drain();
    Probe::answer_now(true);
    // Fill the probe's queue before the manager concludes: its Resume is
    // refused, and the manager keeps it owed.
    while (brio::post<Probe>(Junk{})) {
    }
    // The manager served before the probe (a pack that ranks it higher):
    // the probe's queue is still full when the Resume is posted.
    using Kh = brio::Tenuto<DP, Requester, Pm, Probe, Bus>;
    REQUIRE(Kh::step());               // the manager concludes: switch, Resume refused
    CHECK(Pm::releases_owed() != 0u);
    request_rate(2);                   // refused while a release is owed
    REQUIRE(Kh::step());               // the requester's outcome first
    REQUIRE(Kh::step());               // the manager: the retry refused again, the request busy
    CHECK(Pm::releases_owed() != 0u);
    drain();                           // the probe drains its junk
    CHECK(Probe::resumes == 0);
    tick();                            // the retry tick delivers the Resume
    CHECK(Probe::resumes == 1);
    CHECK(Pm::releases_owed() == 0u);
    REQUIRE(Requester::rates.size() == 2);
    CHECK(Requester::rates[0] == RateResult::done);
    CHECK(Requester::rates[1] == RateResult::busy);
}

TEST_CASE("new work while holding in a sleep round, during the count: the round ends refused") {
    fresh();
    Probe::withhold = true;
    request_sleep(SleepDepth::deep);
    drain();
    request_bus(5);                    // the bus holds: it says so through its kept reply
    drain();
    REQUIRE(Requester::sleeps.size() == 1);
    CHECK(!Requester::sleeps[0]);
    CHECK(Site::arms == 0);
    REQUIRE(FakeBus::started.size() == 1);   // released by its Resume
    Probe::answer_now(true);
    drain();
    CHECK(Probe::resumes == 1);
}

TEST_CASE("new work while holding in a sleep round, once armed: the wake, the site disarmed before it starts") {
    fresh();
    request_sleep(SleepDepth::deep);
    drain();
    REQUIRE(Requester::sleeps.size() == 1);
    CHECK(Requester::sleeps[0]);
    CHECK(Site::state == SleepDepth::deep);
    request_bus(9);
    drain();
    CHECK(Site::state == SleepDepth::none);
    REQUIRE(FakeBus::started.size() == 1);
    CHECK(at("disarm") < at("start 9"));
    CHECK(Probe::resumes == 1);
}

TEST_CASE("the shallow idle is armed at once: no voter asked") {
    fresh();
    request_sleep(SleepDepth::light);
    drain();
    REQUIRE(Requester::sleeps.size() == 1);
    CHECK(Requester::sleeps[0]);
    CHECK(Site::state == SleepDepth::light);
    CHECK(Probe::asked == 0);
    request_sleep(SleepDepth::none);   // the wake path's acknowledgement
    drain();
    CHECK(Site::state == SleepDepth::none);
    CHECK(Probe::resumes == 0);
}

TEST_CASE("one round at a time: a clock request during a sleep round is answered busy") {
    fresh();
    Probe::withhold = true;
    request_sleep(SleepDepth::deep);
    drain();
    request_rate(1);
    drain();
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::busy);
    Probe::answer_now(true);
    drain();
    CHECK(Site::state == SleepDepth::deep);
}

TEST_CASE("the forced commit during a clock round: the round abandoned, the cut transfer answered through the bus") {
    fresh();
    request_bus(3);
    drain();
    Probe::withhold = true;
    request_rate(1);
    drain();
    brio::SimClockBench::crystal_fails();
    CHECK(Pm::failure_isr());          // the handler's body: the clock's record and the flag
    CHECK(Pm::queue.empty());          // nothing posted from the failure's handler
    drain();
    CHECK(Requester::rates.empty());   // no event yet: the ring is the tick's
    DP::kernel_turn();                 // the loop's turn rings the manager
    drain();
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::failed);
    CHECK(Clock::hz() == 8'000'000u);  // the fallback, the pack's last
    REQUIRE(Requester::done.size() == 1);
    CHECK(Requester::done[0] == brio::clock_lost_status);
    CHECK(Probe::resumes == 1);
    Probe::answer_now(true);
    drain();
    CHECK(Pm::releases_owed() == 0u);
}

TEST_CASE("the failure's ring lost to a full queue: the next dispatch follows anyway") {
    fresh();
    brio::SimClockBench::crystal_fails();
    CHECK(Clock::failure_isr());       // the clock's body alone, no ring
    CHECK(Clock::state() == ClockState::failed);
    request_sleep(SleepDepth::none);   // any event the manager dispatches
    drain();
    CHECK(Clock::state() == ClockState::running);
}

TEST_CASE("the failure's handler touches no queue: the manager's queue is the same bytes before and after") {
    fresh();
    request_rate(1);                   // an event waiting in the manager's queue
    std::vector<unsigned char> before(sizeof(Pm::queue));
    std::memcpy(before.data(), &Pm::queue, sizeof(Pm::queue));
    brio::SimClockBench::crystal_fails();
    CHECK(Pm::failure_isr());
    CHECK(std::memcmp(before.data(), &Pm::queue, sizeof(Pm::queue)) == 0);
    DP::kernel_turn();
    drain();
    CHECK(Clock::state() == ClockState::running);
}

namespace {
uint32_t points = 0;
uint32_t land_at = 0;
bool landed = false;
void count_point() { ++points; }
void land_failure() {
    if (!landed && ++points == land_at) {
        landed = true;
        brio::SimClockBench::crystal_fails();
        (void)Pm::failure_isr();
    }
}
/// One run of the scenario: a transfer and a clock round, the probe's
/// late answer, then the tick's handler and whatever the run left in
/// flight completed.
void scenario() {
    request_bus(3);
    drain();
    Probe::withhold = true;
    request_rate(1);
    drain();
    Probe::answer_now(true);
    drain();
    ExploringHost::hook = nullptr;
    DP::kernel_turn();
    drain();
    if (FakeBus::in_flight) {
        complete_bus();
        drain();
    }
    tick(12);                          // past any deadline still armed
}
} // namespace

TEST_CASE("the failure landed at every interleaving point of a round: every answer once, no queue hurt") {
    fresh();
    points = 0;
    ExploringHost::hook = &count_point;
    scenario();
    const uint32_t total = points;
    REQUIRE(total > 10u);
    for (uint32_t n = 1; n <= total; ++n) {
        CAPTURE(n);
        fresh();
        points = 0;
        land_at = n;
        landed = false;
        ExploringHost::hook = &land_failure;
        scenario();
        CHECK(landed);
        CHECK(Clock::state() != ClockState::failed);   // the forced commit followed
        CHECK(Requester::rates.size() == 1u);           // the round answered once
        CHECK((Requester::rates.empty() || Requester::rates[0] == RateResult::done ||
               Requester::rates[0] == RateResult::failed));
        CHECK(Requester::done.size() == 1u);            // the transfer answered once
        CHECK(Pm::releases_owed() == 0u);
        CHECK(Pm::queue.empty());
        CHECK(Bus::queue.empty());
        CHECK(Probe::queue.empty());
        CHECK(Requester::queue.empty());
        CHECK(Pm::queue.overflows() == 0u);
    }
}

namespace {
/// A second round of each kind, after whatever ended the first, with no
/// init_all() between: a deep sleep round armed and woken by a request at
/// depth none, then a clock round switched. Both must run to their end.
void second_rounds(uint8_t rate_index) {
    Probe::withhold = false;
    Probe::answer = true;
    FakeUart::bytes_left = 0;
    const size_t sleeps = Requester::sleeps.size();
    const size_t rates = Requester::rates.size();
    const uint16_t resumes = Probe::resumes;
    request_sleep(SleepDepth::deep);
    drain();
    REQUIRE(Requester::sleeps.size() == sleeps + 1u);
    CHECK(Requester::sleeps.back());
    CHECK(Site::state == SleepDepth::deep);
    request_sleep(SleepDepth::none);
    drain();
    CHECK(Site::state == SleepDepth::none);
    request_rate(rate_index);
    drain();
    REQUIRE(Requester::rates.size() == rates + 1u);
    CHECK(Requester::rates.back() == RateResult::done);
    CHECK(Clock::hz() == Clock::rate_hz(rate_index));
    CHECK(Probe::resumes == resumes + 2u);
}
} // namespace

TEST_CASE("second rounds after a wake by new work at the holding bus (the doorbell taken down)") {
    fresh();
    request_sleep(SleepDepth::deep);
    drain();
    request_bus(9);                    // the kept reply's doorbell wakes the armed round
    drain();
    complete_bus();
    drain();
    second_rounds(1);
}

TEST_CASE("second rounds after the deadline") {
    fresh();
    Probe::withhold = true;
    request_rate(1);
    drain();
    tick(10);
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::deadline);
    Probe::answer_now(true);
    drain();
    second_rounds(2);
}

TEST_CASE("second rounds after a round abandoned by a crystal's failure") {
    fresh();
    Probe::withhold = true;
    request_rate(1);
    drain();
    brio::SimClockBench::crystal_fails();
    CHECK(Pm::failure_isr());
    DP::kernel_turn();
    drain();
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::failed);
    Probe::answer_now(true);
    drain();
    second_rounds(1);                  // the fallback is index 2: a switch to 1
}

TEST_CASE("second rounds after a switch the hardware failed") {
    fresh();
    brio::SimClockBench::fail_next = true;
    request_rate(1);
    drain();
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::failed);
    second_rounds(1);
}

TEST_CASE("a kept reply of the round before is not counted in the next (the round's parity)") {
    // The manager ranked above the bus: round k ends refused by the probe
    // and its Resume waits in the bus's queue behind the bus's question
    // and a request; the bus says ok to round k late, the accounts close,
    // round k+1 begins - and only then does the still-holding bus meet the
    // request and send its kept reply, round k's.
    using Km = brio::Tenuto<DP, Requester, Pm, Probe, Bus>;
    fresh();
    Probe::answer = false;
    FakeBus::synchronous = true;
    request_sleep(SleepDepth::deep);
    REQUIRE(Km::step());               // the manager asks
    REQUIRE(Km::step());               // the probe: no
    request_bus(4);                    // behind the bus's question
    REQUIRE(Km::step());               // the manager: round k refused, Resume to both
    REQUIRE(Km::step());               // the requester told no
    REQUIRE(Km::step());               // the probe's Resume
    REQUIRE(Km::step());               // the bus: ok to round k, late; it holds
    REQUIRE(Requester::sleeps.size() == 1u);
    CHECK(!Requester::sleeps[0]);
    Probe::answer = true;
    request_sleep(SleepDepth::deep);
    REQUIRE(Km::step());               // the manager: the late answer closes the accounts
    REQUIRE(Km::step());               // round k+1 begins
    while (Km::step()) {
    }
    REQUIRE(Requester::sleeps.size() == 2u);
    CHECK(Requester::sleeps[1]);       // armed: round k's kept reply was dropped
    CHECK(Site::state == SleepDepth::deep);
    CHECK(FakeBus::started.size() == 1u);
}

TEST_CASE("a request at depth none is always answered ok, even while a round runs") {
    fresh();
    Probe::withhold = true;
    request_rate(1);
    drain();
    request_sleep(SleepDepth::none);
    drain();
    REQUIRE(Requester::sleeps.size() == 1);
    CHECK(Requester::sleeps[0]);
    Probe::answer_now(true);
    drain();
    REQUIRE(Requester::rates.size() == 1);
    CHECK(Requester::rates[0] == RateResult::done);
}

TEST_CASE("init(hz) is refused once the kernel runs; a bench round is refused inside a dispatch") {
    fresh();
    CHECK_FALSE(Clock::init(24'000'000));      // running: the rate changes through the round alone
    CHECK(Clock::hz() == 48'000'000u);
    brio::dispatching<ExploringHost> = 0;      // as a dispatch on the base platform would
    CHECK(brio::RateRound<DP>::set(24'000'000) == RateChange::refused);
    brio::dispatching<ExploringHost> = brio::no_dispatch;
    CHECK(Clock::hz() == 48'000'000u);
}

namespace {
/// A pack with two rates at one figure fed alike, two on an internal RC
/// oscillator: no frequency chooses between them, so the manager takes the
/// request by index alone, and the hertz form does not compile (a negative
/// fixture per family with such packs).
using DupClock = brio::SimDynamicClock<brio::SimRates<48'000'000, 24'000'000, 24'000'000, 8'000'000>, FakeUart>;
using DupP = brio::Managed<ExploringHost, DupClock>;
using DupRound = brio::RateRound<DupP>;
static_assert(DupRound::Pm::rate_by_index && !DupRound::Pm::rate_by_hz);
static_assert(Pm::rate_by_hz && !Pm::rate_by_index);
static_assert(DupClock::index_of(24'000'000) == DupClock::rate_count);   // the figure names none

/// A pack with a crystal's rate beside its RC twin at 48 MHz (rate 1 the
/// crystal's PLL, rate 0 the internal oscillator's) and at 8 MHz (rate 3
/// the bare crystal, rate 2 the bare RC): the crystal is the default, so
/// the hertz form compiles and names the crystal's, and the RC twin is
/// named by index - the manager takes both.
using TwinClock = brio::SimDynamicClock<
    brio::SimCrystalRates<0b1010u, 48'000'000, 48'000'000, 8'000'000, 8'000'000, 24'000'000>, FakeUart>;
using TwinP = brio::Managed<ExploringHost, TwinClock>;
using TwinRound = brio::RateRound<TwinP>;
static_assert(TwinRound::Pm::rate_by_hz && TwinRound::Pm::rate_by_index);
static_assert(TwinClock::index_of(48'000'000) == 1u && TwinClock::index_of(8'000'000) == 3u);
static_assert(TwinClock::index_of(24'000'000) == 4u && TwinClock::index_of(12'000'000) == TwinClock::rate_count);
/// Two crystal rates and one RC rate at a figure: open again.
using OpenClock = brio::SimDynamicClock<brio::SimCrystalRates<0b011u, 48'000'000, 48'000'000, 48'000'000>, FakeUart>;
static_assert(OpenClock::index_of(48'000'000) == OpenClock::rate_count && !OpenClock::rates_named_by_hz());
static_assert(!brio::detail::rates_by_hz<OpenClock>() && brio::detail::rates_by_hz<TwinClock>());
} // namespace

TEST_CASE("a crystal's rate and its RC twin: the round by hertz lands on the crystal's, by index on either") {
    HostPlatform::reset();
    brio::SimClockBench::reset();
    FakeUart::reset();
    (void)TwinClock::init();                      // rate 0, the RC's 48 MHz
    CHECK(TwinClock::rate_index() == 0u);
    CHECK(TwinRound::set(48'000'000) == RateChange::done);
    CHECK(TwinClock::rate_index() == 1u);         // the crystal's 48 MHz, not the RC's at index 0
    CHECK(TwinRound::set(8'000'000) == RateChange::done);
    CHECK(TwinClock::rate_index() == 3u);         // the bare crystal
    CHECK(TwinRound::set_index(TwinClock::index_of(48'000'000) - 1u) == RateChange::done);
    CHECK(TwinClock::rate_index() == 0u);         // the RC twin, by index
    CHECK(TwinRound::set_index(2) == RateChange::done);
    CHECK(TwinClock::rate_index() == 2u);
    CHECK(TwinRound::set(24'000'000) == RateChange::done);
    CHECK(TwinClock::rate_index() == 4u);         // a figure of its own
    CHECK(TwinRound::set(12'000'000) == RateChange::refused);
    CHECK(TwinClock::rate_index() == 4u);
}

TEST_CASE("init(hz) names a rate by the same rule") {
    using Boot = brio::SimDynamicClock<brio::SimCrystalRates<0b10u, 48'000'000, 48'000'000, 8'000'000>, FakeUart>;
    brio::SimClockBench::reset();
    CHECK(Boot::init(48'000'000));
    CHECK(Boot::rate_index() == 1u);              // the crystal's twin
    (void)DupClock::init();                       // back to `boot`: init(hz) is a boot's verb
    CHECK_FALSE(DupClock::init(24'000'000));      // twins fed alike: the figure names no rate
    CHECK(DupClock::rate_index() == 0u);
}

TEST_CASE("two rates at one figure: the round names the rate by index and lands on that one") {
    HostPlatform::reset();
    brio::SimClockBench::reset();
    FakeUart::reset();
    (void)DupClock::init();
    CHECK(DupRound::set_index(2) == RateChange::done);
    CHECK(DupClock::rate_index() == 2u);       // the second 24 MHz, not the first
    CHECK(DupRound::set_index(1) == RateChange::done);
    CHECK(DupClock::rate_index() == 1u);
    CHECK(DupRound::set_index(0) == RateChange::done);
}
