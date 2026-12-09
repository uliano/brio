// Host tests for util/block_stream.hpp: the BlockSource/BlockPlayer
// concepts and BlockRelay - filled blocks handed to subscribers as
// Lease::dispatch loans, returned to their source on the relay's next
// dispatch, one block per source per dispatch, self-post whenever a
// loan is outstanding, and the accounting passed through rather than
// duplicated.
// Run with: ctest --preset host (or ctest --preset host -R <suite name>)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <array>
#include <cstdint>
#include <variant>
#include <vector>

#include "host/platform.hpp"
#include "util/block_stream.hpp"

namespace {

using brio::BlockDone;
using brio::BlockReady;
using brio::HostPlatform;

// A scripted source honest to the ping-pong contract util/block_stream.hpp
// states: two buffers, at most one being filled and at most two pending,
// an overrun SKIPPING the fill rather than tearing the held buffer, and
// release() restarting a stalled stream. The `id` makes two sources two
// (the MeterLatch convention).
template <uint8_t id>
struct SimSource {
    using element = uint16_t;
    static constexpr uint16_t block_len = 4;

    static inline std::array<std::array<uint16_t, block_len>, 2> buf{};
    static inline uint8_t fill = 0;
    static inline uint8_t drain = 0;
    static inline uint8_t pending = 0;
    static inline bool stalled_now = false;
    static inline uint32_t laps_n = 0;
    static inline uint32_t overruns_n = 0;
    static inline int releases = 0;
    static inline int restarts = 0;

    static volatile uint16_t* ready() {
        return pending != 0 ? buf[drain].data() : nullptr;
    }
    static uint16_t ready_length() { return pending != 0 ? block_len : 0; }
    static bool release() {
        if (pending == 0) {
            return false;
        }
        --pending;
        drain ^= 1;
        ++releases;
        if (stalled_now) {
            stalled_now = false;
            ++restarts;
        }
        return true;
    }
    static uint32_t laps() { return laps_n; }
    static uint32_t overruns() { return overruns_n; }
    static bool stalled() { return stalled_now; }

    // ---- test side ----------------------------------------------------
    /// The stimulus: one block just filled, values seeded from `base`.
    /// Mirrors the engine: a completion with both buffers already held
    /// is an overrun and a stall - the buffer is NOT overwritten.
    static void complete_block(uint16_t base) {
        if (pending >= 2) {
            ++overruns_n;
            stalled_now = true;
            return;
        }
        for (uint16_t k = 0; k < block_len; ++k) {
            buf[fill][k] = static_cast<uint16_t>(base + k);
        }
        fill ^= 1;
        ++pending;
        ++laps_n;
    }
    static void reset() {
        buf = {};
        fill = drain = pending = 0;
        stalled_now = false;
        laps_n = overruns_n = 0;
        releases = restarts = 0;
    }
};

using SrcA = SimSource<0>;
using SrcB = SimSource<1>;

static_assert(brio::BlockSource<SrcA>);
static_assert(brio::BlockSource<SrcB>);

// The playback half of the vocabulary, concept-checked against a
// minimal fake (each family's engines are concept-checked in its own
// fixture, where they are in scope).
struct FakePlayer {
    using element = uint16_t;
    static uint32_t laps() { return 0; }
    static uint32_t faults() { return 0; }
    static bool running() { return false; }
    static void stop() {}
};
static_assert(brio::BlockPlayer<FakePlayer>);

// The consumer: copies every block OUT during its dispatch (the loan's
// whole window) and remembers the raw pointer so a test can prove the
// storage was reused only after release.
struct Consumer : brio::Fsm<Consumer, BlockReady<uint16_t>> {
    using Base = brio::Fsm<Consumer, BlockReady<uint16_t>>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline brio::EventQueue<Event, 8, HostPlatform> queue;

    struct Got {
        uint8_t source;
        std::vector<uint16_t> data;
        const volatile uint16_t* raw;
    };
    static inline std::vector<Got> got;

    static void init() { Base::start(&only); }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return Base::handled(); },
            [](brio::Exit) { return Base::handled(); },
            [](BlockReady<uint16_t> b) {
                REQUIRE(static_cast<bool>(b.read() != nullptr));
                Got g{b.source, {}, b.read()};
                for (uint16_t k = 0; k < b.length; ++k) {
                    // A volatile load, then a plain value: reading a
                    // block IS copying it out of memory the compiler
                    // cannot see written.
                    const uint16_t v = b.read()[k];
                    g.data.push_back(v);
                }
                got.push_back(std::move(g));
                return Base::handled();
            });
    }
};

using Relay = brio::BlockRelay<HostPlatform, brio::Subscribers<Consumer>,
                               SrcA, SrcB>;

/// The kernel loop's essence, pack order Consumer THEN Relay: the
/// borrower is served before the lender runs again, which is the
/// contract the release timing rests on.
void run_scheduler() {
    for (;;) {
        if (auto e = Consumer::queue.pop()) {
            Consumer::dispatch(*e);
        } else if (auto r = Relay::queue.pop()) {
            Relay::dispatch(*r);
        } else {
            break;
        }
    }
}

void fresh_start() {
    SrcA::reset();
    SrcB::reset();
    Consumer::got.clear();
    while (Relay::queue.pop()) {
    }
    while (Consumer::queue.pop()) {
    }
    Consumer::init();
    Relay::init();
}

TEST_CASE("one block: lent whole, copied intact, returned after the "
          "consumer's dispatch") {
    fresh_start();
    SrcA::complete_block(100);
    brio::post<Relay>(BlockDone{});
    run_scheduler();

    REQUIRE(Consumer::got.size() == 1);
    CHECK(Consumer::got[0].source == 0);
    CHECK(Consumer::got[0].data ==
          std::vector<uint16_t>{100, 101, 102, 103});
    CHECK(Relay::published() == 1);
    // The loan came back: the buffer was released (by the relay's
    // self-posted second dispatch), and only AFTER the consumer ran.
    CHECK(SrcA::releases == 1);
    CHECK(SrcA::pending == 0);
}

TEST_CASE("the storage is reused only after release: the copy taken "
          "during the dispatch survives the source moving on") {
    fresh_start();
    SrcA::complete_block(100);
    brio::post<Relay>(BlockDone{});
    run_scheduler();
    // The source refills the SAME buffer (two completions advance the
    // fill index past both): the consumer's copy must not change.
    SrcA::complete_block(500);
    SrcA::complete_block(900);
    CHECK(Consumer::got[0].data ==
          std::vector<uint16_t>{100, 101, 102, 103});
}

TEST_CASE("two sources in one wakeup: both lent, list order is the "
          "source index") {
    fresh_start();
    SrcA::complete_block(10);
    SrcB::complete_block(20);
    brio::post<Relay>(BlockDone{});
    run_scheduler();

    REQUIRE(Consumer::got.size() == 2);
    CHECK(Consumer::got[0].source == 0);
    CHECK(Consumer::got[1].source == 1);
    CHECK(Consumer::got[0].data[0] == 10);
    CHECK(Consumer::got[1].data[0] == 20);
    CHECK(SrcA::releases == 1);
    CHECK(SrcB::releases == 1);
}

TEST_CASE("a stall drains in order and release restarts the stream") {
    fresh_start();
    SrcA::complete_block(100);
    SrcA::complete_block(200);   // both buffers pending
    SrcA::complete_block(300);   // nowhere to go: overrun + stall
    brio::post<Relay>(BlockDone{});
    run_scheduler();

    // Both held blocks arrive, once each, oldest first; the overrun is
    // the SOURCE's count and the skipped block's samples exist nowhere.
    REQUIRE(Consumer::got.size() == 2);
    CHECK(Consumer::got[0].data[0] == 100);
    CHECK(Consumer::got[1].data[0] == 200);
    CHECK(SrcA::overruns_n == 1);
    CHECK(SrcA::restarts == 1);   // the first release lifted the stall
    CHECK(SrcA::pending == 0);
    CHECK(Relay::overruns(0) == 1);
}

TEST_CASE("coalesced or extra wakeups neither lose nor duplicate a "
          "block") {
    fresh_start();
    SrcA::complete_block(1);
    // Three wakeups for one block (the ISR glue racing the self-post is
    // the real-world shape): the scan-everything dispatch makes the
    // extras no-ops.
    brio::post<Relay>(BlockDone{});
    brio::post<Relay>(BlockDone{});
    brio::post<Relay>(BlockDone{});
    run_scheduler();
    CHECK(Consumer::got.size() == 1);
    CHECK(SrcA::releases == 1);

    // And a steady stream through repeated wakeups: every block exactly
    // once, in order.
    for (uint16_t n = 0; n < 5; ++n) {
        SrcA::complete_block(static_cast<uint16_t>(1000 + 100 * n));
        brio::post<Relay>(BlockDone{});
        run_scheduler();
    }
    REQUIRE(Consumer::got.size() == 6);
    for (uint16_t n = 0; n < 5; ++n) {
        CHECK(Consumer::got[n + 1].data[0] == 1000 + 100 * n);
    }
    CHECK(Relay::published() == 6);
}

TEST_CASE("accounting is the source's, passed through by position") {
    fresh_start();
    SrcA::complete_block(1);
    SrcB::complete_block(2);
    SrcB::complete_block(3);
    brio::post<Relay>(BlockDone{});
    run_scheduler();
    CHECK(Relay::laps(0) == SrcA::laps());
    CHECK(Relay::laps(1) == SrcB::laps());
    CHECK(Relay::laps(0) == 1);
    CHECK(Relay::laps(1) == 2);
    CHECK(Relay::overruns(0) == 0);
    CHECK(Relay::source_count == 2);
}

// ---- a source that can tear -------------------------------------------
// A circular source's honesty (the CH32V203's DmaPingPongEngine): it cannot
// skip a held buffer, so a block held past one block's time is written
// under its holder, and its release() answers false. The relay must tell
// the subscribers which block it was (BlockTorn), after the fact; and it
// refuses at compile time a subscriber that could not receive one.
struct TearSource {
    using element = uint16_t;
    static constexpr bool can_tear = true;
    static constexpr uint16_t block_len = 4;
    static inline std::array<std::array<uint16_t, block_len>, 2> buf{};
    static inline uint8_t fill = 0;
    static inline uint8_t drain = 0;
    static inline uint8_t pending = 0;
    static inline uint8_t torn = 0;   // bit b: buffer b written under its holder
    static inline uint32_t overruns_n = 0;
    static inline uint8_t epoch_n = 0;
    static inline int releases = 0;
    static uint8_t epoch() { return epoch_n; }
    /// A new stream: every loan of the last voided, the epoch moved.
    static void restart() {
        ++epoch_n;
        fill = drain = pending = torn = 0;
    }

    static volatile uint16_t* ready() { return pending != 0 ? buf[drain].data() : nullptr; }
    static uint16_t ready_length() { return pending != 0 ? block_len : 0; }
    static bool release() {
        ++releases;
        if (pending == 0) {
            return false;
        }
        const uint8_t b = drain;
        --pending;
        drain ^= 1;
        if ((torn & (1u << b)) != 0u) {
            torn = static_cast<uint8_t>(torn & ~(1u << b));
            return false;
        }
        return true;
    }
    static uint32_t laps() { return 0; }
    static uint32_t overruns() { return overruns_n; }
    static bool stalled() { return pending >= 2; }

    static void complete_block(uint16_t base) {
        for (uint16_t k = 0; k < block_len; ++k) {
            buf[fill][k] = static_cast<uint16_t>(base + k);
        }
        if (pending == 0) {
            drain = fill;
        }
        fill ^= 1;
        ++pending;
    }
    /// The channel came round to the oldest held block: written under its
    /// holder.
    static void tear_held() {
        torn = static_cast<uint8_t>(torn | (1u << drain));
        ++overruns_n;
    }
    static void reset() {
        buf = {};
        fill = drain = pending = torn = 0;
        overruns_n = 0;
        epoch_n = 0;
        releases = 0;
    }
};
static_assert(brio::BlockSource<TearSource>);
static_assert(brio::block_source_has_epoch<TearSource>);
static_assert(brio::block_source_can_tear<TearSource>);
static_assert(!brio::block_source_can_tear<SrcA>);

struct TearConsumer : brio::Fsm<TearConsumer, BlockReady<uint16_t>, brio::BlockTorn> {
    using Base = brio::Fsm<TearConsumer, BlockReady<uint16_t>, brio::BlockTorn>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline brio::EventQueue<Event, 8, HostPlatform> queue;
    static inline std::vector<uint16_t> lent;    // the sequences lent
    static inline std::vector<uint16_t> torn;    // the sequences said torn
    static inline bool tear_during_dispatch = false;
    static inline bool restart_during_dispatch = false;
    static inline std::vector<uint8_t> streams;   // BlockReady::stream of each lend
    static inline std::vector<bool> voids;        // BlockTorn::voided of each tell
    static inline std::vector<bool> readable;     // read() non-null at each lend
    static inline bool restart_on_tear = false;   // a restart-on-tear policy, once
    static inline int tear_restarts = 0;

    static void init() { Base::start(&only); }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return Base::handled(); },
            [](brio::Exit) { return Base::handled(); },
            [](BlockReady<uint16_t> b) {
                lent.push_back(b.sequence);
                streams.push_back(b.stream);
                readable.push_back(b.read() != nullptr);
                if (restart_during_dispatch) {
                    restart_during_dispatch = false;
                    TearSource::restart();   // a new stream while this loan is out
                }
                if (tear_during_dispatch) {
                    TearSource::tear_held();   // the channel reaches the block while it is read
                }
                return Base::handled();
            },
            [](brio::BlockTorn t) {
                REQUIRE(t.source == 0);
                torn.push_back(t.sequence);
                voids.push_back(t.voided);
                if (!t.voided && restart_on_tear) {
                    restart_on_tear = false;
                    ++tear_restarts;
                    TearSource::restart();   // a restart inside the BlockTorn handler
                }
                return Base::handled();
            });
    }
};

using TearRelay = brio::BlockRelay<HostPlatform, brio::Subscribers<TearConsumer>, TearSource>;

void run_tear_scheduler() {
    for (;;) {
        if (auto e = TearConsumer::queue.pop()) {
            TearConsumer::dispatch(*e);
        } else if (auto r = TearRelay::queue.pop()) {
            TearRelay::dispatch(*r);
        } else {
            break;
        }
    }
}

TEST_CASE("a block written under its holder reaches the subscriber as BlockTorn, naming it") {
    TearSource::reset();
    TearConsumer::lent.clear();
    TearConsumer::torn.clear();
    TearConsumer::voids.clear();
    TearConsumer::readable.clear();
    while (TearRelay::queue.pop()) {
    }
    while (TearConsumer::queue.pop()) {
    }
    TearConsumer::init();
    TearRelay::init();

    // Two blocks read in time: lent as 0 and 1, released intact, no tear.
    TearConsumer::tear_during_dispatch = false;
    TearSource::complete_block(10);
    brio::post<TearRelay>(BlockDone{});
    run_tear_scheduler();
    TearSource::complete_block(20);
    brio::post<TearRelay>(BlockDone{});
    run_tear_scheduler();
    CHECK(TearConsumer::lent == std::vector<uint16_t>{0, 1});
    CHECK(TearConsumer::torn.empty());

    // The third read while the channel comes round to it: the subscriber
    // has already handled it when the relay's release finds it torn, and
    // is told after the fact - BlockTorn naming sequence 2.
    TearConsumer::tear_during_dispatch = true;
    TearSource::complete_block(30);
    brio::post<TearRelay>(BlockDone{});
    run_tear_scheduler();
    CHECK(TearConsumer::lent == std::vector<uint16_t>{0, 1, 2});
    REQUIRE(TearConsumer::torn.size() == 1);
    CHECK(TearConsumer::torn[0] == 2);
    CHECK_FALSE(TearConsumer::voids[0]);   // a tear, not a void
    CHECK(TearRelay::overruns(0) == 1);
    TearConsumer::tear_during_dispatch = false;
}

TEST_CASE("a restart with a loan out never waits: the loan is voided, told as BlockTorn, nothing released") {
    TearSource::reset();
    TearConsumer::lent.clear();
    TearConsumer::torn.clear();
    TearConsumer::streams.clear();
    TearConsumer::voids.clear();
    TearConsumer::readable.clear();
    while (TearRelay::queue.pop()) {
    }
    while (TearConsumer::queue.pop()) {
    }
    TearConsumer::init();
    TearRelay::init();
    TearConsumer::tear_during_dispatch = false;

    // A block lent as sequence 0 of stream 0; the subscriber restarts the
    // source inside its dispatch, the loan still out.
    TearConsumer::restart_during_dispatch = true;
    TearSource::complete_block(10);
    brio::post<TearRelay>(BlockDone{});
    run_tear_scheduler();
    // The relay found its loan of stream 0 under stream 1: nothing released
    // into the new stream, the loan told as torn.
    CHECK(TearSource::releases == 0);
    REQUIRE(TearConsumer::torn.size() == 1);
    CHECK(TearConsumer::torn[0] == 0);
    CHECK(TearConsumer::voids[0]);   // a void, not a tear
    CHECK(TearRelay::stream(0) == 1);

    // The new stream's first block lent as stream 1 and released intact.
    TearSource::complete_block(20);
    brio::post<TearRelay>(BlockDone{});
    run_tear_scheduler();
    REQUIRE(TearConsumer::streams.size() == 2);
    CHECK(TearConsumer::streams[0] == 0);
    CHECK(TearConsumer::streams[1] == 1);
    CHECK(TearSource::releases == 1);
    CHECK(TearConsumer::torn.size() == 1);
}

TEST_CASE("a restart inside the BlockTorn handler finds no BlockReady queued behind the tell, and a stale loan reads null") {
    TearSource::reset();
    TearConsumer::lent.clear();
    TearConsumer::torn.clear();
    TearConsumer::streams.clear();
    TearConsumer::voids.clear();
    TearConsumer::readable.clear();
    TearConsumer::tear_restarts = 0;
    while (TearRelay::queue.pop()) {
    }
    while (TearConsumer::queue.pop()) {
    }
    TearConsumer::init();
    TearRelay::init();

    // Two blocks filled; the first lent and torn while read; the second
    // pending, ready to be lent.
    TearConsumer::tear_during_dispatch = true;
    TearConsumer::restart_on_tear = true;
    TearSource::complete_block(10);
    TearSource::complete_block(20);
    brio::post<TearRelay>(BlockDone{});
    // Serve the relay's lend and the consumer's read only.
    REQUIRE(TearRelay::queue.pop());
    TearRelay::dispatch(TearRelay::Event{BlockDone{}});
    auto e = TearConsumer::queue.pop();
    REQUIRE(e);
    TearConsumer::dispatch(*e);
    TearConsumer::tear_during_dispatch = false;
    // The relay's next dispatch tells the tear and lends NOTHING with it.
    auto r = TearRelay::queue.pop();
    REQUIRE(r);
    TearRelay::dispatch(*r);
    int ready_queued = 0;
    int torn_queued = 0;
    while (auto q = TearConsumer::queue.pop()) {
        if (std::holds_alternative<brio::BlockTorn>(*q)) {
            ++torn_queued;
            TearConsumer::dispatch(*q);   // the policy restarts here
        } else if (std::holds_alternative<BlockReady<uint16_t>>(*q)) {
            ++ready_queued;
        }
    }
    CHECK(torn_queued == 1);
    CHECK(ready_queued == 0);
    CHECK(TearConsumer::tear_restarts == 1);
    // The relay comes back; the new stream has nothing yet; then its first
    // block is lent as stream 1, readable.
    run_tear_scheduler();
    TearSource::complete_block(30);
    brio::post<TearRelay>(BlockDone{});
    run_tear_scheduler();
    REQUIRE(TearConsumer::streams.size() == 2);
    CHECK(TearConsumer::streams[1] == 1);
    CHECK(TearConsumer::readable[1]);
    CHECK(TearConsumer::tear_restarts == 1);   // the policy did not run again

    // A BlockReady of the older stream still queued reads null.
    const uint16_t cell[4] = {1, 2, 3, 4};
    BlockReady<uint16_t> stale{0, brio::lend<brio::Lease::dispatch>(static_cast<const volatile uint16_t*>(cell)), 4,
                               0, 0, &TearSource::epoch};
    const bool stale_null = stale.read() == nullptr;
    CHECK(stale_null);
    BlockReady<uint16_t> fresh{0, brio::lend<brio::Lease::dispatch>(static_cast<const volatile uint16_t*>(cell)), 4,
                               0, TearSource::epoch(), &TearSource::epoch};
    const bool fresh_read = fresh.read() != nullptr;
    CHECK(fresh_read);
}

} // namespace
