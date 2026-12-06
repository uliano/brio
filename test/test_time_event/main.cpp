// Host tests for kernel/time_event.hpp: one-shot exactness, drift-free
// periodics, catch-up after lag, disarm, re-arm from fire, counter wrap,
// and ticks_to_next() (the question a power manager asks before it
// decides how deeply to stop).
// Run with: ctest --preset host (or ctest --preset host -R <suite name>)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "host/platform.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/time_event.hpp"

namespace {

using brio::HostPlatform;
using TE = brio::TimeEvents<HostPlatform>;

struct Beep { uint8_t id; };

std::vector<uint32_t> fired_at;   // HostPlatform::ticks at each Beep

struct Ear : brio::Fsm<Ear, Beep> {
    static inline brio::EventQueue<Event, 8, HostPlatform> queue;
    static void init() { start(&only); }
    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return handled(); },
            [](Beep) { fired_at.push_back(HostPlatform::ticks); return handled(); },
            [](auto) { return unhandled(); }
        );
    }
};

// advance the virtual clock one tick at a time, processing + draining
// like the real loop would
void run_ticks(uint32_t n) {
    for (uint32_t i = 0; i < n; ++i) {
        ++HostPlatform::ticks;
        TE::process();
        while (auto e = Ear::queue.pop()) {
            Ear::dispatch(*e);
        }
    }
}

void reset() {
    HostPlatform::reset();
    TE::clear_all();
    fired_at.clear();
    while (Ear::queue.pop().has_value()) {}
    Ear::init();
}

struct Self : brio::Fsm<Self, Beep> {
    static inline brio::EventQueue<Event, 4, HostPlatform> queue;
    static inline brio::TimeEvent<HostPlatform, Self, Beep> te{Beep{4}};
    static inline uint8_t count = 0;
    static void init() { start(&only); }
    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return handled(); },
            [](Beep) {
                if (++count < 3) { te.arm(4); }
                return handled();
            },
            [](auto) { return unhandled(); }
        );
    }
};

} // namespace

TEST_CASE("a one-shot fires exactly once, at its tick, never before") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> te{Beep{1}};

    te.arm(10);
    CHECK(te.armed());
    run_ticks(9);
    CHECK(fired_at.empty());          // not early
    run_ticks(1);
    CHECK(fired_at == std::vector<uint32_t>{10});
    CHECK_FALSE(te.armed());          // consumed
    run_ticks(50);
    CHECK(fired_at.size() == 1);      // once means once
}

TEST_CASE("a periodic fires with drift-free cadence") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> te{Beep{2}};

    te.arm_every(7);
    run_ticks(70);
    CHECK(fired_at == std::vector<uint32_t>{7, 14, 21, 28, 35, 42, 49, 56, 63, 70});
    CHECK(te.armed());                // still going
    te.disarm();
    run_ticks(30);
    CHECK(fired_at.size() == 10);     // disarm stops it
}

TEST_CASE("processing lag: at most one firing per turn, cadence catches up") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> te{Beep{3}};

    te.arm_every(5);
    // the loop stalls for 23 ticks (e.g. a long dispatch), then resumes
    HostPlatform::ticks += 23;
    TE::process();                    // one firing per process() call...
    while (auto e = Ear::queue.pop()) { Ear::dispatch(*e); }
    CHECK(fired_at.size() == 1);
    TE::process();                    // ...but the backlog drains turn by turn
    while (auto e = Ear::queue.pop()) { Ear::dispatch(*e); }
    TE::process();
    while (auto e = Ear::queue.pop()) { Ear::dispatch(*e); }
    TE::process();
    while (auto e = Ear::queue.pop()) { Ear::dispatch(*e); }
    CHECK(fired_at.size() == 4);      // deadlines 5,10,15,20 all served
    // long-run count is preserved: after 50 total ticks, 10 firings
    run_ticks(27);                    // now at tick 50
    CHECK(fired_at.size() == 10);
}

TEST_CASE("a one-shot may re-arm itself from its own firing") {
    HostPlatform::reset();
    TE::clear_all();
    Self::count = 0;
    Self::init();
    Self::te.arm(4);
    for (uint32_t i = 0; i < 20; ++i) {
        ++HostPlatform::ticks;
        TE::process();
        while (auto e = Self::queue.pop()) { Self::dispatch(*e); }
    }
    CHECK(Self::count == 3);        // 3 chained one-shots, then quiet
    CHECK_FALSE(Self::te.armed());
}

TEST_CASE("ticks_to_next: nothing armed, nothing to say") {
    reset();
    CHECK_FALSE(TE::ticks_to_next().has_value());
}

TEST_CASE("ticks_to_next: one armed event counts down to its deadline") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> te{Beep{6}};

    te.arm(10);
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{10});
    run_ticks(4);
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{6});
    run_ticks(6);                       // fired and consumed
    CHECK_FALSE(TE::ticks_to_next().has_value());
}

TEST_CASE("ticks_to_next: several armed events, the nearest wins") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> far{Beep{7}};
    brio::TimeEvent<HostPlatform, Ear, Beep> near{Beep{8}};
    brio::TimeEvent<HostPlatform, Ear, Beep> mid{Beep{9}};

    far.arm(100);
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{100});
    near.arm(3);
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{3});
    mid.arm(20);                        // arming behind the nearest changes nothing
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{3});
    near.disarm();
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{20});
}

TEST_CASE("ticks_to_next: an overdue deadline clamps to 0") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> te{Beep{10}};

    te.arm_every(5);                    // periodic: stays armed while overdue
    HostPlatform::ticks += 17;          // the loop stalled past three deadlines
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{0});
    TE::process();                      // one firing per turn, deadline now 10
    while (auto e = Ear::queue.pop()) { Ear::dispatch(*e); }
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{0});   // still behind
}

TEST_CASE("ticks_to_next: the answer is a distance, across the wrap too") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> te{Beep{11}};

    HostPlatform::ticks = UINT32_MAX - 3;     // 4 ticks to the wrap
    te.arm(10);                               // deadline is 6, past the wrap
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{10});
    run_ticks(6);                             // now at UINT32_MAX - 3 + 6 = 2
    CHECK(HostPlatform::ticks == 2);
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{4});
    run_ticks(4);
    CHECK(fired_at.size() == 1);
    CHECK_FALSE(TE::ticks_to_next().has_value());
}

TEST_CASE("next_deadline: nothing armed, nothing to say") {
    reset();
    CHECK_FALSE(TE::next_deadline().has_value());
}

TEST_CASE("next_deadline: an absolute tick, not a countdown") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> te{Beep{6}};

    HostPlatform::ticks = 5;
    te.arm(10);                                                   // deadline 15
    CHECK(TE::next_deadline() == std::optional<uint32_t>{15});
    run_ticks(4);                                                 // now 9
    CHECK(TE::next_deadline() == std::optional<uint32_t>{15});    // unchanged
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{6});     // the sibling counts
    run_ticks(6);                                                 // fired and consumed
    CHECK_FALSE(TE::next_deadline().has_value());
}

TEST_CASE("next_deadline: several armed events, the nearest wins") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> far{Beep{7}};
    brio::TimeEvent<HostPlatform, Ear, Beep> near{Beep{8}};
    brio::TimeEvent<HostPlatform, Ear, Beep> mid{Beep{9}};

    HostPlatform::ticks = 1000;
    far.arm(100);
    CHECK(TE::next_deadline() == std::optional<uint32_t>{1100});
    near.arm(3);
    CHECK(TE::next_deadline() == std::optional<uint32_t>{1003});
    mid.arm(20);
    CHECK(TE::next_deadline() == std::optional<uint32_t>{1003});
    near.disarm();
    CHECK(TE::next_deadline() == std::optional<uint32_t>{1020});
}

TEST_CASE("next_deadline: an overdue deadline is still the nearest") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> late{Beep{10}};
    brio::TimeEvent<HostPlatform, Ear, Beep> soon{Beep{12}};

    late.arm_every(5);                  // deadline 5, periodic: stays armed
    soon.arm(30);                       // deadline 30
    HostPlatform::ticks += 17;          // the loop stalled past three deadlines
    CHECK(TE::next_deadline() == std::optional<uint32_t>{5});     // its past deadline
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{0});     // the sibling clamps
}

TEST_CASE("next_deadline: the nearest by signed distance, across the wrap") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> before{Beep{11}};
    brio::TimeEvent<HostPlatform, Ear, Beep> after{Beep{12}};

    HostPlatform::ticks = UINT32_MAX - 3;     // 4 ticks to the wrap
    before.arm(2);                            // deadline UINT32_MAX - 1
    after.arm(10);                            // deadline 6, past the wrap
    // Numerically 6 < UINT32_MAX - 1; by distance from now it is 10 ticks
    // away against 2. The nearest is the big number.
    CHECK(TE::next_deadline() == std::optional<uint32_t>{UINT32_MAX - 1});
    run_ticks(3);                             // before fired; now = UINT32_MAX
    CHECK(fired_at.size() == 1);
    CHECK(TE::next_deadline() == std::optional<uint32_t>{6});
}

TEST_CASE("deadlines survive the 32-bit counter wrap") {
    reset();
    brio::TimeEvent<HostPlatform, Ear, Beep> te{Beep{5}};

    HostPlatform::ticks = UINT32_MAX - 3;   // 4 ticks to the wrap
    te.arm(10);                             // deadline wraps past zero
    run_ticks(9);
    CHECK(fired_at.empty());
    run_ticks(1);
    CHECK(fired_at.size() == 1);
    CHECK(HostPlatform::ticks == 6);        // we are past the wrap indeed
}

namespace {

// An event that carries the generation of the arming that fired it.
struct Timeout {
    uint8_t id;
    brio::TimerStamp stamp;
};

struct Watcher : brio::Fsm<Watcher, Timeout> {
    static inline brio::EventQueue<Event, 8, HostPlatform> queue;
    static void init() { start(&only); }
    static Status only(const Event& e) {
        return brio::match(e, [](brio::Entry) { return handled(); }, [](auto) { return unhandled(); });
    }
};

void drain_watcher() {
    while (Watcher::queue.pop().has_value()) {
    }
}

std::optional<Timeout> next_timeout() {
    auto e = Watcher::queue.pop();
    if (!e) {
        return std::nullopt;
    }
    return std::get<Timeout>(*e);
}

} // namespace

TEST_CASE("a cancelled or re-armed timeout is told apart from the present arming") {
    reset();
    drain_watcher();
    brio::TimeEvent<HostPlatform, Watcher, Timeout> te{Timeout{1, {}}};

    // Fired and still current: nothing touched the timer since.
    te.arm(2);
    HostPlatform::ticks += 2;
    TE::process();
    auto first = next_timeout();
    REQUIRE(first.has_value());
    CHECK(te.current(*first));

    // Matured on the same turn as a disarm: the event is queued, then the
    // owner cancels - the event it takes afterwards is stale.
    te.arm(1);
    HostPlatform::ticks += 1;
    TE::process();
    te.disarm();
    auto cancelled = next_timeout();
    REQUIRE(cancelled.has_value());
    CHECK_FALSE(te.current(*cancelled));

    // Re-armed after firing: the old event is stale, the new arming's is not.
    te.arm(1);
    HostPlatform::ticks += 1;
    TE::process();
    te.arm(3);
    auto old = next_timeout();
    REQUIRE(old.has_value());
    CHECK_FALSE(te.current(*old));
    HostPlatform::ticks += 3;
    TE::process();
    auto fresh = next_timeout();
    REQUIRE(fresh.has_value());
    CHECK(te.current(*fresh));

    // A periodic timer's events are all current until it is re-armed.
    te.arm_every(2);
    HostPlatform::ticks += 2;
    TE::process();
    HostPlatform::ticks += 2;
    TE::process();
    auto p1 = next_timeout();
    auto p2 = next_timeout();
    REQUIRE((p1.has_value() && p2.has_value()));
    CHECK(te.current(*p1));
    CHECK(te.current(*p2));
    te.disarm();
}

TEST_CASE("process() answers the tick it judged maturity by") {
    reset();
    HostPlatform::ticks = 41;
    CHECK(TE::process() == 41u);
}
