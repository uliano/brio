// Host tests for util/power.hpp: the sleep-depth ladder, the vote round,
// standing restrictions, the deadline guard and the first-event-after-
// wake contract - driven through a real Tenuto pack, so the AO contract
// is exercised and not simulated.
// Run with: ctest --preset host (or ctest --preset host -R <suite name>)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <algorithm>
#include <cstdint>
#include <variant>
#include <vector>

#include "host/platform.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/rubato.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time_event.hpp"
#include "util/power.hpp"

namespace {

using brio::HostPlatform;
using brio::PowerConfig;
using brio::PowerLock;
using brio::PrepareSleep;
using brio::SleepDepth;
using brio::SleepRequested;
using brio::SleepVote;
using brio::Resume;
/// The platform every manager here runs on: the host's, managed
/// (util/power.hpp's Managed), so every vote is a commitment.
using HP = brio::Managed<HostPlatform>;
using TE = brio::TimeEvents<HP>;

/**
 * A sleep site that only remembers. `deepest` models a target that does
 * NOT realize the whole ladder: anything below it is mapped to the
 * nearest shallower rung, which is the rule the concept states and the
 * AVR site (which has all four) cannot exercise.
 */
template <int Tag>
struct FakeSite {
    static inline uint16_t arms = 0;
    static inline uint16_t disarms = 0;
    static inline SleepDepth asked = SleepDepth::none;
    static inline SleepDepth state = SleepDepth::none;
    static inline SleepDepth deepest = SleepDepth::deep;
    static inline bool refuse = false;

    static bool arm(SleepDepth d) {
        ++arms;
        asked = d;
        if (refuse) {
            return false;
        }
        state = brio::shallower(d, deepest);
        return true;
    }

    static void disarm() {
        ++disarms;
        state = SleepDepth::none;
    }

    static SleepDepth armed() { return state; }

    static void reset() {
        arms = disarms = 0;
        asked = state = SleepDepth::none;
        deepest = SleepDepth::deep;
        refuse = false;
    }
};

static_assert(brio::SleepSite<FakeSite<0>>);

using Site = FakeSite<0>;

/// A stakeholder that votes as it is told and remembers being told.
template <int Tag>
struct Voter : brio::Fsm<Voter<Tag>, PrepareSleep, Resume> {
    using Base = brio::Fsm<Voter<Tag>, PrepareSleep, Resume>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;

    static inline brio::EventQueue<Event, 4, HP> queue;

    static inline bool accept = true;
    static inline uint16_t asked = 0;
    static inline uint16_t woke = 0;
    static inline SleepDepth asked_depth = SleepDepth::none;
    static inline SleepDepth woke_from = SleepDepth::none;

    static void init() { Base::start(&only); }
    static void dispatch(const Event& e) { Base::dispatch(e); }

    static void reset() {
        accept = true;
        asked = woke = 0;
        asked_depth = woke_from = SleepDepth::none;
        while (queue.pop().has_value()) {
        }
    }

    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return Base::handled(); },
            [](brio::Exit) { return Base::handled(); },
            [](const PrepareSleep& p) {
                ++asked;
                asked_depth = p.depth;
                p.reply.send(SleepVote{accept});
                return Base::handled();
            },
            [](Resume w) {
                ++woke;
                woke_from = w.was;
                return Base::handled();
            });
    }
};

using VoterA = Voter<1>;
using VoterB = Voter<2>;

/// The one that asks for a sleep and hears the answer. It also owns the
/// time event the deadline guard looks at.
struct Asker : brio::Fsm<Asker, SleepVote> {
    static inline brio::EventQueue<Event, 4, HP> queue;
    static inline std::vector<bool> votes;
    static inline brio::TimeEvent<HP, Asker, SleepVote> deadline{SleepVote{true}};

    static void init() { start(&only); }
    static void dispatch(const Event& e) { Base::dispatch(e); }

    static void reset() {
        votes.clear();
        deadline.disarm();
        while (queue.pop().has_value()) {
        }
    }

    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return handled(); },
            [](brio::Exit) { return handled(); },
            [](SleepVote v) { votes.push_back(v.ok); return handled(); });
    }

private:
    using Base = brio::Fsm<Asker, SleepVote>;
};

using Pm = brio::PowerManager<HP, Site, PowerConfig{}, VoterA, VoterB>;
using K = brio::Tenuto<HP, Asker, VoterA, VoterB, Pm>;

/// A manager with no voters at all: the degenerate pack must still work.
using SoloSite = FakeSite<3>;
using Solo = brio::PowerManager<HP, SoloSite>;
using SoloK = brio::Tenuto<HP, Solo>;

/// Serve events until every queue is empty (the loop, minus the sleep).
void pump() {
    for (int i = 0; i < 100 && K::step(); ++i) {
    }
}

void ask(SleepDepth d) {
    brio::post<Pm>(SleepRequested{d, brio::reply_to<Asker, SleepVote>()});
}

/// A fresh world: platform, time events, fakes, then the kernel's own
/// init - and only then are the site counters zeroed, so a test counts
/// what it caused and not what init did.
void setup() {
    HostPlatform::reset();
    TE::clear_all();
    Site::reset();
    VoterA::reset();
    VoterB::reset();
    Asker::reset();
    while (Pm::queue.pop().has_value()) {
    }
    K::init_all();
    Site::reset();
}

} // namespace

TEST_CASE("unanimity arms the requested depth") {
    setup();

    ask(SleepDepth::standby);
    pump();

    CHECK(VoterA::asked == 1);
    CHECK(VoterB::asked == 1);
    CHECK(VoterA::asked_depth == SleepDepth::standby);
    CHECK(VoterB::asked_depth == SleepDepth::standby);
    CHECK(Site::arms == 1);
    CHECK(Site::armed() == SleepDepth::standby);
    CHECK(Pm::armed_depth() == SleepDepth::standby);
    CHECK(Asker::votes == std::vector<bool>{true});
}

TEST_CASE("one refusal aborts the round and leaves nothing armed") {
    setup();
    VoterB::accept = false;

    ask(SleepDepth::standby);
    pump();

    CHECK(VoterA::asked == 1);          // everyone is still asked
    CHECK(VoterB::asked == 1);
    CHECK(Site::arms == 0);             // and the site is never armed
    CHECK(Site::disarms == 1);
    CHECK(Site::armed() == SleepDepth::none);
    CHECK(Pm::armed_depth() == SleepDepth::none);
    CHECK(Asker::votes == std::vector<bool>{false});
}

TEST_CASE("a site that refuses to arm ends the round the same way") {
    setup();
    Site::refuse = true;

    ask(SleepDepth::standby);
    pump();

    CHECK(Site::arms == 1);
    CHECK(Site::armed() == SleepDepth::none);
    CHECK(Asker::votes == std::vector<bool>{false});
}

TEST_CASE("a target without the deepest rung is armed at the nearest shallower one") {
    setup();
    Site::deepest = SleepDepth::standby;

    ask(SleepDepth::deep);
    pump();

    CHECK(Site::asked == SleepDepth::deep);            // asked for what was wanted
    CHECK(Site::armed() == SleepDepth::standby);       // took what it has
    CHECK(Pm::armed_depth() == SleepDepth::standby);   // and the manager records THAT
    CHECK(Asker::votes == std::vector<bool>{true});
}

TEST_CASE("a lock clamps the depth, releasing it restores the ladder") {
    setup();

    {
        PowerLock lock = Pm::restrict(SleepDepth::light);
        CHECK(static_cast<bool>(lock));
        CHECK(Pm::ceiling() == SleepDepth::light);

        ask(SleepDepth::deep);
        pump();
        CHECK(VoterA::asked == 0);                         // the shallow rung takes no vote
        CHECK(Site::armed() == SleepDepth::light);
        CHECK(Asker::votes == std::vector<bool>{true});
    }
    CHECK(Pm::ceiling() == SleepDepth::deep);

    // The manager is armed: this request is the wake, and the round it
    // asks for is judged with the lock gone.
    ask(SleepDepth::deep);
    pump();
    CHECK(VoterA::woke == 0);                          // nobody was asked: no Resume owed
    CHECK(VoterA::asked == 1);
    CHECK(Site::armed() == SleepDepth::deep);
    CHECK(Asker::votes == std::vector<bool>{true, true});
}

TEST_CASE("the shallowest live lock wins, and a moved lock still releases") {
    setup();

    PowerLock light = Pm::restrict(SleepDepth::light);
    PowerLock standby = Pm::restrict(SleepDepth::standby);
    CHECK(Pm::ceiling() == SleepDepth::light);

    light.release();
    CHECK(Pm::ceiling() == SleepDepth::standby);
    light.release();                                  // idempotent
    CHECK(Pm::ceiling() == SleepDepth::standby);

    {
        PowerLock moved = std::move(standby);
        CHECK_FALSE(static_cast<bool>(standby));
        CHECK(Pm::ceiling() == SleepDepth::standby);  // the right moved, it did not die
    }
    CHECK(Pm::ceiling() == SleepDepth::deep);
}

TEST_CASE("a deadline nearer than min_deep_ticks refuses a deep request") {
    setup();

    Asker::deadline.arm(1);                     // sooner than the two-tick default
    ask(SleepDepth::deep);
    pump();

    CHECK(VoterA::asked == 0);                  // nobody is even asked
    CHECK(Site::arms == 0);
    CHECK(Asker::votes == std::vector<bool>{false});

    // Light is not deep: the guard does not apply to it.
    ask(SleepDepth::light);
    pump();
    CHECK(Site::armed() == SleepDepth::light);
    CHECK(Asker::votes == std::vector<bool>{false, true});
}

TEST_CASE("a distant deadline allows the deep request") {
    setup();

    Asker::deadline.arm(1000);
    ask(SleepDepth::deep);
    pump();

    CHECK(VoterA::asked == 1);
    CHECK(Site::armed() == SleepDepth::deep);
    CHECK(Asker::votes == std::vector<bool>{true});
    CHECK(TE::ticks_to_next() == std::optional<uint32_t>{1000});   // untouched
}

TEST_CASE("the first event after a wake disarms and releases every voter") {
    setup();

    ask(SleepDepth::standby);
    pump();
    REQUIRE(Site::armed() == SleepDepth::standby);
    const uint16_t disarms_before = Site::disarms;

    // The wake path has nothing to ask for: "awake, no new request".
    ask(SleepDepth::none);
    pump();

    CHECK(VoterA::woke == 1);
    CHECK(VoterB::woke == 1);
    CHECK(VoterA::woke_from == SleepDepth::standby);
    CHECK(Site::disarms > disarms_before);
    CHECK(Site::armed() == SleepDepth::none);
    CHECK(Pm::armed_depth() == SleepDepth::none);
    CHECK(Asker::votes == std::vector<bool>{true, true});   // the no-op still replies ok
    CHECK(VoterA::asked == 1);                              // and asks nobody
}

TEST_CASE("a none request is a no-op that still replies ok") {
    setup();

    ask(SleepDepth::none);
    pump();

    CHECK(VoterA::asked == 0);
    CHECK(Site::arms == 0);
    CHECK(Site::armed() == SleepDepth::none);
    CHECK(Asker::votes == std::vector<bool>{true});
}

TEST_CASE("a second request while the votes are out is refused, not queued") {
    setup();

    ask(SleepDepth::standby);
    CHECK(K::step());                 // the manager posts the PrepareSleeps
    ask(SleepDepth::light);           // ...and now a rival request arrives
    pump();

    CHECK(Site::armed() == SleepDepth::standby);            // the first round won
    CHECK(Asker::votes == std::vector<bool>{false, true});  // rival refused, then ok
    CHECK(VoterA::asked == 1);
}

TEST_CASE("a manager with no voters arms on its own") {
    HostPlatform::reset();
    TE::clear_all();
    SoloSite::reset();
    while (Solo::queue.pop().has_value()) {
    }
    SoloK::init_all();
    SoloSite::reset();

    brio::post<Solo>(SleepRequested{SleepDepth::deep, {}});   // fire and forget
    for (int i = 0; i < 10 && SoloK::step(); ++i) {
    }
    CHECK(SoloSite::armed() == SleepDepth::deep);
    CHECK(Solo::armed_depth() == SleepDepth::deep);

    brio::post<Solo>(SleepRequested{SleepDepth::none, {}});
    for (int i = 0; i < 10 && SoloK::step(); ++i) {
    }
    CHECK(SoloSite::armed() == SleepDepth::none);
}

namespace {

/// A pack where the voters sit BELOW the manager: the manager's dispatch
/// posts its PrepareSleeps while a voter's queue still holds what it has
/// not been given the CPU to serve (a bus engine behind the manager, the
/// shape util/bus_master.hpp sizes its queue against).
using LowSite = FakeSite<5>;
using VoterC = Voter<3>;
using VoterD = Voter<4>;
using LowPm = brio::PowerManager<HP, LowSite, PowerConfig{}, VoterC, VoterD>;
using LowK = brio::Tenuto<HP, Asker, LowPm, VoterC, VoterD>;

void low_pump() {
    for (int i = 0; i < 100 && LowK::step(); ++i) {
    }
}

void low_ask(SleepDepth d) {
    brio::post<LowPm>(SleepRequested{d, brio::reply_to<Asker, SleepVote>()});
}

void low_setup() {
    HostPlatform::reset();
    TE::clear_all();
    LowSite::reset();
    VoterC::reset();
    VoterD::reset();
    Asker::reset();
    while (LowPm::queue.pop().has_value()) {
    }
    LowK::init_all();
    LowSite::reset();
}

} // namespace

TEST_CASE("a PrepareSleep a full voter queue refuses ends the round not-ok, and the next round runs") {
    low_setup();

    // VoterD's queue full of what it has not served yet: the PrepareSleep
    // the manager posts to it is refused.
    uint16_t filled = 0;
    while (VoterD::queue.push(Resume{SleepDepth::none})) {
        ++filled;
    }
    REQUIRE(filled >= 1u);

    low_ask(SleepDepth::standby);
    low_pump();

    CHECK(VoterC::asked == 1);                       // the voter that heard the question answered
    CHECK(VoterD::asked == 0);                       // the one whose queue refused it never heard it
    CHECK(VoterD::woke == filled);                   // and has served what filled its queue since
    CHECK(LowSite::arms == 0);                       // a voter not asked is no unanimity
    CHECK(LowSite::armed() == SleepDepth::none);
    CHECK(Asker::votes == std::vector<bool>{false}); // the requester is told, not left waiting

    // The manager is between rounds again: VoterD has room, the round runs.
    low_ask(SleepDepth::standby);
    low_pump();

    CHECK(VoterC::asked == 2);
    CHECK(VoterD::asked == 1);
    CHECK(LowSite::armed() == SleepDepth::standby);
    CHECK(LowPm::armed_depth() == SleepDepth::standby);
    CHECK(Asker::votes == std::vector<bool>{false, true});
}

TEST_CASE("every voter's queue full: no voter asked, the round ends not-ok at once") {
    low_setup();
    uint16_t c = 0;
    uint16_t d = 0;
    while (VoterC::queue.push(Resume{SleepDepth::none})) {
        ++c;
    }
    while (VoterD::queue.push(Resume{SleepDepth::none})) {
        ++d;
    }
    REQUIRE(c >= 1u);
    REQUIRE(d >= 1u);

    low_ask(SleepDepth::standby);
    REQUIRE(LowK::step());                           // the manager's one dispatch of the request
    CHECK(Asker::queue.size() == 1u);                // answered within it: nobody to wait for
    low_pump();
    CHECK(VoterC::asked == 0);
    CHECK(VoterD::asked == 0);
    CHECK(LowSite::arms == 0);
    CHECK(Asker::votes == std::vector<bool>{false});

    low_ask(SleepDepth::standby);                    // between rounds again
    low_pump();
    CHECK(Asker::votes == std::vector<bool>{false, true});
    CHECK(LowSite::armed() == SleepDepth::standby);
}

namespace {

/// Requesters told apart: request k's answer lands in `answered` as k.
std::vector<int> answered;

template <int k>
bool answer_to(const SleepVote&) {
    answered.push_back(k);
    return true;
}

using Answer = brio::ReplyTo<SleepVote>;
constexpr Answer requester[] = {
    Answer::through<&answer_to<0>>(), Answer::through<&answer_to<1>>(), Answer::through<&answer_to<2>>(),
    Answer::through<&answer_to<3>>(), Answer::through<&answer_to<4>>(), Answer::through<&answer_to<5>>(),
    Answer::through<&answer_to<6>>(), Answer::through<&answer_to<7>>(), Answer::through<&answer_to<8>>(),
    Answer::through<&answer_to<9>>(), Answer::through<&answer_to<10>>(), Answer::through<&answer_to<11>>(),
    Answer::through<&answer_to<12>>(), Answer::through<&answer_to<13>>(),
};
constexpr int requesters = static_cast<int>(sizeof(requester) / sizeof(requester[0]));

/// The manager's queue filled with requests, each from its own requester;
/// how many it took.
int fill_with_requests() {
    int n = 0;
    while (n < requesters && Pm::queue.push(SleepRequested{SleepDepth::standby, requester[n]})) {
        ++n;
    }
    return n;
}

/// Every request answered, and once: the answers sorted are 0..n-1.
bool each_answered_once(int n) {
    std::vector<int> got = answered;
    std::sort(got.begin(), got.end());
    std::vector<int> want(static_cast<size_t>(n));
    for (int k = 0; k < n; ++k) {
        want[static_cast<size_t>(k)] = k;
    }
    return got == want;
}

} // namespace

// A round opened from a queue full of requests: the opener's slot is free
// again by the time the voters answer, so the doorbell is queued here (the
// case after this one refuses it). Every request is answered once, judged
// by who asked, and the manager is left ready for the next round.
TEST_CASE("every request a manager between rounds queued is answered once, though its queue is full") {
    setup();
    answered.clear();
    const int n = fill_with_requests();
    REQUIRE(n >= 2);
    REQUIRE(n < requesters);   // the queue full, not the list of requesters
    pump();
    CHECK(each_answered_once(n));
    CHECK(VoterA::asked >= 1);

    // And the manager is not left inside a round: a fresh request is
    // judged, by a round of its own or as the wake of an armed one, and
    // answered.
    answered.clear();
    brio::post<Pm>(SleepRequested{SleepDepth::standby, requester[0]});
    pump();
    CHECK(answered == std::vector<int>{0});
    CHECK(Site::armed() == SleepDepth::standby);   // the voters agree: that round armed
}

// The queue full again when the voters answer: the doorbell is refused, and
// the round is concluded by the next request's dispatch, which finds every
// vote counted and no doorbell queued.
TEST_CASE("a doorbell the full queue refuses loses no vote: the next request concludes the round") {
    setup();
    answered.clear();
    const int n = fill_with_requests();
    REQUIRE(n >= 2);
    REQUIRE(n + 1 < requesters);
    REQUIRE(K::step());   // the opener dispatched: the questions out, its slot free
    REQUIRE(Pm::queue.push(SleepRequested{SleepDepth::standby, requester[n]}));   // full again
    const uint16_t overflows = Pm::queue.overflows();
    REQUIRE(K::step());   // VoterA answers: its doorbell refused
    CHECK(static_cast<uint16_t>(Pm::queue.overflows() - overflows) == 1u);
    pump();
    CHECK(each_answered_once(n + 1));
    // The opener's answer right behind the refusal of the request that
    // followed it: that request's dispatch concluded the round.
    REQUIRE(answered.size() >= 2u);
    CHECK(answered[0] == 1);
    CHECK(answered[1] == 0);

    answered.clear();
    brio::post<Pm>(SleepRequested{SleepDepth::standby, requester[0]});
    pump();
    CHECK(answered == std::vector<int>{0});
    CHECK(Site::armed() == SleepDepth::standby);
}

TEST_CASE("every request reaching an armed manager is answered once, though its queue is full") {
    setup();
    ask(SleepDepth::standby);
    pump();
    REQUIRE(Site::armed() == SleepDepth::standby);

    // The manager's queue full of requests while it is armed: the first
    // is the wake, and it is re-posted to be judged against the machine
    // as it is now - into a queue with no room left for it.
    answered.clear();
    const int n = fill_with_requests();
    REQUIRE(n >= 2);
    REQUIRE(n < requesters);
    pump();
    CHECK(each_answered_once(n));
    CHECK(VoterA::woke == 1);
}

// ---- under the preemptive kernel ---------------------------------------------
// Rubato runs a voter above the manager inside the manager's own post of the
// question, so its vote lands while the round is being opened; one below
// the manager votes after. Both must end the round, and a doorbell the full
// queue refuses must lose nothing here either.

namespace rub {

using RP = brio::Managed<brio::RubatoHostPlatform>;

struct Site {
    static inline uint16_t arms = 0;
    static inline SleepDepth state = SleepDepth::none;
    static bool arm(SleepDepth d) {
        ++arms;
        state = d;
        return true;
    }
    static void disarm() { state = SleepDepth::none; }
    static SleepDepth armed() { return state; }
};

template <int Tag>
struct Voter : brio::Fsm<Voter<Tag>, PrepareSleep, Resume> {
    using Base = brio::Fsm<Voter<Tag>, PrepareSleep, Resume>;
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    static inline brio::EventQueue<Event, 4, RP> queue;
    static inline uint16_t asked = 0;
    static void init() { Base::start(&only); }
    static void dispatch(const Event& e) { Base::dispatch(e); }
    static Status only(const Event& e) {
        return brio::match(e,
            [](brio::Entry) { return Base::handled(); },
            [](brio::Exit) { return Base::handled(); },
            [](const PrepareSleep& p) {
                ++asked;
                p.reply.send(SleepVote{true});
                return Base::handled();
            },
            [](Resume) { return Base::handled(); });
    }
};

std::vector<bool> verdicts;
template <int k>
bool answer_to(const SleepVote& v) {
    answered.push_back(k);
    verdicts.push_back(v.ok);
    return true;
}
constexpr Answer requester[] = {
    Answer::through<&answer_to<0>>(), Answer::through<&answer_to<1>>(), Answer::through<&answer_to<2>>(),
    Answer::through<&answer_to<3>>(), Answer::through<&answer_to<4>>(), Answer::through<&answer_to<5>>(),
    Answer::through<&answer_to<6>>(), Answer::through<&answer_to<7>>(), Answer::through<&answer_to<8>>(),
    Answer::through<&answer_to<9>>(), Answer::through<&answer_to<10>>(), Answer::through<&answer_to<11>>(),
    Answer::through<&answer_to<12>>(), Answer::through<&answer_to<13>>(),
};

/// What an interrupt handler does under Rubato: its posts, then the exit
/// that runs whatever they made ready.
template <typename F>
void isr(F f) {
    RP::in_isr = true;
    f();
    RP::in_isr = false;
    RP::interrupt_exit();
}

// One voter above the manager, one below.
using Above = Voter<1>;
using Below = Voter<2>;
using SplitPm = brio::PowerManager<RP, Site, PowerConfig{}, Above, Below>;
using SplitK = brio::Rubato<RP, Above, SplitPm, Below>;

// Both voters above the manager.
using HighA = Voter<3>;
using HighB = Voter<4>;
using HighPm = brio::PowerManager<RP, Site, PowerConfig{}, HighA, HighB>;
using HighK = brio::Rubato<RP, HighA, HighB, HighPm>;

template <typename K, typename Pm, typename V1, typename V2>
void fresh() {
    answered.clear();
    verdicts.clear();
    RP::reset();
    RP::quiet = &brio::quiet_posts<RP>;   // the kernel's count, keyed by the declaring type
    brio::quiet_posts<RP> = 0;
    brio::TimeEvents<RP>::clear_all();
    while (Pm::queue.pop().has_value()) {
    }
    while (V1::queue.pop().has_value()) {
    }
    while (V2::queue.pop().has_value()) {
    }
    V1::asked = 0;
    V2::asked = 0;
    K::init_all();
    RP::scheduler = &K::activate;
    Site::arms = 0;
    Site::state = SleepDepth::none;
}

} // namespace rub

TEST_CASE("under Rubato a voter above the manager votes inside the question's post, one below after") {
    rub::fresh<rub::SplitK, rub::SplitPm, rub::Above, rub::Below>();
    rub::isr([] { brio::post<rub::SplitPm>(SleepRequested{SleepDepth::standby, rub::requester[0]}); });
    CHECK(answered == std::vector<int>{0});
    CHECK(rub::verdicts == std::vector<bool>{true});
    CHECK(rub::Site::arms == 1);
    CHECK(rub::Site::armed() == SleepDepth::standby);
    CHECK(rub::SplitPm::queue.empty());
}

TEST_CASE("under Rubato a doorbell the full queue refuses loses no vote") {
    rub::fresh<rub::HighK, rub::HighPm, rub::HighA, rub::HighB>();
    int n = 0;
    uint16_t filled = 0;   // the overflow count once the handler's posts are done
    rub::isr([&n, &filled] {
        while (n < 14 && brio::post<rub::HighPm>(SleepRequested{SleepDepth::standby, rub::requester[n]})) {
            ++n;
        }
        filled = rub::HighPm::queue.overflows();
    });
    REQUIRE(n >= 2);
    REQUIRE(n < 14);
    // After the handler's exit: the voters, above the manager, voted inside
    // its dispatch of the opener, whose slot is still taken - the doorbell
    // refused at least once.
    CHECK(rub::HighPm::queue.overflows() != filled);
    CHECK(each_answered_once(n));
    CHECK(rub::HighPm::queue.empty());

    answered.clear();
    rub::isr([] { brio::post<rub::HighPm>(SleepRequested{SleepDepth::standby, rub::requester[0]}); });
    CHECK(answered == std::vector<int>{0});
}
