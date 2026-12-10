/*
 * power.hpp
 *
 * The power model: who decides that the program may stop its clocks,
 * and how everyone with something at stake gets a say. A program that
 * wants to sleep deeper than the kernel's own idle lists a
 * PowerManager among its active objects (objects with their own event
 * queues, dispatched by the kernel loop), names the stakeholders that
 * vote and the target's sleep site, and posts a SleepRequested when it
 * knows it is idle; the manager asks every voter, and on a unanimous ok
 * arms the site, and the kernel's next idle is the sleep. The smallest
 * use, as the AVR's power suite (test_avr_power) spells it:
 *
 *     using P = brio::Managed<brio::AvrPlatform>;
 *     using Pm = brio::PowerManager<P, brio::AvrSleepSite, brio::PowerConfig{}, Bus, Probe>;
 *     brio::Tenuto<P, Probe, Bus, Pm>::run();
 *
 *     // whoever decides the program is done for now:
 *     brio::post<Pm>(brio::SleepRequested{d, brio::reply_to<Probe, brio::SleepVote>()});
 *     // every voter, on PrepareSleep: answer exactly once, and on Resume
 *     // start again what it held
 *     p.reply.send(brio::SleepVote{ok});
 *
 * The platform type is managed (Managed, below), which turns every vote
 * into a commitment held until the manager's Resume; one that names its
 * dynamic clock there gains the clock round, RateRequested: the one
 * switch of that clock during run()
 * (docs/design/power.md, "The commitment").
 *
 * In every program, the wake path that resumes the program posts the
 * same request at depth none, SleepRequested{SleepDepth::none, reply_to<...>()} with the
 * reply going to whoever wants the ok, "awake, no new request" (the
 * prerequisite docs/design/power.md states first, and why it matters on
 * a target whose tick stops). The page this model belongs to is
 * docs/design/power.md, "The power model".
 *
 * Who calls what, and from where:
 *  - SleepRequested reaches the manager through post(), legal from any
 *    context (kernel/post.hpp); the manager dispatches it in the kernel
 *    loop, in main context, and posts PrepareSleep to each voter, which
 *    answers in its own dispatch through the reply the question carries:
 *    the vote is counted in the manager's words under the platform's
 *    critical section and a doorbell event is posted, so no full queue
 *    loses a vote;
 *  - nothing in the manager waits: a round is a sequence of
 *    dispatches, and the sleep itself is the platform's idle() when
 *    every queue is empty after the site was armed;
 *  - restrict(), ceiling() and a PowerLock's release() take the
 *    platform's critical section for a counter update, so an interrupt
 *    handler may take and give back a lock; armed_depth() is a plain
 *    read for diagnostics.
 *
 * The mechanism - which sleep mode exists, what it gates, what wakes it
 * - belongs to the target (its own sleep.hpp). What belongs here is the
 * policy shape, and it is target-independent: an ordered ladder of
 * depths, a site that arms one, a round of votes among the
 * stakeholders, and standing restrictions for the stakeholders that
 * cannot vote because they live in an interrupt.
 *
 * Why a round of votes (docs/design/power.md, "The round: unanimity
 * among stakeholders"). The kernel's idle hook sleeps by itself, but
 * only in the shallowest mode a target has: there the wake-up list is
 * complete, so "no events queued" is the whole of what it must know.
 * Deeper modes gate clock domains and shrink that list - a bus engine
 * mid-transfer, a converter mid-conversion, a driver whose oscillator
 * is about to stop all have facts the requester does not have. So the
 * manager asks them, one PrepareSleep each, and a single not-ok ends
 * the round. Unanimity is required because the cost of being wrong is
 * asymmetric: a refused sleep wastes power, an accepted one loses data.
 *
 * Why the site only arms (docs/design/power.md, "The site: arming and
 * sleeping are two different acts"). Arming a sleep mode and executing
 * the sleep instruction are two different acts on every machine brio
 * targets: the mode sits in a register, and the CPU stops when the idle
 * path takes it. That split is what lets this whole model exist
 * without a new kernel hook - the manager arms, its dispatch returns,
 * the kernel loop finds every queue empty and calls the platform's
 * idle(), and that is the sleep. A target whose idle path would
 * otherwise impose its own shallow mode must let an already-armed
 * deeper one stand; each target's platform.hpp says how it does.
 *
 * The deadline guard (docs/design/power.md, "The deadline guard").
 * Leaving a deep mode is not free: it costs the oscillator's restart,
 * and on some silicon a separate voltage-regulator bill on top
 * (on the AVR128DB48 bench board: ~290 us of regulator, which
 * docs/avrxt/platform.md measures, and 1.77 ms for the whole wake
 * beside a crystal main clock, this header's own figure - the platform
 * page gives about 1.5 ms for that crystal's restart alone). Stopping
 * for less than that is a losing
 * trade, so a request for standby or deeper is refused when the
 * nearest armed time event is nearer than `min_deep_ticks`
 * (kernel/time_event.hpp's ticks_to_next() answers exactly this
 * question). The default, two ticks, is that worst case expressed in
 * the coarsest timebase brio runs on; an app with a faster tick or a
 * cheaper wake sets its own.
 *
 * The first event after a wake disarms (docs/design/power.md, "The
 * first event after a wake disarms"). The manager does not sleep and
 * does not wake anyone: the CPU comes back on an interrupt, that
 * interrupt's handler posts what it always posts, and the manager's
 * next dispatch - of any event posted to it - first disarms the site
 * and posts Resume to every voter it asked. Nothing
 * polls, and the round ends where the program resumes. A wake path that has
 * nothing to say to the manager says it with a SleepRequested{none}:
 * "awake, no new request" is a no-op that still replies ok.
 */

#pragma once

#include <stdint.h>
#include <concepts>
#include <optional>
#include <type_traits>
#include <utility>
#include <variant>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/panic.hpp"
#include "kernel/platform.hpp"
#include "kernel/post.hpp"
#include "kernel/shared.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/clock.hpp"

namespace brio {

/// The panic context a sleep site's clock fault writes (kernel/panic.hpp's
/// breadcrumb), under PanicCode::assert_failed.
inline constexpr uint8_t sleep_clock_fault_context = 0xC1;

/**
 * What a target's sleep site does when the clock does not come back after
 * a Stop or a Standby: the clock task's restore false - the crystal did not
 * start, a PLL did not lock, the scale did not settle, each within its
 * bounded wait. That is a hardware fault, and the program would go on at
 * the wake clock with every baud rate, timer and tick computed for the
 * clock it was promised, so every site's default stops it there: panic()
 * on platform P with the reporter the program names (HaltReporter by
 * default), the breadcrumb PanicCode::assert_failed with
 * sleep_clock_fault_context. A program that would rather carry on gives
 * the site a type of its own with a static fault() (the sites' last
 * template argument, `OnClockFault`).
 */
template <Platform P, typename Reporter = HaltReporter>
struct SleepClockPanic {
    [[noreturn, gnu::cold]] static void fault() { panic<P, Reporter>(PanicCode::assert_failed, sleep_clock_fault_context); }
};

/**
 * The ladder, shallowest first (docs/design/power.md, "The ladder"; a
 * rung is one depth of it). `none` is not a sleep mode: it is the
 * absence of a request - the kernel's plain idle hook stays exactly as
 * it is, which is what every brio program does when it has nothing to
 * do. The deeper rungs are the target's gated modes.
 *
 * A target need not have all four. What it does not have it maps to the
 * nearest shallower mode - never deeper than asked - so a portable app
 * asking for `deep` gets the deepest stop that target really offers, and
 * never a stop that loses more than the app agreed to lose.
 */
enum class SleepDepth : uint8_t {
    none = 0,
    light = 1,
    standby = 2,
    deep = 3,
};

/// Depth as its rung number: the ladder is ordered and code says so
/// once, here, instead of casting at every comparison.
constexpr uint8_t rung(SleepDepth d) { return static_cast<uint8_t>(d); }

/// The shallower of two depths (the clamp a restriction applies).
constexpr SleepDepth shallower(SleepDepth a, SleepDepth b) {
    return rung(a) < rung(b) ? a : b;
}

/// Standby and below: the modes that gate clock domains, shrink the
/// wake-up list and cost real time to leave.
constexpr bool is_deep_mode(SleepDepth d) { return rung(d) >= rung(SleepDepth::standby); }

/**
 * What a target must provide for a manager to run on it: arming, and
 * saying what is armed. Not the sleep instruction - see the file header.
 * The manager calls all three in main context: from its own dispatch,
 * and disarm() also from its init(), which Tenuto calls before the
 * first event.
 *
 *  - `arm(d)`: put the machine in a state where the next idle path stops
 *    at depth d. False = this site cannot or will not do it (a target
 *    lacking the rung maps it shallower instead and returns true; false
 *    is for a real refusal, e.g. an interlock the silicon imposes).
 *  - `disarm()`: back to the kernel's own idle behaviour.
 *  - `armed()`: what a following idle path would take, `none` when
 *    nothing was armed.
 */
template <typename S>
concept SleepSite = requires(SleepDepth d) {
    { S::arm(d) } -> std::same_as<bool>;
    { S::disarm() } -> std::same_as<void>;
    { S::armed() } -> std::same_as<SleepDepth>;
};

// ---- the vocabulary ----------------------------------------------------------

/// A stakeholder's answer. One not-ok ends the round.
struct SleepVote {
    bool ok;
};

/// Asked of every voter before a sleep round: "may the program stop at
/// this depth right now?" Answer through `reply` - always, exactly once,
/// from the voter's own dispatch (reply.send() records the vote with
/// the manager and does not wait; a full manager queue cannot lose it):
/// a voter that never replies stalls the round (the manager
/// waits for unanimity, it does not time out - a missing reply is a
/// bug, not a condition to recover from). A PrepareSleep the voter's
/// queue refuses is that voter's not-ok: the manager counts it as one,
/// so a full queue costs the round and never stalls it. A voter that
/// must not refuse rounds that way keeps a slot for the PrepareSleep.
struct PrepareSleep {
    SleepDepth depth;
    ReplyTo<SleepVote> reply;
};

/// The request itself, posted to the manager by whoever decides the
/// program is done for now (an idle-detecting active object, a console
/// command, a supervisor). `reply` learns the outcome the same way a
/// voter speaks: ok = the site is armed at some depth (or, for `none`,
/// nothing was asked of anyone), not-ok = the round was refused - by a
/// voter (or a voter's queue with no room for the question), by the
/// site, by the deadline guard, because another round was already
/// running, or because the manager's own queue had no room to judge a
/// request again after a wake. Every request the manager's queue took is
/// answered once (a post to the requester, which its own queue must have
/// room for); one the manager's queue refused is answered by post()
/// itself, false at the requester's own call. `depth` is what the requester wants; standing
/// restrictions may clamp it and the target may map it shallower.
struct SleepRequested {
    SleepDepth depth;
    ReplyTo<SleepVote> reply;
};

// ---- the commitment ------------------------------------------------------------
//
// A program with a power manager runs it on a managed platform type
// (Managed, below), and every round runs under the commitment of docs/design/power.md, "A vote
// is a commitment": an ok means "I have finished what I had and start
// nothing until you say resume", every voter asked in a round gets
// exactly one Resume whatever the round's end, and the manager keeps a
// mask of the releases it owes and posts again the one a full queue
// refused.

/// The end of a round for a participant that was asked: held work starts
/// in arrival order and the participant runs again. Posted by the manager
/// exactly once to every voter it asked, whatever the round's end; every
/// voter accepts it. `was` is the depth the round had armed the site at
/// (what the target took), `none` for a round that armed nothing - a
/// refused one, or a clock round.
struct Resume {
    SleepDepth was;
};

/// Asked of every voter at the start of a clock round: "finish what you
/// have, start nothing, and say ok when you are quiet". Answered through
/// `reply` exactly once - at once when quiet, at the end of the operation
/// in flight otherwise, or, if the Resume comes first, at the Resume
/// (the manager waits for every answer before another round may start,
/// so an answer never lands in the wrong round). `hz` is the rate the
/// round would switch to.
struct PrepareRate {
    uint32_t hz;
    ReplyTo<SleepVote> reply;
};

/// How a clock round ended, told to its requester: `done`, the clock runs
/// at the rate asked and every user follows it; `busy`, another round
/// (of either kind) was in force or still settling, nothing asked;
/// `refused`, a voter said no or could not be asked, the rate is not in
/// the clock's set, or a user cannot follow it; `deadline`, the voters or
/// the drivers were not quiet within the ticks the program stated;
/// `failed`, the hardware did not reach the rate (the clock names the one
/// it is at) or a crystal's failure abandoned the round.
enum class RateResult : uint8_t { done, busy, refused, deadline, failed };

/// The requester's answer, once per request the manager's queue took.
struct RateOutcome {
    RateResult result;
};

/// A clock round, posted to the power manager: switch to the rate `hz`
/// names in the clock's set (refused when it names none). Where two rates
/// share the figure, the crystal is the default: of a rate the board's
/// crystal feeds (bare or through a PLL) and its twin on an internal RC
/// oscillator - 48 MHz from a crystal's PLL and from the HSI's - this
/// form names the crystal's, and the RC twin is asked for by
/// RateIndexRequested (docs/design/clock.md, "A rate named by its
/// frequency"). Where two rates fed alike share a figure - two from the
/// crystal, or two from an RC oscillator - no frequency can choose, the
/// manager takes RateIndexRequested alone, and posting this form does not
/// compile, with a message that says so.
struct RateRequested {
    uint32_t hz;
    ReplyTo<RateOutcome> reply;
};

/// A clock round for a clock whose set holds two rates at one hertz
/// figure: switch to the rate at `index` of the set, named exactly -
/// `SysClock::index_of<Rate>()` gives a rate's index from its type. The
/// way to an internal oscillator's rate whose crystal twin the hertz form
/// names, and the one way to either of two rates fed alike.
struct RateIndexRequested {
    uint8_t index;
    ReplyTo<RateOutcome> reply;
};

/// "Look again": posted by the manager's own timer while a round waits
/// (the deadline, a driver still busy, a release a full queue refused),
/// and by a program's interrupt glue at a transmitter's tx_drained() edge
/// when it wants a switch waiting on that transmitter tried at once
/// instead of at the next tick.
struct RoundRetry {};

/// The ring of a crystal's failure: posted to the manager from main
/// context at the kernel's next turn (Managed::kernel_turn()), once the
/// failure's body (the manager's failure_isr(), which may be the
/// non-maskable interrupt and posts nothing) has stored the state and the
/// rate, moved the tick and counted the failure; the forced commit runs in
/// the manager's next dispatch.
struct ClockFailed {};

/// Told by the manager, after a forced commit, to every voter that
/// declares it: a transfer the failure cut is owed its requester, and the
/// bus object reads its engine's clock_lost() edge to know whether it was
/// its own (util/bus_master.hpp).
struct ClockLost {};

/**
 * The site of a program that declares a dynamic clock and no deep sleep:
 * every request is the kernel's own idle (nothing is armed, every
 * depth maps to `none`), so the manager runs no sleep round for it.
 */
struct NoSleepSite {
    static constexpr bool deep_rungs = false;
    static bool arm(SleepDepth) { return true; }
    static void disarm() {}
    static SleepDepth armed() { return SleepDepth::none; }
};

/// Whether a site has rungs that gate clocks (standby, deep): true unless
/// it states `deep_rungs = false`, as NoSleepSite does.
template <typename S>
constexpr bool site_has_deep_rungs() {
    if constexpr (requires { { S::deep_rungs } -> std::convertible_to<bool>; }) {
        return S::deep_rungs;
    } else {
        return true;
    }
}

namespace detail {
/// The clock of a managed platform that names none: a program whose power
/// manager runs sleep rounds alone. A dynamic clock left out keeps the
/// rate it started at: it has no other public switch than the round
/// (docs/design/clock.md, "Three situations").
struct NoClock {
    static constexpr bool is_static = true;
};
} // namespace detail

/**
 * The platform type of a program with a power manager (docs/design/
 * power.md, "The commitment"): the family's platform `Base`, unchanged,
 * plus the clock the manager switches (none by default), read by every
 * participant through the type it already takes, and two calls the
 * kernel makes where they exist (kernel/platform.hpp's optional
 * members): run_begins() as run() begins, and kernel_turn() at every turn
 * of the loop.
 *
 *     using P = brio::Managed<brio::AvrPlatform>;                 // sleep rounds
 *     using P = brio::Managed<brio::Stm32f4Platform<>, SysClock>; // and clock rounds
 *
 * What it compiles, and nothing where a program does not name it: every
 * vote of the bus objects and of the manager is a commitment (a power
 * manager runs on a managed platform and on no other); and where `Clock`
 * is dynamic, it is put in its `running` state as run() begins, run()'s
 * pack must hold the power manager that switches it (the build stops
 * otherwise), and a crystal's failure the manager's failure_isr() records
 * is rung to that manager at the next turn of the loop, from main context
 * - nothing for the program to write in its tick. Every active object of
 * the program, and every time event, names this type as its platform (the
 * kernel's statics are keyed by it).
 */
template <Platform Base, typename Clock = detail::NoClock>
struct Managed : Base {
    using BasePlatform = Base;
    using DeclaredClock = Clock;
    /// The kernel's check on its pack (kernel/tenuto.hpp): a dynamic
    /// clock is switched during run() by its power manager alone.
    static constexpr bool needs_rate_manager = !Clock::is_static;
    /// Called by the kernel as run() begins, before the first init().
    static void run_begins() {
        if constexpr (!Clock::is_static) {
            Clock::run_begins();
        }
    }

    /// Called by the kernel at every turn of its loop, where the clock is
    /// dynamic: a crystal's failure the manager's failure_isr() recorded
    /// (one flag, set from the failure's handler, which may be the
    /// non-maskable interrupt) is taken down here and rung to the manager
    /// that registered itself (its init()), in main context, where a post
    /// is legal. One load and a branch a turn otherwise.
    static void kernel_turn()
        requires(!Clock::is_static)
    {
        const uint8_t n = failures.load();
        if (n != failures_seen) {
            failures_seen = n;
            if (ring != nullptr) {
                ring();
            }
        }
    }

    /// The failures the manager's failure_isr() counted (the handler the
    /// one writer), the count the loop has rung, and the manager's ring
    /// (its init() sets it): the library's, not a program's.
    static inline SharedOf<Base, uint8_t, By::isr> failures{};
    static inline uint8_t failures_seen = 0;
    static inline void (*ring)() = nullptr;
};

/// Whether platform P is managed with a dynamic clock (Managed).
template <typename P>
constexpr bool declares_dynamic_clock() {
    if constexpr (requires { typename P::DeclaredClock; }) {
        return !P::DeclaredClock::is_static;
    } else {
        return false;
    }
}

/// Whether the votes on platform P are commitments: P is managed (a power
/// manager runs on it). Read by the manager and by every bus object.
template <typename P>
constexpr bool votes_commit() {
    return requires { typename P::DeclaredClock; };
}

// ---- standing restrictions ---------------------------------------------------

/// The manager's compile-time knobs. Declared before the lock because
/// the manager's own declaration - which the lock befriends - names it.
struct PowerConfig {
    /// A request for standby or deeper is refused when the nearest armed
    /// time event is nearer than this. Default: two ticks - the worst
    /// wake-up bill brio has measured (a crystal's 1.77 ms restart) in
    /// the coarsest timebase it runs on (1024 Hz).
    uint32_t min_deep_ticks = 2;
    /// The clock round's deadline, in kernel ticks: the voters and the
    /// drivers have this long, from the request, to be quiet, or the
    /// round ends with RateResult::deadline. 0, the default, is 100 ms of
    /// the platform's ticks; a program sets it to at least the longest
    /// operation a voter finishes plus the longest transmit ring a driver
    /// drains.
    uint32_t rate_deadline_ticks = 0;
};

template <Platform P, SleepSite Site, PowerConfig config, typename... Voters>
class PowerManager;

/**
 * A standing ceiling on how deeply the program may sleep, held as an
 * object: while it lives, no round judged after it was taken may arm
 * deeper than the depth it names (docs/design/power.md, "Standing
 * restrictions: the
 * stakeholders that cannot be asked"). A request deeper than the
 * ceiling is clamped, not refused.
 *
 * The vote is for stakeholders the manager can ask - active objects,
 * dispatched in the loop. A stakeholder that lives in an interrupt (an
 * ISR pump mid-burst, a pin edge that must not be missed) cannot answer
 * a PrepareSleep, and asking it later would be asking too late. It takes
 * a lock instead: `auto lock = Pm::restrict(SleepDepth::light);` at the
 * start of the burst, `lock.release()` or scope exit at its end. The
 * counters are guarded by the platform's critical section, so both ends
 * are safe from an ISR.
 *
 * Non-copyable, movable (a lock is an owned right, and moving it is how
 * it is handed to the object that will end the burst). A moved-from or
 * released lock holds nothing and its destructor does nothing.
 *
 * The ceiling is read when a request is judged, at the start of its
 * round. A lock taken after that - while the voters are asked, or once
 * the site is armed - does not touch that round: it applies from the
 * next request on. Where the lock is taken by the interrupt that woke
 * the CPU from the armed sleep, that is no gap: the first event the
 * wake path posts to the manager disarms. A lock taken while the CPU is
 * still awake, between the arming and the idle, does not stop that
 * sleep: the site stays armed at the depth the round chose, and nothing
 * here checks for it.
 */
class PowerLock {
public:
    using Release = void (*)(SleepDepth);

    constexpr PowerLock() = default;   ///< holds nothing

    PowerLock(const PowerLock&) = delete;
    PowerLock& operator=(const PowerLock&) = delete;

    constexpr PowerLock(PowerLock&& other)
        : release_(other.release_), level_(other.level_) {
        other.release_ = nullptr;
    }

    PowerLock& operator=(PowerLock&& other) {
        if (this != &other) {
            release();
            release_ = other.release_;
            level_ = other.level_;
            other.release_ = nullptr;
        }
        return *this;
    }

    ~PowerLock() { release(); }

    /// Give the right back early; idempotent.
    void release() {
        if (release_ != nullptr) {
            Release r = release_;
            release_ = nullptr;
            r(level_);
        }
    }

    /// The ceiling this lock imposes while it lives.
    constexpr SleepDepth level() const { return level_; }

    /// True while it holds a restriction.
    constexpr explicit operator bool() const { return release_ != nullptr; }

private:
    template <Platform P, SleepSite Site, PowerConfig config, typename... Voters>
    friend class PowerManager;

    constexpr PowerLock(Release r, SleepDepth l) : release_(r), level_(l) {}

    Release release_ = nullptr;
    SleepDepth level_ = SleepDepth::deep;
};

/**
 * The power-management active object.
 *
 * `Voters` are the stakeholders: each is asked before every round and
 * gets one Resume at its end. A voter's event variant must accept
 * PrepareSleep and Resume (and PrepareRate where the clock is declared
 * dynamic) - a stakeholder that cannot be asked does not compile into
 * the list. P must declare its dynamic clock or its deep sleep
 * (P is a Managed platform).
 *
 * The manager itself never sleeps and never wakes anyone (see the file
 * header). Its whole surface is: take a request, clamp it, guard it,
 * collect the votes, arm - and disarm again on the first event after the
 * machine comes back.
 */
namespace detail {
/// The one maker of a RateKey (util/clock.hpp): its make() is private, and
/// PowerManager is its one friend - so the keyed switch of a dynamic clock
/// is the manager's clock round and nobody else's.
struct RateKeyIssuer {
private:
    template <Platform P, SleepSite Site, PowerConfig config, typename... Voters>
    friend class brio::PowerManager;
    static constexpr RateKey make() { return RateKey{}; }
};

/// Whether every hertz figure of clock C's set is a rate's own: true for a
/// prescaler ladder (`hz_names_rate`, its equal rungs one divider), else
/// whether every rate of the pack is at a figure of its own - where it is
/// not, the manager also takes a clock round by index.
template <typename C>
constexpr bool rates_unique() {
    if constexpr (requires { requires C::hz_names_rate; }) {
        return true;
    }
    for (uint8_t i = 0; i < C::rate_count; ++i) {
        for (uint8_t j = static_cast<uint8_t>(i + 1u); j < C::rate_count; ++j) {
            if (C::rate_hz(i) == C::rate_hz(j)) {
                return false;
            }
        }
    }
    return true;
}

/// Whether a clock round may be asked by hertz on clock C: where every
/// figure is a rate's own, and where twins resolve by the clock's rule -
/// a crystal's rate over its RC twin (C::rates_named_by_hz(),
/// docs/design/clock.md "A rate named by its frequency"); not where two
/// rates fed alike share a figure.
template <typename C>
constexpr bool rates_by_hz() {
    if constexpr (rates_unique<C>()) {
        return true;
    } else if constexpr (requires { requires C::rates_named_by_hz(); }) {
        return true;
    } else {
        return false;
    }
}

/// The manager's Fsm base: the clock round's events exist only where the
/// clock is declared dynamic - the request by hertz where a figure names
/// a rate (rates_by_hz), by index where two rates share a figure, both
/// where both hold.
template <typename P, typename Self, bool rates = declares_dynamic_clock<P>()>
struct PowerManagerFsmOf {
    using type = Fsm<Self, SleepRequested, SleepVote, RoundRetry>;
    static constexpr bool by_hz = false;
    static constexpr bool by_index = false;
};
template <typename P, typename Self>
struct PowerManagerFsmOf<P, Self, true> {
    using C = typename P::DeclaredClock;
    static constexpr bool by_hz = rates_by_hz<C>();
    static constexpr bool by_index = !rates_unique<C>();
    using type = std::conditional_t<
        !by_index, Fsm<Self, SleepRequested, SleepVote, RoundRetry, RateRequested, ClockFailed>,
        std::conditional_t<by_hz,
                           Fsm<Self, SleepRequested, SleepVote, RoundRetry, RateRequested,
                               RateIndexRequested, ClockFailed>,
                           Fsm<Self, SleepRequested, SleepVote, RoundRetry, RateIndexRequested,
                               ClockFailed>>>;
};

/// The declared clock of P, `void` where P declares no dynamic one.
template <typename P, bool = declares_dynamic_clock<P>()>
struct DeclaredClockOf {
    using type = void;
};
template <typename P>
struct DeclaredClockOf<P, true> {
    using type = typename P::DeclaredClock;
};

/// The smallest unsigned word with a bit per voter.
template <size_t n>
using VoterMask = std::conditional_t<(n <= 8), uint8_t, std::conditional_t<(n <= 16), uint16_t, uint32_t>>;
} // namespace detail

template <Platform P, SleepSite Site, PowerConfig config = PowerConfig{},
          typename... Voters>
class PowerManager
    : public detail::PowerManagerFsmOf<P, PowerManager<P, Site, config, Voters...>>::type {
    using Self = PowerManager<P, Site, config, Voters...>;

    /// Whether the clock round exists (the platform declares a dynamic
    /// clock). The votes are commitments on every manager.
    static constexpr bool rates = declares_dynamic_clock<P>();
    using Base = typename detail::PowerManagerFsmOf<P, Self>::type;
    using Clock = typename detail::DeclaredClockOf<P>::type;
    using Mask = detail::VoterMask<sizeof...(Voters)>;

    static_assert(votes_commit<P>(),
                  "a power manager runs on a managed platform (util/power.hpp's Managed): it is "
                  "what makes every bus object's vote a commitment");
    static_assert(sizeof...(Voters) <= 32,
                  "the manager keeps a bit per voter in a word: 32 at most");
    static_assert((std::constructible_from<typename Voters::Event, Resume> && ...),
                  "under the commitment every voter accepts Resume: the end of every round "
                  "it was asked in (docs/design/power.md, \"A vote is a commitment\")");
    static_assert(!rates || (std::constructible_from<typename Voters::Event, PrepareRate> && ...),
                  "a declared dynamic clock asks every voter PrepareRate before a switch");
    /// The clock round's deadline: the program's, or 100 ms of its ticks.
    static constexpr uint32_t rate_deadline =
        config.rate_deadline_ticks != 0 ? config.rate_deadline_ticks : ticks_from_ms<P>(100);

public:
    using Event = typename Base::Event;
    using Status = typename Base::Status;
    /// The clock round's requests this manager takes: RateRequested where
    /// a hertz figure names a rate of the clock's set (every figure a
    /// rate's own, or a crystal's rate over its RC twin), and
    /// RateIndexRequested where two rates share a figure - both on a pack
    /// that holds a crystal's rate beside its RC twin.
    static constexpr bool rate_by_hz = detail::PowerManagerFsmOf<P, Self>::by_hz;
    static constexpr bool rate_by_index = detail::PowerManagerFsmOf<P, Self>::by_index;

    /// The kernel's check on its pack (kernel/tenuto.hpp): this manager
    /// runs the declared clock's rounds, the one switch during run().
    static constexpr bool rate_manager = rates;

    /// sizeof...(Voters) + 6 events deep (kernel/event_queue.hpp's
    /// depth: the events that can WAIT while one is being dispatched).
    /// Nothing a round needs to end travels in the queue alone: the votes,
    /// the releases and the failure are words, the queue carries one
    /// doorbell for the votes at most, and a doorbell the full queue
    /// refuses is replaced by the dispatches of the events that filled it.
    /// So the depth decides only how many events wait instead of being
    /// refused at their post: the doorbell, the timer's RoundRetry, the
    /// failure's ClockFailed, the request the wake path re-posts and a
    /// second requester's two, and the voter count is margin for further
    /// requesters, which a program that counts its own could shrink.
    static inline EventQueue<Event, sizeof...(Voters) + 6, P> queue;

    /// Disarms the site and starts between rounds, every lock count
    /// left as it is. Called by Tenuto, in main context, before the
    /// first event.
    static void init() {
        Site::disarm();
        armed_depth_ = SleepDepth::none;
        refused_ = false;
        said_no_ = false;
        rung_ = false;
        TimeEvents<P>::disarm(timer_);
        asked_mask_ = 0;
        voted_mask_ = 0;
        owed_ = 0;
        lost_owed_ = 0;
        late_ = false;
        ended_ = false;
        rate_round_ = false;
        if constexpr (rates) {
            P::ring = &ring_failure;   // the loop's turn rings this manager (Managed::kernel_turn())
        }
        Base::start(&d_idle);
    }

    /// The failure's body, for a managed dynamic clock: what the program's
    /// clock-failure handler calls in place of the clock's own
    /// failure_isr(), its one line. The clock's body stores the state and
    /// the rate and moves the tick; on a failure this answers true and
    /// counts it for the loop, and nothing else - no post, no queue
    /// touched - because on the STM32F4 and the CH32 (and on the AVR where
    /// the program chose the non-maskable kind) the handler is the
    /// non-maskable interrupt, which lands inside any masked section, a
    /// push to a queue included. The kernel's next turn rings this manager
    /// (Managed::kernel_turn()), and the forced commit (the clock's
    /// follow_failure()) runs in its next dispatch, where a clock round in
    /// flight is abandoned. Interrupt context, any.
    [[gnu::always_inline]] static bool failure_isr()
        requires rates
    {
        if (!Clock::failure_isr()) {
            return false;
        }
        P::failures.store(static_cast<uint8_t>(P::failures.load() + 1u));
        return true;
    }

    /// What a declaring program's manager owes: releases (Resume) and
    /// ClockLost notices a full queue refused, as a mask of voters, and
    /// whether the voters asked in the last round have all answered. A
    /// diagnostic, main context.
    /// The ring the loop's turn calls: ClockFailed posted from main
    /// context. A post the full queue refuses loses nothing: every
    /// dispatch looks at the clock's state first.
    static void ring_failure() { (void)post<Self>(ClockFailed{}); }

    static Mask releases_owed() {
        typename P::CriticalSection cs;
        return owed_;
    }

    static void dispatch(const Event& e) { Base::dispatch(e); }

    /**
     * Take a standing restriction: while the returned lock lives, no
     * round arms deeper than `max_allowed`. Safe from an interrupt
     * handler (a counter update under the critical section, no wait).
     * It does not disarm a round already armed: it applies from the
     * next request on.
     *
     *   static brio::PowerLock burst;            // released: holds nothing
     *   burst = Pm::restrict(brio::SleepDepth::light);
     *   ...
     *   burst.release();
     */
    static PowerLock restrict(SleepDepth max_allowed) {
        typename P::CriticalSection cs;
        uint8_t& n = locks_[rung(max_allowed)];
        if (n != UINT8_MAX) {
            ++n;
        }
        return PowerLock{&release_lock, max_allowed};
    }

    /// The shallowest active restriction, `deep` when there is none.
    static SleepDepth ceiling() {
        typename P::CriticalSection cs;
        for (uint8_t i = 0; i < 4; ++i) {
            if (locks_[i] != 0) {
                return static_cast<SleepDepth>(i);
            }
        }
        return SleepDepth::deep;
    }

    /// What the site was armed at by the round in force (what the target
    /// really took, which may be shallower than asked), `none` between
    /// rounds. Diagnostics and tests; a plain read, main context.
    static SleepDepth armed_depth() { return armed_depth_; }

private:
    /// Would a deep stop be over before the next thing the program has
    /// to do? No armed time event = nothing says no.
    static bool deadline_allows() {
        const std::optional<uint32_t> next = TimeEvents<P>::ticks_to_next();
        return !next.has_value() || *next >= config.min_deep_ticks;
    }

    static void release_lock(SleepDepth d) {
        typename P::CriticalSection cs;
        uint8_t& n = locks_[rung(d)];
        if (n != 0) {
            --n;
        }
    }

    /// One counter per rung, indexed by the ceiling a lock imposes; the
    /// effective ceiling is the shallowest rung with a live lock. The
    /// increment saturates at 255 and the release stops at zero: 255
    /// simultaneous locks at one rung is a design error, and past it the
    /// count falls to zero while locks still live (the restriction lifts
    /// with as many locks alive as went uncounted).
    static inline uint8_t locks_[4]{};

    static inline SleepDepth requested_ = SleepDepth::none;
    static inline SleepDepth armed_depth_ = SleepDepth::none;
    static inline ReplyTo<SleepVote> requester_{};
    static inline bool refused_ = false;   // the dispatch's: a question a voter's queue refused
    static inline bool said_no_ = false;   // shared with vote_from(), under the critical section
    static inline bool rung_ = false;      // a doorbell is queued; shared the same way

    // ==== the machine ===========================================================
    //
    // Five states: d_idle between
    // rounds; d_collecting, a sleep round's votes; d_armed, the site armed;
    // r_collecting, a clock round's votes; r_switching, every voter holding
    // and a driver still busy. Every dispatch first runs prelude(): the
    // forced commit if the clock has fallen, the releases and notices
    // owed, the accounts of the last round closed once every voter asked
    // has answered and every Resume is delivered - a new round starts only
    // then, so no answer is ever counted in a round it was not asked in.

    template <size_t I>
    static constexpr Mask bit_of() {
        return static_cast<Mask>(Mask{1} << I);
    }
    static constexpr Mask all_voters() {
        Mask m = 0;
        for (size_t i = 0; i < sizeof...(Voters); ++i) {
            m = static_cast<Mask>(m | static_cast<Mask>(Mask{1} << i));
        }
        return m;
    }

    /// The one timer node: the clock round's deadline, a busy driver's
    /// retry tick, a release's retry tick. It posts RoundRetry; a post the
    /// full queue refuses loses nothing, since the events that filled the
    /// queue bring dispatches that look again.
    struct RetryNode : TimeEvents<P>::Base {
        constexpr RetryNode() : TimeEvents<P>::Base(&fire) {}

    private:
        static void fire(typename TimeEvents<P>::Base&) { (void)post<Self>(RoundRetry{}); }
    };

    /// A voter's answer, through the reply its question carried (one thunk
    /// per voter, so the manager knows who spoke). The first answer of a
    /// voter asked in the round in force is its vote; a second one is the
    /// kept reply of a holding voter given new work (late_): a no while
    /// the votes are counted, the wake once the site is armed. From the
    /// voter's dispatch, or any context on the manager's core: the words
    /// are taken under the platform's critical section, the doorbell's
    /// post outside it, as vote_in()'s.
    /// Each round's questions carry the thunks of one parity of the round
    /// count (`odd`), so an answer of the round before - a holding voter's
    /// kept reply sent just before its Resume reached it, after the next
    /// round began - is told apart and dropped. One bit is enough: a new
    /// round starts only once every answer of the last one is in and every
    /// Resume delivered, and a voter drops its kept reply at its Resume.
    template <size_t I, bool odd>
    static bool vote_from(const SleepVote& v) {
        constexpr Mask b = bit_of<I>();
        bool ring = false;
        {
            typename P::CriticalSection cs;
            if (odd != odd_round_ || (asked_mask_ & b) == 0u) {
                return true;   // not asked in the round in force: dropped
            }
            if ((voted_mask_ & b) != 0u) {
                late_ = true;
            } else {
                voted_mask_ = static_cast<Mask>(voted_mask_ | b);
                if (!v.ok) {
                    said_no_ = true;
                }
            }
            if (!rung_) {
                rung_ = true;
                ring = true;
            }
        }
        if (ring && !post<Self>(SleepVote{v.ok})) {
            typename P::CriticalSection cs;
            rung_ = false;   // the queue is full: its events bring the look
        }
        return true;
    }

    /// Post `q(I)` to every voter; the mask of those whose queue took it.
    /// The asked mask is opened whole first, so an answer that preempts
    /// the posting (a preemptive kernel) is counted, then narrowed to the
    /// voters really asked.
    template <typename MakeQuestion, size_t... I>
    static Mask ask_all(MakeQuestion q, std::index_sequence<I...>) {
        bool odd;
        {
            typename P::CriticalSection cs;
            odd_round_ = !odd_round_;
            odd = odd_round_;
            asked_mask_ = all_voters();
            voted_mask_ = 0;
            said_no_ = false;
            late_ = false;
        }
        refused_ = false;
        Mask asked = 0;
        ((post<Voters>(q(odd ? ReplyTo<SleepVote>::template through<&Self::template vote_from<I, true>>()
                             : ReplyTo<SleepVote>::template through<&Self::template vote_from<I, false>>()))
              ? void(asked = static_cast<Mask>(asked | bit_of<I>()))
              : void(refused_ = true)),
         ...);
        {
            typename P::CriticalSection cs;
            asked_mask_ = asked;
            voted_mask_ = static_cast<Mask>(voted_mask_ & asked);
        }
        return asked;
    }

    template <typename V, size_t I>
    static void deliver_one() {
        constexpr Mask b = bit_of<I>();
        if constexpr (std::constructible_from<typename V::Event, ClockLost>) {
            if ((lost_owed_ & b) != 0u && post<V>(ClockLost{})) {
                lost_owed_ = static_cast<Mask>(lost_owed_ & ~b);
            }
        }
        if ((owed_ & b) != 0u && post<V>(Resume{resume_was_})) {
            owed_ = static_cast<Mask>(owed_ & ~b);
        }
    }
    template <size_t... I>
    static void deliver(std::index_sequence<I...>) {
        (deliver_one<Voters, I>(), ...);
    }

    template <size_t... I>
    static constexpr Mask lost_voters(std::index_sequence<I...>) {
        return static_cast<Mask>(
            ((std::constructible_from<typename Voters::Event, ClockLost> ? bit_of<I>() : Mask{0}) | ... | Mask{0}));
    }

    /// The start of every declared dispatch (Entry and Exit excepted).
    /// True when a crystal's failure was followed here: a clock round in
    /// force is then abandoned by the caller.
    static bool prelude() {
        bool fell = false;
        if constexpr (rates) {
            if constexpr (requires { Clock::follow_failure(); }) {
                if (Clock::state() == ClockState::failed) {
                    (void)Clock::follow_failure();
                    lost_owed_ = lost_voters(std::index_sequence_for<Voters...>{});
                    fell = true;
                }
            }
        }
        settle();
        return fell;
    }

    /// Deliver what is owed, close the last round's accounts when they can
    /// be, and keep a retry tick armed while anything is owed between
    /// rounds (inside a clock round the round's own tick looks).
    static void settle() {
        if ((owed_ | lost_owed_) != 0u) {
            deliver(std::index_sequence_for<Voters...>{});
        }
        if (!rate_round_) {
            if ((owed_ | lost_owed_) != 0u) {
                TimeEvents<P>::arm(timer_, 1, 0);
            } else if (TimeEvents<P>::armed(timer_)) {
                TimeEvents<P>::disarm(timer_);   // nothing owed: no tick to hold off a deep sleep
            }
        }
        if (ended_ && owed_ == 0u) {
            typename P::CriticalSection cs;
            if (voted_mask_ == asked_mask_) {
                asked_mask_ = 0;
                voted_mask_ = 0;
                ended_ = false;
            }
        }
    }

    /// The round is over for everyone asked: one Resume each, the mask of
    /// releases owed keeping the ones a full queue refused.
    static void end_round(SleepDepth was = SleepDepth::none) {
        ended_ = true;
        resume_was_ = was;
        owed_ = static_cast<Mask>(owed_ | asked_mask_);
        settle();
    }

    /// Between rounds and settled: a new round may start.
    static bool accounts_open() { return asked_mask_ != 0u || owed_ != 0u || ended_; }

    struct Look {
        bool no;
        bool all;
        bool rung;
    };
    static Look look(bool doorbell) {
        typename P::CriticalSection cs;
        if (doorbell) {
            rung_ = false;
        }
        return Look{said_no_ || late_ || refused_, voted_mask_ == asked_mask_, rung_};
    }

    // ---- between rounds ----------------------------------------------------

    static Status d_idle(const Event& e) {
        if (std::holds_alternative<Entry>(e) || std::holds_alternative<Exit>(e)) {
            return Base::handled();
        }
        (void)prelude();   // no clock round to abandon here
        return match(e,
            [](Entry) { return Base::handled(); },
            [](Exit) { return Base::handled(); },
            [](const SleepRequested& r) {
                if (r.depth == SleepDepth::none) {
                    Site::disarm();   // "awake, no new request": always ok
                    r.reply.send(SleepVote{true});
                    return Base::handled();
                }
                if (accounts_open()) {
                    r.reply.send(SleepVote{false});
                    return Base::handled();
                }
                return begin_sleep(r);
            },
            [](const SleepVote&) {
                (void)look(true);   // a late answer's doorbell: the accounts are prelude()'s
                return Base::handled();
            },
            [](const auto& other) {
                using T = std::remove_cvref_t<decltype(other)>;
                if constexpr (std::same_as<T, RateRequested> || std::same_as<T, RateIndexRequested>) {
                    if (accounts_open()) {
                        other.reply.send(RateOutcome{RateResult::busy});
                        return Base::handled();
                    }
                    return begin_rate(other);
                } else {
                    return Base::handled();   // RoundRetry, ClockFailed: prelude() did it
                }
            });
    }

    // ---- the sleep round ---------------------------------------------------

    static Status begin_sleep(const SleepRequested& r) {
        const SleepDepth d = shallower(r.depth, ceiling());
        if (d == SleepDepth::none) {
            Site::disarm();
            r.reply.send(SleepVote{true});
            return Base::handled();
        }
        if (!is_deep_mode(d) || !site_has_deep_rungs<Site>()) {
            // The shallow idle takes no vote: the core alone stops, every
            // clock runs and every interrupt wakes it.
            if (!Site::arm(d)) {
                Site::disarm();
                r.reply.send(SleepVote{false});
                return Base::handled();
            }
            armed_depth_ = Site::armed();
            r.reply.send(SleepVote{true});
            return Base::transition(&d_armed);
        }
        if constexpr (site_has_deep_rungs<Site>()) {
            if (!deadline_allows()) {
                r.reply.send(SleepVote{false});
                return Base::handled();
            }
            requested_ = d;
            requester_ = r.reply;
            if constexpr (sizeof...(Voters) == 0) {
                if (!Site::arm(d)) {
                    Site::disarm();
                    r.reply.send(SleepVote{false});
                    return Base::handled();
                }
                armed_depth_ = Site::armed();
                r.reply.send(SleepVote{true});
                return Base::transition(&d_armed);
            } else {
                const Mask asked = ask_all([d](ReplyTo<SleepVote> reply) { return PrepareSleep{d, reply}; },
                                           std::index_sequence_for<Voters...>{});
                if (asked == 0u) {
                    end_round();
                    r.reply.send(SleepVote{false});
                    return Base::handled();
                }
                return Base::transition(&d_collecting);
            }
        } else {
            return Base::handled();   // unreachable: a site without deep rungs took the branch above
        }
    }

    /// A sleep round's votes. A no - a voter's, a refused question's, or
    /// a holding voter's new work - ends the round at once (Resume to all
    /// asked; the answers still owed close the accounts later). All ok
    /// arms the site, but only once no doorbell is queued, so none
    /// reaches d_armed to be taken for the wake.
    static Status d_collecting(const Event& e) {
        if (std::holds_alternative<Entry>(e) || std::holds_alternative<Exit>(e)) {
            return Base::handled();
        }
        (void)prelude();
        bool doorbell = false;
        if (const SleepRequested* r = std::get_if<SleepRequested>(&e)) {
            r->reply.send(SleepVote{r->depth == SleepDepth::none});   // none is always ok
        } else if (std::holds_alternative<SleepVote>(e)) {
            doorbell = true;
        } else {
            refuse_rate(e);
        }
        const Look l = look(doorbell);
        if (l.no) {
            Site::disarm();
            end_round();
            requester_.send(SleepVote{false});
            return Base::transition(&d_idle);
        }
        if (l.rung || !l.all) {
            return Base::handled();
        }
        if (!Site::arm(requested_)) {
            Site::disarm();
            end_round();
            requester_.send(SleepVote{false});
            return Base::transition(&d_idle);
        }
        armed_depth_ = Site::armed();
        requester_.send(SleepVote{true});
        return Base::transition(&d_armed);
    }

    /// The site is armed: any event is the wake (as armed_state's), and
    /// the site is disarmed and every voter released BEFORE anything a
    /// voter held can start - the held work starts at its Resume. A
    /// request is re-posted to be judged against the machine as it is.
    static Status d_armed(const Event& e) {
        if (std::holds_alternative<Entry>(e) || std::holds_alternative<Exit>(e)) {
            return Base::handled();
        }
        Site::disarm();
        const SleepDepth was = armed_depth_;
        armed_depth_ = SleepDepth::none;
        if (std::holds_alternative<SleepVote>(e)) {
            (void)look(true);   // the doorbell that woke the round: taken down
        }
        (void)prelude();
        end_round(was);
        if (const SleepRequested* r = std::get_if<SleepRequested>(&e)) {
            if (r->depth == SleepDepth::none) {
                r->reply.send(SleepVote{true});   // "awake, no new request": the wake was the round's end
            } else if (!post<Self>(*r)) {
                r->reply.send(SleepVote{false});
            }
        } else if constexpr (rates) {
            if constexpr (rate_by_hz) {
                if (const RateRequested* q = std::get_if<RateRequested>(&e)) {
                    if (!post<Self>(*q)) {
                        q->reply.send(RateOutcome{RateResult::busy});
                    }
                }
            }
            if constexpr (rate_by_index) {
                if (const RateIndexRequested* q = std::get_if<RateIndexRequested>(&e)) {
                    if (!post<Self>(*q)) {
                        q->reply.send(RateOutcome{RateResult::busy});
                    }
                }
            }
        }
        return Base::transition(&d_idle);
    }

    /// A clock request met while another round runs: answered busy.
    static void refuse_rate(const Event& e) {
        if constexpr (rate_by_hz) {
            if (const RateRequested* q = std::get_if<RateRequested>(&e)) {
                q->reply.send(RateOutcome{RateResult::busy});
            }
        }
        if constexpr (rate_by_index) {
            if (const RateIndexRequested* q = std::get_if<RateIndexRequested>(&e)) {
                q->reply.send(RateOutcome{RateResult::busy});
            }
        }
        (void)e;
    }

    // ---- the clock round ---------------------------------------------------

    static Status begin_rate(const RateRequested& r)
        requires rates
    {
        uint8_t i = 0;
        if constexpr (rate_by_index) {
            i = Clock::index_of(r.hz);   // twins at one figure: the crystal's rate (the clock's rule)
        } else {
            while (i < Clock::rate_count && Clock::rate_hz(i) != r.hz) {
                ++i;
            }
        }
        return begin_rate_at(i, r.reply);
    }
    static Status begin_rate(const RateIndexRequested& r)
        requires rates
    {
        return begin_rate_at(r.index, r.reply);
    }
    static Status begin_rate_at(uint8_t i, ReplyTo<RateOutcome> reply)
        requires rates
    {
        if (i >= Clock::rate_count) {
            reply.send(RateOutcome{RateResult::refused});
            return Base::handled();
        }
        rate_index_ = i;
        rate_hz_ = Clock::rate_hz(i);
        rate_requester_ = reply;
        rate_round_ = true;
        deadline_at_ = P::now() + rate_deadline;
        TimeEvents<P>::arm(timer_, rate_deadline, 0);
        if constexpr (sizeof...(Voters) == 0) {
            return try_switch(false);
        } else {
            const uint32_t hz = rate_hz_;
            const Mask asked = ask_all([hz](ReplyTo<SleepVote> reply) { return PrepareRate{hz, reply}; },
                                       std::index_sequence_for<Voters...>{});
            if (asked == 0u) {
                return end_rate(RateResult::refused);
            }
            return Base::transition(&r_collecting);
        }
    }

    static bool past_deadline() {
        return static_cast<int32_t>(P::now() - deadline_at_) >= 0;
    }

    /// The switch, in this dispatch, with the key only this manager makes
    /// (util/clock.hpp's RateKey). A driver still busy (a transmitter with
    /// bytes left) leaves every voter holding and is asked again at the
    /// next tick or RoundRetry, until the deadline.
    static Status try_switch(bool switching)
        requires rates
    {
        const RateChange c = Clock::set_index(detail::RateKeyIssuer::make(), rate_index_);
        switch (c) {
        case RateChange::done:
            return end_rate(RateResult::done);
        case RateChange::failed:
            return end_rate(RateResult::failed);
        case RateChange::refused:
            return end_rate(RateResult::refused);
        case RateChange::busy:
            break;
        }
        if (past_deadline()) {
            return end_rate(RateResult::deadline);
        }
        TimeEvents<P>::arm(timer_, 1, 0);
        return switching ? Base::handled() : Base::transition(&r_switching);
    }

    static Status end_rate(RateResult result)
        requires rates
    {
        TimeEvents<P>::disarm(timer_);
        rate_round_ = false;
        end_round();
        rate_requester_.send(RateOutcome{result});
        return Base::transition(&d_idle);
    }

    /// A clock round's votes: a no ends it refused, all ok makes the
    /// switch, the deadline ends it. A sleep request meanwhile is refused,
    /// a second clock request answered busy.
    static Status r_collecting(const Event& e)
        requires rates
    {
        if (std::holds_alternative<Entry>(e) || std::holds_alternative<Exit>(e)) {
            return Base::handled();
        }
        if (prelude()) {
            return end_rate(RateResult::failed);
        }
        bool doorbell = false;
        if (const SleepRequested* r = std::get_if<SleepRequested>(&e)) {
            r->reply.send(SleepVote{r->depth == SleepDepth::none});   // none is always ok
        } else if (std::holds_alternative<SleepVote>(e)) {
            doorbell = true;
        } else {
            refuse_rate(e);
        }
        const Look l = look(doorbell);
        if (l.no) {
            return end_rate(RateResult::refused);
        }
        if (l.all) {
            return try_switch(false);
        }
        if (past_deadline()) {
            return end_rate(RateResult::deadline);
        }
        return Base::handled();
    }

    /// Every voter holds; a driver was busy. Every dispatch tries again.
    static Status r_switching(const Event& e)
        requires rates
    {
        if (std::holds_alternative<Entry>(e) || std::holds_alternative<Exit>(e)) {
            return Base::handled();
        }
        if (prelude()) {
            return end_rate(RateResult::failed);
        }
        if (const SleepRequested* r = std::get_if<SleepRequested>(&e)) {
            r->reply.send(SleepVote{r->depth == SleepDepth::none});   // none is always ok
        } else if (std::holds_alternative<SleepVote>(e)) {
            (void)look(true);
        } else {
            refuse_rate(e);
        }
        return try_switch(true);
    }

    // The declared machine's words. asked_mask_, voted_mask_, said_no_,
    // late_ and rung_ are shared with vote_from() (under the critical
    // section); the rest are main context only.
    static inline Mask asked_mask_ = 0;
    static inline Mask voted_mask_ = 0;
    static inline bool odd_round_ = false;   ///< the round count's parity: vote_from()'s check
    static inline bool late_ = false;
    static inline Mask owed_ = 0;        ///< Resume owed, a bit per voter
    static inline Mask lost_owed_ = 0;   ///< ClockLost owed, a bit per voter
    static inline bool ended_ = false;   ///< the last round ended; its accounts not closed
    static inline SleepDepth resume_was_ = SleepDepth::none;   ///< the Resume's `was`, while owed
    static inline bool rate_round_ = false;
    static inline RetryNode timer_{};
    static inline uint32_t rate_hz_ = 0;
    static inline uint8_t rate_index_ = 0;
    static inline uint32_t deadline_at_ = 0;
    static inline ReplyTo<RateOutcome> rate_requester_{};
};

/// The manager of a program that switches its clock and sleeps no deeper
/// than the kernel's idle: no sleep site, the default deadline - what such
/// a program writes, PowerManager's other arguments taken as they are.
template <Platform P, typename... Voters>
using RateManager = PowerManager<P, NoSleepSite, PowerConfig{}, Voters...>;

/// A clock round posted in a form the manager does not take: chosen by
/// overload resolution exactly where kernel/post.hpp's post() is not (the
/// manager's Event cannot hold the request), so its one effect is to say
/// why the program does not compile and how to fix it, instead of the
/// compiler's own failed constraint.
template <typename Ao, typename Ev>
    requires(std::same_as<Ev, RateRequested> || std::same_as<Ev, RateIndexRequested>) &&
            requires { requires Ao::rate_manager; } && (!std::constructible_from<typename Ao::Event, Ev>)
bool post(const Ev&) {
    if constexpr (std::same_as<Ev, RateRequested>) {
        static_assert(!std::same_as<Ev, RateRequested>,
                      "brio PowerManager: RateRequested{hz, reply} names no single rate of this "
                      "clock. Two rates of its Rates pack run at one frequency from the same kind "
                      "of source - two fed by the crystal, or two by an internal RC oscillator - "
                      "so a frequency cannot choose between them (a crystal's rate beside its RC "
                      "twin would resolve by itself, to the crystal's). Name the rate exactly: "
                      "post RateIndexRequested{SysClock::index_of<TheRate>(), reply} "
                      "(docs/design/clock.md, \"A rate named by its frequency\").");
    } else {
        static_assert(!std::same_as<Ev, RateIndexRequested>,
                      "brio PowerManager: RateIndexRequested{index, reply} is taken where two rates "
                      "of the clock's Rates pack share a frequency, and on this pack every "
                      "frequency is one rate's own. Ask by hertz: post RateRequested{"
                      "SysClock::rate_hz(index), reply}.");
    }
    return false;
}

} // namespace brio
