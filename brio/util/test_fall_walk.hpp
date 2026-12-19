/*
 * test_fall_walk.hpp
 *
 * A crystal's failure staged at delays walked along a sequence that brings
 * a clock's root up, written once for the suites of the families whose
 * clock has a security system: DynamicClock's init(), init(hz), a clock
 * round and restore(), each called many times with the failure landing a
 * little later each time, and the end of each call judged: the core on the
 * internal oscillator, the crystal stopped, the record and the kernel tick
 * at the rate the core runs.
 *
 * WHY A WALK. A sequence goes on after the failure's interrupt has
 * returned, and what it does next depends on the step the failure landed
 * in: ahead of the store that starts the crystal it starts it again, while
 * a PLL locks it may name that PLL as the system clock. One staged failure
 * tries one step, and a defect a few instructions wide is passed by.
 *
 * HOW ONE IS STAGED. No letter can stop a crystal, so a timer's compare
 * interrupt does it by hand: Stage::fall() does to the clock tree what the
 * family's manual says the security system does, then the clock's failure
 * body runs whole through its flag's seam (failure_isr<Flag>(), a flag that
 * stands and a clear that clears nothing). The silicon's body is the
 * non-maskable interrupt's; this one is an ordinary interrupt's, so a step
 * made with interrupts masked is not reached.
 *
 * WHERE THE SILICON'S LAND. The security system watches a crystal from its
 * ready flag on, so inside a sequence its failures lie between that flag and
 * the switch to the root: most of it is the PLL's lock. Every entry has some
 * there, counted as they land (`locking`). Where the crystal starts inside
 * the call, the spread of its start can be longer than the lock, so a lead
 * counted from the call cannot be aimed at it: those leads are counted from
 * the crystal's ready interrupt.
 *
 * A failure the security system could not raise is among the rest: one ahead
 * of the crystal's ready flag, where the crystal was at rest as the call
 * began. It stands for the store a failure cuts in two. Each sequence
 * writes the control register by read-modify-write, after the crystal is
 * ready as before it; a failure between the load and the store is undone by
 * the store, which writes the crystal's enable back, and the sequence then
 * goes on as it does behind a failure ahead of that enable. That gap is a
 * cycle or two, and no lead can promise to land in it.
 *
 * Who calls what: a letter, in main context, calls along() and judge();
 * the timer's handler calls isr() and nothing else, and the clock tree's own
 * interrupt handler ready_isr() and nothing else. Nothing here touches a
 * register: the suite's Stage does.
 */

#pragma once

#include <stdint.h>

#include "util/clock.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"

namespace brio {

/// A clock user that stamps the suite's timer in its prepare(): listed
/// last, its stamp is the moment a round enters commit(), so a walk along
/// a round's switch begins there and not at the request. A lead given it is
/// armed there too, once.
template <class Timer>
struct PrepareStamp {
    static inline volatile uint32_t at = 0;
    static inline volatile uint32_t lead = 0;   ///< the count to arm at the next prepare(), 0 none
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) {
        at = Timer::count();
        const uint32_t counts = lead;
        if (counts != 0u) {
            lead = 0u;
            Timer::arm_after(counts);
        }
        return ClockReady::ready;
    }
    static void commit(uint32_t) {}
};

/// A clock user whose commit() is a crystal's failure, once, when a letter
/// asked for it: the moment no lead can be aimed at, a failure landing while
/// the users are told the rate. Listed AHEAD of the tick, so the tick is told
/// behind it. Marked a tick itself (util/clock.hpp, clock_tick_user), so a
/// clock that tells its ticks alone reaches it too; the failure's body, which
/// does that, finds it disarmed. `arm()` takes what stages the failure, the
/// clock's failure body included; it runs in the context of the call that
/// tells the users. `Carried` false leaves a user that does nothing.
template <bool Carried = true>
struct FallWhileTold {
    using Fall = void (*)();
    static constexpr bool clock_tick = true;
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void hold() {}
    static void commit(uint32_t) {
        if constexpr (Carried) {
            if (const Fall f = fall_; f != nullptr) {
                fall_ = nullptr;
                f();
            }
        }
    }
    static void arm(Fall f) { fall_ = f; }
    static void disarm() { fall_ = nullptr; }
    static bool armed() { return fall_ != nullptr; }

private:
    static inline Fall volatile fall_ = nullptr;
};

/// The same, the failure a function named when the program is compiled: the
/// call is a direct one. For a suite whose clock tells its users from a
/// vector too, on a core whose vectors are checked by walking what they reach
/// (cli/vector_guard.py, the CH32V303): a call through a pointer ends the walk.
template <void (*Fall)()>
struct NamedFallWhileTold {
    static constexpr bool clock_tick = true;
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void hold() {}
    static void commit(uint32_t) {
        if (armed_) {
            armed_ = false;
            Fall();
        }
    }
    static void arm() { armed_ = true; }
    static void disarm() { armed_ = false; }
    static bool armed() { return armed_; }

private:
    static inline volatile bool armed_ = false;
};

/// `Stage` is the suite's:
///   Clock, Ruler                 the DynamicClock judged; the suite's CycleRuler
///   Timer::count()               a free-running 32-bit count of the core's clock
///   Timer::arm_after(n)          its compare interrupt, n counts from now: the
///                                flag cleared BEFORE the compare is written, and
///                                no interrupt between the count read and the store
///   Timer::arming                counts from that read to the compare in force,
///                                the longest, from the listing: no n under it
///   Timer::disarm()              the compare interrupt off
///   fall()                       what the security system does; false when a wait ran out
///   on_crystal()                 SYSCLK on the crystal, or on a PLL it feeds
///   crystal_on()                 the crystal's enable set
///   pll_on()                     the system's PLL started
///   locking()                    the crystal ready, the system's PLL started
///                                and its ready flag still low
///   parked()                     SYSCLK on the fallback oscillator, undivided,
///                                the crystal and the system's PLL off
///   tick_hz()                    the rate the kernel tick's reload is for
///   ready_step                   counts between two of the leads counted from the
///                                crystal's ready interrupt (below, THE LEADS)
///   ready_line(on)               the interrupt of the crystal's ready flag, any
///                                older edge dropped first; or off
template <class Stage>
struct FallWalk {
    using Clock = typename Stage::Clock;
    using Timer = typename Stage::Timer;
    using Ruler = typename Stage::Ruler;

    /// The seam: a security system's flag that stands.
    struct Flag {
        static bool css_failed() { return true; }
        static void clear_css() {}
    };

    /// The failure made now, by the caller.
    static bool fall_now() {
        const bool staged = Stage::fall();
        return Clock::template failure_isr<Flag>() && staged;
    }

    /// The timer's interrupt body.
    static void isr() {
        Timer::disarm();
        if (!armed_) {
            return;
        }
        armed_ = false;
        inside_ = in_call_ && (!by_window_ || Clock::switching());
        on_root_ = Stage::on_crystal();
        crystal_on_ = Stage::crystal_on();
        pll_on_ = Stage::pll_on();
        locking_ = Stage::locking();
        fallen_ = fall_now();
    }

    /// The body of the crystal's ready interrupt: a lead counted from there.
    static void ready_isr() {
        Stage::ready_line(false);
        Timer::arm_after(from_ready_);
    }

    /// What a call with a failure in it leaves.
    struct End {
        bool answer = false;
        bool parked = false;
        bool owed = false;   ///< state() failed: follow_failure() still to come
        uint32_t hz = 0;
        uint32_t tick_hz = 0;
    };
    static End standing(bool answer) {
        End e{};
        e.answer = answer;
        e.parked = Stage::parked();
        e.owed = Clock::state() == ClockState::failed;
        e.hz = Clock::hz();
        e.tick_hz = Stage::tick_hz();
        return e;
    }
    /// The end the clock states for it, the answer apart.
    static bool on_record(const End& e) {
        constexpr uint32_t fallen = Clock::rate_hz(Clock::fallback_index());
        return e.parked && e.owed && e.hz == fallen && e.tick_hz == fallen;
    }

    // THE LEADS, in counts of the timer, which runs on the core's clock. Each
    // is counted from the read of the timer that arms it and begins at
    // Timer::arming, so that the compare is in force before the count gets
    // there: a compare written late waits for the counter's wrap.
    //  - The fine ones, 10 apart from the sequence's beginning to 400, walk
    //    the steps up to the crystal's start: the park on the internal
    //    oscillator, the PLL's stop, the regulator.
    //  - The coarse ones divide what follows, the crystal's start and the
    //    PLL's lock, up to one and a half times the length timed with no
    //    failure in it: the last one lands outside, which is checked, so the
    //    walk is known to span the sequence. Half past and no less, because
    //    a crystal started inside the call starts in another time at each
    //    call: one sequence took 5,900 to 7,430 counts on the STM32F411, a
    //    spread of 1.26, whichever of them the timed call was.
    //  - Where the crystal was off as the call began, 8 more are counted from
    //    its ready interrupt, Stage::ready_step apart. From that edge the
    //    sequence has a ratio to write, or two, before it starts the PLL, and
    //    the lock follows: how long each takes is the family's, so the step
    //    is the suite's, with its arithmetic - most of the 8 past the longest
    //    stretch, and the last ahead of the shortest lock's end.
    //  - Where the crystal ran as the call began, the coarse leads are up to
    //    (1.5 L - fine_end) / 12 apart, 229 counts for the STM32G474's 2,100,
    //    and a relock can be as short. So 8 more divide the stretch between
    //    the last coarse lead that landed ahead of the PLL's start and the
    //    first that landed behind its ready flag: the lock lies in it whole,
    //    and it is at most the lock and two coarse steps long, so the 8 are
    //    a ninth of that apart. A lock of 240 counts between steps of 229
    //    holds three of them: (240 + 458) / 9 = 78.
    static constexpr uint8_t fine_tries = 40u;
    static constexpr uint32_t fine_step = 10u;
    static constexpr uint32_t fine_end = fine_tries * fine_step;
    static constexpr uint8_t coarse_tries = 12u;
    static constexpr uint8_t aimed_tries = 8u;
    // HOW MANY MUST LAND INSIDE.
    //  - Fine, 24 of 40. The sequence is open at most 160 counts after the
    //    leads' beginning: under 60 of call, and one handler of the kernel
    //    tick (under 100 cycles) in the way. 160 / 10 = 16 leads at the most
    //    fall ahead of it, and all the others inside, the sequence being
    //    longer than 400 (long_enough()).
    //  - Coarse, five: the fifth of the 12 lies at fine_end + 5/12 x (1.5 L -
    //    fine_end) = 0.625 L + 0.583 fine_end. Inside a call as short as
    //    L / 1.3, 0.77 L - a spread of 1.3, the crystal's above and some -
    //    as long as fine_end is under 0.24 L. The last, at 1.5 L, is outside
    //    a call as long as 1.5 L.
    //  - `ahead`, the ones ahead of the store that starts the crystal: the
    //    suite's figure, from the length of that stretch in its listing. They
    //    are the failures the sequence undoes, so a walk without them shows
    //    nothing. Read as each lands: the crystal's enable still clear; or,
    //    where the crystal ran as the call began and that bit tells nothing,
    //    SYSCLK still on it or the system's PLL not yet started again.
    //  - `locking`, one: the failures the silicon does raise.
    static constexpr uint8_t fine_least = fine_tries - 160u / fine_step;
    static constexpr uint8_t coarse_least = 5u;
    static_assert(fine_least == 24u);
    static constexpr bool long_enough(uint32_t length) { return fine_end * 100u <= length * 24u; }

    struct Walk {
        uint32_t length = 0;      ///< counts from the origin to the return, no failure in it
        uint8_t fine = 0;         ///< failures that landed inside, of the fine leads
        uint8_t coarse = 0;       ///< of the coarse ones
        uint8_t aimed = 0;        ///< and of those aimed at the PLL's lock
        uint8_t ahead = 0;        ///< of all, those ahead of the crystal's start (below)
        uint8_t locking = 0;      ///< of all, those in the PLL's lock
        uint8_t missed = 0;       ///< leads whose compare never came: no failure made
        uint8_t wrong = 0;        ///< ended any way but the one stated
        uint8_t late = 0;         ///< behind the last question, the answer already given
        bool sound = true;        ///< every step of the letter's own done
        const char* broke = nullptr;   ///< the first that was not, and
        uint8_t broke_at = 0;          ///< the lead it belonged to, 0 the timed call
        bool bracketed = false;   ///< the last coarse failure made, and outside the sequence
        End last_wrong{};
    };

    /// The failures along `call`, each from the state `ready` brings back.
    /// `want` is the answer a failure inside must give; `by_window` counts
    /// as inside what lands while the clock's switching() stands - a round,
    /// whose request does not touch the clock, and restore() - and not the
    /// whole call; `stamped` counts the leads from the PrepareStamp's
    /// prepare() and not from the call; `kept` is asked after each failure
    /// inside: what must have survived it.
    ///
    /// Every call begins from one state of the crystal, the timed one
    /// included: `ready` brings it, running or stopped, a failure and its
    /// follow-up lie behind each, and rest() is the same time after it.
    template <typename Ready, typename Call, typename Kept>
    static Walk along(bool want, bool by_window, bool stamped, Ready ready, Call call, Kept kept) {
        Walk w{};
        by_window_ = by_window;
        step(w, 0, fall_now() && Clock::follow_failure() == RateChange::done, "a failure followed");
        step(w, 0, ready(), "the state before it");
        const bool cold = !Stage::crystal_on();
        rest();
        const uint32_t t0 = Timer::count();
        step(w, 0, call(), "the call without a failure");
        const uint32_t t1 = Timer::count();
        w.length = t1 - (stamped ? static_cast<uint32_t>(Stamp::at) : t0);
        const uint32_t span = w.length + w.length / 2u;
        const uint32_t coarse_step = span > fine_end ? (span - fine_end) / coarse_tries : 1u;
        constexpr uint8_t by_count = fine_tries + coarse_tries;
        constexpr uint8_t tries = by_count + aimed_tries;
        // The lock between two leads, where the crystal runs: the last that
        // landed ahead of the PLL's start, and the first behind its ready flag.
        uint32_t before_lock = Timer::arming + fine_end;
        uint32_t after_lock = 0u;
        for (uint8_t i = 1; i <= tries; ++i) {
            const bool fine = i <= fine_tries;
            const bool coarse = !fine && i <= by_count;
            const uint32_t n = i - (fine ? 0u : coarse ? fine_tries : by_count);
            const uint32_t lead = fine     ? Timer::arming + n * fine_step
                                  : coarse ? Timer::arming + fine_end + n * coarse_step
                                  : cold   ? Timer::arming + n * Stage::ready_step
                                           : before_lock + n * (after_lock - before_lock) / (aimed_tries + 1u);
            step(w, i, ready(), "the state before it");
            rest();
            inside_ = false;
            fallen_ = false;
            armed_ = true;
            if (cold && !fine && !coarse) {
                from_ready_ = lead;
                Stage::ready_line(true);
            } else if (stamped) {
                Stamp::lead = lead;
            } else {
                Timer::arm_after(lead);
            }
            in_call_ = true;
            const bool answer = call();
            in_call_ = false;
            const End e = standing(answer);
            const bool survived = kept();
            // A lead past the return lands here: under a length, whose
            // longest is a crystal's start and a PLL's lock.
            const bool made = wait_until<Ruler>([] { return !armed_; }, 50'000u);
            Stage::ready_line(false);
            Timer::disarm();
            Stamp::lead = 0u;
            armed_ = false;
            if (!made) {
                // Not a failure that landed outside: none was made.
                bump(w.missed);
                step(w, i, false, "the compare");
                w.bracketed = coarse ? false : w.bracketed;
                continue;
            }
            if (coarse) {
                w.bracketed = !inside_;
            }
            if (!cold && coarse) {
                if (inside_ && !pll_on_) {
                    before_lock = lead;
                    after_lock = 0u;
                } else if (after_lock == 0u && !locking_) {
                    after_lock = lead;
                }
                if (i == by_count && after_lock == 0u) {
                    after_lock = lead;
                }
            }
            if (inside_) {
                bump(fine ? w.fine : coarse ? w.coarse : w.aimed);
                if (cold ? !crystal_on_ : fine && (on_root_ || !pll_on_)) {
                    bump(w.ahead);
                }
                if (locking_) {
                    bump(w.locking);
                }
                const bool right = on_record(e) && survived;
                if (right && answer != want && on_root_) {
                    bump(w.late);
                } else if (!right || answer != want) {
                    bump(w.wrong);
                    w.last_wrong = e;
                }
            }
            // A failure ahead of a round's switch may have been followed by
            // the power manager, in its own dispatch.
            const bool followed = !inside_ && Clock::state() != ClockState::failed;
            step(w, i, fallen_, "the failure made whole");
            step(w, i, followed || Clock::follow_failure() == RateChange::done, "the failure followed");
        }
        step(w, tries, ready(), "the state after it");
        return w;
    }
    template <typename Ready, typename Call>
    static Walk along(bool want, bool by_window, bool stamped, Ready ready, Call call) {
        return along(want, by_window, stamped, ready, call, [] { return true; });
    }

    /// The failures landed where they had to. as_stated() alone holds over a
    /// walk whose failures all landed outside: the two are asked together.
    static bool spanned(const Walk& w, uint8_t ahead_least) {
        return w.sound && w.missed == 0u && w.bracketed && long_enough(w.length) && w.fine >= fine_least &&
               w.coarse >= coarse_least && w.ahead >= ahead_least && w.locking >= 1u;
    }
    /// One late answer at the most: the instructions between the clock's
    /// last question and its return are fewer than the counts between two
    /// coarse leads, where alone the system clock is already the root.
    static bool as_stated(const Walk& w) { return w.wrong == 0u && w.late <= 1u; }

    template <typename Console>
    static void print_end(const End& e) {
        print(Console{}, "answered ", e.answer ? "true" : "false", ", ",
              e.parked ? "on the internal oscillator with the crystal off" : "NOT PARKED", ", the record ", e.hz,
              " Hz, the tick for ", e.tick_hz, e.owed ? "" : ", NOTHING OWED");
    }
    template <typename Console>
    static void print_walk(const char* name, const Walk& w) {
        print(Console{}, "  ", name, " takes ", w.length, " counts; failures inside: ", w.fine, " fine, ", w.coarse,
              " coarse, ", w.aimed, " aimed at the PLL's lock; ", w.ahead, " of them ahead of the crystal's start, ",
              w.locking, " in it; ", w.wrong, " ended wrong, ", w.late, " behind the answer");
        if (w.missed != 0u) {
            print(Console{}, ", ", w.missed, " LEADS MISSED THEIR COMPARE");
        }
        if (w.broke != nullptr) {
            print(Console{}, ", A STEP OF THE LETTER FAILED at lead ", w.broke_at, ": ", w.broke);
        }
        print(Console{}, w.bracketed ? "" : ", NOT BRACKETED", crlf);
        if (w.wrong != 0u) {
            print(Console{}, "    the last wrong one: ");
            print_end<Console>(w.last_wrong);
            print(Console{}, crlf);
        }
    }

private:
    using Stamp = PrepareStamp<Timer>;

    /// The same time between `ready` and every call: at least 2 ms, and
    /// longer by the ratio of the rates where the core runs slower than the
    /// ruler's figure - on the fallback oscillator, where the crystal is
    /// stopped, 12 ms and more, so that its next start is a cold one each
    /// time.
    static void rest() { spin_us<Ruler>(2'000u); }
    static void step(Walk& w, uint8_t lead, bool done, const char* what) {
        if (!done) {
            w.sound = false;
            if (w.broke == nullptr) {
                w.broke = what;
                w.broke_at = lead;
            }
        }
    }
    static void bump(uint8_t& n) { n = static_cast<uint8_t>(n + 1u); }

    static inline volatile bool armed_ = false;
    static inline volatile bool in_call_ = false;
    static inline volatile bool by_window_ = false;
    static inline volatile bool inside_ = false;
    static inline volatile bool on_root_ = false;
    static inline volatile bool crystal_on_ = false;
    static inline volatile bool pll_on_ = false;
    static inline volatile bool locking_ = false;
    static inline volatile uint32_t from_ready_ = 0;
    static inline volatile bool fallen_ = false;
};

}  // namespace brio
