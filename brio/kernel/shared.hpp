/*
 * shared.hpp
 *
 * The words an interrupt handler shares with the program, and the
 * operations either of them may end, written so that the compiler sees
 * who writes what.
 *
 * A brio program has two contexts and one boundary (docs/design/
 * kernel.md, section 1): main context (the kernel loop, every active
 * object's dispatch, the setup before the loop) and interrupt handlers,
 * which run to completion and never nest. A word both touch is correct
 * only if every access is a real access, in program order, and if each
 * write's side is known. A plain static gives neither: the compiler may
 * keep it in a register across a loop (a "fold"), reorder it against the
 * accesses around it, and nothing says which context writes it. This
 * header is the vocabulary that removes both doubts.
 *
 *  - SharedWord<T, by, W, Hook> - one word, its writer named by `by`:
 *      By::isr   the handler writes it, the program reads it;
 *      By::main  the program writes it (one writer: one object's
 *                dispatch, or setup), handlers read it;
 *      By::both  both write it; the program's store takes its guard.
 *    Every load is a load and every store a store, through a volatile
 *    access, in program order with the other volatile accesses. There is
 *    no assignment, no conversion and no ++: a read-modify-write is
 *    spelled as a load and a store, so its context is visible at the
 *    call. A T wider than W, the platform's single-copy atomic width in
 *    bytes (kernel/platform.hpp's atomic_width), is read and written only
 *    under a guard, on both sides. What the type cannot prove is the
 *    context of a call; it makes the call say it, which a reader and the
 *    shared-word lint of `brio check` read.
 *  - InFlight<State, Hook> - an operation that two contexts can each end
 *    (the handler completes it, the program abandons it). `end()` tells
 *    exactly one of its two callers that it ended the operation; that
 *    caller reports the outcome and the other reports nothing.
 *  - Recovery, Recovered<Count> - what a recover() found.
 *  - Tally, since() - a diagnostic counter: one writer, 16 bits,
 *    wrapping, never cleared; a reader takes differences.
 *  - increment_masked() - a counter both contexts increment (a fault an
 *    engine's abandon() counts from a handler's error path and from the
 *    program's give-up): the load, the add and the store under the
 *    caller's named guard type, so an increment a handler makes between
 *    the program's load and its store is not lost.
 *
 * The guard. Every program-side store of a By::both word, every access
 * of a wide word, and every program-side transition of an InFlight takes
 * the guard object the caller holds - the platform's CriticalSection,
 * an RAII type that masks interrupts for its lifetime. The argument is
 * the compiler's proof that the mask is held at the call: a guard type
 * says so with `static constexpr bool masks_interrupts = true`, and
 * nothing else is accepted. A handler's accesses need none, because no
 * handler is interrupted by another.
 *
 * The hook. On the host, the platform may offer `interleave_point()`,
 * the same optional member kernel/event_queue.hpp calls: every access of
 * a SharedOf word calls it, and a test's harness then runs a scripted
 * handler body at any chosen access, which is how the races at these
 * words are enumerated off the bench. On a target the hook is
 * `NoInterleave`, whose point() compiles to nothing.
 *
 * Cost: what a volatile access costs - one load where the program reads,
 * one store where a side writes, nothing hidden. The guarded forms cost
 * the mask the code needed anyway. No allocation, no virtual call.
 *
 * Which alias to name. Code that has the platform type P (util/, the
 * kernel, the simulated chips) names SharedOf<P, T, by>, which takes W
 * and the hook from P. A driver of a target stratum names its core
 * stratum's Shared<T, by>, which fixes W for that core (cortexm/,
 * qingke/, rp2350/core_hazard3.hpp, avrxt/).
 */
#pragma once

#include <cstdint>
#include <type_traits>

namespace brio {

/// Who writes a shared word (the header's opening).
enum class By : uint8_t { isr, main, both };

/// A guard type: an RAII object that masks interrupts for its lifetime
/// and says so.
template <typename G>
concept MasksInterrupts = requires {
    requires G::masks_interrupts;
};

/// The hook of a target: nothing.
struct NoInterleave {
    [[gnu::always_inline]] static void point() {}
};

namespace detail {
/// The platform's interleave_point() as a hook (the header's opening).
template <typename P>
struct PlatformInterleave {
    static void point() { P::interleave_point(); }
};
template <typename P>
struct interleave_of {
    using type = NoInterleave;
};
template <typename P>
    requires requires { P::interleave_point(); }
struct interleave_of<P> {
    using type = PlatformInterleave<P>;
};
}  // namespace detail

/// One word shared by a handler and the program (the header's opening).
/// T is a scalar: an integer, an enum, a pointer.
template <typename T, By by, unsigned W, typename Hook = NoInterleave>
class SharedWord {
    static_assert(std::is_scalar_v<T>, "brio SharedWord: a scalar word (an integer, an enum, a pointer)");
    static_assert(W > 0u, "brio SharedWord: the platform's atomic width, in bytes");
    static constexpr bool wide = sizeof(T) > W;

public:
    using value_type = T;

    constexpr SharedWord() = default;
    constexpr explicit SharedWord(T initial) : value_(initial) {}

    SharedWord(const SharedWord&) = delete;
    SharedWord& operator=(const SharedWord&) = delete;

    /// Any context; a word no wider than the platform's atomic width.
    [[gnu::always_inline]] T load() const
        requires(!wide)
    {
        Hook::point();
        return *const_cast<const volatile T*>(&value_);
    }

    /// Any context, under the guard the caller holds; the only read of a
    /// wide word.
    template <typename G>
        requires MasksInterrupts<G>
    [[gnu::always_inline]] T load(const G&) const {
        Hook::point();
        return *const_cast<const volatile T*>(&value_);
    }

    /// The declaring side's store: the handler's on By::isr and on
    /// By::both, the program's on By::main. A wide word has none: both
    /// sides take the guard.
    [[gnu::always_inline]] void store(T v)
        requires(!wide)
    {
        Hook::point();
        *const_cast<volatile T*>(&value_) = v;
    }

    /// The program's store under the guard it holds: the only program
    /// store of a By::both word, and the store of a wide word on any
    /// side.
    template <typename G>
        requires MasksInterrupts<G> && (by == By::both || by == By::main || wide)
    [[gnu::always_inline]] void store(T v, const G&) {
        Hook::point();
        *const_cast<volatile T*>(&value_) = v;
    }

private:
    T value_{};
};

/// The alias for code that has the platform type: W and the hook from P.
template <typename P, typename T, By by>
using SharedOf = SharedWord<T, by, P::atomic_width, typename detail::interleave_of<P>::type>;

/// What begin() found (the header's opening; docs/design/kernel.md).
enum class Begun : uint8_t { begun, busy, closed };

/// What a recover() found.
enum class Recovery : uint8_t {
    recovered,   ///< this call ended the operation: the caller reports it
    completed,   ///< nothing was in flight: a started operation was, or will be, reported by its handler
    dead         ///< the hardware did not come back
};

/// A recover() that can say how much the operation moved before it ended.
template <typename Count>
struct Recovered {
    Recovery result;
    Count moved;
};

/// An operation that two contexts can each end (the header's opening).
/// State is a one-byte enum with the enumerators `idle` and `closed`;
/// every other value means in flight, so a host with phases keeps its
/// phase in the token and moves it from its handler with set().
template <typename State, typename Hook = NoInterleave>
class InFlight {
    static_assert(std::is_enum_v<State> && sizeof(State) == 1u, "brio InFlight: a one-byte enum");

public:
    constexpr InFlight() : state_(State::idle) {}

    /// The program's begin, under its guard: busy over an operation in
    /// flight, closed over a closed engine, and otherwise `running`
    /// stored and begun.
    template <typename G>
        requires MasksInterrupts<G>
    [[gnu::always_inline]] Begun begin(State running, const G& guard) {
        const State s = state_.load(guard);
        if (s == State::closed) {
            return Begun::closed;
        }
        if (s != State::idle) {
            return Begun::busy;
        }
        state_.store(running, guard);
        return Begun::begun;
    }

    /// The handler's begin, bare: a pump relaunching from its own vector.
    [[gnu::always_inline]] Begun begin(State running) {
        const State s = state_.load();
        if (s == State::closed) {
            return Begun::closed;
        }
        if (s != State::idle) {
            return Begun::busy;
        }
        state_.store(running);
        return Begun::begun;
    }

    /// The handler's end, bare: true when this call ended the operation.
    [[gnu::always_inline]] bool end() {
        const State s = state_.load();
        if (s == State::idle || s == State::closed) {
            return false;
        }
        state_.store(State::idle);
        return true;
    }

    /// The program's end (an abandon, a recover), under its guard: true
    /// when this call ended the operation.
    template <typename G>
        requires MasksInterrupts<G>
    [[gnu::always_inline]] bool end(const G& guard) {
        const State s = state_.load(guard);
        if (s == State::idle || s == State::closed) {
            return false;
        }
        state_.store(State::idle, guard);
        return true;
    }

    /// The handler's phase step, bare: one in-flight value to the next.
    [[gnu::always_inline]] void set(State phase) { state_.store(phase); }

    /// Close (a transfer error, a stop that did not stop): every begin
    /// answers closed until reopen().
    [[gnu::always_inline]] void close() { state_.store(State::closed); }
    template <typename G>
        requires MasksInterrupts<G>
    [[gnu::always_inline]] void close(const G& guard) {
        state_.store(State::closed, guard);
    }

    /// The program's bring-up: true when the token was closed and is now
    /// idle.
    template <typename G>
        requires MasksInterrupts<G>
    [[gnu::always_inline]] bool reopen(const G& guard) {
        if (state_.load(guard) != State::closed) {
            return false;
        }
        state_.store(State::idle, guard);
        return true;
    }

    /// Looks, any context.
    [[gnu::always_inline]] State state() const { return state_.load(); }
    [[gnu::always_inline]] bool active() const {
        const State s = state_.load();
        return s != State::idle && s != State::closed;
    }
    [[gnu::always_inline]] bool closed() const { return state_.load() == State::closed; }

private:
    SharedWord<State, By::both, 1u, Hook> state_;
};

/// One increment of a counter both contexts increment (the header's
/// opening), its three accesses under a G the function opens: G is a guard
/// type (MasksInterrupts), the platform's CriticalSection or the core's
/// InterruptGuard. Any context; masks interrupts for the load, the add
/// and the store. Wraps at T's width.
template <typename G, typename T>
    requires MasksInterrupts<G> && std::is_unsigned_v<T>
[[gnu::always_inline]] inline void increment_masked(volatile T& counter) {
    G guard;
    counter = static_cast<T>(counter + 1u);
}

/// A diagnostic counter (the header's opening): one writer, 16 bits,
/// wrapping, never cleared.
struct Tally {
    uint16_t n;
};

/// How far a counter moved between two snapshots, across a wrap.
constexpr uint16_t since(Tally now, Tally before) {
    return static_cast<uint16_t>(now.n - before.n);
}

}  // namespace brio
