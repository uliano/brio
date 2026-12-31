/*
 * clock.hpp (util)
 *
 * The target-independent side of brio's clock model: the one concept
 * and the two helpers through which a clocked driver asks the program's
 * clock type for the rate, whatever the target. A program never calls
 * them itself; it names its family's clock type, initializes it first
 * in main() and passes the tag object (an empty value of the clock
 * type, standing for it in a call) to every driver that needs the rate.
 * The AVR spelling of the smallest use, as docs/design/clock.md gives
 * it:
 *
 *     using SysClock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;
 *     constexpr SysClock clock;
 *     SysClock::init();                  // first in main()
 *     Serial::init(clock, 460800);       // the driver reads clock_hz(clock)
 *
 * Nothing here knows an oscillator or a prescaler: that is each
 * target's own clock.hpp. Everything here is constexpr, pure, and
 * callable from any context; nothing waits or masks. The model, its
 * realizations per family and what a caller owes at a rate change are
 * docs/design/clock.md.
 *
 * A clock type C is one of two kinds (docs/design/clock.md, "Two
 * regimes, one shape"):
 *  - static:  `C::is_static == true`, `C::hz` a compile-time constant;
 *  - dynamic: `C::is_static == false`, `C::hz()` a value, and a
 *    compile-time list of ClockUsers it asks before a switch and tells
 *    after it (docs/design/clock.md, "A rate change asks, then tells").
 * Drivers read the rate with clock_hz(clock), which folds to a constant
 * for the static kind, and, in their init(clock), assert
 * clock_follows<C, Driver>(): a driver fed by a dynamic clock must be
 * among the users that clock lists, or it would keep the old rate with
 * nothing to say so. The assertion makes that a compile error.
 *
 * Beside the concept and the helpers, the vocabulary every family's
 * dynamic clock answers in (ClockReady, RateChange, ClockState), the key
 * a power manager will hold (RateKey), and the default answer to a
 * crystal's failure under a clock that cannot follow it
 * (CrystalFaultPanic). The helpers that fan a switch out over a users
 * pack (users_serve, users_prepare, users_commit, users_commit_tick) are
 * what every family's DynamicClock calls; they hold no state. And the
 * rule by which a frequency names a rate of an explicit pack where two
 * rates share it - the crystal's over an RC twin, none between twins fed
 * alike (rate_named_by_hz).
 */

#pragma once

#include <stdint.h>
#include <stddef.h>
#include <concepts>
#include <type_traits>

#include "kernel/panic.hpp"
#include "kernel/platform.hpp"

namespace brio {

/// A user's answer to a dynamic clock that asks whether it may switch
/// (ClockUser's prepare): `ready`, nothing of the user's runs on the
/// clock now and the switch may happen; `busy`, something does (a byte in
/// a transmitter, a character not yet taken from a receiver that the switch
/// empties, a conversion, a transfer) and the switch must wait for
/// it, asked again later; `cannot`, the user cannot follow this rate at
/// all (a divisor out of range), so asking again is pointless.
enum class ClockReady : uint8_t { ready, busy, cannot };

/// A dynamic clock's answer to a switch (set(), commit()): `done`, the
/// rate is in force and every user follows it; `busy`, a user answered
/// busy and nothing moved; `refused`, nothing moved because the rate is
/// not in the clock's set, a user cannot follow it, or the switch is not
/// the caller's to make now (ClockState::running, below); `failed`, the
/// hardware did not reach the rate (an oscillator that did not start, a
/// PLL that did not lock) and the users follow the rate the silicon is
/// on, which the clock's hz() names.
enum class RateChange : uint8_t { done, busy, refused, failed };

/// The situation a dynamic clock's switch is in, one byte of the clock's
/// state (docs/design/clock.md, "Three situations"): `boot`, the reset
/// value, before the program's kernel runs, where the clock starts at
/// init() or init(hz) and no program code switches it; `running`, once the
/// kernel has said it runs (the clock's run_begins(), which the kernel
/// calls as run() begins where the program declares the clock:
/// util/power.hpp's Managed), where the one switch is a power
/// manager's, through the key below; `failed`, after a crystal's failure
/// moved the core to the internal oscillator, where the clock's rate is
/// the fallback's and the users are owed a forced commit. A dynamic
/// clock has no public switch: during run() a rate changes through the
/// manager's clock round alone.
enum class ClockState : uint8_t { boot, running, failed };

/// The key a dynamic clock's keyed switch takes: its default constructor
/// is private, and its one friend, detail::RateKeyIssuer, lets util/power.hpp's
/// PowerManager alone make one - so a switch while the clock is `running`
/// is the manager's clock round and nobody else's (docs/design/clock.md,
/// "Three situations"). Beside it, the kernel's pack is checked to hold
/// that manager where the platform declares the clock (kernel/tenuto.hpp).
namespace detail {
struct RateKeyIssuer;   // util/power.hpp's
} // namespace detail

class RateKey {
    friend struct detail::RateKeyIssuer;
    constexpr RateKey() = default;
};

/// What a driver must offer to be listed among a dynamic clock's users,
/// three static members (docs/design/clock.md, "A rate change asks, then
/// tells"):
///  - serves(hz), constexpr: whether the driver can follow a clock at
///    `hz` at all, from what it knows at compile time (a divisor's range,
///    a converter's ceiling); a clock with a compile-time set of rates
///    checks it for every rate of the set, and for the rate a crystal's
///    failure falls back to, where the users are listed;
///  - prepare(hz): whether the driver may be switched now, ClockReady,
///    from the state it already keeps; it never waits and changes
///    nothing, not even for the frame in a transmitter's shift register;
///  - commit(hz): load the dividers for `hz`, the rate the clock has
///    just reached; it never waits either.
/// The clock calls prepare() on every user, switches only when all are
/// ready, then commit() on every user, in list order, all in the
/// caller's context. A type without the three, or whose serves() is not
/// a constant expression, is refused where the list is written.
template <typename U>
concept ClockUser = requires(uint32_t hz) {
    { U::serves(hz) } -> std::same_as<bool>;
    { U::prepare(hz) } -> std::same_as<ClockReady>;
    { U::commit(hz) } -> std::same_as<void>;
    typename std::integral_constant<bool, U::serves(uint32_t{1})>;
};

/// What a user may add for a crystal's failure (the forced commit,
/// docs/design/clock.md "Three situations"): `bool fail_over(hz)`, called
/// with no prepare() over whatever the user had in flight. It ends that
/// work - a transfer on an engine silenced and owed its requester the
/// answer clock_lost_status, a conversion stopped - loads the dividers
/// for `hz`, and answers whether the user follows `hz` (false: a divisor
/// out of range, the user left as it was). A user without it is told by
/// commit() and follows by definition.
template <typename U>
inline constexpr bool fail_over_user = requires(uint32_t hz) {
    { U::fail_over(hz) } -> std::same_as<bool>;
};

/// The answer a transfer cut by a crystal's failure is owed (a bus
/// object's TransferDone status, util/bus_master.hpp's vocabulary): the
/// top of the range but one, beside bus_timeout (255), above every
/// engine's own codes. A host that ended a transfer in fail_over() says
/// so once through its clock_lost() edge; a declaring program's power
/// manager tells its bus objects (util/power.hpp's ClockLost), each of
/// which reads its engine's edge and answers the requester, and a program
/// that declares nothing posts the completion itself.
inline constexpr uint8_t clock_lost_status = 254;

/// A user a crystal's failure must move at once, in the failure's own
/// interrupt handler, before anything else runs: the kernel tick where it
/// rides the core clock, which would otherwise run early or late until
/// the program's forced commit. Marked by `static constexpr bool
/// clock_tick = true` beside its three members, and `hold()`, which stops
/// its count for the length of a switch (the clock calls it before the
/// hardware moves, and the commit that follows restarts the count), so a
/// tick never runs at the new rate on the old reload - late, never early.
template <typename U>
inline constexpr bool clock_tick_user = requires { requires U::clock_tick; };

/// Every user serves `hz` (a constant expression where the users are
/// listed: a clock's static_assert over its set).
template <ClockUser... Users>
constexpr bool users_serve(uint32_t hz) {
    (void)hz;   // an empty pack reads nothing
    return (Users::serves(hz) && ...);
}

/// Ask every user (none is skipped, so a later `cannot` is not hidden by
/// an earlier `busy`): `cannot` if any cannot, else `busy` if any is,
/// else `ready`. Never waits; the caller's context.
template <ClockUser... Users>
ClockReady users_prepare(uint32_t hz) {
    (void)hz;   // an empty pack reads nothing
    bool busy = false;
    bool cannot = false;
    ([&] {
        const ClockReady r = Users::prepare(hz);
        busy = busy || r == ClockReady::busy;
        cannot = cannot || r == ClockReady::cannot;
    }(), ...);
    if (cannot) {
        return ClockReady::cannot;
    }
    return busy ? ClockReady::busy : ClockReady::ready;
}

/// Tell every user the rate reached, in list order; `skip_ticks` leaves
/// out the clock-tick users a failure handler has already moved.
template <bool skip_ticks, ClockUser... Users>
void users_commit(uint32_t hz) {
    (void)hz;   // an empty pack reads nothing
    ([&] {
        if constexpr (!(skip_ticks && clock_tick_user<Users>)) {
            Users::commit(hz);
        }
    }(), ...);
}

/// Stop the clock-tick users' count before the hardware moves (their
/// commit, or users_commit_tick(), restarts it).
template <ClockUser... Users>
[[gnu::always_inline]] inline void users_hold_tick() {
    ([&] {
        if constexpr (clock_tick_user<Users>) {
            Users::hold();
        }
    }(), ...);
}

/// The forced commit over every user, in list order: fail_over(hz) where
/// the user has it, commit(hz) otherwise; `skip_ticks` leaves out the tick
/// users a failure handler has already moved. True when every user
/// follows `hz`. Main context.
template <bool skip_ticks, ClockUser... Users>
bool users_fail_over(uint32_t hz) {
    (void)hz;   // an empty pack reads nothing
    bool all = true;
    ([&] {
        if constexpr (!(skip_ticks && clock_tick_user<Users>)) {
            if constexpr (fail_over_user<Users>) {
                all = Users::fail_over(hz) && all;
            } else {
                Users::commit(hz);
            }
        }
    }(), ...);
    return all;
}

/// Tell the clock-tick users alone (a failure handler's step).
template <ClockUser... Users>
[[gnu::always_inline]] inline void users_commit_tick(uint32_t hz) {
    (void)hz;   // a pack with no tick reads nothing
    ([&] {
        if constexpr (clock_tick_user<Users>) {
            Users::commit(hz);
        }
    }(), ...);
}

/// The panic context a crystal's failure writes under a clock that cannot
/// follow it (kernel/panic.hpp's breadcrumb), under
/// PanicCode::assert_failed.
inline constexpr uint8_t crystal_fault_context = 0xC2;

/**
 * What a static clock's crystal-failure body does by default: the
 * security system (a clock security system or a clock failure detector)
 * has already moved the core to the internal oscillator, and nothing in a
 * program with a fixed clock can follow a new rate - every divisor, tick
 * and delay was computed for the crystal's - so the program stops there:
 * panic() on platform P with the reporter the program names (HaltReporter
 * by default), the breadcrumb PanicCode::assert_failed with
 * crystal_fault_context. A program that would rather carry on names a
 * type of its own with a static fault(), as a sleep site's
 * `OnClockFault` (util/power.hpp's SleepClockPanic).
 */
template <Platform P, typename Reporter = HaltReporter>
struct CrystalFaultPanic {
    [[noreturn, gnu::cold]] static void fault() { panic<P, Reporter>(PanicCode::assert_failed, crystal_fault_context); }
};

/**
 * The rate a hertz figure names in a dynamic clock's explicit pack
 * (docs/design/clock.md, "A rate named by its frequency"): `rates` the
 * pack's figures in its order, `crystal` whether each rate is fed by the
 * board's crystal or external clock - bare, or through a PLL - rather
 * than by an internal RC oscillator. The answer is the one rate at `hz`;
 * where several share it, the one the crystal feeds when exactly one is
 * and every other is fed by an RC oscillator - the crystal is the
 * default, and the RC twin is named by its index, for what it is good at
 * (a fast wake from Stop, energy at a low rate). Else n: no rate at `hz`,
 * or twins that leave the choice open (two fed by the crystal, or two by
 * an RC oscillator). Pure and constexpr; a clock's index_of(hz) answers
 * with it.
 */
template <size_t n>
constexpr uint8_t rate_named_by_hz(const uint32_t (&rates)[n], const bool (&crystal)[n], uint32_t hz) {
    static_assert(n < 0xFFu, "brio rate_named_by_hz: a pack's index is a byte");
    uint8_t at = 0;                                  // rates at hz
    uint8_t fed = 0;                                 // ... of them fed by the crystal
    uint8_t only = static_cast<uint8_t>(n);          // the last at hz
    uint8_t crystal_at = static_cast<uint8_t>(n);    // the crystal's at hz
    for (uint8_t i = 0; i < n; ++i) {
        if (rates[i] != hz) {
            continue;
        }
        ++at;
        only = i;
        if (crystal[i]) {
            ++fed;
            crystal_at = i;
        }
    }
    if (at == 1u) {
        return only;
    }
    return fed == 1u ? crystal_at : static_cast<uint8_t>(n);
}

/// Whether two rates of a pack share a hertz figure.
template <size_t n>
constexpr bool rate_figures_twin(const uint32_t (&rates)[n]) {
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1u; j < n; ++j) {
            if (rates[i] == rates[j]) {
                return true;
            }
        }
    }
    return false;
}

/// Whether every figure of a pack names one of its rates by
/// rate_named_by_hz()'s rule: where it does, a request by hertz compiles
/// (util/power.hpp's RateRequested); where a figure leaves the choice
/// open, the rates are named by index alone.
template <size_t n>
constexpr bool rate_figures_name_rates(const uint32_t (&rates)[n], const bool (&crystal)[n]) {
    for (size_t i = 0; i < n; ++i) {
        if (rate_named_by_hz(rates, crystal, rates[i]) == n) {
            return false;
        }
    }
    return true;
}

/// The rate of any clock type, in hertz: a constant for a static clock,
/// the current value for a dynamic one. Drivers write the same
/// `clock_hz(clock)` either way, and for a static clock the divisors
/// computed from it fold at compile time.
// clock-lint: the rate reader itself - it returns the rate in force and keeps nothing; its callers are judged
template <typename C>
constexpr uint32_t clock_hz(C) {
    if constexpr (C::is_static) {
        return C::hz;
    } else {
        return C::hz();
    }
}

/// For a clocked driver's init(clock): true when the clock is static
/// (nothing to follow) or when the dynamic clock lists Driver among its
/// users. The driver writes
/// static_assert(clock_follows<Clock, Driver>()), so a forgotten user
/// stops the build with the driver's message.
template <typename C, typename Driver>
constexpr bool clock_follows() {
    if constexpr (C::is_static) {
        return true;
    } else {
        return C::template lists<Driver>;
    }
}

} // namespace brio
