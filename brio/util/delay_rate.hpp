/*
 * delay_rate.hpp (util)
 *
 * The pieces of a microsecond busy-wait that name no core. A wait itself
 * spins on a counter, and a counter is a core's: cortexm/delay.hpp counts
 * SysTick down, qingke/delay.hpp counts the STK up. What both of them ask
 * of the program's clock, and what a driver keeps of either, is here, once:
 *
 *  - DelayRate and delay_rate(hz): the cycles in a microsecond, rounded up
 *    so that every conversion error lands late;
 *  - delay_rates<Clock>: the same for every rate a dynamic clock may run
 *    at, a table expanded at compile time, so that no wait ever divides;
 *  - RateChangesCounted: a dynamic clock (util/clock.hpp) whose rate can
 *    move while a wait runs, and which counts those moves;
 *  - DelayBound and delay_unbound(): a wait a driver was handed by its
 *    init(clock), the one member that sees the clock's type, to call later
 *    from members that do not;
 *  - delay_fall_per_us<Clock>(): what a time-out counted in core cycles is
 *    sized at so that a crystal's failure never shortens it.
 *
 * A program includes none of this: it includes its family's delay.hpp and
 * calls delay_us(clock, us). Everything here is a type, a constant or a
 * constant expression, callable from any context.
 */

#pragma once

#include <stdint.h>

#include <array>
#include <concepts>

namespace brio {

/// The cycles-per-microsecond factor, precomputed. delay_us(clock, us)
/// folds it at compile time, and a dynamic clock keeps one per rate of its
/// pack (delay_rates below); a caller that stores one keeps it for a rate
/// that cannot move under it, a clock fixed at compile time, and never
/// divides at wait time (the SAM C21's and the PL022's select setup, the
/// RP2040's I2C spin). A driver a dynamic clock commits stores none for a
/// WAIT, which must not end early: a stored rate goes stale between a
/// crystal's fall and the forced commit, so it binds the wait to the clock
/// instead (DelayBound, below). The I2C hosts of the STM32F4, STM32G0,
/// STM32H5 and the QingKe families do store one, for their TIME-OUTS, the
/// bounds of a wait for a flag, counted in cycles: what keeps those long
/// enough through a fall is delay_fall_per_us(), below, where the fall can
/// be to a faster rate.
struct DelayRate {
    uint32_t cycles_per_us = 0;
};

/// Ceil: a 48.000001 MHz claim pays 49 cycles per microsecond and a
/// 64.000001 MHz one 65 - late, never early, the at-least direction.
constexpr DelayRate delay_rate(uint32_t hz) {
    return {static_cast<uint32_t>((hz + 999'999UL) / 1'000'000UL)};
}

/// The per-rate factors of a DYNAMIC clock, expanded at compile time over
/// its discrete-rate surface (rate_count, rate_hz(i)): one table in
/// flash, indexed by rate_index() at wait time - which is the reason no
/// division ever runs there.
template <typename Clock>
inline constexpr auto delay_rates = [] {
    std::array<DelayRate, Clock::rate_count> table{};
    for (uint8_t i = 0; i < Clock::rate_count; ++i) {
        table[i] = delay_rate(Clock::rate_hz(i));
    }
    return table;
}();

/// A dynamic clock whose rate can move under a wait in progress: it
/// counts every write of its rate record, and says whether the record
/// names the rate the silicon runs. Each of the three answers a wait
/// reads - rate_changes(), rate_settled() and rate_index() - is a load of
/// a VOLATILE word of the clock's (every family's DynamicClock that
/// answers them declares its count, its flags and its record so), which is
/// what keeps the wait's reads in the order it writes them and makes each
/// a fresh load: the compiler neither moves two volatile accesses past
/// each other nor keeps one from an earlier read.
template <typename Clock>
concept RateChangesCounted = requires {
    { Clock::rate_changes() } -> std::same_as<uint32_t>;
    { Clock::rate_settled() } -> std::same_as<bool>;
};

/// A DRIVER'S WAIT, BOUND TO ITS CLOCK. A driver's engine functions cannot
/// name the Clock type - init(clock) is the one member that sees it - so
/// init() binds the wait here (the core's delay_bound<Clock>, in
/// cortexm/delay.hpp or qingke/delay.hpp) and the engine calls what was
/// bound: one pointer, one indirect call per wait. `serve` true is
/// delay_us(clock, us) - the watched form where the clock counts its
/// rate's changes, the static form at a constant rate where the clock is
/// static, chosen at compile time - and false is delay_admits(clock, us),
/// the judgement with no time spent. Nothing the driver stores at a commit
/// takes part: the wait reads the clock's own record at the moment it
/// runs, so a rate that moved under it, or a crystal's fall recorded
/// before the driver's commit, is the clock's to tell and not the driver's
/// to remember.
using DelayBound = bool (*)(uint32_t us, bool serve);

/// What a driver holds before its init() binds a clock: every wait
/// refused, no time spent.
[[nodiscard]] inline bool delay_unbound(uint32_t, bool) { return false; }

/// THE FLOOR OF A TIME-OUT COUNTED IN CORE CYCLES. A driver that bounds a
/// wait for a flag by a count of polls, or by a cycle counter, counts
/// CYCLES, not time: at a rate faster than the one it counted for, the
/// bound runs out early. Between a crystal's failure and the forced
/// commit (follow_failure()) the rate a driver recorded at its last commit
/// is the rate the crystal left, and a failure that lands inside the bound
/// moves the core under it; either way the core runs at most the faster of
/// that rate and the rate the security system falls to. This is that
/// fallback's cycles per microsecond - the rate the clock's
/// fallback_index() names - for every dynamic clock that names one, whether
/// or not its pack holds a crystal's rate (with no crystal in the pack the
/// floor only lengthens a bound), and 0 for every other clock: a static
/// clock's failure is a panic, the STM32G0's dynamic clock drives no crystal,
/// the CH32X035 has none, and the CH32V00x's, which names no
/// fallback_index(), checks that its fall is never to a faster rate. A bound counted at the
/// larger of the two lasts at least its time through the fall; init()
/// stores it, a constant of the clock type.
template <typename Clock>
constexpr uint32_t delay_fall_per_us() {
    if constexpr (Clock::is_static) {
        return 0u;
    } else if constexpr (requires { Clock::fallback_index(); }) {
        constexpr uint8_t f = Clock::fallback_index();
        if constexpr (f < Clock::rate_count) {
            return delay_rate(Clock::rate_hz(f)).cycles_per_us;
        } else {
            return 0u;   // a pack that names no fallback: the failure body's binding refuses it
        }
    } else {
        return 0u;
    }
}

} // namespace brio
