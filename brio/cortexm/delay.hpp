/*
 * delay.hpp - the CORE stratum: microsecond busy-waits on SysTick.
 *
 * "At least", never early, and CAPPED BELOW ONE SYSTICK PERIOD - one
 * millisecond, which is one kernel tick on the SysTick-ticked programs
 * and 1.024 ticks on a program whose kernel time runs on the STM32G0's
 * 1024 Hz LPTIM timebase (SysTick then counts cycles and nothing else).
 * Each family's delay.hpp is the device include, this file, and its own
 * measured facts. Nothing below reads anything but CMSIS-Core's SysTick
 * and the clock's own record of its rate.
 *
 * WHY THE CAP IS THE DESIGN AND NOT A LIMITATION. In a cooperative
 * kernel a dispatch that busy-waits for milliseconds starves every
 * other active object; a wait of a millisecond or more is TimeEvent
 * territory (kernel/time_event.hpp) and this file REFUSES it rather than serving
 * it - the misuse fails visibly (false, and no time spent) instead of
 * becoming a latency bug. What remains is exactly what a busy-wait is
 * for: hardware timing at the microsecond scale - a chip-select setup,
 * an analog settle, a protocol gap.
 *
 * WHY SYSTICK AND NOT A COUNTED LOOP. The Cortex-M0+ has no cycle counter
 * (DWT arrives with the M3, and the M4 and M33 families keep this path
 * for the one code), and a counted loop is not
 * cycle-deterministic through flash wait states, prefetch and code
 * placement - a calibrated app-local spin is an honest workaround, not a
 * foundation. SysTick IS a cycle counter in all but name:
 * cortexm/ticker.hpp clocks it from the processor clock (CLKSOURCE = 1)
 * and reloads it every 1/tps second, so VAL is the current tick's phase
 * in CPU cycles - 20.8 ns of resolution at the SAM C21's 48 MHz, 15.6 ns
 * at the STM32G0's 64.
 *
 * THE OWNERSHIP LINE: SysTick belongs to its one writer - the BasicTicker
 * that is the kernel timebase, or cortexm/ticker.hpp's SysTickCounter
 * where the timebase is elsewhere - IN WRITING: a store to VAL clears
 * the counter and would skew the tick - but reading
 * VAL has no side effect at all. The one CTRL read below tests ENABLE;
 * a CTRL read clears COUNTFLAG, which is harmless because the ticker
 * does not use that flag. The wait accumulates VAL deltas with the wrap
 * folded in, so it is correct across reload boundaries; it never
 * consults the tick COUNT, so it is equally correct with interrupts
 * masked - inside the samc21's SysTickInterruptGuard windows, where the
 * counter runs under a masked interrupt, as anywhere else.
 *
 * WHAT THE NUMBERS MEAN: the wait is in CPU cycles, converted from
 * microseconds through clock_hz(clock) - the one truth about the rate, as
 * everywhere in brio - with the cycles-per-microsecond factor rounded UP
 * so every conversion error lands LATE (the kernel's own "at least"). NO
 * DIVISION RUNS AT WAIT TIME, EVER: the M0+ has no divide instruction, so
 * gcc calls __aeabi_uidiv even for a CONSTANT divisor - about 4 us a
 * call, measured on the SAM C21. The ONE division lives in delay_rate() -
 * folded to a constant with a compile-time Clock, expanded into a
 * per-rate TABLE at compile time for a DynamicClock and selected by its
 * rate index (the discrete-rate surface of docs/design/clock.md), paid
 * once per clock change by a caller that only has a runtime rate (the
 * SpiHost's commit shape) - and everything else runs in 32 bits, because
 * this core taxes WIDTH too: a 64-bit product is another libcall of the
 * same size (measured).
 *
 * THE 32-BIT PRODUCT CANNOT WRAP, and the guard that makes that true is
 * SysTick's own geometry rather than any promise of the Ticker's: the
 * request is refused at 65536 us, and above that the product would
 * still have to clear `period` - which is at most 2^24 cycles, RELOAD
 * being a 24-bit field - so the largest product this file can compute
 * is 65535 x cycles_per_us, and cycles_per_us is 250 at the fastest
 * family's ceiling (the STM32H5's 250 MHz): 16383750, far below 2^32.
 *
 * A RATE THAT MOVES UNDER A WAIT IN PROGRESS. The wait counts cycles at
 * the rate in force when it began, against the period LOAD held then. Two
 * contexts can move both under it: a crystal's failure, whose body runs
 * from the non-maskable interrupt - which lands inside any wait, a
 * handler's or a masked one included - records the rate the silicon fell
 * to and restarts the tick there (cortexm/ticker.hpp's commit: a new
 * LOAD, VAL cleared); and, under the preemptive kernel (Rubato), a clock
 * round of a higher-priority dispatch over a wait of a lower one. Either
 * leaves the
 * wait's sum wrong in the EARLY direction: the cleared VAL reads as a
 * whole period gone by, and a fall to a FASTER clock (a bare 8 MHz
 * crystal falling to a 16 MHz RC oscillator) serves cycles counted for
 * the slower rate. So a dynamic clock whose rate can move that way counts
 * every write of its rate record (`rate_changes()`, the STM32F4's, the
 * STM32G0's, the STM32G4's and the STM32H5's), and the wait reads that count at each
 * poll: when it moved, the wait STARTS AGAIN in full at the rate then in
 * force, against the period LOAD then holds. That serves at least the
 * time asked after the move whatever its direction, and the time served
 * before it is the price - a wait the move cuts lasts at least the time
 * asked and at most about twice it (the part served before the move, then
 * the whole request again, each part late by its rate's rounding up),
 * plus the moving context's own time, and a second move inside the same
 * wait adds another request; the cap is judged at
 * the request alone, so a restart at a rate whose period the request no
 * longer fits under is still served. The poll costs a load, a compare
 * and a branch more than the plain form's, and keeps the cycles still
 * owed rather than those counted, so the turn holds in registers: 13
 * instructions a turn against the plain form's 11 in the Cortex-M4's
 * release listing, 15 cycles against 12 on the Cortex-M0+'s (eight low
 * registers). What no software closes: the silicon moves SYSCLK
 * before the handler's first instruction, so a poll that the core
 * completes between the two counts its few cycles at the rate left.
 * The rate moves under a wait by a crystal's failure (the STM32F4, the
 * STM32G4, the STM32H5) and by a preempting dispatch's clock round
 * where the platform runs Rubato (the STM32F4 and the STM32G0). A
 * static clock does not watch (its crystal's failure is a panic, and
 * nothing else moves its rate).
 *
 * A RATE NOT YET SETTLED. The count catches a move UNDER a wait; it cannot
 * catch a wait that BEGINS while the record names a rate the silicon is
 * not running, because nothing moves after the wait reads it. A switch
 * writes the record first and then parks SYSCLK on the internal
 * oscillator and runs the new rate's sequence; a Stop wakes on the
 * internal oscillator with the record unchanged, and handlers - the one
 * that woke the chip among them - run before the rate is put back (the
 * sleep site's disarm(), or a handler's own restore()). A wait begun
 * there would count cycles at the record's rate on a core running
 * another, short where the record's is the slower. So these clocks also
 * answer `rate_settled()` - false from a switch's first store to its
 * return, and, from a Stop the sleep site arms to the site's disarm(),
 * whenever SYSCLK is off the record's source (every wake under the arm,
 * a second Stop under it included) - and the wait REFUSES to begin while
 * it is false: false, and no time spent, as for the cap. A wait asked
 * from a handler during a main-context switch, from a dispatch that
 * preempts a round, or in a Stop's wake before the rate is back, gets
 * that refusal, never a short wait. A Stop entered other than through
 * the sleep site's arm() is not seen. The STM32G4, which has no sleep
 * site, keeps a simpler Stop mark (stm32g4/clock.hpp, rate_settled()).
 *
 * A DRIVER'S WAIT. A driver whose engine waits (a select's setup time, a
 * recovery's half bit) cannot name the Clock type outside init(clock),
 * and a rate it stored at a commit goes stale between a crystal's fall
 * and the forced commit. So init() binds the wait to the clock itself
 * (delay_bound(), a pointer to one function: the watched form where the
 * clock counts its changes) and the engine calls what was bound. The
 * binding also JUDGES (delay_admits(): every refusal the wait would
 * answer, no time spent), so a driver can refuse the work before it
 * moves what the wait is the setup of; an answer of false is a refusal
 * the driver reports, never a wait taken as served. A time-out a driver
 * counts in core cycles - polls, or the DWT's count - is counted at a
 * stored rate and, where the clock has a crystal's fall, at
 * delay_fall_per_us()'s floor too, so the fall never shortens it.
 *
 * WHAT THIS FILE DOES NOT SERVE, stated: a program with SysTick not
 * running (neither a BasicTicker nor a SysTickCounter started it) gets
 * false, not a fallback loop - a counted
 * loop could only promise "at least" by overshooting wildly, and a
 * caller that wants one can write one; and nothing here survives a
 * sleep that stops the CPU clock (the SAM's standby, the STM32's Stop
 * modes), where SysTick stops with it - a busy-wait is awake by
 * definition, so that is a non-question until someone makes it one.
 *
 * Include-order contract: the family's device header first (it brings
 * the CMSIS core header with `SysTick`); the family's delay.hpp does.
 */

#pragma once

#include <stdint.h>

#include <array>
#include <concepts>

#if !defined(__CM0PLUS_REV) && !defined(__CM0_REV) && !defined(__CM4_REV) && !defined(__CM33_REV)
#error "cortexm/delay.hpp: include the family's device header first (samc21/delay.hpp, stm32g0/delay.hpp, rp2040/delay.hpp, stm32f4/delay.hpp and stm32h5/delay.hpp do)"
#endif

#include "util/clock.hpp"

namespace brio {

/// The cycles-per-microsecond factor, precomputed. delay_us(clock, us)
/// folds it at compile time, and a dynamic clock keeps one per rate of its
/// pack (delay_rates below); a caller that stores one keeps it for a rate
/// that cannot move under it (the SAM C21's and the PL022's select setup,
/// the RP2040's I2C spin, each on a clock fixed at compile time) and never
/// divides at wait time. A driver a DynamicClock commits stores none FOR A
/// WAIT: a stored rate goes stale between a crystal's fall and the forced
/// commit, so it binds its wait to the clock instead (delay_bound(),
/// below). The I2C hosts of the STM32F4, STM32G0 and STM32H5 store one for
/// their time-outs, counts of cycles (delay_fall_per_us(), below, is what
/// keeps those long enough through a fall; the STM32G0 has none).
struct DelayRate {
    uint32_t cycles_per_us = 0;
};

/// Ceil: a 48.000001 MHz claim pays 49 cycles per microsecond and a
/// 64.000001 MHz one 65 - late, never early, the at-least direction.
constexpr DelayRate delay_rate(uint32_t hz) {
    return {static_cast<uint32_t>((hz + 999'999UL) / 1'000'000UL)};
}

/// Busy-wait AT LEAST `us` microseconds on the SysTick counter, at the
/// rate `rate` was made from.
///
/// True when the time was served; false - AND NO TIME IS SPENT - when
/// SysTick is not running (nothing started it in this program) or when
/// the request is one SysTick period - one millisecond - or more (the
/// cap: such waits belong to TimeEvents, and a refused misuse beats a
/// served one).
///
/// NOT WATCHED: this form knows no clock, so a rate change under it - a
/// crystal's failure, or a preempting dispatch's clock round under Rubato
/// (the header comment) - can end it early, and it is not refused while a
/// clock's rate is unsettled. It is the form for a caller whose rate
/// cannot move under the wait, and the engine of delay_us(clock, us)
/// below; any other caller calls that form, which watches, or - a driver,
/// whose engine cannot name the clock - binds it at init() (delay_bound()).
///
/// Callable with interrupts masked (pure VAL reads, wrap folded in) and
/// from any context that is allowed to spend the time. The elapsed time
/// includes the interruptions a busy-wait suffers - an ISR that fires
/// mid-wait lengthens the wait, which is the only honest reading of "at
/// least" on a machine with interrupts.
[[nodiscard]] inline bool delay_us(DelayRate rate, uint32_t us) {
    if ((SysTick->CTRL & SysTick_CTRL_ENABLE_Msk) == 0u) {
        return false;   // SysTick off: nothing here can count time
    }
    const uint32_t period = SysTick->LOAD + 1u;   // one SysTick period, in CPU cycles

    // The cap, in 32 bits and nothing wider (the header says why width
    // costs here). A zero rate has nothing to count with; past the
    // 65536 us gate the product cannot wrap; and then a whole tick or
    // more is TimeEvent territory, refused.
    if (rate.cycles_per_us == 0u || us >= 65'536u) {
        return false;
    }
    const uint32_t cycles = us * rate.cycles_per_us;
    if (cycles >= period) {
        return false;
    }

    // Accumulated VAL deltas: the counter counts DOWN and reloads at
    // zero, so each delta is (last - now) with one period folded in
    // across a wrap. Consecutive polls are a few cycles apart, so a
    // delta can never span a whole period and the sum is exact.
    uint32_t last = SysTick->VAL;
    uint32_t elapsed = 0;
    while (elapsed < cycles) {
        const uint32_t now = SysTick->VAL;
        elapsed += (last >= now) ? (last - now) : (last + period - now);
        last = now;
    }
    return true;
}

/// The per-rate factors of a DYNAMIC clock, expanded at compile time over
/// its discrete-rate surface (rate_count, rate_hz(i)): one table in
/// flash, indexed by rate_index() at wait time - which is the reason no
/// division ever runs here.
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
/// names the rate the silicon runs (the file header). Each of the three
/// answers the wait reads - rate_changes(), rate_settled() and
/// rate_index() - is a load of a VOLATILE word of the clock's (the
/// STM32F4's, STM32G0's, STM32G4's and STM32H5's DynamicClock declare
/// their count, their flags and their record so), which is what keeps the
/// wait's reads in the order it writes them and makes each a fresh load:
/// the compiler neither moves two volatile accesses past each other nor
/// keeps one from an earlier read.
template <typename Clock>
concept RateChangesCounted = requires {
    { Clock::rate_changes() } -> std::same_as<uint32_t>;
    { Clock::rate_settled() } -> std::same_as<bool>;
};

/// The wait of delay_us(DelayRate, us) for a clock that counts its rate's
/// changes: the same refusals and one more - a rate not settled (the file
/// header) - the same sum, and at each poll the count
/// compared with the one read at the start. When it moved, the wait
/// starts again in full at the rate the clock then records and against
/// the period LOAD then holds, without the cap (the request was judged
/// at its entry, and the 32-bit product cannot wrap: 65535 x 250).
/// SysTick stays enabled across a move: BasicTicker's commit sets ENABLE
/// and, refusing a reload, writes nothing; SysTickCounter's would stop
/// the counter on a refused reload, but no switch commits it at a rate it
/// does not serve (every clock asserts its users' serves() over its whole
/// pack), and a crystal's failure does not commit it at all (it is no
/// tick user).
template <RateChangesCounted Clock>
[[nodiscard]] bool delay_us_watching(uint32_t us) {
    if ((SysTick->CTRL & SysTick_CTRL_ENABLE_Msk) == 0u) {
        return false;   // SysTick off: nothing here can count time
    }
    // One consistent reading of the rate and the period to judge the
    // request against: the count, then the record it counts and LOAD, then
    // the count again, read anew while it moved - every one of them a
    // volatile load (the concept above), so the compiler keeps this order
    // and the second count vouches for what was read between the two. A
    // move that lands inside this reading makes it a wait begun after the
    // move, refused or taken by the state the move left. The settled state
    // is read inside it too: a wait begun inside a switch or a Stop's wake
    // window is refused, not served at a rate the core is not running.
    uint32_t seen = 0;
    bool settled = false;
    uint32_t per_us = 0;
    uint32_t period = 0;
    do {
        seen = Clock::rate_changes();
        settled = Clock::rate_settled();
        per_us = delay_rates<Clock>[Clock::rate_index()].cycles_per_us;
        period = SysTick->LOAD + 1u;
    } while (Clock::rate_changes() != seen);
    if (!settled || per_us == 0u || us >= 65'536u) {
        return false;
    }
    uint32_t cycles = us * per_us;
    if (cycles >= period) {
        return false;
    }
    if (cycles == 0u) {
        return true;
    }
    for (;;) {
        // The count read AFTER the VAL it vouches for: a move that lands
        // between any two reads of this turn is seen before its cleared
        // VAL is summed. What is kept is the cycles still owed, `left`,
        // and not the cycles counted against a target: one live word
        // fewer in the turn, which on the Cortex-M0+'s eight low
        // registers is the difference between a turn held in registers
        // and one that spills its sum to the stack.
        uint32_t last = SysTick->VAL;
        uint32_t left = cycles;
        for (;;) {
            const uint32_t now = SysTick->VAL;
            if (Clock::rate_changes() != seen) {
                break;
            }
            const uint32_t d = (last >= now) ? (last - now) : (last + period - now);
            if (d >= left) {
                return true;
            }
            left -= d;
            last = now;
        }
        // The rate moved: start again at the rate in force, the count read
        // first again, then the index and LOAD (volatile loads, in this
        // order, each read anew).
        seen = Clock::rate_changes();
        cycles = us * delay_rates<Clock>[Clock::rate_index()].cycles_per_us;
        period = SysTick->LOAD + 1u;
    }
}

/// The form a program calls, with the clock task's tag. The answer is
/// delay_us(DelayRate, us)'s: true when the time was served; false, no
/// time spent, when SysTick is not running or the request is a SysTick
/// period or more - and, under a dynamic clock that counts its rate's
/// changes, while the rate is not settled (a switch in progress, or a
/// Stop's wake before restore(): the file header).
// clock-lint: reads the rate at the wait (a dynamic clock's rate index) and keeps nothing
template <typename Clock>
[[nodiscard]] bool delay_us(Clock clock, uint32_t us) {
    if constexpr (Clock::is_static) {
        return delay_us(delay_rate(clock_hz(clock)), us);
    } else if constexpr (RateChangesCounted<Clock>) {
        (void)clock;
        return delay_us_watching<Clock>(us);
    } else {
        (void)clock;
        return delay_us(delay_rates<Clock>[Clock::rate_index()], us);
    }
}

/// Would delay_us(clock, us) serve `us` NOW? Every refusal it would answer
/// is judged and no time is spent: SysTick not running, the cap at the rate
/// and the period in force, and, under a clock that counts its rate's
/// changes, a rate not settled (read in the same consistent reading the
/// watched wait's entry makes, so a move landing inside it never pairs one
/// rate with another's period). A driver asks it before it moves what the
/// wait is the setup of - a select, a pad - so that a wait that would be
/// refused refuses the work instead, nothing moved. The answer is the
/// state at the call: a wait asked after it can still be refused (a switch
/// begun in between), and the wait's own answer is the one that counts.
template <typename Clock>
[[nodiscard]] bool delay_admits(Clock clock, uint32_t us) {
    if ((SysTick->CTRL & SysTick_CTRL_ENABLE_Msk) == 0u || us >= 65'536u) {
        return false;
    }
    bool settled = true;
    uint32_t per_us = 0;
    uint32_t period = 0;
    if constexpr (Clock::is_static) {
        per_us = delay_rate(clock_hz(clock)).cycles_per_us;
        period = SysTick->LOAD + 1u;
    } else if constexpr (RateChangesCounted<Clock>) {
        (void)clock;
        uint32_t seen = 0;
        do {
            seen = Clock::rate_changes();
            settled = Clock::rate_settled();
            per_us = delay_rates<Clock>[Clock::rate_index()].cycles_per_us;
            period = SysTick->LOAD + 1u;
        } while (Clock::rate_changes() != seen);
    } else {
        (void)clock;
        per_us = delay_rates<Clock>[Clock::rate_index()].cycles_per_us;
        period = SysTick->LOAD + 1u;
    }
    return settled && per_us != 0u && us * per_us < period;
}

/// A DRIVER'S WAIT, BOUND TO ITS CLOCK. A driver's engine functions cannot
/// name the Clock type - init(clock) is the one member that sees it - so
/// init() binds the wait here and the engine calls what was bound: one
/// pointer, one indirect call per wait. `serve` true is delay_us(clock,
/// us) - the watched form where the clock counts its rate's changes, the
/// static form at a constant rate where the clock is static, chosen at
/// compile time - and false is delay_admits(clock, us), the judgement with
/// no time spent. Nothing the driver stores at a commit takes part: the
/// wait reads the clock's own record at the moment it runs, so a rate that
/// moved under it, or a crystal's fall recorded before the driver's
/// commit, is the clock's to tell and not the driver's to remember.
using DelayBound = bool (*)(uint32_t us, bool serve);

template <typename Clock>
[[nodiscard]] bool delay_bound(uint32_t us, bool serve) {
    return serve ? delay_us(Clock{}, us) : delay_admits(Clock{}, us);
}

/// What a driver holds before its init() binds a clock: every wait
/// refused, no time spent.
[[nodiscard]] inline bool delay_unbound(uint32_t, bool) { return false; }

/// THE FLOOR OF A TIME-OUT COUNTED IN CORE CYCLES. A driver that bounds a
/// wait for a flag by a count of polls, or by the DWT's cycle counter,
/// counts CYCLES, not time: at a rate faster than the one it counted for,
/// the bound runs out early. Between a crystal's failure and the forced
/// commit (follow_failure()) the rate a driver recorded at its last commit
/// is the rate the crystal left, and a failure that lands inside the bound
/// moves the core under it; either way the core runs at most the faster of
/// that rate and the rate the security system falls to. This is that
/// fallback's cycles per microsecond - the rate the clock's
/// fallback_index() names - for every dynamic clock that names one, whether
/// or not its pack holds a crystal's rate (on the STM32F4 and the STM32H5
/// every one does; with no crystal in the pack the floor only lengthens a
/// bound), and 0 for every other clock:
/// a static clock's failure is a panic, and the STM32G0's dynamic clock
/// drives no crystal. A bound counted at the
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
