/*
 * delay.hpp - the CORE stratum: microsecond busy-waits on a QingKe core's
 * system counter.
 *
 * A wait shorter than a tick, for a driver's settling time or a bus's
 * setup time - a pad's settling, a peripheral's start-up: a microsecond
 * busy-wait on the STK counter (qingke/stk.hpp), which spins the calling
 * context for the time asked and returns, written once for the CH32V00x,
 * the CH32V203 and the CH32V303, and the CH32X035. A program never
 * includes this file: it includes its family's delay.hpp. A call, half a
 * millisecond, after the clock task and the ticker are initialized:
 *
 *     (void)brio::delay_us(clock, 500u);
 *
 * `clock` is the clock task's tag (the family's clock.hpp), and the
 * factor comes from the rate its type claims, so a wait timed before the
 * clock task ran is off by the ratio of the two rates: longer than asked
 * under a type faster than the 8 MHz reset clock, shorter under a slower
 * one (on the CH32V203, HPRE divides SYSCLK down to an HCLK below the
 * HSI's rate, and Clock<ClockSource::internal, 1'000'000> is such a type)
 * - derived from the factor arithmetic, not measured.
 *
 * THE CONTRACT. "At least", never early, and capped below one tick period
 * (a millisecond at the 1000 Hz Ticker: a wait of a tick period or more is
 * TimeEvent territory and is refused rather than served as a latency bug).
 * False is a refusal, and no time is spent: the request a tick period or
 * more, or 65536 us or more; a rate that gives zero cycles a microsecond;
 * the STK not running (Ticker::init() not yet called, or a clock's switch
 * holding the count); and, under a dynamic clock, a rate not settled
 * (below). The answer is [[nodiscard]]: a caller that ignores a refusal
 * waited for nothing, and a program that means to ignore one says so with
 * the (void).
 *
 * A RATE THAT MOVES UNDER A WAIT. The wait counts cycles at the rate in
 * force when it began, against the compare the STK held then. Two contexts
 * can move both under it: a crystal's failure, whose body runs as the
 * non-maskable interrupt (the CH32V00x, CH32V203 and CH32V303: their
 * clock.hpp's failure_isr()), and, under the preemptive kernel (Rubato, on
 * the CH32V203, CH32V303 and CH32X035), a clock round of a higher-priority
 * dispatch over a wait of a lower one. Both end in the ticker's commit()
 * (qingke/ticker.hpp), which zeroes the count and writes a new compare: to
 * a counter that runs UP, a count below the last one read is a restart at
 * the compare, so the wait would credit itself the rest of a period that
 * never ran - up to a whole tick, and early. A move to a faster rate would
 * cut it as well, its cycles counted for the slower one. So a dynamic
 * clock counts every write of its rate record (rate_changes(),
 * util/delay_rate.hpp's RateChangesCounted), the wait reads that count at
 * each poll, and when it moved the wait STARTS AGAIN in full at the rate
 * then in force, against the compare then standing. What a switch does to
 * the count before it moves the hardware is harmless here: the ticker's
 * hold() clears STE, the count stands where it was, and a wait reads no
 * progress until the commit that ends every switch sets STE again.
 * The price is the time served before the move, spent again: a wait that a
 * move cuts lasts at least the time asked, and at most the part served
 * before the move plus the request at the rate's factor after it, plus the
 * moving context's own time; a second move adds another. After a clock round
 * that factor is the rate's own. After a crystal's fall it is the record's
 * index, never a slower rate than the core's and possibly a faster one: on
 * the CH32V203 and the CH32V303 the pack's slowest rate at or above the HSI
 * over HPRE, on the CH32V00x the failed root's, at most twice the HSI's (its
 * clock.hpp says why) - the whole wait then up to three times the time
 * asked. The cap is judged at the request
 * alone, so a restart at a rate whose period the request no longer fits
 * is still served. A static clock does not watch: its crystal's failure is
 * a panic, and nothing else moves its rate.
 *
 * A RATE NOT SETTLED. The count cannot catch a wait that BEGINS while the
 * clock's record names a rate the core is not running: inside a switch, or
 * in the wake of a deep sleep, which leaves SYSCLK on the HSI whatever the
 * record says. The clock answers that too (rate_settled(), each family's
 * clock.hpp with its own windows), and the wait refuses to begin: false,
 * no time spent, never a short wait.
 *
 * A DRIVER'S WAIT is bound to the clock by its init(clock)
 * (delay_bound(), util/delay_rate.hpp), and the binding also judges
 * (delay_admits()): every refusal the wait would answer, no time spent, so
 * that a driver refuses its work before it moves what the wait is the
 * setup of.
 *
 * Who calls it: any context - main, an active object's handler, an
 * interrupt handler - with interrupts masked or not; it reads the STK's
 * registers and the clock's record, and masks nothing itself. It spins for
 * the whole wait, so every other active object waits with it; an interrupt
 * taken during it counts toward the wait, which may then end later than
 * asked, never earlier. The spin is
 * the time asked plus the polling granularity: measured, delay_us(100) spends 4871 cycles for 4800 asked
 * on the CH32V006K8U6 at 48 MHz (twenty delay_us(500) take exactly ten
 * ticks; test_ch32_platform letter d), some 40 cycles late on both
 * CH32V203 and CH32V303 bench parts at 144 MHz, and 108 to 140 cycles
 * late on the CH32X035F8U6 at 48 MHz (docs/ch32vx03/platform.md and
 * docs/ch32x035/platform.md, "Bench findings").
 *
 * The counter counts up from zero to the compare and reloads (STRE), so
 * each poll's delta is (now - last) with one period folded in across the
 * reload - the mirror image of SysTick's down-count. It runs at HCLK
 * (STCLK = 1, qingke/ticker.hpp) so the counter's low word is the
 * current tick's phase in CPU cycles: 20.8 ns of resolution at the
 * CH32V00x's and the CH32X035's 48 MHz, 6.9 ns at the CH32V203's
 * 144 MHz. Reading it has no side effect, and the wait never consults
 * the tick count, so it is correct with interrupts masked as anywhere
 * else. On the V4 only the low half is read: the period is far below
 * 2^32 cycles, so the high half never moves inside one tick.
 *
 * No division at wait time. The QingKe V2 has no divide instruction
 * (RV32EmC - the multiply-only M on the CH32V006, no multiply at all on
 * the CH32V003's V2A), so gcc would call __udivsi3 even for a constant
 * divisor there; the V4 cores have the M extension and could divide, but
 * a division per wait is work bought for nothing. The one division lives
 * in delay_rate(), folded to a constant for a compile-time Clock, and the
 * wait runs in 32 bits with the 65536 us gate keeping the product from
 * wrapping.
 *
 * Under a DynamicClock the wait dispatches by rate index into a table
 * expanded at compile time (util/delay_rate.hpp). Below 1 MHz of
 * HCLK - the lowest rungs of the CH32V00x's and the CH32X035's ladders -
 * the factor rounds up to one cycle per microsecond, so the wait is longer
 * than asked, never shorter, and the cap comes sooner: at 187.5 kHz a tick
 * is 187 cycles, and a request of 187 us or more is refused.
 *
 * Include-order contract: the family's device header first (it defines
 * `stk()` and `StkRegs`), which the family's delay.hpp includes before
 * this file.
 */

#pragma once

#include <stdint.h>

#include "qingke/stk.hpp"
#include "util/clock.hpp"
#include "util/delay_rate.hpp"

namespace brio {

/// The wait itself, over the family's STK register struct: each width's
/// register names spelled in place - the counter's low word CNT or CNTL
/// and the compare's CMP or CMPLR (qingke/stk.hpp) - and only the branch
/// the struct selects checked against it. With `serve` false it judges and
/// spends nothing: what it answers is whether the wait would be served.
/// Forced inline into its callers below, where `serve` is a constant or
/// the one branch between the judge and the wait.
template <class Stk>
[[gnu::always_inline]] inline bool delay_spin(uint32_t cycles_per_us, uint32_t us, bool serve = true) {
    if ((stk()->CTLR & stk_ste) == 0u) {
        return false;   // the counter is off: nothing here can count time
    }
    Stk* const regs = stk();
    if constexpr (Stk64<Stk>) {
        const uint32_t period = regs->CMPLR + 1u;   // one tick period, in CPU cycles

        if (cycles_per_us == 0u || us >= 65'536u) {
            return false;
        }
        const uint32_t cycles = us * cycles_per_us;
        if (cycles >= period) {
            return false;
        }
        if (!serve) {
            return true;
        }

        uint32_t last = regs->CNTL;
        uint32_t elapsed = 0;
        while (elapsed < cycles) {
            const uint32_t now = regs->CNTL;
            elapsed += (now >= last) ? (now - last) : (now + period - last);
            last = now;
        }
    } else {
        const uint32_t period = regs->CMP + 1u;   // one tick period, in CPU cycles

        if (cycles_per_us == 0u || us >= 65'536u) {
            return false;
        }
        const uint32_t cycles = us * cycles_per_us;
        if (cycles >= period) {
            return false;
        }
        if (!serve) {
            return true;
        }

        uint32_t last = regs->CNT;
        uint32_t elapsed = 0;
        while (elapsed < cycles) {
            const uint32_t now = regs->CNT;
            elapsed += (now >= last) ? (now - last) : (now + period - last);
            last = now;
        }
    }
    return true;
}

/// Busy-wait at least `us` microseconds on the STK counter, at the rate
/// `rate` was made from. Any context, masked or not; it masks nothing.
///
/// True when the time was served; false - and no time is spent - when
/// STK is not running, when the factor is zero, when `us` is 65536 or
/// more (the gate that keeps the product in 32 bits), or when the
/// request is one tick period or more.
///
/// NOT WATCHED: this form knows no clock, so a rate that moves under it
/// can end it early (the file header). It is for a caller whose rate
/// cannot move under the wait, and the engine of delay_us(clock, us)
/// below under a static clock.
[[nodiscard]] inline bool delay_us(DelayRate rate, uint32_t us) {
    return delay_spin<StkRegs>(rate.cycles_per_us, us);
}

/// The counter's low word, CNT or CNTL by the width, and the compare's,
/// CMP or CMPLR (qingke/stk.hpp): one volatile load each.
template <class Stk>
[[gnu::always_inline]] inline uint32_t stk_count(const Stk& regs) {
    if constexpr (Stk64<Stk>) {
        return regs.CNTL;
    } else {
        return regs.CNT;
    }
}
template <class Stk>
[[gnu::always_inline]] inline uint32_t stk_compare(const Stk& regs) {
    if constexpr (Stk64<Stk>) {
        return regs.CMPLR;
    } else {
        return regs.CMP;
    }
}

/// The wait under a clock that counts its rate's changes, and its judge:
/// the refusals of delay_spin() and one more, a rate not settled; the same
/// sum; and at each poll the clock's count compared with the one read at
/// the start (the file header, "A rate that moves under a wait"). `serve`
/// false returns at the end of the judgement, no time spent. One body for
/// the two, because on the CH32V003 a second copy of the judgement is
/// flash an image may not have.
template <RateChangesCounted Clock, class Stk = StkRegs>
[[nodiscard]] bool delay_watched(uint32_t us, bool serve) {
    if ((stk()->CTLR & stk_ste) == 0u || us >= 65'536u) {
        return false;   // nothing counts time here, or the product could wrap
    }
    const Stk& regs = *stk();
    // One consistent reading of the rate and the period: the count, then
    // the record it counts and the compare, then the count again, read anew
    // while it moved - every one a volatile load, so the compiler keeps
    // this order and the second count vouches for what was read between. A
    // move that lands inside the reading makes this a wait begun after the
    // move, refused or taken by the state the move left.
    uint32_t seen = 0;
    bool settled = false;
    uint32_t per_us = 0;
    uint32_t period = 0;
    do {
        seen = Clock::rate_changes();
        settled = Clock::rate_settled();
        per_us = delay_rates<Clock>[Clock::rate_index()].cycles_per_us;
        period = stk_compare(regs) + 1u;
    } while (Clock::rate_changes() != seen);
    uint32_t left = us * per_us;
    if (!settled || per_us == 0u || left >= period) {
        return false;
    }
    if (!serve || left == 0u) {
        return true;
    }
    for (;;) {
        // What is kept is the cycles still owed and not the cycles counted
        // against a target: one live word fewer in a turn the V2's sixteen
        // registers must hold.
        uint32_t last = stk_count(regs);
        for (;;) {
            // The clock's count is read AFTER the counter it vouches for:
            // a move that lands between any two reads of this turn is seen
            // before its zeroed counter is summed.
            const uint32_t now = stk_count(regs);
            if (Clock::rate_changes() != seen) {
                break;
            }
            uint32_t ran = now - last;
            if (now < last) {
                ran += period;   // restarted from zero at the compare
            }
            if (ran >= left) {
                return true;
            }
            left -= ran;
            last = now;
        }
        // The rate moved: the whole request again at the rate in force,
        // without the cap - it was judged at the entry, and 65535 us at 144
        // cycles is far from the product's 32 bits.
        seen = Clock::rate_changes();
        left = us * delay_rates<Clock>[Clock::rate_index()].cycles_per_us;
        period = stk_compare(regs) + 1u;
    }
}

/// The form a program calls, with the clock task's tag. A static clock's
/// factor is folded at compile time; a dynamic one that counts its rate's
/// changes - each family's DynamicClock does - is watched while the wait
/// runs; any other reads its table once. The answer is the file header's:
/// true when the time was served, false and no time spent on a refusal.
// clock-lint: the wait reads the rate in force at each call (a dynamic clock's rate index) and keeps nothing
template <typename Clock>
[[nodiscard]] bool delay_us(Clock clock, uint32_t us) {
    if constexpr (Clock::is_static) {
        return delay_us(delay_rate(clock_hz(clock)), us);
    } else if constexpr (RateChangesCounted<Clock>) {
        (void)clock;
        return delay_watched<Clock>(us, true);
    } else {
        (void)clock;
        return delay_us(delay_rates<Clock>[Clock::rate_index()], us);
    }
}

/// What a driver's init(clock) stores as its wait (util/delay_rate.hpp's
/// DelayBound, which says why): `serve` true is delay_us(clock, us), false
/// delay_admits(clock, us).
template <typename Clock>
[[nodiscard]] bool delay_bound(uint32_t us, bool serve) {
    if constexpr (Clock::is_static) {
        return delay_spin<StkRegs>(delay_rate(Clock::hz).cycles_per_us, us, serve);
    } else if constexpr (RateChangesCounted<Clock>) {
        return delay_watched<Clock>(us, serve);
    } else {
        return delay_spin<StkRegs>(delay_rates<Clock>[Clock::rate_index()].cycles_per_us, us, serve);
    }
}

/// Would delay_us(clock, us) serve `us` NOW? Every refusal it would answer
/// is judged and no time is spent. A driver asks it before it moves what
/// the wait is the setup of - a select, a pad - so that a wait that would
/// be refused refuses the work instead, nothing moved. The answer is the
/// state at the call: a wait asked after it can still be refused (a switch
/// begun in between), and the wait's own answer is the one that counts.
template <typename Clock>
[[nodiscard]] bool delay_admits(Clock, uint32_t us) {
    return delay_bound<Clock>(us, false);
}

} // namespace brio
