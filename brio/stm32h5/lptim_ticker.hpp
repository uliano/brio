/*
 * lptim_ticker.hpp
 *
 * The tickless kernel timebase of the STM32H5: kernel time counted on a
 * low-power timer clocked from the 32768 Hz LSE crystal, which keeps
 * counting through Stop (RM0481 48.5 table 542, 11.4.9) - so kernel time
 * never stands still and the loop's next deadline is placed in the
 * timer's compare register instead of being counted out in ticks.
 * `LptimTicker<cfg>` is what stm32h5/platform.hpp's `Stm32h5Platform<TB>`
 * takes to become tickless: it is `Tickless` (ticks, ticks_per_second,
 * arm_wake, park), and the platform's idle_until() calls arm_wake() and
 * park(). There is no periodic interrupt in such a program: the LPTIM
 * raises one at the deadline (CC1IF), one or two per lap of its 16-bit
 * counter to carry the high word (ARRM, every two seconds), and nothing
 * else. What a program gives up is one LPTIM and its vector:
 *
 *     using Tb = brio::LptimTicker<>;                  // LPTIM1 on the LSE, 1024 Hz
 *     using P = brio::Stm32h5Platform<Tb>;             // the kernel's platform
 *     extern "C" void LPTIM1_IRQHandler() { (void)Tb::isr(); }
 *     ...                                              // in main(), after the clock
 *     if (!Tb::init(clock)) {                          // no crystal: no kernel time
 *         brio::panic<P>(brio::PanicCode::assert_failed);
 *     }
 *     brio::Tenuto<P, ...>::run();                     // never returns
 *
 * Time events count ticks, so a program that writes its durations through
 * kernel/time.hpp's ticks_from_ms<P>() keeps them when it moves from the
 * SysTick timebase's 1000 ticks a second to this one's 1024; a duration
 * written as a raw tick count is 2.3 % shorter here.
 *
 * Who calls what. init() runs once in main(), after the clock task's
 * init() and before interrupts are enabled; it waits, bounded, for the
 * crystal and for the timer's write handshakes and returns false when the
 * program has no timebase. ticks(), millis(), secs() and now() may be
 * read from any context, inside a masked window too, under the one-second
 * rule at the end of this comment. arm_wake() and park() are the
 * platform's alone: the kernel loop calls them through idle_until() with
 * interrupts masked, and nothing in them waits - every "not yet" is a
 * declined turn, taken with interrupts back on. isr() is the vector's
 * body. The counters at the bottom are readbacks for a bench. No storage
 * changes hands.
 *
 * Written from RM0481 ch. 48 and ES0565, the surface being the Tickless
 * concept's (stm32h5/platform.hpp: arm_wake, park). Three facts of this
 * chip shape the engine:
 *  - no erratum restricts a flag clear on this LPTIM (ES0565 2.11), so the
 *    store path clears CMP1OK itself right before each write;
 *  - DIER is written with the timer ENABLED and acknowledged by DIEROK
 *    (48.7.9), once, at init: the two enables never change afterwards, so
 *    ES0565 2.11.3 (a DIER write clears the flag it touches) can only
 *    clear a flag at init, where nothing stands yet;
 *  - ARR must stay strictly above the compare (48.7.13), so the parked
 *    compare is 0xFFFE, not ARR - see rule 4.
 *
 * ## The counter runs at the crystal's rate; the tick is a shift
 *
 * The LPTIM counts the crystal undivided, 32768 counts a second, and the
 * kernel tick is that count shifted right: `shift` 5 gives 1024 ticks a
 * second, a power of two, so millis() is two shifts and a multiply and
 * exact (1000 ms per 1024 ticks, floor at every reading). Not the
 * prescaler: every latency of this block - the CCR1 write's landing, the
 * compare flag's one-count lag - is in counter clocks (48.4.11, 48.4.19),
 * so an undivided counter keeps them at tens of microseconds. The price
 * is a lap of two seconds.
 *
 * The LSI for a board without a crystal: DS14258 table 47 bounds it at
 * 29.76..33.6 kHz for a junction at -40..110 C (29.4 kHz is the floor to
 * 130 C), a rate no header can know, so `source = lsi` takes the rate the
 * program states in `lsi_hz`, and the directional rule decides what to
 * state: a tick is a tick, but N ticks of a clock faster than stated are
 * fewer real milliseconds than asked - early, which brio's time contract
 * forbids. So the default is the table's ceiling, 33600 (never early, up
 * to 13 % late on a slow part, 14 % at the 130 C floor), and a stated
 * rate must be a whole number of ticks a second (a multiple of 2^shift),
 * or the kernel would convert with a rate slower than the ticks run;
 * millis()/secs()/now() then divide instead of shifting.
 *
 * SysTick stays on, interrupt-less: cortexm/delay.hpp counts cycles on
 * SysTick's VAL and never needs its interrupt, so init() starts it as
 * cortexm/ticker.hpp's SysTickCounter and a program on this timebase
 * binds nothing to SysTick_Handler.
 *
 * ## The compare, and the rules its arming follows
 *
 * The wake is CCR1: CC1IF rises one counter clock after CNT equals CCR1
 * (48.4.19's note: "when the LPTIM_CCRx is set to 3 the CCxIF is set when
 * the LPTIM_CNT = 4"), on the same LSE edge ticks() reads - so a compare
 * at (the deadline's first count - 1) wakes at the deadline, never early.
 *
 *  1. One write in flight at a time (48.4.11): a store is issued only when
 *     the previous one's CMP1OK has risen; the flag is cleared right
 *     before each store, so its rising always belongs to the last store.
 *     A store still in flight answers false: the loop turns with
 *     interrupts on and asks again - no masked wait.
 *  2. The landing race has a floor: a compare must reach the register
 *     before the counter reaches it, and a write lands within three
 *     counter clocks (48.4.16 gives REPOK's path as four APB clocks plus
 *     three kernel clocks; CCR1's measured the same, test_stm32h5_lptim's
 *     letter b). So
 *     the first count of a deadline must be at least `min_counts_ahead`
 *     counts past the count `now` was read in; a nearer deadline is not
 *     slept for and the loop spins the few counts through.
 *  3. Before a Stop the store must have landed: whether a transfer in
 *     flight completes with the APB clock stopped is written nowhere in
 *     ch. 48, so with SLEEPDEEP set a store answers false until a turn
 *     finds CMP1OK up (the mirror below lets that turn through). In Sleep
 *     the APB runs and the store lands on its own. A store not landed
 *     `write_landing_counts` counts later is counted in write_timeouts()
 *     and slept on regardless.
 *  4. A deadline a lap or more away is not armed: the compare is parked
 *     and the lap's own ARRM re-evaluates. The parked compare is 0xFFFE,
 *     the highest value 48.7.13 allows below ARR = 0xFFFF; its CC1IF rises
 *     at CNT = 0xFFFF, one count before the ARRM of the wrap, so a lap
 *     with nothing armed costs two interrupts 30.5 us apart. A deadline whose
 *     compare would be 0xFFFF (its first count the wrap itself) is parked
 *     the same way: the wake comes one count early and the loop spins that
 *     count through (rule 2), never firing early. The register is
 *     mirrored: a deadline whose compare is already there stores nothing.
 *
 * ## ticks() inside a masked window
 *
 * The count is the high word (laps_, carried by the ARRM handler) over
 * the 16-bit CNT. With PRIMASK set the wrap happens but the handler does
 * not run, and ISR.ARRM standing with a low count says exactly that: one
 * lap more than laps_ knows. The read is bracketed (laps, ARRM, CNT,
 * ARRM, laps; retried unless both pairs agree). Precondition, the
 * program's to keep: no masked window longer than half a lap (one
 * second). CNT itself is two agreeing reads (48.4.14), retried without
 * bound. The tick wraps at 2^32 ticks, 48 days at 1024 Hz.
 */

#pragma once

#include <stdint.h>

#include <optional>

#include "stm32h5xx.h"

#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/ticker.hpp"
#include "util/timestamp.hpp"

#if defined(LPTIM1_BASE)

namespace brio {

/// The counter's clock: the crystal, or the LSI at a rate the program
/// states.
enum class LptimTickerSource : uint8_t { lse, lsi };

/// Which LPTIM, which clock, how far the count is shifted to make the
/// tick. Default: LPTIM1 on the LSE, shift 5, 1024 ticks a second.
struct LptimTickerConfig {
    uint8_t instance = 1;
    uint8_t shift = 5;
    LptimTickerSource source = LptimTickerSource::lse;
    uint32_t lsi_hz = 33'600;
};

constexpr uint32_t lptim_ticker_count_hz(const LptimTickerConfig& c) {
    return c.source == LptimTickerSource::lse ? 32'768u : c.lsi_hz;
}
constexpr uint32_t lptim_ticker_hz(const LptimTickerConfig& c) {
    return c.shift < 32u ? lptim_ticker_count_hz(c) >> c.shift : 0u;
}
/// An instance with a compare channel that exists on this part, a shift
/// leaving at least 32 ticks a second, and a stated LSI rate inside table
/// 47's band and a whole number of ticks a second.
constexpr bool lptim_ticker_config_valid(const LptimTickerConfig& c) {
    if (!lptim_known || !lptim_present(c.instance) || c.shift >= 16u || lptim_ticker_hz(c) < 32u) return false;
    if (c.source == LptimTickerSource::lsi) {
        return c.lsi_hz >= 29'760u && c.lsi_hz <= 33'600u && c.lsi_hz % (1u << c.shift) == 0u;
    }
    return true;
}

template <LptimTickerConfig cfg = LptimTickerConfig{}>
class LptimTicker {
    static_assert(lptim_ticker_config_valid(cfg),
                  "brio LptimTicker: the LPTIM instance must exist on this part (and its manual be read), "
                  "the shift must leave at least 32 ticks a second, and a stated LSI rate must sit inside "
                  "DS14258 table 47's 29.76..33.6 kHz and be a multiple of 2^shift (a whole number of ticks "
                  "a second)");

public:
    LptimTicker() = delete;

    using L = Lptim<cfg.instance>;

    static constexpr LptimTickerSource source = cfg.source;
    static constexpr bool on_crystal = source == LptimTickerSource::lse;
    static constexpr uint32_t count_hz = lptim_ticker_count_hz(cfg);
    static constexpr uint8_t shift = cfg.shift;
    static constexpr uint32_t ticks_per_second = lptim_ticker_hz(cfg);
    static constexpr uint32_t counts_per_tick = 1u << shift;

    static constexpr uint32_t lap_counts = 0x10000u;
    static constexpr uint32_t lap_ticks = lap_counts >> shift;

    /// Rule 2's floor, in counts past the count `now` was read in: a CCR1
    /// write lands within three counter clocks (measured: 22883 HCLK cycles
    /// at 250 MHz, 2.999 LSE periods, test_stm32h5_lptim's letter b), one
    /// more for the phase of the read, two of margin.
    static constexpr uint32_t min_counts_ahead = 6;
    /// Rule 3's bound: a store not landed this many counts after it was
    /// issued (about 1 ms) is counted and slept on regardless.
    static constexpr uint16_t write_landing_counts = 32;
    /// Rule 4's parking place: the highest compare below ARR = 0xFFFF.
    static constexpr uint16_t parked_cmp = 0xFFFE;

    static constexpr IRQn_Type irq() { return L::irq(); }

    /**
     * Bring the timebase up: the LSE (RCC_BDCR through PWR_DBPCR.DBP, the
     * drive left as it is if it already runs; nothing else of the backup
     * domain is touched) or the LSI, the LPTIM on it undivided as a
     * free-running counter with ARRM and CC1IF enabled, the compare
     * parked, the wake line and the NVIC line open, the counter started -
     * and SysTick as the interrupt-less counter delay_us reads. Once, from
     * main(), after the clock init, before interrupts are enabled; waits,
     * bounded, for the oscillator (3 s for a crystal, DS14258's tSU(LSE) at
     * its medium-high drive is about 2 s) and for each register write to
     * land. False = no oscillator, or a step refused: no timebase. Under a
     * DynamicClock the oscillator's wait is counted at the pack's fastest
     * rate, and the counter delay_us reads is SysTickCounter, a user the
     * clock must list.
     */
    // clock-lint: the rate bounds the oscillator's wait alone, counted at the
    // fastest rate of a DynamicClock's pack (clock_fastest_hz); the LPTIM runs
    // on the LSE or the LSI, and SysTickCounter::start() asserts its clock_follows
    template <typename C>
    static bool init(C clock) {
        if constexpr (on_crystal) {
            (void)Rcc::lse_enable(LseDrive::medium_high);   // false only when it runs at another drive
            if (!wait_oscillator([] { return Rcc::lse_ready(); }, clock)) {
                return false;
            }
        } else {
            RCC->BDCR = RCC->BDCR | RCC_BDCR_LSION;
            if (!wait_oscillator([] { return (RCC->BDCR & RCC_BDCR_LSIRDY) != 0u; }, clock)) {
                return false;
            }
        }
        L::init();
        L::kernel_clock(on_crystal ? LptimClock::lse : LptimClock::lsi);
        laps_ = 0;
        write_pending_ = false;
        floor_declines_ = 0;
        in_flight_declines_ = 0;
        stores_ = 0;
        write_timeouts_ = 0;
        stop_waits_ = 0;
        // Channel 1 a compare with its output off: CC1IF rises on the match
        // whatever CC1E says (48.4.17: the comparator is the output stage's
        // input, the enable its last gate).
        if (!lptim_bring_up<L>({.prescaler = LptimPrescaler::div1}, LptimFlag::arrm | LptimFlag::cc1, 0xFFFFu,
                               LptimChannelConfig{.capture = false, .enable = false})) {
            return false;
        }
        // Parked BEFORE the counter starts: CCR1 comes out of reset at 0.
        if (!L::set_compare(0, parked_cmp) || !L::wait_cmp_ok(0)) {
            return false;
        }
        cmp_reg_ = parked_cmp;
        L::clear_flags(LptimFlag::all);
        if (!L::wake_line(true)) {
            return false;
        }
        Nvic::clear_pending(irq());
        Nvic::enable(irq());
        if (!L::start_continuous()) {
            return false;
        }
        return SysTickCounter::start(clock);
    }

    /// The 32-bit COUNT (32768 a second, wraps in 36 hours), exact with
    /// interrupts masked.
    static uint32_t count() {
        uint32_t hi;
        uint16_t lo;
        read_pair(hi, lo);
        return (hi << 16) | lo;
    }

    /// The kernel tick: the count shifted, wrapping at 2^32 ticks.
    static uint32_t ticks() {
        uint32_t hi;
        uint16_t lo;
        read_pair(hi, lo);
        return tick_of(hi, lo);
    }

    /// floor(ticks * 1000 / tps): two shifts on the crystal, two divisions
    /// on the LSI (whole seconds first, no overflow).
    static uint32_t millis() {
        const uint32_t t = ticks();
        if constexpr (on_crystal) {
            return (t >> tick_shift) * 1000u + (((t & (ticks_per_second - 1u)) * 1000u) >> tick_shift);
        } else {
            return (t / ticks_per_second) * 1000u + ((t % ticks_per_second) * 1000u) / ticks_per_second;
        }
    }
    static uint32_t secs() {
        if constexpr (on_crystal) {
            return ticks() >> tick_shift;
        } else {
            return ticks() / ticks_per_second;
        }
    }
    /// TimeStamp from ONE reading.
    static void now(TimeStamp& out) {
        const uint32_t t = ticks();
        if constexpr (on_crystal) {
            out.seconds = t >> tick_shift;
            out.millis = static_cast<uint16_t>(((t & (ticks_per_second - 1u)) * 1000u) >> tick_shift);
        } else {
            out.seconds = t / ticks_per_second;
            out.millis = static_cast<uint16_t>(((t % ticks_per_second) * 1000u) / ticks_per_second);
        }
    }

    /**
     * Place the wake for `deadline` (absolute tick, after `now`, this
     * timebase's reading a moment ago), by the rules of the header. Called
     * masked by Stm32h5Platform::idle_until() and by nothing else; never
     * waits. True: sleep. False: do not sleep this turn.
     */
    static bool arm_wake(uint32_t now, uint32_t deadline) {
        (void)now;   // re-read: a tick edge may have passed since
        uint32_t hi;
        uint16_t lo;
        read_pair(hi, lo);
        const uint32_t c = (hi << 16) | lo;
        const int32_t distance = static_cast<int32_t>(deadline - tick_of(hi, lo));
        if (distance <= 0) {
            return false;   // due: the loop's next turn fires it
        }
        if (static_cast<uint32_t>(distance) >= lap_ticks - 1u) {
            return store(parked_cmp);   // rule 4
        }
        // The count where the tick becomes `deadline`, the compare one below.
        const uint32_t target = (c & ~(counts_per_tick - 1u)) + (static_cast<uint32_t>(distance) << shift);
        if (target - c < min_counts_ahead) {
            floor_declines_ = floor_declines_ + 1u;
            return false;   // rule 2
        }
        uint16_t cmp = static_cast<uint16_t>(target - 1u);
        if (cmp == 0xFFFFu) {
            // CCR1 = ARR is not allowed (48.7.13): parked one count lower,
            // the wake one count early, the loop spins the count (rule 4).
            cmp = parked_cmp;
        }
        return store(cmp);
    }

    /// Nothing armed: the compare parked (rule 4). Same answer as arm_wake.
    static bool park() { return store(parked_cmp); }

    /**
     * The ISR body, bound by the program to the LPTIM's vector: the
     * resource's clear of what is enabled and set, and the lap carry.
     * Returns what was served.
     */
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t served = L::isr();
        if ((served & LptimFlag::arrm) != 0u) {
            laps_ = laps_ + 1u;
        }
        return served;
    }

    // ---- readbacks, for the bench ------------------------------------------------
    static uint32_t laps() { return read_laps(); }
    static uint16_t cmp_reg() { return cmp_reg_; }
    static bool write_pending() { return write_pending_; }
    /// Arms declined because the deadline was too near to place (rule 2).
    static uint32_t floor_declines() { return floor_declines_; }
    /// Arms declined because the previous store had not landed (rule 1).
    static uint32_t in_flight_declines() { return in_flight_declines_; }
    static uint32_t stores() { return stores_; }
    static uint32_t write_timeouts() { return write_timeouts_; }
    static uint32_t stop_waits() { return stop_waits_; }

private:
    static constexpr uint8_t tick_shift = static_cast<uint8_t>(15u - shift);

    template <typename F, typename C>
    static bool wait_oscillator(F ready, C) {
        // 3 s on the core clock, counted by the CPU's own loop: a few
        // cycles a turn, so hz / 4 turns are at least a second at rate hz
        // and longer at any slower one - a DynamicClock's count is its
        // fastest rate's.
        for (uint32_t s = 0; s < 3u; ++s) {
            for (uint32_t i = 0; i < clock_fastest_hz<C>() / 4u; ++i) {
                if (ready()) {
                    return true;
                }
            }
        }
        return ready();
    }

    /// The one store path (rules 1 and 3, the mirror). Never waits.
    static bool store(uint16_t cmp) {
        const bool stop = (SCB->SCR & SCB_SCR_SLEEPDEEP_Msk) != 0u;
        if (cmp == cmp_reg_) {
            if (stop && write_pending_ && !L::cmp_ok(0)) {
                if (static_cast<uint16_t>(L::count_raw() - stored_at_) < write_landing_counts) {
                    return false;   // rule 3: in flight before a Stop
                }
                write_timeouts_ = write_timeouts_ + 1u;
                write_pending_ = false;
            }
            return true;
        }
        if (write_pending_) {
            if (!L::cmp_ok(0)) {
                in_flight_declines_ = in_flight_declines_ + 1u;
                return false;   // rule 1
            }
            write_pending_ = false;
        }
        L::clear_flags(LptimFlag::cmp1ok);
        (void)L::set_compare(0, cmp);
        stored_at_ = L::count_raw();
        cmp_reg_ = cmp;
        write_pending_ = true;
        stores_ = stores_ + 1u;
        if (stop) {
            stop_waits_ = stop_waits_ + 1u;
            return false;   // rule 3: the next turn finds it landed
        }
        return true;
    }

    static uint32_t read_laps() { return *const_cast<const volatile uint32_t*>(&laps_); }

    /// laps, ARRM, CNT, ARRM, laps - retried unless both pairs agree - with
    /// the pending-ARRM correction folded into `hi`.
    static void read_pair(uint32_t& hi, uint16_t& lo) {
        for (;;) {
            const uint32_t hi0 = read_laps();
            const bool wrapped0 = (L::status() & LptimFlag::arrm) != 0u;
            const uint16_t l = count_agreed();
            const bool wrapped1 = (L::status() & LptimFlag::arrm) != 0u;
            const uint32_t hi1 = read_laps();
            if (hi0 != hi1 || wrapped0 != wrapped1) {
                continue;
            }
            hi = (wrapped0 && l < 0x8000u) ? hi0 + 1u : hi0;
            lo = l;
            return;
        }
    }
    static uint32_t tick_of(uint32_t hi, uint16_t lo) {
        return (hi << (16u - shift)) | (static_cast<uint32_t>(lo) >> shift);
    }
    static uint16_t count_agreed() {
        for (;;) {
            const std::optional<uint16_t> v = L::count();
            if (v.has_value()) {
                return *v;
            }
        }
    }

    static inline uint32_t laps_ = 0;
    static inline bool write_pending_ = false;
    static inline uint16_t stored_at_ = 0;
    static inline uint16_t cmp_reg_ = parked_cmp;
    static inline uint32_t floor_declines_ = 0;
    static inline uint32_t in_flight_declines_ = 0;
    static inline uint32_t stores_ = 0;
    static inline uint32_t write_timeouts_ = 0;
    static inline uint32_t stop_waits_ = 0;
};

} // namespace brio

#endif // LPTIM1_BASE
