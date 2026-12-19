/*
 * clock.hpp
 *
 * The main clock of the CH32X035: where HCLK comes from and what its rate
 * is, as one compile-time truth every driver of this stratum derives from
 * (docs/design/clock.md; no F_CPU here either). A program names its rate
 * as a type, brings the chip to it first thing in main(), and hands the
 * type's tag to every driver it initializes:
 *
 *     using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
 *     constexpr SysClock clock;
 *     SysClock::init();                // first thing in main()
 *     Serial::init(clock, 115200);     // drivers ask the tag
 *
 * Who calls what: Clock::init() is a setup verb, main() before any
 * driver's init(), because a driver computes its divisors from the rate
 * the type claims and nothing reads the hardware - a driver initialized
 * on a chip still at its 8 MHz reset rate with a 48 MHz type runs six
 * times too slowly, and nothing refuses it; init() waits, bounded, for
 * the oscillator's ready flag. DynamicClock's set<hz>(), set(hz),
 * prepare(), commit() and abandon() are main-context verbs that wait for
 * nothing: they ask every listed user (one with work in flight answers
 * busy and nothing moves), move the divider, then tell each one in turn.
 * restore() is a sleep site's, and no sleep site exists in this stratum
 * yet. Rcc's verbs are plain register accesses,
 * read-modify-writes of a shared register with no guard of their own:
 * a driver opens its gate from its init(), main context, and a program
 * that touches a gate from an interrupt handler masks the other side.
 *
 * The tree, in one paragraph (RM 3.3). There is one root: the 48 MHz
 * internal RC (HSI), on out of reset, factory-calibrated through HSICAL
 * and nudged by a five-bit HSITRIM. There is no PLL, no crystal
 * oscillator, no low-speed RC and no clock switch: SYSCLK is the HSI, and
 * HCLK is SYSCLK divided by HPRE - whose reset value is /6, which is why
 * the chip wakes up at 8 MHz. There is no peripheral-bus prescaler
 * either: every block, the four USARTs included, runs at HCLK (14.3), so
 * `pclk_hz` is `hz`. The auto-wakeup's and the independent watchdog's
 * clock is the HSI divided by 1024, some 47 kHz, and the USB blocks take
 * their 48 MHz straight from the HSI - neither is a rate this file sets.
 *
 * What init() orders. The HSI is asked for (it is on out of reset, and a
 * program that stopped it wants it back), then the flash's wait states
 * are raised to what the faster of the two rates needs, then HPRE, then
 * the wait states are set to the new rate's (RM 20.3.1: 0 waits to 12
 * MHz, 1 to 24, 2 to 48). WCH's own clock setup does the same with two
 * waits as the ceiling (system_ch32x035.c in the EVT, read as the
 * vendor's sequence and not copied).
 *
 * One note this file does not act on. RM 3.4.2 closes HPRE's description
 * with "when the prescaler factor of the HB clock source is greater than
 * 1, the prefetch buffer must be turned on" - and no register of this
 * manual has a prefetch-buffer bit: FLASH_ACTLR holds LATENCY alone
 * (20.3.1), and the vendor's clock setup divides HCLK without touching
 * anything else. The sentence is recorded (docs/ch32x035/clock.md), and
 * what a divided HCLK does is the clock suite's measurement.
 *
 * The resource under the tasks. `Rcc` is the block itself: the HSI and
 * its trim, the divider as it stands, the MCO output, the reset flags
 * RCC_RSTSCKR holds, and the per-peripheral clock enables and resets on
 * the three buses. Every configuring driver of the stratum opens its own
 * enable through it.
 *
 * The runtime regime. `DynamicClock<Boot, Users...>` is the CH32V00x's
 * shape, and the simplest there is: one root, one divider, and
 * set<hz>() / set(hz) that name the new rate, ask the users, move the
 * divider - with the flash wait states raised before a rise and lowered
 * after a fall - and then tell the users, in list order. The
 * discrete-rate surface (rate_count, rate_hz, rate_index) is what a delay
 * table indexes by.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "ch32x035/device.hpp"
#include "ch32x035/pin.hpp"
#include "util/clock.hpp"

namespace brio {

/// Where SYSCLK comes from: the HSI, and nothing else on this series.
enum class ClockSource : uint8_t {
    internal,   ///< HSI, the 48 MHz internal RC
};

inline constexpr uint32_t sysclk_max_hz = 48'000'000UL;

/// RM 3.4.2, HPRE[3:0]: codes 0..7 divide by 1..8, codes 8..15 divide by
/// 2, 4, 8, 16, 32, 64, 128, 256. The two halves overlap on 2, 4 and 8;
/// hpre_for() below picks the low code there, so a divider has one
/// spelling.
constexpr uint32_t hpre_divider(uint8_t code) {
    return code < 8u ? static_cast<uint32_t>(code) + 1u
                     : 2UL << (code - 8u);
}

/// The HPRE code that divides `src_hz` to exactly `hz`, or 0xFF when no
/// divider does.
constexpr uint8_t hpre_for(uint32_t src_hz, uint32_t hz) {
    for (uint8_t code = 0; code < 16u; ++code) {
        const uint32_t div = hpre_divider(code);
        if (hz != 0u && src_hz / div == hz && src_hz % div == 0u) {
            return code;
        }
    }
    return 0xFF;
}

/// How long the HSI may take before a verb gives up. Bounded spins, not
/// while(1): a boot that cannot reach its rate must return and let the
/// program say so (the datasheet's table 3-9 gives the HSI 3.5 us).
inline constexpr uint32_t clock_timeout_turns = 100'000UL;

/// Which bus a peripheral's enable and reset bits sit on (RM 3.4.3..3.4.9).
enum class Bus : uint8_t { hb, pb2, pb1 };

/// What the clock output carries (RM 3.4.2, MCO[2:0]): SYSCLK or the HSI,
/// and every other code no clock at all.
enum class McoSource : uint8_t { none = 0, sysclk = 4, hsi = 5 };

/**
 * The RCC block, monostate: the root, the divider, the output, the reset
 * flags and the peripheral gates. Verbs read and write the registers as
 * they stand; the policy - which rate - is the task's below.
 */
struct Rcc {
    Rcc() = delete;

    // ---- the peripheral gates --------------------------------------------
    static void enable(Bus bus, uint32_t mask) {
        switch (bus) {
            case Bus::hb:  rcc()->AHBPCENR |= mask; break;
            case Bus::pb2: rcc()->APB2PCENR |= mask; break;
            case Bus::pb1: rcc()->APB1PCENR |= mask; break;
        }
    }

    static void disable(Bus bus, uint32_t mask) {
        switch (bus) {
            case Bus::hb:  rcc()->AHBPCENR &= ~mask; break;
            case Bus::pb2: rcc()->APB2PCENR &= ~mask; break;
            case Bus::pb1: rcc()->APB1PCENR &= ~mask; break;
        }
    }

    static bool enabled(Bus bus, uint32_t mask) {
        switch (bus) {
            case Bus::hb:  return (rcc()->AHBPCENR & mask) == mask;
            case Bus::pb2: return (rcc()->APB2PCENR & mask) == mask;
            case Bus::pb1: return (rcc()->APB1PCENR & mask) == mask;
        }
        return false;
    }

    /// Pulse a peripheral's reset line: held, then released, which is how
    /// a driver puts its block back to its reset state without touching
    /// anyone else's. On the HB bus the mask is RCC_AHBRSTR's, whose bits
    /// are the USBFS's, the PIOC's and the USB PD's alone (3.4.9). The
    /// power controller's line is refused (false, nothing written): a
    /// pulse on PWRRST left a CH32X035F8U6 unreachable by its debug port
    /// until its supply was cycled - observed once, with the pulse the
    /// last thing the program did before its console went silent, and not
    /// measured again on purpose, because the way back is a hand on the
    /// board (docs/ch32x035/clock.md).
    static bool reset(Bus bus, uint32_t mask) {
        if (bus == Bus::pb1 && (mask & rcc_pb1_pwr) != 0u) {
            return false;
        }
        switch (bus) {
            case Bus::hb:  rcc()->AHBRSTR |= mask;   rcc()->AHBRSTR &= ~mask;   break;
            case Bus::pb2: rcc()->APB2PRSTR |= mask; rcc()->APB2PRSTR &= ~mask; break;
            case Bus::pb1: rcc()->APB1PRSTR |= mask; rcc()->APB1PRSTR &= ~mask; break;
        }
        return true;
    }

    // ---- the root ----------------------------------------------------------
    static bool hsi_on() { return (rcc()->CTLR & rcc_hsion) != 0u; }
    static bool hsi_ready() { return (rcc()->CTLR & rcc_hsirdy) != 0u; }

    /// Start the HSI and wait a bounded time for HSIRDY. It is on out of
    /// reset, so this is usually a readback - but a program that stopped
    /// it must be able to get it back: it is the only root there is.
    static bool hsi_start() {
        rcc()->CTLR |= rcc_hsion;
        for (uint32_t i = 0; i < clock_timeout_turns; ++i) {
            if ((rcc()->CTLR & rcc_hsirdy) != 0u) {
                return true;
            }
        }
        return false;
    }

    /// The HSI's user trim, five bits around a centre of 16, added to the
    /// factory calibration (3.4.1: "about 110 kHz per step").
    static void hsi_trim(uint8_t trim) {
        rcc()->CTLR = (rcc()->CTLR & ~rcc_hsitrim_mask) |
                      ((static_cast<uint32_t>(trim) & 0x1Fu) << 3);
    }
    static uint8_t hsi_trim() {
        return static_cast<uint8_t>((rcc()->CTLR & rcc_hsitrim_mask) >> 3);
    }
    /// The factory calibration the hardware loaded at reset (read-only).
    static uint8_t hsi_calibration() {
        return static_cast<uint8_t>((rcc()->CTLR & rcc_hsical_mask) >> 8);
    }

    // ---- the divider as it stands -----------------------------------------
    static uint8_t hpre_code() {
        return static_cast<uint8_t>((rcc()->CFGR0 & rcc_hpre_mask) >> rcc_hpre_shift);
    }
    static void hpre(uint8_t code) {
        rcc()->CFGR0 = (rcc()->CFGR0 & ~rcc_hpre_mask) |
                       (static_cast<uint32_t>(code & 0xFu) << rcc_hpre_shift);
    }
    /// HCLK as the registers say it is: the HSI through the current HPRE.
    static uint32_t hclk_hz() { return hsi_hz / hpre_divider(hpre_code()); }

    // ---- the clock output --------------------------------------------------
    /// The clock output's SOURCE. The pad is the caller's (Mco below
    /// claims it): this verb only says what the multiplexer carries.
    static void mco(McoSource src) {
        rcc()->CFGR0 = (rcc()->CFGR0 & ~rcc_mco_mask) |
                       (static_cast<uint32_t>(src) << rcc_mco_shift);
    }
    static McoSource mco() {
        const uint32_t code = (rcc()->CFGR0 & rcc_mco_mask) >> rcc_mco_shift;
        return code == 4u ? McoSource::sysclk : code == 5u ? McoSource::hsi : McoSource::none;
    }

    // ---- the reset flags (RCC_RSTSCKR, 3.4.8) -------------------------------
    /// The reset causes as they accumulate: every flag a reset raised since
    /// the last clear - PORRSTF among them after a power-on, and PINRSTF
    /// too if table 3-1's reset value and not 3.4.8's bit table is the
    /// silicon's (device.hpp). The bits are the rcc_*rstf constants of
    /// device.hpp.
    static uint32_t reset_flags() { return rcc()->RSTSCKR & rcc_reset_flags; }

    /// RMVF: clear the flags, then clear RMVF itself. On this silicon the
    /// bit is a level and not a pulse (measured on a CH32X035F8U6: written
    /// 1 it reads back 1, where the CH32V203's clears itself), and a
    /// standing RMVF would clear the next reset's flags before the boot
    /// read them. What the clear leaves is what the next reset raises.
    static void clear_reset_flags() {
        rcc()->RSTSCKR = rcc()->RSTSCKR | rcc_rmvf;
        rcc()->RSTSCKR = rcc()->RSTSCKR & ~rcc_rmvf;
    }
};

/**
 * The clock output on PB9 as a task: the pad claimed and the multiplexer
 * set in one verb, so a program cannot half-do it.
 *
 *   brio::Mco::init(brio::McoSource::hsi);      // the RC on the pad
 *   brio::Mco::off();                           // the pad released
 *
 * The pad is a part fact: PB9 is bonded on the LQFP64M, the LQFP48 and the
 * two 28-pin packages and on none of the 20-pin ones, so `has_pad` says
 * which and init() answers false on a package without it rather than
 * refusing to compile - the multiplexer still exists there and
 * `Rcc::mco()` still writes it. The pad is named through its port and not
 * as Pin<'B', 9>, because a Pin naming a pad is formed where it is
 * written, and this header compiles on every part.
 */
struct Mco {
    Mco() = delete;

    /// Whether this package brings the output pad out at all.
    static constexpr bool has_pad = (device::port_pins('B') & (1UL << 9)) != 0u;

    /// Claim the pad and put `src` on it. False, and nothing done, on a
    /// package with no such pad.
    static bool init(McoSource src) {
        if constexpr (!has_pad) {
            (void)src;
            return false;
        } else {
            Port<'B'>::configure(9, pin_nibble_alternate);
            Rcc::mco(src);
            return true;
        }
    }

    /// Stop driving: the multiplexer to no clock, the pad back to a
    /// floating input.
    static void off() {
        Rcc::mco(McoSource::none);
        if constexpr (has_pad) {
            Port<'B'>::configure(9, pin_nibble_floating);
        }
    }

    static McoSource source() { return Rcc::mco(); }
};

/**
 * The static main clock: `hz` is the one compile-time truth about HCLK.
 *
 *   using SysClock = brio::Clock<brio::ClockSource::internal, 48'000'000>;
 *   constexpr SysClock clock;
 *   SysClock::init();                // first thing in main()
 *   Serial::init(clock, 115200);     // drivers ask the tag
 *
 * `Clock<ClockSource::internal, 8'000'000>` is the reset clock named out
 * loud; any rate that is 48 MHz divided by an HPRE divider exactly is
 * legal, and one that is not is a compile error, never a rounded one.
 */
template <ClockSource src, uint32_t target_hz>
struct Clock {
    static constexpr ClockSource source = src;
    static constexpr uint32_t hz = target_hz;        ///< HCLK
    static constexpr uint32_t pclk_hz = target_hz;   ///< every bus runs at HCLK here
    static constexpr bool is_static = true;

    /// SYSCLK before HPRE: the HSI, always.
    static constexpr uint32_t sysclk_hz = hsi_hz;
    static constexpr uint8_t hpre_code = hpre_for(sysclk_hz, target_hz);

    static_assert(src == ClockSource::internal,
                  "brio Clock: the CH32X035 has one root, the 48 MHz HSI");
    static_assert(hpre_code != 0xFF,
                  "brio Clock: this rate is not the 48 MHz HSI divided by an HPRE divider "
                  "(1..8, then 16, 32, 64, 128, 256) - the CH32X035 has no PLL and no crystal");
    static_assert(target_hz <= sysclk_max_hz, "HCLK must not exceed 48 MHz");

    /**
     * Take the clock to `hz`: the first call of main(), before any
     * driver's init() (the file header). Waits, bounded, for the HSI's
     * ready flag; returns false, the tree untouched, if it never comes -
     * the caller decides what to say about a boot that stayed on the
     * reset clock.
     */
    static bool init() {
        if (!Rcc::hsi_start()) {
            return false;
        }
        // The wait states the faster of the two rates needs, BEFORE the
        // divider moves - then the new rate's own, after it. At boot the
        // core runs at the reset rate (8 MHz, zero waits), and init() is
        // also restore(), which runs from whatever rate the program was
        // left at.
        const uint32_t now_hz = Rcc::hclk_hz();
        const uint32_t high = now_hz > target_hz ? now_hz : target_hz;
        flash_ctl()->ACTLR = flash_latency_for(high);
        Rcc::hpre(hpre_code);
        flash_ctl()->ACTLR = flash_latency_for(target_hz);
        return true;
    }

    /// After a Stop or a Standby the HSI is SYSCLK again (RM 2.3.3, 2.3.4)
    /// and the tree is put back by running init() again, which is what a
    /// sleep site would call on its way out.
    static bool restore() { return init(); }
};

/**
 * The runtime regime. Boot is a static Clock<...> naming the root and
 * its undivided rate; the dynamic set is that rate over the sixteen HPRE
 * codes (the app speaks Hz - the code that produces it is this silicon's
 * detail, resolved by hpre_for). Users are the drivers whose divisors
 * follow HCLK, each a ClockUser (util/clock.hpp: serves, prepare,
 * commit), checked by the concept where the list is written. Their
 * serves() is checked for the rate a set<hz>() names, at compile time,
 * and for any other at prepare(): the set is implied by the divider
 * rather than chosen, so a user that cannot serve its slowest rungs (the
 * tick at a period under a count) refuses those rungs, not the type.
 *
 * A switch asks, then tells (docs/design/clock.md): prepare(hz) asks
 * every user whether it may move now and answers ready, busy or cannot,
 * waiting for nothing; commit() moves the divider - the flash wait states
 * raised before a rise and lowered after a fall, so the array is never
 * read with fewer waits than its rate needs - and then tells every user
 * the rate reached, in list order; abandon() drops a prepared switch.
 * set(hz) is the three in one call and answers RateChange: done, busy (a
 * user had work in flight - a byte in a transmitter, a transfer - and
 * nothing moved: ask again later), refused (no divider reaches the rate
 * from the 48 MHz HSI, a user cannot follow it, or the switch is not the
 * caller's: below), or failed (never, on this family: the divider always
 * takes). Main context only: main(), or an active object's handler; a
 * driver that takes this clock's tag and is not among the Users is
 * refused where it is initialized (its init()'s static_assert).
 *
 * The three situations (util/clock.hpp's ClockState): `boot`, the reset value, where
 * the clock starts at init() or init(hz) and no program code switches it
 * (the unkeyed switch is private: the library's own, refused from
 * `running` on); `running`, from run_begins() on - the call the kernel
 * makes as run() begins where the program declares this clock in its
 * platform type - where the keyed set(RateKey, hz), the power manager's
 * clock round (util/power.hpp), is the one switch. The third,
 * `failed`, never arises here: the series has no crystal oscillator and
 * no clock security system.
 *
 *   using Boot = brio::Clock<brio::ClockSource::internal, 48'000'000>;
 *   using SysClock = brio::DynamicClock<Boot, brio::Ticker, Serial>;
 *   constexpr SysClock clock;
 *   SysClock::init();                 // Boot's init: 48 MHz
 *   // or SysClock::init<6'000'000>(): start at another rate of the set
 *   ...
 *   // during run(), the one switch: a clock round, through the power
 *   // manager the platform type declares the clock for (util/power.hpp)
 *   brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::reply_to<Me, brio::RateOutcome>()});
 */
template <typename Boot, ClockUser... Users>
struct DynamicClock {
    /// A rate is its hertz figure here: the ladder's rungs that share one
    /// are one divider (util/power.hpp's RateRequested names the rate).
    static constexpr bool hz_names_rate = true;
    static constexpr ClockSource source = Boot::source;
    static constexpr uint32_t source_hz = Boot::sysclk_hz;
    static constexpr bool is_static = false;
    static_assert(Boot::hpre_code == 0,
                  "DynamicClock: give Boot the root's undivided rate (HPRE 1); the "
                  "divider is what set() changes");

    static uint32_t hz() { return hz_; }
    /// Every bus runs at HCLK on this series.
    static uint32_t pclk_hz() { return hz_; }

    /// The discrete-rate surface: this clock only ever runs at source_hz
    /// divided by one of the sixteen HPRE codes, so per-rate arithmetic
    /// can be expanded per index at compile time, and the one runtime
    /// fact is WHICH code is current. (Three rates have two codes; the
    /// low one is the spelling hpre_for() picks.)
    static constexpr uint8_t rate_count = 16;
    static constexpr uint32_t rate_hz(uint8_t i) { return source_hz / hpre_divider(i); }
    static uint8_t rate_index() { return idx_; }
    /// How many times the rate record - hz() and rate_index() - has been
    /// written since reset, wrapping at 2^32. A busy-wait in progress
    /// (qingke/delay.hpp) compares it at each poll, because under the
    /// preemptive kernel a clock round of a higher-priority dispatch runs
    /// under a lower one's wait; when it moved, the wait starts again at
    /// the rate then in force. Any context; one load.
    [[gnu::always_inline]] static uint32_t rate_changes() { return changes_; }
    /// Whether the rate record names the rate the silicon runs: false from
    /// the first store to the return of init(), restore() and a switch -
    /// the divider moves before the record, and init() and restore() pass
    /// through HPRE 1, up to 256 times the rate of the record. A busy-wait
    /// (qingke/delay.hpp) refuses to begin while it is false. A Stop's or a
    /// Standby's wake is no such window: it leaves SYSCLK on the HSI, the
    /// one root there is, over a divider that is a register and keeps its
    /// value (RM 2.3.3, 2.3.4). Any context; one load.
    [[gnu::always_inline]] static bool rate_settled() { return !switching_; }
    /// A switch is in progress: init(), restore() or commit(), from its
    /// first store to its return.
    static bool switching() { return switching_; }

    /// Is U one of the users this clock lists? Drivers assert this in
    /// init(clock) (clock_follows).
    template <typename U>
    static constexpr bool lists = (std::same_as<U, Users> || ...);

    /// Boot's init(): the root at its undivided rate, HPRE 1, rate index
    /// 0. Its answer is Boot::init()'s; called once in main() as
    /// Clock::init() is.
    static bool init() {
        const SwitchWindow window;   // unsettled to the return (rate_settled())
        const bool ok = Boot::init();
        hz_ = Boot::hz;
        idx_ = 0;
        changes_ = changes_ + 1u;
        return ok;
    }

    /// Start at `hz`, a rate of the set, instead of the boot rate: the
    /// boot's own act - starting at a rate is not a change, so nobody is
    /// asked or told (call it before any user's init(), as init()). False
    /// when `hz` is not a rate of the set, or as init()'s false, and false
    /// with nothing done once the kernel runs (the clock's `running`
    /// state) or after a crystal's failure. The
    /// template form refuses a rate the set has not got at compile time.
    /// After this, a rate changes only through the power manager's clock
    /// round (util/power.hpp's RateRequested): this clock has no other
    /// public switch.
    static bool init(uint32_t hz) {
        if (state() != ClockState::boot) {
            return false;   // not a boot any more: the rate changes through the manager's round
        }
        const uint8_t code = hpre_for(source_hz, hz);
        if (code == 0xFF) {
            return false;
        }
        const SwitchWindow window;
        const bool ok = init();
        apply(code);
        return ok;
    }
    template <uint32_t hz>
    static bool init() {
        static_assert(can_run_at(hz), "DynamicClock: this rate is not the root divided by an HPRE divider");
        return init(hz);
    }

    /// The verb a sleep site calls after a Stop or a Standby, as on every
    /// family: the root's init, then the current rate's divider and wait
    /// states again, the users told nothing. A wake of this part is on the
    /// HSI, its one root, with the registers kept (RM 2.3.3, 2.3.4), so the
    /// rate it finds is the rate on record.
    static bool restore() {
        if (switching_) {
            return true;   // under a switch in progress: the switch's own rate is on its way
        }
        const SwitchWindow window;
        const bool ok = Boot::init();
        Rcc::hpre(idx_);
        flash_ctl()->ACTLR = flash_latency_for(hz_);
        changes_ = changes_ + 1u;   // HPRE 1 for a moment: a wait this cut counted at a faster rate
        return ok;
    }

    static constexpr bool can_run_at(uint32_t hz) { return hpre_for(source_hz, hz) != 0xFF; }

    // ---- the three situations ----------------------------------------------

    /// The situation a switch is in (util/clock.hpp's ClockState).
    static ClockState state() { return running_ ? ClockState::running : ClockState::boot; }
    /// The program's kernel runs from now on: the one switch is the keyed
    /// one, the power manager's. One store; main context,
    /// called once as run() begins.
    static void run_begins() { running_ = true; }

    // ---- the switch: ask, then tell -----------------------------------------

private:   // the switch is the power manager's: its key below, nothing else (util/clock.hpp)
    /// Ask every user whether the clock may move to `hz` now, waiting for
    /// nothing: `ready` (the switch is prepared: commit() makes it),
    /// `busy` (a user has work in flight: nothing prepared, ask again),
    /// `cannot` (no divider reaches `hz`, a user cannot follow it, or the
    /// clock is `running` - see run_begins() - so the switch is not this
    /// caller's). Main context.
    static ClockReady prepare(uint32_t hz) {
        if (running_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(hz);
    }
    /// The keyed form, the power manager's (util/clock.hpp's RateKey): the
    /// same question in `boot` or `running`.
    static ClockReady prepare(RateKey, uint32_t hz) { return prepare_rate(hz); }

    /// Make the prepared switch: the divider and the wait states, then
    /// every user told the rate reached, in list order. `done`; `refused`
    /// when nothing is prepared (no ready prepare() since the last commit
    /// or abandon). Call it right after the prepare() that answered ready,
    /// in the same handler: the users' readiness is a fact of that moment.
    /// Main context; never waits.
    static RateChange commit() {
        if (pending_ == no_rate) {
            return RateChange::refused;
        }
        const uint8_t code = pending_;
        pending_ = no_rate;
        const SwitchWindow window;   // unsettled to the return (rate_settled())
        users_hold_tick<Users...>();
        apply(code);
        users_commit<false, Users...>(hz_);
        return RateChange::done;
    }
    /// Drop a prepared switch: nothing moves.
    static void abandon() { pending_ = no_rate; }

    /// Switch to a rate checked at compile time: prepare, then commit, the
    /// answers of set(hz).
    template <uint32_t hz>
    static RateChange set() {
        static_assert(can_run_at(hz),
                      "DynamicClock: this rate is not the root divided by an HPRE "
                      "divider (1..8, then 16, 32, 64, 128, 256)");
        static_assert(users_serve<Users...>(hz),
                      "brio DynamicClock: a listed user cannot serve this rate (its "
                      "serves() says no)");
        return set(hz);
    }
    /// Switch to a rate chosen at run time: prepare, then commit, in one
    /// call. `done`; `busy` (a user had work in flight, nothing moved);
    /// `refused` (no divider reaches the rate, a user cannot follow it, or
    /// the clock is `running`). Main context; never waits.
    static RateChange set(uint32_t hz) { return finish(prepare(hz)); }
public:
    /// The keyed switch, the power manager's (util/clock.hpp's RateKey).
    static RateChange set(RateKey key, uint32_t hz) { return finish(prepare(key, hz)); }
    /// The keyed switch to the rate at index `i` of the ladder (each rung
    /// at a hertz figure of its own) - the power manager's.
    static RateChange set_index(RateKey key, uint8_t i) {
        return i < rate_count ? set(key, rate_hz(i)) : RateChange::refused;
    }

private:
    static constexpr uint8_t no_rate = 0xFFu;

    static ClockReady prepare_rate(uint32_t hz) {
        pending_ = no_rate;
        const uint8_t code = hpre_for(source_hz, hz);
        if (code == 0xFF || !users_serve<Users...>(hz)) {
            return ClockReady::cannot;
        }
        const ClockReady r = users_prepare<Users...>(hz);
        if (r == ClockReady::ready) {
            pending_ = code;
        }
        return r;
    }

    static RateChange finish(ClockReady r) {
        if (r == ClockReady::ready) {
            return commit();
        }
        return r == ClockReady::busy ? RateChange::busy : RateChange::refused;
    }

    static void apply(uint8_t code) {
        const uint32_t next = rate_hz(code);
        const bool rising = next > hz_;
        if (rising) {
            flash_ctl()->ACTLR = flash_latency_for(next);
        }
        Rcc::hpre(code);
        if (!rising) {
            flash_ctl()->ACTLR = flash_latency_for(next);
        }
        hz_ = next;
        idx_ = code;
        changes_ = changes_ + 1u;
    }

    /// The rate record, hz() and rate_index(): written by every switch,
    /// which under the preemptive kernel runs in the power manager's
    /// dispatch over a lower one's wait. Volatile, so that every read is a
    /// load of the word as it stands; a reader that needs the two of one
    /// moment reads them between two reads of rate_changes(), as
    /// qingke/delay.hpp's wait does.
    static inline volatile uint32_t hz_ = Boot::hz;
    static inline volatile uint8_t idx_ = 0;
    /// rate_changes(): moved after every write of hz_ and idx_.
    static inline volatile uint32_t changes_ = 0;
    /// A switch's window, SwitchWindow's below: read by any handler through
    /// rate_settled().
    static inline volatile bool switching_ = false;
    /// Plain, both: pending_ is written and read inside one
    /// prepare-and-commit call of the one dispatch that switches, running_
    /// stored once as the kernel starts.
    static inline uint8_t pending_ = no_rate;
    static inline bool running_ = false;
    /// The window in which the record may not name the rate the silicon
    /// runs: switching_ from its first store to whichever return the scope
    /// takes, an outer window's value put back.
    struct SwitchWindow {
        const bool outer = switching_;
        SwitchWindow() { switching_ = true; }
        ~SwitchWindow() { switching_ = outer; }
        SwitchWindow(const SwitchWindow&) = delete;
        SwitchWindow& operator=(const SwitchWindow&) = delete;
    };
};

} // namespace brio
