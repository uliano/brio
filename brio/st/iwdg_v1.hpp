/*
 * iwdg_v1.hpp
 *
 * ST's independent watchdog, versions 1, 2 and 3, written once for every
 * family that carries one. A program uses it to be reset when its loop
 * stops, whatever stopped it: the counter runs on the low-speed internal
 * oscillator (the LSI, about 32 kHz), which keeps going when the system
 * clock does not, and once started nothing but a reset stops it.
 *
 *  IwdgV1<Chip>   the resource. A class with static members and no
 *                 instances, because a part has one independent watchdog.
 *
 * The three versions differ by what was added, and the driver reads each
 * addition off the version's register description (Chip::Regs):
 *
 *   version 1 (regs/iwdg_v1.hpp)   a prescaler and a reload value
 *   version 2 (regs/iwdg_v2.hpp)   and a window: a refresh made too early
 *                                  is a reset as well
 *   version 3 (regs/iwdg_v3.hpp)   and an early interrupt, a flag that says
 *                                  the watchdog runs, prescalers to /1024
 *
 * A program never writes this name. It includes its family's reset.hpp,
 * which binds the driver to the chip's table as `Iwdg` and names the
 * version's own setting `IwdgConfig` and `IwdgPrescaler`; what a version
 * lacks is not a member there, so asking for it does not compile.
 *
 *     if (!brio::Iwdg::arm(brio::IwdgConfig{.prescaler = brio::IwdgPrescaler::div8,
 *                                           .reload = 0x0EEE})) {
 *         ...                                            // an update did not cross
 *     }
 *     for (;;) { brio::Iwdg::refresh(); ... }            // about a second of rope
 *
 * WHICH CONTEXT CALLS WHAT. configure(), arm() and force_reset() are
 * setup's, in main(): keyed sequences a second caller could tear, with
 * bounded waits in them and interrupts left enabled. refresh() is one store
 * and may be made from any context; with a window, a refresh made early is
 * a reset, so the caller times it. isr() (version 3) is the body the
 * program binds to the watchdog's vector. The reads are one load each.
 * Nothing here masks interrupts.
 *
 * Section numbers without a document are RM0444 Rev 6's (the STM32G0's
 * manual, chapter 28, version 2; RM0440's 35.x has the same text). Version
 * 1 is cited from RM0090 Rev 22 chapter 21 and version 3 from RM0481 Rev 5
 * chapter 49. WCH's manuals describe version 1 in chapters of their own,
 * which the CH32 families' tables cite.
 *
 * FOUR FACTS OF THE BLOCK shape everything below. What was measured is in
 * docs/st/iwdg_v1.md with the chip it was measured on.
 *
 * 1. Two clocks. The registers are on the bus and the counter on the LSI,
 *    so each value written crosses from one to the other, and its bit in SR
 *    stands meanwhile. While it stands the register must not be written
 *    again and reads back an old value (28.4.2, 28.4.3, 28.4.5). It is some
 *    periods of the LSI, but for version 2's reload and window and version 3's
 *    window and early interrupt, which wait for steps of the counter: on
 *    version 3 up to 35 ms at /1024.
 *
 * 2. The path of an update is clocked by the watchdog's own start: on a
 *    stopped watchdog no update completes on versions 1 and 2, and on
 *    version 3 the window's and the early interrupt's do not (measured on
 *    the STM32F446RE, the STM32G0B1RE and the STM32H562RG). So arm()
 *    starts the watchdog and then configures it, as the chapters' own
 *    sequences do, and configure() on a stopped watchdog gives up after a
 *    bound and answers false.
 *    WCH's CH32 parts carry version 1, and on the CH32V203 and the CH32V303
 *    it is the oscillator and not the start that the crossing waits for: with
 *    the LSI running for another reason an update lands on a stopped watchdog
 *    (measured, docs/st/iwdg_v1.md). arm() is right on both.
 *
 * 3. The key. PR, RLR, WINR and EWCR take a write only after 0x5555 in KR,
 *    and any other key locks them, a refresh included (28.3.4). Every
 *    sequence below opens the registers for itself and leaves them locked.
 *
 * 4. A write of WINR reloads the counter (28.3.2), and so does a keyed
 *    write of EWCR (RM0481 49.6). So the window is written last, over a
 *    reload value already in force.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "st/regs/iwdg_v1.hpp"
#include "st/regs/iwdg_v2.hpp"
#include "st/regs/iwdg_v3.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// Vocabulary: each version's prescaler, setting, and what a setting may be
// =============================================================================

/// PR on versions 1 and 2: the LSI's divider ahead of the counter. Codes 6
/// and 7 both mean /256 (28.4.2), and 7 is never written.
enum class IwdgV1Prescaler : uint8_t {
    div4 = 0,
    div8 = 1,
    div16 = 2,
    div32 = 3,
    div64 = 4,
    div128 = 5,
    div256 = 6,
};

/// PR on version 3: four bits, every code from 8 up /1024 (RM0481 49.7.2),
/// and 9 to 15 are never written.
enum class IwdgV3Prescaler : uint8_t {
    div4 = 0,
    div8 = 1,
    div16 = 2,
    div32 = 3,
    div64 = 4,
    div128 = 5,
    div256 = 6,
    div512 = 7,
    div1024 = 8,
};

/// A setting of version 1. The defaults of all three are what the registers
/// hold after a reset: /4 and 0xFFF, half a second at 32 kHz.
struct IwdgV1Config {
    IwdgV1Prescaler prescaler = IwdgV1Prescaler::div4;
    /// RLR.RL, 12 bits: the value every refresh loads. 0 is legal and is
    /// the shortest time-out the block has (RM0090 21.3, its table 107).
    uint16_t reload = 0x0FFF;
};

/// A setting of version 2: version 1's and the window.
struct IwdgV2Config {
    IwdgV1Prescaler prescaler = IwdgV1Prescaler::div4;
    uint16_t reload = 0x0FFF;
    /// WINR.WIN, 12 bits: a refresh with the counter above it is a reset
    /// (28.3.2), so a window at or above `reload` is no window.
    uint16_t window = 0x0FFF;
};

/// A setting of version 3: version 2's and the early interrupt.
struct IwdgV3Config {
    IwdgV3Prescaler prescaler = IwdgV3Prescaler::div4;
    uint16_t reload = 0x0FFF;
    uint16_t window = 0x0FFF;
    /// EWCR.EWIT, 12 bits: the interrupt comes when the counter reaches
    /// early_wakeup - 1 (RM0481 49.7.6). 0 is no early interrupt.
    uint16_t early_wakeup = 0;
};

/// Version 1: twelve bits, and any of their values.
constexpr bool iwdg_config_valid(const IwdgV1Config& c) {
    return c.reload <= 0x0FFFu;
}

/// Version 2: two fields of twelve bits, and a window no counter value is
/// ever below refused, because every refresh would be a reset.
/// force_reset() is how a program asks for that on purpose.
constexpr bool iwdg_config_valid(const IwdgV2Config& c) {
    return c.reload <= 0x0FFFu && c.window <= 0x0FFFu && c.window != 0u;
}

/// Version 3: three fields of twelve bits. RL below 2 is "not recommended"
/// (RM0481 49.7.3). A refresh is legal below WIN + 1 and above 1 (49.7.5),
/// so a window below 2 is refused as version 2's zero is. EWIT "must be
/// bigger than 1" (49.7.6), and one above RL would stand at every refresh.
constexpr bool iwdg_config_valid(const IwdgV3Config& c) {
    return c.reload <= 0x0FFFu && c.window <= 0x0FFFu && c.reload >= 2u && c.window >= 2u &&
           (c.early_wakeup == 0u || (c.early_wakeup >= 2u && c.early_wakeup <= c.reload));
}

/// Either version's prescaler code.
template <typename P>
concept IwdgPrescalerCode = std::same_as<P, IwdgV1Prescaler> || std::same_as<P, IwdgV3Prescaler>;

/// The divider a code means.
template <IwdgPrescalerCode P>
constexpr uint32_t iwdg_divider(P p) {
    return 4UL << static_cast<uint8_t>(p);
}

/// The time from a refresh to the reset, in milliseconds rounded down, at a
/// STATED LSI rate: reload + 1 steps of the prescaled clock. The LSI is an
/// uncalibrated oscillator (from 17 to 47 kHz on the STM32F4), so the rate
/// is the caller's argument. The widest product, 1024 x 4096 x 1000, fits
/// 32 bits.
template <IwdgPrescalerCode P>
constexpr uint32_t iwdg_nominal_ms(P p, uint16_t reload, uint32_t lsi_hz = 32'000UL) {
    return static_cast<uint32_t>((iwdg_divider(p) * (static_cast<uint32_t>(reload) + 1UL) * 1000UL) / lsi_hz);
}

/// Whether a register description has version 2's window and version 3's
/// early interrupt.
template <typename Regs>
concept IwdgHasWindow = requires { typename Regs::Winr; };
template <typename Regs>
concept IwdgHasEarlyWakeup = requires { typename Regs::Ewcr; };

namespace detail {
template <typename Regs>
struct IwdgWords;
template <>
struct IwdgWords<IwdgV1Regs> {
    using Prescaler = IwdgV1Prescaler;
    using Config = IwdgV1Config;
    static constexpr Prescaler slowest = Prescaler::div256;
};
template <>
struct IwdgWords<IwdgV2Regs> {
    using Prescaler = IwdgV1Prescaler;
    using Config = IwdgV2Config;
    static constexpr Prescaler slowest = Prescaler::div256;
};
template <>
struct IwdgWords<IwdgV3Regs> {
    using Prescaler = IwdgV3Prescaler;
    using Config = IwdgV3Config;
    static constexpr Prescaler slowest = Prescaler::div1024;
};
} // namespace detail

// =============================================================================
// What a chip owes
// =============================================================================

/**
 * The chip's table for this block (brio/st/chip.hpp says what a table is).
 * The block has no bus clock gate on any part that carries it, so the
 * table names none.
 */
template <typename C>
concept IwdgV1Chip = requires {
    /// The version's description, and the registers under the chip's word.
    typename C::Regs;
    typename C::Word;
    { C::regs() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
    /// The debug unit's freeze bit for this block: whether the counter
    /// stops while a debugger halts the core. A table whose family leaves
    /// the bit to the debugger has this reader alone; the others also have
    /// debug_freeze(bool), which writes it.
    { C::debug_freeze() } -> std::same_as<bool>;
    /// Two more a table may state. started(), a witness that the watchdog
    /// runs, which gives a version without the flag its running(); and
    /// `clocked_unstarted = true` where the clock it counts runs before the
    /// start and no manual says whether an update crosses then, nor how
    /// fast: the driver does the same either way, and the suite judges what
    /// it finds.
} && (IwdgHasEarlyWakeup<typename C::Regs> || requires {
    /// Versions 1 and 2: how many turns of the loop in sync() outlast any
    /// crossing at the slowest prescaler, the lowest LSI rate and the fastest
    /// core. It ends a wait for a crossing that never comes, and times nothing.
    { C::sync_turns } -> std::convertible_to<uint32_t>;
}) && (!IwdgHasEarlyWakeup<typename C::Regs> || requires(uint32_t us) {
    /// Version 3: the early interrupt's line; a wait of at least `us`
    /// microseconds whatever rate the core runs at, needing no clock and
    /// masking nothing; and the lowest rate the data sheet gives the LSI.
    typename C::Irq;
    { C::irq() } -> std::same_as<typename C::Irq>;
    C::spin_us(us);
    { C::lsi_min_hz } -> std::convertible_to<uint32_t>;
});

// =============================================================================
// The resource
// =============================================================================

template <IwdgV1Chip C>
struct IwdgV1 {
    IwdgV1() = delete;

    using Chip = C;
    using Regs = typename C::Regs;
    using Prescaler = typename detail::IwdgWords<Regs>::Prescaler;
    using Config = typename detail::IwdgWords<Regs>::Config;

    static constexpr bool has_window = IwdgHasWindow<Regs>;
    static constexpr bool has_early_wakeup = IwdgHasEarlyWakeup<Regs>;
    /// Whether running() exists: version 3 has a flag for it, and a chip
    /// whose table offers a witness says so with a started() of its own.
    static constexpr bool has_running = has_early_wakeup || requires { { C::started() } -> std::same_as<bool>; };

    /// The key values (28.4.1).
    static constexpr uint16_t key_refresh = Regs::Kr::refresh;
    static constexpr uint16_t key_unlock = Regs::Kr::unlock;
    static constexpr uint16_t key_start = Regs::Kr::start;
    static constexpr uint16_t key_lock = Regs::Kr::lock;

    // ---- the keys ---------------------------------------------------------

    /// Reload the counter from RLR, and lock the registers: the verb a
    /// program calls in its loop. One store, from any context. With a
    /// window, a refresh made while the counter is above it is a reset
    /// (28.3.2). On version 3 a refresh written while the one before still
    /// crosses is ignored (RM0481 49.4.4), which matters only to a program
    /// that refreshes twice within two LSI periods and a prescaled one.
    [[gnu::always_inline]] static void refresh() { C::regs().KR = key_refresh; }

    /// Open the registers to a write, and close them.
    static void unlock() { C::regs().KR = key_unlock; }
    static void lock() { C::regs().KR = key_lock; }

    /// Start the watchdog, which starts the LSI with it. "Once running, the
    /// IWDG cannot be stopped" (28.3.1), except by a reset: a program that
    /// boots after one does not inherit a running watchdog (measured on the
    /// STM32F446RE, the STM32G0B1RE and the STM32H562RG).
    static void start() { C::regs().KR = key_start; }

    /// Whether the watchdog runs. On version 3 the block says so (ONF,
    /// RM0481 49.7.4). On a chip of the older versions it is what the
    /// table's witness says, and the family's page says how far to trust
    /// it.
    static bool running()
        requires has_running
    {
        if constexpr (has_early_wakeup) {
            return (C::regs().SR & Regs::Sr::onf) != 0u;
        } else {
            return C::started();
        }
    }

    // ---- the update bits ---------------------------------------------------

    /// Every update bit the version has.
    static constexpr uint32_t update_mask = Regs::Sr::updating;

    static uint32_t status() { return C::regs().SR; }
    static bool busy(uint32_t mask = update_mask) { return (C::regs().SR & mask) != 0u; }

    /// The bound of sync() on version 3, in microseconds. EWU and WVU fall
    /// with a step of the counter, and not within the 6 periods RM0481 table
    /// 546 gives them (STM32H562RG: EWU 7.2 ms after the store at /1024, WVU
    /// 14.9). So the longest crossing is 6 periods and a step, and the step
    /// may be the slowest prescaler's whatever the new one is: 1030 periods,
    /// 35 ms at the LSI's lowest rate.
    static constexpr uint32_t sync_us = [] {
        if constexpr (has_early_wakeup) {
            return (6u + iwdg_divider(detail::IwdgWords<Regs>::slowest)) * 1'000'000u / C::lsi_min_hz + 1u;
        } else {
            return uint32_t{0};
        }
    }();

    /// Wait, bounded, until the updates named have crossed; false when the
    /// bound came first, as it does on a stopped watchdog (fact 2). It
    /// turns what would be a hang into an answer. The bound is the table's
    /// turns on versions 1 and 2, and sync_us on version 3, a look every
    /// microsecond; a core below the rate spin_us() is counted at waits as
    /// many times longer.
    static bool sync(uint32_t mask = update_mask) {
        if constexpr (has_early_wakeup) {
            for (uint32_t waited = 0; waited <= sync_us; ++waited) {
                if (!busy(mask)) {
                    return true;
                }
                C::spin_us(1);
            }
        } else {
            for (uint32_t spin = 0; spin < C::sync_turns; ++spin) {
                if (!busy(mask)) {
                    return true;
                }
            }
        }
        return false;
    }

    // ---- readback -----------------------------------------------------------
    //
    // Each is valid only while its register's update bit is clear (fact 1):
    // after a configure() or an arm() that answered true, or a look at busy().

    /// The code in force; a code that repeats the slowest divider reads as
    /// the one this driver writes for it.
    static Prescaler prescaler() {
        constexpr uint8_t last = static_cast<uint8_t>(detail::IwdgWords<Regs>::slowest);
        const uint8_t pr = prescaler_bits();
        return static_cast<Prescaler>(pr > last ? last : pr);
    }
    static uint8_t prescaler_bits() { return static_cast<uint8_t>(Regs::Pr::pr.in(C::regs().PR)); }
    static uint16_t reload() { return static_cast<uint16_t>(Regs::Rlr::rl.in(C::regs().RLR)); }
    static uint16_t window()
        requires has_window
    {
        return static_cast<uint16_t>(Regs::Winr::win.in(C::regs().WINR));
    }
    /// EWIT, or 0 when the early interrupt is off.
    static uint16_t early_wakeup()
        requires has_early_wakeup
    {
        const uint32_t v = C::regs().EWCR;
        return (v & Regs::Ewcr::ewie) != 0u ? static_cast<uint16_t>(Regs::Ewcr::ewit.in(v)) : uint16_t{0};
    }

    // ---- configuration -------------------------------------------------------

    /**
     * Write the timing, without starting the watchdog: how a program
     * re-times one that runs. The registers are left locked.
     *
     * False when the setting is impossible, with nothing written, and when
     * an update never crossed, with the setting perhaps half written; on a
     * stopped watchdog it is false wherever the start is what lets an update
     * cross (fact 2).
     *
     * THE ORDER is prescaler, reload, early interrupt, window, and what is
     * waited for in between is each version's own.
     *
     * Version 1 waits for the prescaler to cross before it writes the
     * reload. Right after a start the block has no clock yet, and the
     * start, the prescaler and the reload all wait for the same first edges
     * of the LSI: with the two writes back to back, as RM0090 21.3 lists
     * them, a reload of 0 was in force before the start's own count began,
     * and the reset came 297 us after the start key with both update bits
     * standing (STM32F446RE, 8 boots of 8; none in 24 with the wait). A
     * crossing already seen proves the block is clocked.
     *
     * Version 2 writes the two back to back and waits for both, then writes
     * the window, whose own reload takes the new value (fact 4). That
     * reload lands about three steps of the counter after the store and WVU
     * falls two later (measured on the STM32G0B1RE), so a reload value of 0
     * to 2 resets the device before this verb returns.
     *
     * Version 3 waits for all three, and then for the refresh the write of
     * EWCR started, before it writes the window. Written at once, as RM0481
     * 49.4.4 lists them, the window's reload did not leave the counter at
     * RL (STM32H562RG: a refresh that was legal by RL reset the board every
     * run). That refresh lands when a step of the counter ends, and the
     * step under way when PVU falls is finished at the old division ratio
     * (49.4.4, the note on the new prescaler value), so the wait is for the
     * slower of the two prescalers. EWU itself stands until such a step, and
     * so does WVU (sync_us). EWCR is written with EWIC, so that a
     * flag left from an older timing does not outlive it.
     */
    static bool configure(const Config& cfg) {
        if (!iwdg_config_valid(cfg) || !sync()) {
            return false;
        }
        unlock();
        const bool crossed = write(cfg);
        lock();
        return crossed;
    }

    /// The compile-time twin: a setting the version cannot serve is a build
    /// error.
    template <Config cfg>
    static bool configure() {
        static_assert(iwdg_config_valid(cfg),
                      "IwdgConfig: every field but the prescaler is twelve bits wide; a window no "
                      "counter value is legally refreshed in is refused (0 on version 2, below 2 on "
                      "version 3), and on version 3 so are a reload below 2 and an early interrupt "
                      "of 1 or above the reload (docs/st/iwdg_v1.md). Iwdg::force_reset() is how to "
                      "ask for a reset deliberately");
        return configure(cfg);
    }

    /**
     * Start the watchdog and give it this timing. One way until the next
     * reset: from here the device resets unless something refreshes.
     *
     * False with nothing started when the setting is impossible; false with
     * the watchdog running under a timing it cannot vouch for when an
     * update did not cross, and then the program refreshes it all the same,
     * or resets.
     *
     * The closing refresh loads the new reload value. With a window it is
     * not made: the write of WINR has just reloaded the counter, which
     * stands above the window, where a refresh is a reset.
     */
    static bool arm(const Config& cfg) {
        if (!iwdg_config_valid(cfg)) {
            return false;
        }
        start();
        if (!configure(cfg)) {
            return false;
        }
        if constexpr (has_window) {
            if (cfg.window < cfg.reload) {
                return true;
            }
        }
        if constexpr (has_early_wakeup) {
            // The write of WINR started a refresh of its own, and one sent
            // while it is on its way is ignored (RM0481 49.4.4): sent at
            // once, the counter ran from 0xFFF and not from RL
            // (STM32H562RG).
            settle_refresh(cfg.prescaler);
        }
        refresh();
        return true;
    }

    /**
     * Reset the device through the watchdog, started first if it was not:
     * the next boot reads the independent watchdog's flag. It returns, and
     * the reset comes a little later, in the watchdog's own time; a caller
     * that means to end here spins.
     *
     * With a window: close it, WIN = 0, and refresh. Version 2 makes the
     * four stores and waits for none, and the core runs on for about four
     * steps of the counter at the prescaler in force: 31 ms at /256
     * (STM32G0B1RE). Version 3 waits for the window to cross, or the
     * refresh would be judged by the old one, and then for the reload that
     * the window's change performs, or the refresh would be ignored (RM0481
     * 49.4.4): up to 0.35 ms and then 0.2 at /4, up to 35 ms and then 35 at
     * /1024. The reset comes one step after the refresh. Without a window: the
     * shortest time-out, a reload of 0 at /4.
     *
     * False when an update it waited for did not cross; the watchdog runs
     * all the same, and the reset is only later.
     */
    static bool force_reset() {
        start();
        bool crossed = true;
        if constexpr (!has_window) {
            crossed = configure(Config{Prescaler::div4, 0});
        } else {
            if constexpr (has_early_wakeup) {
                crossed = sync();
            }
            unlock();
            C::regs().WINR = 0u;
            if constexpr (has_early_wakeup) {
                crossed = sync(Regs::Sr::wvu) && crossed;
                settle_refresh(prescaler());
            }
        }
        refresh();
        return crossed;
    }

    /**
     * Wait out a refresh on its way, version 3's: at least 2 periods of the
     * LSI and one step of the counter (RM0481 49.4.1, table 546), at the
     * LSI's lowest rate. 341 us at /8, 35 ms at /1024. `p` is the prescaler
     * the counter steps by: after a change, the slower of the old and the
     * new until the step under way is over. Main context; masks nothing.
     */
    static void settle_refresh(Prescaler p)
        requires has_early_wakeup
    {
        C::spin_us((2u + iwdg_divider(p)) * 1'000'000u / C::lsi_min_hz + 1u);
    }

    // ---- the early interrupt, version 3 (RM0481 49.6) ---------------------------

    /// The interrupt's line, the watchdog's own.
    static constexpr auto irq()
        requires has_early_wakeup
    {
        return C::irq();
    }

    /// EWIF: the counter reached EWIT - 1.
    static bool flag()
        requires has_early_wakeup
    {
        return (C::regs().SR & Regs::Sr::ewif) != 0u;
    }

    /**
     * Clear the flag: EWIC written 1, the rest of EWCR written back as it
     * stands. One load and one store, without the key, on purpose: EWIC
     * acts all the same, EWIT and EWIE take nothing, and the counter is NOT
     * refreshed, where 49.6 says that a write of EWCR refreshes it. All
     * three were measured on the STM32H562RG. So the acknowledgement can
     * neither re-time the interrupt nor put the reset off.
     */
    [[gnu::always_inline]] static void acknowledge()
        requires has_early_wakeup
    {
        C::regs().EWCR = (C::regs().EWCR & (Regs::Ewcr::ewie.mask | Regs::Ewcr::ewit.mask)) | Regs::Ewcr::ewic;
    }

    /// The interrupt's body: whether the early warning was what fired, now
    /// acknowledged. It does not refresh, so the reset still comes unless
    /// the handler refreshes: to log and let it come, or to recover and
    /// carry on, is the program's choice.
    [[gnu::always_inline]] static bool isr()
        requires has_early_wakeup
    {
        if (!flag()) {
            return false;
        }
        acknowledge();
        return true;
    }

    // ---- debug ---------------------------------------------------------------

    /// Whether the counter stops while a debugger halts the core. The
    /// family's page says what the bit needs before it takes a store, and
    /// that a system reset does not clear it.
    static bool debug_freeze() { return C::debug_freeze(); }
    static bool debug_frozen() { return C::debug_freeze(); }
    static void debug_freeze(bool on)
        requires requires { C::debug_freeze(on); }
    {
        C::debug_freeze(on);
    }

private:
    /// The registers in their order, unlocked by the caller; configure()
    /// says why each wait is where it is.
    static bool write(const Config& cfg) {
        [[maybe_unused]] Prescaler slower = cfg.prescaler;
        if constexpr (has_early_wakeup) {
            // The one in force: configure() has just seen every update cross.
            const Prescaler before = prescaler();
            slower = before > slower ? before : slower;
        }
        C::regs().PR = Regs::Pr::pr.of(static_cast<uint32_t>(cfg.prescaler));
        if constexpr (!has_window) {
            if (!sync(Regs::Sr::pvu)) {
                return false;
            }
        }
        C::regs().RLR = Regs::Rlr::rl.of(cfg.reload);
        if constexpr (has_early_wakeup) {
            C::regs().EWCR = Regs::Ewcr::ewic.mask |
                             (cfg.early_wakeup != 0u ? Regs::Ewcr::ewie.mask | Regs::Ewcr::ewit.of(cfg.early_wakeup) : 0u);
        }
        if (!sync()) {
            return false;
        }
        if constexpr (has_window) {
            if constexpr (has_early_wakeup) {
                settle_refresh(slower);
            }
            C::regs().WINR = Regs::Winr::win.of(cfg.window);
            return sync();
        }
        return true;
    }
};

} // namespace brio
