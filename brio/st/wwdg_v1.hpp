/*
 * wwdg_v1.hpp
 *
 * ST's system window watchdog, versions 1 and 2, written once for every
 * family that carries one. A program uses it to be reset when its loop
 * refreshes too late, or too early, which is what the window adds, with an
 * interrupt one counter step before the end for a last word. It counts the
 * bus clock, so unlike the independent watchdog it stops when that does.
 *
 *  WwdgV1<Chip>   the resource. A class with static members and no
 *                 instances, because a part has one window watchdog.
 *
 * The two versions differ by the prescaler's field alone: two bits, /1 to
 * /8, on version 1 (regs/wwdg_v1.hpp), and three, /1 to /128, on version 2
 * (regs/wwdg_v2.hpp).
 *
 * A program never writes this name. It includes its family's reset.hpp,
 * which binds the driver to the chip's table as `Wwdg` and names the
 * version's own words `WwdgConfig` and `WwdgPrescaler`:
 *
 *     (void)brio::Wwdg::configure<brio::WwdgConfig{     // checked at compile time
 *         .prescaler = brio::WwdgPrescaler::div8, .window = 0x5F}>();
 *     brio::Wwdg::start(0x7F);
 *     for (;;) {
 *         ...;
 *         if (brio::Wwdg::in_window()) brio::Wwdg::refresh();
 *     }
 *
 * WHICH CONTEXT CALLS WHAT. bus_clock(), configure() and start() are
 * setup's, in main(): each may write the bus clock's register, which other
 * drivers share. refresh() and force_reset() are one store each and may be
 * made from any context, but a refresh outside the window is a reset, so the
 * caller times it. isr() is the body the program binds to the
 * watchdog's vector. Nothing here waits or masks interrupts: the block sits
 * on the bus clock and has no other clock to cross into.
 *
 * Section numbers without a document are RM0444 Rev 6's (the STM32G0's
 * manual, chapter 29, version 2; RM0440 chapter 36 and RM0481 chapter 50
 * have the same rules). Version 1 is RM0090 Rev 22 chapter 22.
 *
 * FOUR FACTS OF THE BLOCK shape everything below. What was measured is in
 * docs/st/wwdg_v1.md with the chip it was measured on.
 *
 * 1. Seven bits, whose top one is the life line. The counter steps every
 *    4096 << WDGTB cycles of the bus clock, and the reset comes when T6
 *    falls, at the step from 0x40 to 0x3F (29.3.4).
 *
 * 2. The bus clock gate is closed after a reset. Through a closed gate the
 *    registers do not answer with their contents, and a store is lost with
 *    nothing to tell it. So configure() and start() open it where it is
 *    closed, and a program names the gate for two things only: to read the
 *    registers before either, and to close it. Whether software can
 *    close it again is the chip's: on the STM32G0, the STM32G4 and the
 *    STM32H5 only a system reset clears its enable bit (RM0444 5.4.15, RM0440
 *    7.4.17; on the STM32H5 measured, against RM0481 11.8.29), on the STM32F4
 *    and WCH's parts a store does.
 *
 * 3. The activation bit WDGA and the interrupt's enable EWI are set by
 *    software and cleared by a reset alone (29.5.1, 29.5.2), a chip's own
 *    reset line of the block included (fact 4). A setting without the early
 *    interrupt does not switch one off.
 *
 * 4. The counter runs "even if the watchdog is disabled" (29.3.3), and EWIF
 *    rises at 0x40 with the interrupt not enabled (29.5.3). So the timing
 *    can be tried on a watchdog that is not started, with no reset to fear.
 *    The interrupt cannot: with WDGA clear the flag rises and no request is
 *    made (measured on the STM32G0B1RE and the STM32F446RE).
 *    WCH's CH32 parts carry version 1, and there the counter stands still
 *    until WDGA is set, though their manuals have the same sentence
 *    (measured, docs/st/wwdg_v1.md); counts_unstarted says which it is. What
 *    those parts offer instead is a reset line of the block in the RCC, which
 *    puts a started watchdog away: reset_block().
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "st/regs/wwdg_v1.hpp"
#include "st/regs/wwdg_v2.hpp"
#include "util/register.hpp"

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// CFR.WDGTB on version 1: a second divider after the bus clock's /4096.
enum class WwdgV1Prescaler : uint8_t {
    div1 = 0,
    div2 = 1,
    div4 = 2,
    div8 = 3,
};

/// CFR.WDGTB on version 2.
enum class WwdgV2Prescaler : uint8_t {
    div1 = 0,
    div2 = 1,
    div4 = 2,
    div8 = 3,
    div16 = 4,
    div32 = 5,
    div64 = 6,
    div128 = 7,
};

/// Either version's prescaler code.
template <typename P>
concept WwdgPrescalerCode = std::same_as<P, WwdgV1Prescaler> || std::same_as<P, WwdgV2Prescaler>;

/// Bus clock cycles from one step of the counter to the next.
template <WwdgPrescalerCode P>
constexpr uint32_t wwdg_step_cycles(P p) {
    return 4096UL << static_cast<uint8_t>(p);
}

/**
 * Microseconds from a counter value `t` down to the reset, rounded down:
 * t - 0x3F steps (29.3.4's formula, its T[5:0] + 1). 0 for a `t` with no
 * step left and for a bus rate that is not a whole number of megahertz,
 * which would be answered wrongly. The cycles are formed first and divided
 * once; the most there can be, 4096 x 128 x 64, fits 32 bits.
 */
template <WwdgPrescalerCode P>
constexpr uint32_t wwdg_timeout_us(uint32_t pclk_hz, P p, uint8_t t) {
    const uint32_t mhz = pclk_hz / 1'000'000UL;
    if (mhz == 0u || pclk_hz % 1'000'000UL != 0u || t <= 0x3Fu) {
        return 0;
    }
    return wwdg_step_cycles(p) * (static_cast<uint32_t>(t) - 0x3FUL) / mhz;
}

/// A whole setting: what CFR holds. The counter's value is not part of it;
/// start() and refresh() write that.
template <WwdgPrescalerCode P>
struct WwdgSetting {
    P prescaler = P::div1;
    /// CFR.W: the highest counter value a refresh is legal at. 0x7F, what
    /// the register holds after a reset, is no window.
    uint8_t window = 0x7Fu;
    /// CFR.EWI: interrupt when the counter reaches 0x40, one step before
    /// the reset. Once set it stays (fact 3).
    bool early_wakeup = false;
};

/// A prescaler code the field holds, and a window that can be served: a
/// refresh is legal at or below W and above 0x3F (29.3.3), so a W below
/// 0x40 leaves no legal instant. force_reset() is how a program asks for a
/// reset on purpose.
template <WwdgPrescalerCode P>
constexpr bool wwdg_config_valid(const WwdgSetting<P>& c) {
    constexpr uint8_t codes = std::same_as<P, WwdgV1Prescaler> ? 4u : 8u;
    return c.window <= 0x7Fu && c.window >= 0x40u && static_cast<uint8_t>(c.prescaler) < codes;
}

namespace detail {
template <typename Regs>
struct WwdgWords;
template <>
struct WwdgWords<WwdgV1Regs> {
    using Prescaler = WwdgV1Prescaler;
};
template <>
struct WwdgWords<WwdgV2Regs> {
    using Prescaler = WwdgV2Prescaler;
};
} // namespace detail

// =============================================================================
// What a chip owes
// =============================================================================

/// The chip's table for this block (brio/st/chip.hpp says what a table is).
template <typename C>
concept WwdgV1Chip = requires(bool on) {
    /// The version's description, and the registers under the chip's word.
    typename C::Regs;
    typename C::Word;
    { C::regs() } -> std::same_as<typename C::Regs::template Block<typename C::Word>&>;
    /// The early interrupt's line.
    typename C::Irq;
    { C::irq() } -> std::same_as<typename C::Irq>;
    /// The bus clock gate: open or close it, read it back; and whether
    /// closing it does anything, or a system reset alone closes it.
    C::bus_clock(on);
    { C::bus_clock() } -> std::same_as<bool>;
    { C::gate_closes } -> std::convertible_to<bool>;
    /// Two more a table may state. `counts_unstarted = false`: the counter
    /// stands still until the watchdog is started (fact 4); a table that says
    /// nothing has the counter of 29.3.3. And block_reset(), a pulse of
    /// the block's own reset line, where the chip has one that stops a started
    /// watchdog: it gives the driver its reset_block().

    /// The debug unit's freeze bit for this block: whether the counter
    /// stops while a debugger halts the core. A table whose family leaves
    /// the bit to the debugger has this reader alone; the others also have
    /// debug_freeze(bool), which writes it.
    { C::debug_freeze() } -> std::same_as<bool>;
};

// =============================================================================
// The resource
// =============================================================================

template <WwdgV1Chip C>
struct WwdgV1 {
    WwdgV1() = delete;

    using Chip = C;
    using Regs = typename C::Regs;
    using Prescaler = typename detail::WwdgWords<Regs>::Prescaler;
    using Config = WwdgSetting<Prescaler>;

    /// The bus clock gate (fact 2): opened to read the registers before
    /// configure() or start(), which open it themselves; closed, the counter
    /// stands, a started one too, until the gate is open again. A
    /// read-modify-write of a register the clock task shares: setup's. Where
    /// the table's gate_closes is false, bus_clock(false) leaves an open gate
    /// open until the next reset.
    static void bus_clock(bool on) { C::bus_clock(on); }
    static bool bus_clock() { return C::bus_clock(); }

    /// Whether the counter runs before the watchdog is started (fact 4).
    static constexpr bool counts_unstarted = [] {
        if constexpr (requires { C::counts_unstarted; }) {
            return C::counts_unstarted;
        } else {
            return true;
        }
    }();

    /// The block's reset line, on a chip whose table has one: every register
    /// at its reset value, WDGA and EWI among them, so the one way a program
    /// has to stop a watchdog it started. The gate stays as it was. Setup's,
    /// as the gate is.
    static void reset_block()
        requires requires { C::block_reset(); }
    {
        C::block_reset();
    }

    /// The early interrupt's line, as the family's interrupt controller
    /// names it.
    static constexpr typename C::Irq irq() { return C::irq(); }

    // ---- state -------------------------------------------------------------

    static uint32_t cr() { return C::regs().CR; }
    static uint32_t cfr() { return C::regs().CFR; }

    /// WDGA: whether the watchdog was started.
    static bool enabled() { return (C::regs().CR & Regs::Cr::wdga) != 0u; }
    /// The counter as it stands; it moves by itself.
    static uint8_t counter() { return static_cast<uint8_t>(Regs::Cr::t.in(C::regs().CR)); }
    static Prescaler prescaler() { return static_cast<Prescaler>(Regs::Cfr::wdgtb.in(C::regs().CFR)); }
    static uint8_t window() { return static_cast<uint8_t>(Regs::Cfr::w.in(C::regs().CFR)); }
    static bool early_wakeup_enabled() { return (C::regs().CFR & Regs::Cfr::ewi) != 0u; }

    /// Whether a refresh made now is legal: the counter at or below the
    /// window and above 0x3F (29.3.3). On a started watchdog the counter
    /// only falls, so an answer of true holds until the next refresh or
    /// the reset.
    static bool in_window() {
        const uint8_t t = counter();
        return t <= window() && t > 0x3Fu;
    }

    // ---- configuration -----------------------------------------------------

    /**
     * Write the prescaler, the window and the early interrupt's enable: one
     * store, legal at any time, the bus clock opened before it where it is
     * closed. False, and nothing touched, for a setting that cannot be
     * served. A new prescaler does not start its division afresh, so the
     * first step after a change may be short or long (docs/st/wwdg_v1.md);
     * start() or refresh() after it, not before.
     */
    static bool configure(const Config& cfg) {
        if (!wwdg_config_valid(cfg)) {
            return false;
        }
        open();
        C::regs().CFR = Regs::Cfr::wdgtb.of(static_cast<uint32_t>(cfg.prescaler)) | Regs::Cfr::w.of(cfg.window) |
                        (cfg.early_wakeup ? Regs::Cfr::ewi.mask : 0u);
        return true;
    }

    /// The compile-time twin: a setting that cannot be served is a build
    /// error.
    template <Config cfg>
    static bool configure() {
        static_assert(wwdg_config_valid(cfg),
                      "WwdgConfig: W is a seven-bit field, and a window below 0x40 can never be "
                      "served - a refresh is legal only while the counter is at or below W and "
                      "above 0x3F (docs/st/wwdg_v1.md) - and the prescaler must be one of its "
                      "field's codes. Wwdg::force_reset() is how to ask for a reset deliberately");
        return configure(cfg);
    }

    /**
     * Load the counter: the verb a program calls in its loop. One store,
     * from any context. T6 is set whatever the value, because a counter
     * written with it clear is an immediate reset (29.3.4's warning), and
     * WDGA, which only a reset clears, needs no reading back. A refresh
     * made while the counter is above the window is a reset.
     */
    [[gnu::always_inline]] static void refresh(uint8_t counter_value = 0x7Fu) {
        C::regs().CR = Regs::Cr::t.of(counter_value) | Regs::Cr::t6;
    }

    /// Start the watchdog with the counter at `counter_value`, the bus clock
    /// opened first where it is closed. One way until the next reset (fact 3).
    static void start(uint8_t counter_value = 0x7Fu) {
        open();
        C::regs().CR = Regs::Cr::wdga.mask | Regs::Cr::t.of(counter_value) | Regs::Cr::t6;
    }

    /// Reset the device now: the watchdog started with T6 clear, the use
    /// 29.3.3's own note suggests. The next boot reads the window
    /// watchdog's flag. The core may execute another instruction first, so
    /// a caller that means to end here spins. One store, for any context, so
    /// it opens no gate: through a closed one it is lost (fact 2).
    static void force_reset() { C::regs().CR = Regs::Cr::wdga.mask; }

    // ---- the early interrupt -------------------------------------------------

    /// EWIF: the counter reached 0x40 (fact 4).
    static bool flag() { return (C::regs().SR & Regs::Sr::ewif) != 0u; }

    /// The flag is cleared by writing 0 to it; a 1 changes nothing.
    static void clear_flag() { C::regs().SR = 0u; }

    /// The interrupt's body: whether the early warning was what fired, its
    /// flag now cleared. It does not refresh: to recover and carry on, or
    /// to log and let the reset come, is the program's choice (29.4).
    [[gnu::always_inline]] static bool isr() {
        if (!flag()) {
            return false;
        }
        clear_flag();
        return true;
    }

    // ---- debug -------------------------------------------------------------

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
    /// The bus clock, opened where it is closed (fact 2).
    static void open() {
        if (!C::bus_clock()) {
            C::bus_clock(true);
        }
    }
};

} // namespace brio
