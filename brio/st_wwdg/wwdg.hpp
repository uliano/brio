/*
 * wwdg.hpp
 *
 * ST's system window watchdog, written once for every family that
 * carries it: the STM32G0's and the STM32H5's WWDG. A program uses it to
 * be reset when its own loop stops refreshing on time - too late, or too
 * early, which is what the window adds - with an interrupt one counter
 * step before the end for a last word. This is an IP stratum - a
 * directory of brio/ named for a peripheral design a vendor puts in
 * several of its chips rather than for a silicon - and it sits where a
 * core stratum sits, above util/ and below the families
 * (docs/st_wwdg/README.md, this file's document, and the rule in
 * docs/design/overview.md: "A core stratum sits between util/ and the
 * families that share a core").
 *
 *  StWwdg<Chip>   the resource: a 7-bit down-counter on the bus clock, an
 *                 activation bit only a reset clears, a window, and an
 *                 early-wakeup interrupt. A monostate - a class with
 *                 static members and no instances - because every part
 *                 of both families has exactly one.
 *
 * An application never writes this name. A family supplies the chip's
 * facts as a traits type - a struct of types and static functions this
 * file reads, checked against the `StWwdgChip` concept below - and keeps
 * the public name `Wwdg` in its own header:
 *
 *   STM32G0  Stm32g0Wwdg in brio/stm32g0/reset.hpp: Wwdg
 *   STM32H5  Stm32h5Wwdg in brio/stm32h5/reset.hpp: Wwdg
 *   host     SimStWwdg in brio/host/sim_st_wwdg.hpp: one block made of
 *            RAM, for the host suite test_st_wwdg
 *
 * The smallest use, a watchdog with a window, as either family spells it
 * (docs/st_wwdg/README.md derives the timing: at /128 the refresh is
 * legal from 67 to 134 ms after the last one at the STM32H5's 250 MHz,
 * from 262 to 524 ms at the STM32G0's 64 MHz):
 *
 *     brio::Wwdg::bus_clock(true);
 *     (void)brio::Wwdg::configure<brio::WwdgConfig{     // checked at compile time
 *         .prescaler = brio::WwdgPrescaler::div128, .window = 0x5F}>();
 *     brio::Wwdg::start(0x7F);
 *     for (;;) {
 *         ...;                                           // a turn under 67 ms
 *         if (brio::Wwdg::counter() <= 0x5F) brio::Wwdg::refresh();
 *     }
 *
 * Which context calls what. bus_clock() and configure() are called from
 * setup, in main(): read-modify-writes of registers the clock task shares, or
 * single stores that a second writer could reorder. start(), refresh()
 * and force_reset() are single stores and may be made from any context -
 * an active object's handler (an active object is a brio task the kernel
 * serves one event at a time) or an interrupt handler - but a refresh
 * outside the window is a reset, so the caller times it. isr() is the
 * body the program binds to the family's WWDG vector. Nothing here
 * waits, spins or masks interrupts: the block has no clock domain of its
 * own to cross into.
 *
 * This file knows no chip. It includes nothing of a vendor or a family;
 * the register bits are the IP's own (WwdgBits below), the same
 * positions in both families' device headers, and the bus clock gate,
 * the interrupt line and the debug freeze bit are asked of the family.
 *
 * Section numbers. Where a comment cites two sections, the first is
 * RM0444's (the STM32G0's reference manual, ch. 29) and the second
 * RM0481's (the STM32H5's, ch. 50); the two chapters describe the same
 * three registers with the same bits and the same rules
 * (docs/st_wwdg/README.md has the comparison the factoring rests on).
 *
 * Five facts of the block shape everything below.
 *
 * 1. It counts the bus clock: PCLK through a fixed /4096 and a
 *    programmable /2^WDGTB, a decrement every 4096 x 2^WDGTB cycles
 *    (29.3.4 / 50.4.5's formula), and the counter is seven bits whose
 *    top bit T6 is the life line: the reset comes when T6 falls, at the
 *    step from 0x40 to 0x3F.
 *
 * 2. It has a bus clock enable that is clear at reset on both families
 *    (the G0's RCC_APBENR1.WWDGEN, the H5's RCC_APB1LENR.WWDGEN), and
 *    through the closed gate the registers do not answer with their
 *    contents: the STM32G0B1RE reads 0, the STM32H562 the reset value
 *    0x7F (measured, docs/stm32h5/reset.md). The hardware option
 *    WWDG_SW = 0, which runs the watchdog from reset, is an option byte
 *    neither family's driver writes (docs/st_wwdg/README.md).
 *
 * 3. WDGA is one-way in software. It is "set by software and only
 *    cleared by hardware after a reset" (29.5.1 / 50.6.1), and so is the
 *    early-wakeup enable EWI (29.5.2 / 50.6.2): a configuration that
 *    clears EWI does not disarm an interrupt already enabled.
 *
 * 4. The counter is free-running "even if the watchdog is disabled"
 *    (29.3.3 / 50.4.4) and EWIF "is also set if the interrupt is not
 *    enabled" (29.5.3 / 50.6.3), which together make the whole timing
 *    path measurable with WDGA never set - the way both families' bench
 *    suites measure it, and the reason configure() and refresh() are
 *    separate verbs from start(). What is not reachable that way is the
 *    interrupt: with WDGA clear the flag rises and no request is made
 *    (measured on the STM32G0B1RE), so 29.2 / 50.2's "triggered (if
 *    enabled and the watchdog activated)" is the exact sentence.
 *
 * 5. A window that cannot be served is refused. A refresh is legal only
 *    while the counter is at or below W and above 0x3F (29.3.3 / 50.4.4),
 *    so any W below 0x40 leaves no legal instant at all, and
 *    wwdg_config_valid() refuses it rather than arming a certain reset;
 *    force_reset() is the deliberate spelling (WDGA set with T6 clear,
 *    29.3.3 / 50.4.4's own note).
 */

#pragma once

#include <stdint.h>

#include <concepts>

namespace brio {

// =============================================================================
// Vocabulary
// =============================================================================

/// WWDG_CFR.WDGTB: a second divider after the fixed PCLK/4096.
enum class WwdgPrescaler : uint8_t {
    div1 = 0,
    div2 = 1,
    div4 = 2,
    div8 = 3,
    div16 = 4,
    div32 = 5,
    div64 = 6,
    div128 = 7,
};

/// PCLK cycles per decrement of the 7-bit counter: 4096 x 2^WDGTB.
constexpr uint32_t wwdg_step_cycles(WwdgPrescaler p) {
    return 4096UL << static_cast<uint8_t>(p);
}

/**
 * Microseconds from a counter value `t` down to the reset, at `pclk_hz`
 * - 29.3.4 / 50.4.5's formula with T[5:0] + 1 spelled as t - 0x3F, which
 * is what it means for the T6-set values (0x40..0x7F) the register may
 * hold.
 *
 * Kept in 32 bits and it need not cost anything: the whole cycle count
 * is formed first and divided by the megahertz last, and the widest it
 * can be is 4096 x 128 x 64 = 33554432 cycles, which fits. A 64-bit
 * intermediate would be a library call on a Cortex-M0+; the only
 * inexactness left is the truncation of the final divide (both manuals'
 * own worked example, 48 MHz at WDGTB 3, comes out 43690 us against its
 * printed 43.69 ms), and a rate that is not a whole number of megahertz
 * is refused with a zero rather than answered wrongly.
 */
constexpr uint32_t wwdg_timeout_us(uint32_t pclk_hz, WwdgPrescaler p, uint8_t t) {
    const uint32_t mhz = pclk_hz / 1'000'000UL;
    if (mhz == 0u || pclk_hz % 1'000'000UL != 0u || t <= 0x3Fu) {
        return 0;
    }
    return wwdg_step_cycles(p) * (static_cast<uint32_t>(t) - 0x3FUL) / mhz;
}

/// A whole WWDG setting: the CFR fields. The counter itself is not here
/// - it is written by start() and refresh(), which is the register the
/// application touches at run time.
struct WwdgConfig {
    WwdgPrescaler prescaler = WwdgPrescaler::div1;
    /// WWDG_CFR.W: the high limit of the refresh window. 0x7F (the
    /// reset value) means "refresh whenever you like".
    uint8_t window = 0x7Fu;
    /// WWDG_CFR.EWI: interrupt when the counter reaches 0x40, one step
    /// before the reset. One-way like WDGA (fact 3).
    bool early_wakeup = false;
};

/// Seven-bit field, and a window below 0x40 can never be served (fact 5).
/// StWwdg::force_reset() is how a caller asks for a reset deliberately.
constexpr bool wwdg_config_valid(const WwdgConfig& c) {
    return c.window <= 0x7Fu && c.window >= 0x40u;
}

/// The IP's register bits, the same positions in both families' device
/// headers (WWDG_CR, WWDG_CFR, WWDG_SR; 29.5 / 50.6).
struct WwdgBits {
    static constexpr uint32_t cr_wdga = 1UL << 7;
    static constexpr uint32_t cr_t_mask = 0x7FUL;
    static constexpr uint32_t cr_t6 = 1UL << 6;
    static constexpr uint32_t cfr_w_mask = 0x7FUL;
    static constexpr uint32_t cfr_ewi = 1UL << 9;
    static constexpr uint32_t cfr_wdgtb_pos = 11;
    static constexpr uint32_t cfr_wdgtb_mask = 0x7UL << cfr_wdgtb_pos;
    static constexpr uint32_t sr_ewif = 1UL << 0;
};

// =============================================================================
// What a family owes
// =============================================================================

/**
 * The traits a family supplies: the register block, its bus clock gate,
 * its interrupt line, and the debug freeze bit. Nothing else about the
 * block differs between the families that carry it.
 */
template <typename C>
concept StWwdgChip = requires(bool on) {
    /// The register block as the family's device description spells it:
    /// CR, CFR, SR at offsets 0x0, 0x4, 0x8.
    typename C::Regs;
    /// What the family's interrupt controller calls a line.
    typename C::Irq;
    { C::regs() } -> std::same_as<typename C::Regs&>;
    { C::irq() } -> std::same_as<typename C::Irq>;
    /// The bus clock gate (fact 2): open or close it, read it back.
    C::bus_clock(on);
    { C::bus_clock() } -> std::same_as<bool>;
    /// The family's debug unit's freeze bit for this block: whether the
    /// counter stops while a debugger holds the core.
    C::debug_freeze(on);
    { C::debug_freeze() } -> std::same_as<bool>;
};

// =============================================================================
// The resource
// =============================================================================

/**
 * StWwdg<Chip>: the system window watchdog.
 *
 * What makes it measurable without risk: the counter free-runs whether
 * or not WDGA is set, and EWIF is raised at 0x40 whether or not the
 * interrupt is enabled (fact 4). So configure(), refresh(), counter()
 * and the flag are all usable on a DISARMED block - the whole timing
 * path, with no reset anywhere - and start() is the separate, one-way
 * verb that puts the reset behind it.
 */
template <StWwdgChip C>
struct StWwdg {
    StWwdg() = delete;

    using Chip = C;
    using Bits = WwdgBits;

    /// The bus clock gate (fact 2). A read-modify-write of a register
    /// the clock task shares: setup's.
    static void bus_clock(bool on) { C::bus_clock(on); }
    static bool bus_clock() { return C::bus_clock(); }

    /// The early-wakeup interrupt's line, as the family names it.
    static constexpr typename C::Irq irq() { return C::irq(); }

    // ---- state -------------------------------------------------------------

    static uint32_t cr() { return C::regs().CR; }
    static uint32_t cfr() { return C::regs().CFR; }

    /// WDGA. Set by software, cleared only by a reset (fact 3).
    static bool enabled() { return (C::regs().CR & Bits::cr_wdga) != 0u; }
    /// T[6:0] as it stands - a live read of a free-running counter.
    static uint8_t counter() { return static_cast<uint8_t>(C::regs().CR & Bits::cr_t_mask); }
    static WwdgPrescaler prescaler() {
        return static_cast<WwdgPrescaler>((C::regs().CFR & Bits::cfr_wdgtb_mask) >>
                                          Bits::cfr_wdgtb_pos);
    }
    static uint8_t window() { return static_cast<uint8_t>(C::regs().CFR & Bits::cfr_w_mask); }
    static bool early_wakeup_enabled() { return (C::regs().CFR & Bits::cfr_ewi) != 0u; }

    // ---- configuration -----------------------------------------------------

    /**
     * Write CFR: prescaler, window, and the early-wakeup enable.
     *
     * Legal at any time, a single store that waits for nothing - CFR is
     * not enable-protected and this chapter has no synchronization at
     * all, both registers being on the bus clock. EWI is a set-only bit,
     * so a configuration that clears it does not disarm an interrupt
     * already enabled (fact 3): `early_wakeup` reads back as a promise
     * only in the direction that can be kept. When a new prescaler takes
     * effect is the silicon's: on the STM32H562 a change from /8 to /1 put
     * the next step up to 128 steps of /1 after the following refresh
     * (docs/stm32h5/reset.md, "Bench findings").
     */
    static bool configure(const WwdgConfig& cfg) {
        if (!wwdg_config_valid(cfg)) {
            return false;
        }
        C::regs().CFR = (static_cast<uint32_t>(cfg.prescaler) << Bits::cfr_wdgtb_pos) |
                        static_cast<uint32_t>(cfg.window) |
                        (cfg.early_wakeup ? Bits::cfr_ewi : 0u);
        return true;
    }

    /// Compile-time twin.
    template <WwdgConfig cfg>
    static bool configure() {
        static_assert(wwdg_config_valid(cfg),
                      "WwdgConfig: W is a seven-bit field, and a window below 0x40 "
                      "can never be served - a refresh is legal only while the "
                      "counter is at or below W and above 0x3F (RM0444 29.3.3, "
                      "RM0481 50.4.4). Wwdg::force_reset() is how to ask for a "
                      "reset deliberately");
        return configure(cfg);
    }

    /**
     * Reload the counter. T6 is forced set, which is 29.3.3 / 50.4.5's
     * Warning ("always write 1 in the T6 bit to avoid generating an
     * immediate reset") made structural: a value below 0x40 cannot be
     * reached through this verb.
     *
     * WDGA is a set-only bit, so this write cannot disarm a running
     * watchdog and does not need to read CR first: one store, from any
     * context. A refresh made while the counter is above the window is a
     * reset, which is the whole point of the peripheral: the caller
     * times it.
     */
    [[gnu::always_inline]] static void refresh(uint8_t counter_value = 0x7Fu) {
        C::regs().CR = static_cast<uint32_t>(counter_value) | Bits::cr_t6;
    }

    /**
     * Start the watchdog with the counter at `counter_value`. One way
     * (fact 3): "it cannot be disabled again, except by a reset". One
     * store; the refresh that must follow is the caller's, inside the
     * window it configured.
     */
    static void start(uint8_t counter_value = 0x7Fu) {
        C::regs().CR = Bits::cr_wdga | static_cast<uint32_t>(counter_value) | Bits::cr_t6;
    }

    /**
     * Reset the device now, by activating the watchdog with T6 CLEAR -
     * 29.3.3 / 50.4.4's own note ("the T6 bit can be used to generate a
     * software reset"). Distinct from a core reset in what the next boot
     * is told: this one raises WWDGRSTF in the family's reset flags, so
     * two intentions can cross a reset with no surviving RAM at all.
     *
     * Not [[noreturn]]: whether the CPU retires another instruction
     * first is the silicon's business, not this driver's promise.
     */
    static void force_reset() { C::regs().CR = Bits::cr_wdga; }

    // ---- the early-wakeup interrupt ----------------------------------------

    /// EWIF. Raised at 0x40 whether or not the interrupt is enabled
    /// (fact 4), which is what lets a disarmed block be timed.
    static bool flag() { return (C::regs().SR & Bits::sr_ewif) != 0u; }

    /// rc_w0: the flag is cleared by writing ZERO to it, and writing one
    /// has no effect - the opposite discipline to the write-one-to-clear
    /// registers elsewhere in both families.
    static void clear_flag() { C::regs().SR = 0u; }

    /// The ISR body: the program binds the family's WWDG vector and
    /// calls this. Returns true when the early warning was what fired.
    ///
    /// It does not refresh. Whether the warning is a "recover and carry
    /// on" or a "log and let it reset" is 29.4 / 50.5's own alternative,
    /// and therefore the application's policy.
    [[gnu::always_inline]] static bool isr() {
        if (!flag()) {
            return false;
        }
        clear_flag();
        return true;
    }

    // ---- debug -------------------------------------------------------------

    /// The family's debug freeze bit for this block: whether the counter
    /// stops while a debugger halts the core. Each family's traits say
    /// what its debug unit needs before the bit takes a store.
    static bool debug_freeze() { return C::debug_freeze(); }
    static void debug_freeze(bool on) { C::debug_freeze(on); }
};

} // namespace brio
