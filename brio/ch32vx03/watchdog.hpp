/*
 * watchdog.hpp (ch32vx03)
 *
 * The two watchdogs of the CH32V203 and the CH32V303, the same two blocks
 * on every device class: the independent one (CH32FV2x_V3xRM ch. 7), a
 * twelve-bit down-counter on the LSI that nothing but a reset stops, and
 * the window one (ch. 8), a seven-bit down-counter on PCLK1 that resets the
 * chip both when it is refreshed too late and when it is refreshed too
 * early. Both are ST's, version 1 of each, so their drivers are
 * brio/st/iwdg_v1.hpp and brio/st/wwdg_v1.hpp: read their opening comments
 * for the verbs and every rule of calling. This file states what the family
 * decides around the two blocks and gives the drivers the names a program
 * uses:
 *
 *   Iwdg, IwdgConfig, IwdgPrescaler
 *   Wwdg, WwdgConfig, WwdgPrescaler
 *
 *     (void)brio::Iwdg::arm({.prescaler = brio::IwdgPrescaler::div32,
 *                            .reload = 249});
 *     for (;;) {
 *         kernel.step();
 *         brio::Iwdg::refresh();
 *     }
 *
 * (The loop is a sketch: `kernel.step()` stands for the program's work
 * between two refreshes.) Which reset happened is read at the next boot
 * through ch32vx03/reset.hpp's flags.
 *
 * The family's facts, each with its measurement in docs/ch32vx03/watchdog.md:
 *
 *  - The LSI is an uncalibrated RC, device::lsi_min_hz to lsi_max_hz, a
 *    spread of 1.8 to one at the least on every part of the two series. A
 *    refresh must come closer than the time-out at the fast corner:
 *    iwdg_nominal_ms(prescaler, reload, device::lsi_max_hz).
 *  - The start key forces the LSI on whatever the program did with LSION,
 *    and it cannot then be switched off (3.3.5.4). No bit of the watchdog
 *    says that it runs, so that is the witness running() reads.
 *  - An update of the prescaler or of the reload crosses while the LSI
 *    runs, and never while it does not. arm() starts the watchdog first and
 *    so has its oscillator; it waits for the two crossings, which begin when
 *    the LSI has started. A program that sets the registers before it commits
 *    starts the oscillator itself: Rcc::lsi_start(), configure(), start().
 *  - The window watchdog's counter stands still until it is started, and a
 *    pulse of its reset line stops it again (reset_block()).
 *  - The debug unit's freeze bits, IWDG_STOP and WWDG_STOP in DBGMCU_CR
 *    (34.2.1), are read here and never written: the register is a CSR of the
 *    core, and a csrw to it from the running program resets the part.
 *
 * What is not here. The option byte that starts the independent watchdog at
 * every boot without software (IWDG_SW): the option bytes are the flash
 * chapter's. What a bounded wait for a crystal does about a running watchdog
 * is ch32vx03/watchdog_wait.hpp's.
 */

#pragma once

#include <stdint.h>

#include "ch32vx03/chip.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/device.hpp"
#include "st/iwdg_v1.hpp"
#include "st/wwdg_v1.hpp"
#include "util/register.hpp"

namespace brio {

namespace detail {
/// DBGMCU_CR (34.2.1), the core's CSR 0x7C0. Read alone (the file header).
[[gnu::always_inline]] inline uint32_t dbgmcu_cr() {
    uint32_t v;
    __asm__ volatile("csrr %0, 0x7C0" : "=r"(v));
    return v;
}
} // namespace detail

/// The independent watchdog (IwdgV1Chip): no window and no clock gate.
struct Ch32vx03Iwdg : Ch32vx03Chip {
    using Regs = IwdgV1Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(pb1_base + 0x3000); }

    /// The witness of running(): an LSI that is ready while nothing in the
    /// program asked for it is the watchdog's doing (3.3.5.4). A program that
    /// runs the LSI for its own reasons - an RTC on it, a measurement - cannot
    /// ask this, and the answer says so by being false.
    static bool started() { return Rcc::lsi_ready() && !Rcc::lsi_enabled(); }

    /// Six steps of the slowest prescaler at the lowest rate of the two
    /// series, 6 x 256 / 25 kHz, are 61 ms, 8.8 million cycles at 144 MHz; a
    /// turn of sync()'s loop is at least Ch32vx03Chip::poll_turn_cycles, so
    /// four million turns are 2.2 times the crossing, and the 77 ms left hold
    /// the oscillator's start, 5 ms typical (CH32V203 data sheet, table 4-14).
    static constexpr uint32_t sync_turns = 4'000'000;

    /// DBGMCU_CR.IWDG_STOP, bit 8.
    static bool debug_freeze() { return (detail::dbgmcu_cr() & (1UL << 8)) != 0u; }
};

/// The window watchdog (WwdgV1Chip), counting PCLK1 / 4096.
struct Ch32vx03Wwdg : Ch32vx03Chip {
    using Regs = WwdgV1Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(pb1_base + 0x2C00); }

    /// The block's own vector, wwdg_handler.
    static constexpr Irq irq() { return Irq::wwdg; }

    /// RCC_PB1PCENR.WWDGEN, clear at reset. What it gates is the block's
    /// clock: with it closed CTLR and CFGR read their reset values and a write
    /// is dropped (measured on both series), and closing it is 8.2.1's own way
    /// to suspend a count.
    static constexpr bool gate_closes = true;
    static void bus_clock(bool on) {
        if (on) {
            Rcc::enable(Bus::pb1, rcc_pb1_wwdg);
        } else {
            Rcc::disable(Bus::pb1, rcc_pb1_wwdg);
        }
    }
    static bool bus_clock() { return Rcc::enabled(Bus::pb1, rcc_pb1_wwdg); }

    /// With WDGA clear the counter holds what the last write put in it, 0x7F
    /// for 20 ms (measured on the CH32V203C8T6, the CH32V303CBT6 and the
    /// CH32V303VCT6), against 8.2.1, by which it counts down "no matter whether
    /// the watchdog function is enabled or not".
    static constexpr bool counts_unstarted = false;

    /// RCC_PB1PRSTR.WWDGRST: WDGA back to zero with every other bit (8.2.1).
    static void block_reset() { Rcc::reset(Bus::pb1, rcc_pb1_wwdg); }

    /// DBGMCU_CR.WWDG_STOP, bit 9.
    static bool debug_freeze() { return (detail::dbgmcu_cr() & (1UL << 9)) != 0u; }
};

static_assert(IwdgV1Chip<Ch32vx03Iwdg> && WwdgV1Chip<Ch32vx03Wwdg>);

using Iwdg = IwdgV1<Ch32vx03Iwdg>;
using IwdgConfig = Iwdg::Config;
using IwdgPrescaler = Iwdg::Prescaler;

using Wwdg = WwdgV1<Ch32vx03Wwdg>;
using WwdgConfig = Wwdg::Config;
using WwdgPrescaler = Wwdg::Prescaler;

} // namespace brio
