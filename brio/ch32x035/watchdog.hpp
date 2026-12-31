/*
 * watchdog.hpp (ch32x035)
 *
 * The two watchdogs of the CH32X035 and the CH32X033: the independent one
 * (CH32X035RM ch. 5), a twelve-bit down-counter that nothing but a reset
 * stops, and the window one (ch. 6), a seven-bit down-counter on HCLK that
 * resets the chip both when it is refreshed too late and when it is refreshed
 * too early. Both are ST's, version 1 of each, so their drivers are
 * brio/st/iwdg_v1.hpp and brio/st/wwdg_v1.hpp: read their opening comments
 * for the verbs and every rule of calling. This file states what the family
 * decides around the two blocks and gives the drivers the names a program
 * uses:
 *
 *   Iwdg, IwdgConfig, IwdgPrescaler, and iwdg_clock_hz, the rate it counts
 *   Wwdg, WwdgConfig, WwdgPrescaler
 *
 *     (void)brio::Iwdg::arm({.prescaler = brio::IwdgPrescaler::div32,
 *                            .reload = 1464});        // a second
 *     for (;;) {
 *         kernel.step();
 *         brio::Iwdg::refresh();
 *     }
 *
 * (The loop is a sketch: `kernel.step()` stands for the program's work
 * between two refreshes.) Which reset happened is read at the next boot with
 * Rcc::reset_flags() (rcc_iwdgrstf, rcc_wwdgrstf), and Rcc::
 * clear_reset_flags() makes ready for the next.
 *
 * The family's facts:
 *
 *  - There is no low-speed oscillator. The independent watchdog counts the
 *    HSI divided by 1024 (5.2.1), 46.875 kHz and as good as the HSI is: -2.6 to
 *    +2.2 % over -40 to 85 degrees (data sheet, table 3-9). So a time-out is
 *    known to a few hundredths, where an LSI's is known to a factor. It also
 *    fails with the system clock: it does not guard against the loss of the
 *    oscillator the core runs on. A started watchdog forces the HSI on
 *    (3.3.3.3).
 *  - No bit and no oscillator says that the independent watchdog runs, so
 *    there is no running() here.
 *  - The debug unit's freeze bits, IWDG_STOP and WWDG_STOP in DBGMCU_CR
 *    (23.2.1), are read here and not written: the register is a CSR of the
 *    core, and what a write from the running program does has not been tried
 *    on this part.
 *
 * What is not here. The option byte that starts the independent watchdog at
 * every boot without software (IWDG_SW): the option bytes are the flash
 * chapter's.
 */

#pragma once

#include <stdint.h>

#include "ch32x035/chip.hpp"
#include "ch32x035/clock.hpp"
#include "ch32x035/device.hpp"
#include "st/iwdg_v1.hpp"
#include "st/wwdg_v1.hpp"
#include "util/register.hpp"

namespace brio {

/// The rate the independent watchdog's prescaler divides: HSI / 1024 (5.2.1).
/// iwdg_nominal_ms(prescaler, reload, iwdg_clock_hz) is a time-out.
inline constexpr uint32_t iwdg_clock_hz = hsi_hz / 1024u;

namespace detail {
/// DBGMCU_CR (23.2.1), the core's CSR 0x7C0. Read alone (the file header).
[[gnu::always_inline]] inline uint32_t dbgmcu_cr() {
    uint32_t v;
    __asm__ volatile("csrr %0, 0x7C0" : "=r"(v));
    return v;
}
} // namespace detail

/// The independent watchdog (IwdgV1Chip): no window and no clock gate.
struct Ch32x035Iwdg : Ch32x035Chip {
    using Regs = IwdgV1Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(pb1_base + 0x3000); }

    /// The HSI runs before the start (it is the clock out of a reset), and
    /// chapter 5 does not say whether an update crosses on a stopped watchdog,
    /// nor whether the "up to 5 HSI cycles" of 5.3.4 are of the HSI or of the
    /// HSI / 1024 the counter takes. Not measured. arm() is right either way.
    static constexpr bool clocked_unstarted = true;

    /// Six steps of the slowest prescaler, 6 x 256 / 45.6 kHz, are 34 ms, 1.6
    /// million cycles at 48 MHz; a turn of sync()'s loop is at least
    /// Ch32x035Chip::poll_turn_cycles, so 800'000 turns are 2.4 times the
    /// crossing.
    static constexpr uint32_t sync_turns = 800'000;

    /// DBGMCU_CR.IWDG_STOP, bit 8.
    static bool debug_freeze() { return (detail::dbgmcu_cr() & (1UL << 8)) != 0u; }
};

/// The window watchdog (WwdgV1Chip), counting HCLK / 4096.
struct Ch32x035Wwdg : Ch32x035Chip {
    using Regs = WwdgV1Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(pb1_base + 0x2C00); }

    /// Entry 16 of the vector table, wwdg_handler.
    static constexpr Irq irq() { return Irq::wwdg; }

    /// RCC_APB1PCENR.WWDGEN, clear at reset. 6.2.1 offers closing it as a way
    /// to suspend the count.
    static constexpr bool gate_closes = true;
    static void bus_clock(bool on) {
        if (on) {
            Rcc::enable(Bus::pb1, rcc_pb1_wwdg);
        } else {
            Rcc::disable(Bus::pb1, rcc_pb1_wwdg);
        }
    }
    static bool bus_clock() { return Rcc::enabled(Bus::pb1, rcc_pb1_wwdg); }

    /// NOT MEASURED ON THIS FAMILY. 6.2.1 has the counter run "regardless of
    /// whether the watchdog function is on or not", and the same sentence is
    /// false of the CH32V006, the CH32V003, the CH32V203 and the CH32V303,
    /// whose counter stands still until WDGA is set. A program that starts the
    /// watchdog before it times it is right either way.
    static constexpr bool counts_unstarted = false;

    /// RCC_APB1PRSTR.WWDGRST, "equivalent to the role of reset" (6.2.1's
    /// note): WDGA cleared.
    static void block_reset() { (void)Rcc::reset(Bus::pb1, rcc_pb1_wwdg); }

    /// DBGMCU_CR.WWDG_STOP, bit 9.
    static bool debug_freeze() { return (detail::dbgmcu_cr() & (1UL << 9)) != 0u; }
};

static_assert(IwdgV1Chip<Ch32x035Iwdg> && WwdgV1Chip<Ch32x035Wwdg>);

using Iwdg = IwdgV1<Ch32x035Iwdg>;
using IwdgConfig = Iwdg::Config;
using IwdgPrescaler = Iwdg::Prescaler;

using Wwdg = WwdgV1<Ch32x035Wwdg>;
using WwdgConfig = Wwdg::Config;
using WwdgPrescaler = Wwdg::Prescaler;

} // namespace brio
