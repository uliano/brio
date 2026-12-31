/*
 * reset.hpp
 *
 * The failing half of the CH32V00x platform: which reset happened, how
 * to cause one, the fault body that turns a crash into a note the next
 * boot can read, and the two watchdogs. The smallest use, beside the
 * platform's glue (docs/ch32v00x/platform.md, "How to use it"):
 *
 *     BRIO_CH32_VECTOR(fault_handler) { brio::fault_reset<P>(); }
 *
 * A reboot on purpose is Reset::software(); a panic that must be seen
 * at the next boot goes through panic<P, ResetReporter>(code, context)
 * (kernel/panic.hpp); Reset::take_flags() at boot reads the flags'
 * history and clears it.
 *
 * Who calls what. fault_reset<P>() is the body of the fault vector the
 * program binds, and runs nowhere else; Wwdg::isr() is the body of the
 * WWDG's vector. Nothing here masks interrupts. The Reset and watchdog
 * verbs are register accesses with no guard of their own:
 * Reset::clear_flags() and the WWDG's bus gate are read-modify-writes
 * of RCC registers other verbs share (RCC_RSTSCKR holds the LSI's bits
 * too), so a program calls them from one context at a time.
 * Iwdg::configure(), arm() and force_reset() wait, bounded, for the
 * update flags (some 40 us each; the bound turns a stopped block's hang
 * into a false); software() and fault_reset() do not return.
 *
 * The flags accumulate. RCC_RSTSCKR (RM 3.4.9) carries one bit per
 * reset source, and they stay set until the software writes RMVF, so a
 * read is a history since the last clear, not "the cause". PORRSTF is
 * set at power-on and reads 1 on a board that never cleared it. And
 * PINRSTF names the pin alone: on the STM32 this register descends
 * from, the pin flag is raised beside every system reset and can only
 * be trusted when it stands by itself; here a software reset leaves
 * SFTRSTF standing without PINRSTF (measured: 0x18000000 at the boot
 * after one, SFTRSTF and the power-on flag and nothing else), so each
 * flag means what it says.
 *
 * The reset request is the core's. There is no reset controller on
 * this family: the request is PFIC_CFGR.SYSRESET written together with
 * its key (QingKe V2 manual 3.1, KEY3 = 0xBEEF in the high half), and
 * it shows up as SFTRSTF at the next boot.
 *
 * The fault body does not go through panic(). panic() ends in
 * break_here(), which on this core is `ebreak`, and `ebreak` with no
 * debugger attached lands in the fault vector - so a fault body that
 * called panic() would re-enter itself. It writes the same record
 * panic() would, by hand, and resets; and it never overwrites a record
 * that already stands, because with no debugger panic()'s own ebreak
 * arrives here, and clobbering the record would turn every diagnosed
 * panic into a kernel_fault.
 *
 * The two watchdogs (RM ch. 4 and 5) live here as well, because what
 * they do is a reset. They are ST's, version 1 of each, so the drivers
 * are brio/st/iwdg_v1.hpp and brio/st/wwdg_v1.hpp and what is here is
 * this family's table of the two: where they sit, the clock gate, the
 * interrupt line, the debugger's freeze bits, and the two things that
 * are not as on an STM32 - the window watchdog's counter stands still
 * until it is started, and a reset line of the block stops it again.
 *
 * Not here: the reset-related option bytes (the RST pin choice, the
 * standby reset, IWDG_SW), which are the flash chapter's.
 */

#pragma once

#include <stdint.h>

#include "ch32v00x/chip.hpp"
#include "ch32v00x/clock.hpp"
#include "ch32v00x/device.hpp"
#include "kernel/panic.hpp"
#include "kernel/platform.hpp"
#include "st/iwdg_v1.hpp"
#include "st/wwdg_v1.hpp"
#include "util/register.hpp"

namespace brio {

/// One bit per reset source, exactly as RCC_RSTSCKR carries them.
struct ResetFlag {
    static constexpr uint32_t window_watchdog      = 1UL << 30;  ///< WWDGRSTF
    static constexpr uint32_t independent_watchdog = 1UL << 29;  ///< IWDGRSTF
    static constexpr uint32_t software             = 1UL << 28;  ///< SFTRSTF
    static constexpr uint32_t power                = 1UL << 27;  ///< PORRSTF
    static constexpr uint32_t pin                  = 1UL << 26;  ///< PINRSTF, the NRST pin alone
    static constexpr uint32_t opcm                 = 1UL << 25;  ///< OPCMRSTF
    static constexpr uint32_t adc                  = 1UL << 23;  ///< ADCRSTF

    static constexpr uint32_t all = window_watchdog | independent_watchdog | software |
                                    power | pin | opcm | adc;
    static constexpr uint32_t watchdog = window_watchdog | independent_watchdog;
};

/// RCC_RSTSCKR's own bits beside the flags.
inline constexpr uint32_t rstsckr_rmvf   = 1UL << 24;
inline constexpr uint32_t rstsckr_lsirdy = 1UL << 1;
inline constexpr uint32_t rstsckr_lsion  = 1UL << 0;

/// PFIC_CFGR: the key the reset bit must be written with.
inline constexpr uint32_t pfic_key3      = 0xBEEF0000UL;
inline constexpr uint32_t pfic_sysreset  = 1UL << 7;

/**
 * The reset flags, and the core's way of causing a reset.
 */
struct Reset {
    Reset() = delete;

    /// The flags as they stand. Non-destructive.
    static uint32_t flags() { return rcc()->RSTSCKR & ResetFlag::all; }

    /// Clear every flag through RMVF, leaving the LSI bits the register
    /// shares with the clock tree alone. RMVF is a plain bit: set, the
    /// flags go, put back to zero so the next boot's read is clean.
    static void clear_flags() {
        rcc()->RSTSCKR = rcc()->RSTSCKR | rstsckr_rmvf;
        rcc()->RSTSCKR = rcc()->RSTSCKR & ~rstsckr_rmvf;
    }

    /// Read-and-clear: the boot verb, called once early in main().
    static uint32_t take_flags() {
        const uint32_t f = flags();
        clear_flags();
        return f;
    }

    /// Reset the device now; never returns. Shows up as SFTRSTF - alone -
    /// at the next boot. The spin after the store is for the compiler and for the
    /// few cycles the request takes to land.
    [[noreturn]] static void software() {
        pfic()->CFGR = pfic_key3 | pfic_sysreset;
        for (;;) {
        }
    }
};

// =============================================================================
// The watchdogs: brio/st/iwdg_v1.hpp and brio/st/wwdg_v1.hpp over this table
// =============================================================================

namespace detail {
/// DBGMCU_CR, the debug module's configuration word: a CSR of the core at
/// 0x7C0 and no register of a peripheral (CH32V00XRM 21.2.1, CH32V003RM
/// 18.2.1). Read alone: what a write from the running program does has not
/// been tried on this family, and on the CH32V203 it resets the part.
[[gnu::always_inline]] inline uint32_t dbgmcu_cr() {
    uint32_t v;
    asm volatile("csrr %0, 0x7C0" : "=r"(v));
    return v;
}
} // namespace detail

/// The CH32V00x's independent watchdog (CH32V00XRM ch. 4, CH32V003RM ch. 4):
/// ST's version 1, no window. It has no clock gate, and it counts the LSI,
/// about 128 kHz here where an STM32's is about 32: a time-out is computed at
/// lsi_hz or at a rate measured on the die, never at
/// iwdg_nominal_ms()'s default.
struct Ch32v00xIwdg : Ch32v00xChip {
    using Regs = IwdgV1Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(pb1_base + 0x3000); }

    /// Six steps of the slowest prescaler at the LSI's floor, 6 x 256 /
    /// 90 kHz (CH32V006 data sheet, table 3-12), are 17 ms, 820'000 cycles at
    /// 48 MHz; a turn of sync()'s loop is at least Ch32v00xChip::
    /// poll_turn_cycles, so 400'000 turns are 2.4 times the crossing.
    static constexpr uint32_t sync_turns = 400'000;

    /// DBGMCU_CR.IWDG_STOP, bit 8.
    static bool debug_freeze() { return (detail::dbgmcu_cr() & (1UL << 8)) != 0u; }
};

/// The CH32V00x's window watchdog (CH32V00XRM ch. 5, CH32V003RM ch. 5): ST's
/// version 1, counting HCLK / 4096.
struct Ch32v00xWwdg : Ch32v00xChip {
    using Regs = WwdgV1Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(pb1_base + 0x2C00); }

    /// Entry 16 of the vector table, wwdg_handler.
    static constexpr Irq irq() { return Irq::wwdg; }

    /// RCC_PB1PCENR.WWDGEN, clear at reset, set and cleared by software (3.4.8).
    /// 5.2.1 offers closing it as a way to suspend the count.
    static constexpr bool gate_closes = true;
    static void bus_clock(bool on) { Rcc::clock(Bus::pb1, rcc_pb1_wwdg, on); }
    static bool bus_clock() { return Rcc::clock(Bus::pb1, rcc_pb1_wwdg); }

    /// The counter stands still until WDGA is set, against 5.2.1, by which it
    /// runs "regardless of whether the watchdog function is turned on or not":
    /// 0x7F for 100 ms with WDGA clear, and EWIF never raised (measured on the
    /// CH32V006F8U6 and the CH32V003F4P6).
    static constexpr bool counts_unstarted = false;

    /// RCC_PB1PRSTR.WWDGRST: "equivalent to the role of reset" (5.2.1's note),
    /// WDGA cleared.
    static void block_reset() { Rcc::reset(Bus::pb1, rcc_pb1_wwdg); }

    /// DBGMCU_CR.WWDG_STOP, bit 9.
    static bool debug_freeze() { return (detail::dbgmcu_cr() & (1UL << 9)) != 0u; }
};

static_assert(IwdgV1Chip<Ch32v00xIwdg> && WwdgV1Chip<Ch32v00xWwdg>);

/// The names a program uses. iwdg_config_valid(), iwdg_divider(),
/// iwdg_nominal_ms(), wwdg_config_valid(), wwdg_step_cycles() and
/// wwdg_timeout_us() come with them (docs/st/iwdg_v1.md, wwdg_v1.md).
using Iwdg = IwdgV1<Ch32v00xIwdg>;
using IwdgConfig = Iwdg::Config;
using IwdgPrescaler = Iwdg::Prescaler;

using Wwdg = WwdgV1<Ch32v00xWwdg>;
using WwdgConfig = Wwdg::Config;
using WwdgPrescaler = Wwdg::Prescaler;

/// The panic Reporter that ends in a reset instead of a halt: the
/// breadcrumb is written by panic() before this runs, and the next boot
/// takes it.
struct ResetReporter {
    static void report(PanicCode, uint8_t) { Reset::software(); }
};

/**
 * The fault vector's body: record the wreck and reset. An app binds it:
 *
 *     BRIO_CH32_VECTOR(fault_handler) {
 *         brio::fault_reset<brio::Ch32v00xPlatform<>>();
 *     }
 *
 * An existing record is not overwritten (see the file header).
 */
template <Platform P>
[[noreturn]] void fault_reset(uint8_t context = 0) {
    if (P::panic_record().magic != panic_magic) {
        record_panic<P>(PanicCode::kernel_fault, context);
    }
    Reset::software();
}

} // namespace brio
