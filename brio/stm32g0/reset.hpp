/*
 * reset.hpp
 *
 * Why the program is running, and how to end it on purpose (STM32G0):
 * the RCC's reset flags (RM0444 5.1, 5.4.24), the two watchdogs the
 * family carries - the independent one on its own oscillator (ch. 28)
 * and the system window watchdog on the bus clock (ch. 29) - and the
 * fault handler body that turns a crash into a message the next boot
 * can read. `Reset` reads and clears the flags and requests a reset;
 * `Iwdg` and `Wwdg` are the two watchdogs; `hard_fault_reset<P>()` and
 * `ResetReporter` are the fault's and the panic's way out.
 *
 *     const uint32_t why = brio::Reset::take_flags();   // once, at boot
 *     if (why & brio::ResetFlag::watchdog) { ... }       // a recovery boot
 *     (void)brio::Iwdg::arm(brio::IwdgConfig{.prescaler = brio::IwdgPrescaler::div8,
 *                                            .reload = 0x0EEE});
 *     for (;;) { brio::Iwdg::refresh(); ... }            // about a second of rope
 *
 * Which context calls what. `take_flags()`, the two `configure()`s and
 * the two `arm()`/`start()`s are setup's, in main(): each is a
 * read-modify-write or a keyed sequence that a second caller could
 * tear. `Iwdg::refresh()` and `Wwdg::refresh()` are single stores and
 * may be made from any context - an active object's handler (an active
 * object is a brio task the kernel serves one event at a time) or an
 * interrupt handler - but a refresh outside the window is a reset, so
 * the caller times it. `Iwdg::configure()` and `arm()` spin, bounded,
 * for the watchdog's own clock domain to take each value (about 0.6 s
 * at 64 MHz before they give up on a stopped watchdog); nothing here
 * masks interrupts. `Wwdg::isr()` is the body the app binds to
 * WWDG_IRQHandler; `hard_fault_reset<P>()` is the body it binds to
 * HardFault_Handler, and runs in the fault. `Reset::software()` never
 * returns; the two watchdogs' `force_reset()` do, for the time the
 * watchdog takes to fire (the IWDG's 31 ms at /256, measured, about a
 * millisecond at /4: its force_reset() says so), and a caller that
 * means to end there spins.
 *
 * This is the other half of the panic breadcrumb. The kernel writes a
 * PanicRecord into reset-surviving storage (kernel/panic.hpp,
 * Stm32g0Platform::panic_record) and hands over to a Reporter - the
 * type a program gives panic() to say what happens once the record is
 * written - whose job may be "reset now and report at the next boot";
 * panic.hpp's contract then says to cross-check the target's
 * reset-cause register for the full story. `Reset::take_flags()` is
 * that cross-check, `Reset::software()` is one way of causing the
 * reset, `Iwdg` and `Wwdg` are two more, and `hard_fault_reset<P>()` is
 * the body an app binds to HardFault_Handler so a fault leaves a note
 * instead of a spin.
 *
 * Three facts of this silicon shape everything below.
 *
 * 1. The flags accumulate, and there is no "the cause". RCC_CSR's seven
 *    reset flags are set by hardware and "cleared by setting the RMVF
 *    bit" - nothing else clears them, and 5.4.24 says the register is
 *    "reset upon system reset, except for reset flags that are only
 *    reset upon power reset". So this register is a HISTORY and not a
 *    single cause, and the verb is read-and-clear: `take_flags()`.
 *    Worse than a history: PINRSTF is a catch-all - 5.4.24 bit 26 sets
 *    it "when a reset from the PF2-NRST pin occurs OR when a system
 *    reset is triggered by any other source" - so a lone PINRSTF is the
 *    only reading that means "the pin", and every other source raises
 *    it alongside its own bit (measured: docs/stm32g0/reset.md). That
 *    is why this file offers no `cause()` enum: with an accumulating
 *    register and a catch-all bit, the cause is not a function of the
 *    register's value. An
 *    application clears the flags when it has read them, and what it
 *    sees at the next boot is the delta.
 *
 * 2. RCC_CSR is a shared register, and the two halves have two owners.
 *    Bits 31..23 are this chapter's (the flags and RMVF); bits 1..0 are
 *    the clock tree's (LSION/LSIRDY) and belong to stm32g0/clock.hpp's
 *    `Rcc`, which is where the LSI verbs live. Every write here is a
 *    read-modify-write that preserves the other owner's bits.
 *
 * 3. The watchdogs are ST's blocks, driven by version: the independent one
 *    is version 2 (brio/st/iwdg_v1.hpp, docs/st/iwdg_v1.md) and the window
 *    one version 2 (brio/st/wwdg_v1.hpp, docs/st/wwdg_v1.md). This file
 *    binds them to the chip and gives them their names. The STM32G0's own:
 *    the LSI the IWDG counts is 29.5 to 34 kHz over the full range
 *    (DS13560 table 46), so a margin here is a real margin; the WWDG
 *    counts PCLK; and the two debug freeze bits sit behind
 *    RCC_APBENR1.DBGEN, clear at reset. No register says whether the IWDG
 *    runs, and LSIRDY standing with LSION clear is not that bit, whatever
 *    5.4.24's list of requestors invites: the RTC domain survives a system
 *    reset, and with RTCSEL = LSI it forces the oscillator too.
 *
 * Errata: ES0548 Rev 3 has no item for the IWDG, the WWDG or the reset
 * flags on either revision - the errata's only LSI item, 2.2.1, is
 * conditioned on "LSI clocks the RTC, or it clocks the clock security
 * system on LSE", neither of which this file can bring about (and its
 * own workaround is keyed on PWRRSTF, a flag this file reads).
 *
 * Not built (docs/stm32g0/reset.md carries the list): the option bytes
 * that decide the watchdogs' hardware/software mode and their behaviour
 * in Stop and Standby (IWDG_SW, IWDG_STOP, IWDG_STDBY, WWDG_SW,
 * nRST_STOP/STDBY/SHDW behind LPWRRSTF) - read-only facts here, because
 * writing FLASH_OPTR belongs to stm32g0/flash.hpp and a bad option byte
 * bricks a board; the NRST pin's three modes; and the PWR side of
 * PWRRSTF, the BOR levels, which are option bytes too.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "kernel/panic.hpp"
#include "kernel/platform.hpp"
#include "st/iwdg_v1.hpp"
#include "st/wwdg_v1.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"

namespace brio {

// =============================================================================
// The reset flags (RCC_CSR, RM0444 5.4.24)
// =============================================================================

/// One bit per reset source, exactly as RCC_CSR carries them. They
/// ACCUMULATE until RMVF is written, so these are masks and not an
/// enumeration of "the cause" (see fact 1 in this file's header).
struct ResetFlag {
    /// LPWRRSTF: an illegal Stop / Standby / Shutdown entry, and only
    /// when the matching nRST_* option byte enables that reset.
    static constexpr uint32_t low_power = RCC_CSR_LPWRRSTF;
    /// WWDGRSTF: the window watchdog bit the counter or a bad refresh.
    static constexpr uint32_t window_watchdog = RCC_CSR_WWDGRSTF;
    /// IWDGRSTF: the independent watchdog reached zero, or was refreshed
    /// outside its window.
    static constexpr uint32_t independent_watchdog = RCC_CSR_IWDGRSTF;
    /// SFTRSTF: the core's own SYSRESETREQ (Reset::software()).
    static constexpr uint32_t software = RCC_CSR_SFTRSTF;
    /// PWRRSTF: a power-on reset or a brown-out.
    static constexpr uint32_t power = RCC_CSR_PWRRSTF;
    /// PINRSTF: the NRST pin - OR ANY OTHER SYSTEM RESET SOURCE. It is
    /// a catch-all (5.4.24), so it only names the pin when it stands
    /// ALONE.
    static constexpr uint32_t pin = RCC_CSR_PINRSTF;
    /// OBLRSTF: the option byte loader restarted the device.
    static constexpr uint32_t option_loader = RCC_CSR_OBLRSTF;

    static constexpr uint32_t all =
        low_power | window_watchdog | independent_watchdog | software |
        power | pin | option_loader;

    /// The two watchdogs together, for a caller that only wants to know
    /// that one of them bit.
    static constexpr uint32_t watchdog = window_watchdog | independent_watchdog;
};

/**
 * The reset flags, and the CPU's own way of causing a reset.
 *
 * There is no reset CONTROLLER on this family: the flags live in the
 * RCC and the reset request lives in the core, so this type is the two
 * of them under one name, which is where an application looks for
 * either.
 */
struct Reset {
    Reset() = delete;

    /// The seven flags as they stand. Non-destructive: reading changes
    /// nothing, so the boot code may sample this as often as it likes.
    static uint32_t flags() { return RCC->CSR & ResetFlag::all; }

    /// Clear every flag through RMVF, preserving the LSI bits this
    /// register shares with the clock tree (fact 2).
    ///
    /// RMVF is a plain rw bit, not a strobe: it is set, the flags go,
    /// and it is put back to zero so the next boot's read of the
    /// register is clean.
    static void clear_flags() {
        RCC->CSR = RCC->CSR | RCC_CSR_RMVF;
        RCC->CSR = RCC->CSR & ~RCC_CSR_RMVF;
    }

    /// Read-and-clear: the boot verb, called once from setup. What comes
    /// back is the history since the last clear, and the register is
    /// empty afterwards, so the next boot reports only what happened in
    /// between.
    static uint32_t take_flags() {
        const uint32_t f = flags();
        clear_flags();
        return f;
    }

    /// True when `bits` (a sample of flags()) names only the NRST pin -
    /// the one reading PINRSTF can be trusted for, since every other
    /// system reset raises it too.
    static constexpr bool pin_only(uint32_t bits) {
        return (bits & ResetFlag::all) == ResetFlag::pin;
    }

    /**
     * Reset the device now, through the Cortex's SYSRESETREQ. Shows up
     * as SFTRSTF (beside PINRSTF) at the next boot. Callable from any
     * context, a fault handler included; it does not return.
     *
     * The mechanism is the core's, not the RCC's - which is why the
     * verb lives here but the code is CMSIS's. It carries the DSBs the
     * ARM ARM asks for.
     */
    [[noreturn]] static void software() {
        NVIC_SystemReset();
        for (;;) {  // NVIC_SystemReset is __NO_RETURN; this satisfies the
        }           // compiler on any CMSIS that forgets to say so.
    }
};

// =============================================================================
// The watchdogs: brio/st/iwdg_v1.hpp and brio/st/wwdg_v1.hpp over this table
// =============================================================================

/// The STM32G0's independent watchdog (RM0444 ch. 28): version 2 of the
/// block, with a window. It has no bus clock enable and answers its registers
/// out of reset.
struct Stm32g0Iwdg : Stm32g0Chip {
    using Regs = IwdgV2Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(IWDG_BASE); }

    /// Six steps of the slowest prescaler at the LSI's floor, 6 x 256 /
    /// 29.5 kHz (DS13560 table 46), are 52 ms, 3.4 million cycles at 64 MHz;
    /// a turn of sync()'s loop is at least Stm32g0Chip::poll_turn_cycles, so
    /// 4'000'000 turns are eight times the crossing. On a stopped watchdog
    /// they are what sync() costs to answer false: about 0.6 s at 64 MHz,
    /// measured.
    static constexpr uint32_t sync_turns = 4'000'000;

    /// DBG_APB_FZ1.DBG_IWDG_STOP (40.10.3). The register takes a store only
    /// with RCC_APBENR1.DBGEN set, which is clear at reset (5.4.15), and a
    /// system reset does not clear it: a program that cares opens the gate
    /// and writes the bit. A read-modify-write: setup's.
    static bool debug_freeze() { return (DBG->APBFZ1 & DBG_APB_FZ1_DBG_IWDG_STOP) != 0u; }
    static void debug_freeze(bool on) {
        DBG->APBFZ1 = on ? (DBG->APBFZ1 | DBG_APB_FZ1_DBG_IWDG_STOP) : (DBG->APBFZ1 & ~DBG_APB_FZ1_DBG_IWDG_STOP);
    }
};

/// The STM32G0's window watchdog (RM0444 ch. 29): version 2 of the block.
struct Stm32g0Wwdg : Stm32g0Chip {
    using Regs = WwdgV2Regs;
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(WWDG_BASE); }

    /// Position 0 of the vector table, the WWDG's alone (table 61).
    static constexpr IRQn_Type irq() { return WWDG_IRQn; }

    /// RCC_APBENR1.WWDGEN, clear at reset, set by software and "cleared by
    /// hardware system reset" (5.4.15): bus_clock(false) does not close it.
    static constexpr bool gate_closes = false;
    static void bus_clock(bool on) { Rcc::apb1_clock(RCC_APBENR1_WWDGEN, on); }
    static bool bus_clock() { return (RCC->APBENR1 & RCC_APBENR1_WWDGEN) != 0u; }

    /// DBG_APB_FZ1.DBG_WWDG_STOP, the other watchdog's neighbour.
    static bool debug_freeze() { return (DBG->APBFZ1 & DBG_APB_FZ1_DBG_WWDG_STOP) != 0u; }
    static void debug_freeze(bool on) {
        DBG->APBFZ1 = on ? (DBG->APBFZ1 | DBG_APB_FZ1_DBG_WWDG_STOP) : (DBG->APBFZ1 & ~DBG_APB_FZ1_DBG_WWDG_STOP);
    }
};

static_assert(IwdgV1Chip<Stm32g0Iwdg> && WwdgV1Chip<Stm32g0Wwdg>);

/// The names a program uses. iwdg_config_valid(), iwdg_divider(),
/// iwdg_nominal_ms(), wwdg_config_valid(), wwdg_step_cycles() and
/// wwdg_timeout_us() come with them (docs/st/iwdg_v1.md, wwdg_v1.md).
using Iwdg = IwdgV1<Stm32g0Iwdg>;
using IwdgConfig = Iwdg::Config;
using IwdgPrescaler = Iwdg::Prescaler;

using Wwdg = WwdgV1<Stm32g0Wwdg>;
using WwdgConfig = Wwdg::Config;
using WwdgPrescaler = Wwdg::Prescaler;

// =============================================================================
// Faults, and the breadcrumb across a reset
// =============================================================================

/**
 * A panic Reporter that ends the program with a system reset instead of
 * a spin, so the breadcrumb panic() has already written is reported at
 * the next boot rather than needing a debugger to be seen.
 *
 * panic() writes the record BEFORE any reporter runs, which is what
 * makes this composable at all: by the time report() is called the
 * information is already safe.
 */
struct ResetReporter {
    static void report(PanicCode, uint8_t) { Reset::software(); }
};

/**
 * The HardFault handler body: record the wreck and reset. It runs in
 * the fault, with whatever the fault left; it reads nothing but the
 * record's storage and never returns.
 *
 * An app binds it, the driver never names a vector:
 *
 *     extern "C" void HardFault_Handler() {
 *         brio::hard_fault_reset<brio::Stm32g0Platform>();
 *     }
 *
 * It does not go through panic(), and the reason is specific to this
 * core. panic() calls P::break_here(), which is BKPT, and on ARMv6-M a
 * BKPT with no debugger attached escalates to HardFault - taken from
 * inside HardFault that is a lockup, and a locked-up core does not
 * reach the reset. So this writes the same record panic() would, by
 * hand, and resets immediately. A debugger that is attached halts on
 * the fault itself long before this runs.
 *
 * The record survives because .noinit is NOLOAD and the crt neither
 * loads nor zeroes it - and because the magic word makes the claim
 * checkable rather than assumed: RM0444 promises nothing about SRAM
 * across a reset, and this
 * family can additionally be told by option byte to raise an NMI on the
 * first read of a never-written word (stm32g0/platform.hpp says where).
 *
 * An existing record is not overwritten, and that is what makes this
 * compose with panic(). With no debugger attached, panic()'s closing
 * BKPT escalates into exactly this handler; clobbering the record here
 * would turn every panic into a kernel_fault and throw away the code
 * the caller actually reported. So a valid record standing means the
 * fault is a CONSEQUENCE of something already diagnosed, and the only
 * thing left to do is the reset.
 */
template <Platform P>
[[noreturn]] void hard_fault_reset(uint8_t context = 0) {
    if (P::panic_record().magic != panic_magic) {
        record_panic<P>(PanicCode::kernel_fault, context);
    }
    Reset::software();
}

} // namespace brio
