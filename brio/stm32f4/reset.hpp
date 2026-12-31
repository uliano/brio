/*
 * reset.hpp
 *
 * Why the program is running, and how to end it on purpose (STM32F4):
 * the RCC's reset flags (RM0090 7.1, 7.3.21 - RM0390 6.3.21, RM0383
 * 6.3.21), the two watchdogs this family carries - the independent one
 * on its own oscillator (RM0090 ch. 21) and the system window watchdog
 * on the APB1 clock (ch. 22) - the four fault vectors a Cortex-M4 has
 * where an M0+ has one (PM0214 4.3.10..4.3.15), and the handler body
 * that turns a crash into a message the next boot can read.
 *
 * The smallest use (docs/stm32f4/reset.md carries it whole): the fault
 * body bound to the HardFault vector, the flags read once at boot, and
 * an independent watchdog armed and fed by the loop:
 *
 *     extern "C" void HardFault_Handler() {
 *         brio::hard_fault_reset<brio::Stm32f4Platform<>>();
 *     }
 *     const uint32_t why = brio::Reset::take_flags();   // once, at boot
 *     (void)brio::Iwdg::arm(brio::IwdgConfig{
 *         .prescaler = brio::IwdgPrescaler::div8, .reload = 0x0EEE});
 *     for (;;) { brio::Iwdg::refresh(); ... }
 *
 * Who calls what, and from where. take_flags() and clear_flags() are the
 * boot's, in main() before anything else clears the register; flags() is
 * one load, legal anywhere. The configuring verbs - Iwdg::arm(),
 * Iwdg::configure(), Wwdg::configure(), Wwdg::start(), Faults::enable()
 * and the two traps - are setup verbs for main(): each is a store or a
 * read-modify-write with no guard of its own, and nothing in this file
 * masks interrupts. Iwdg::arm() and Iwdg::configure() wait, bounded, for
 * each update to cross into the IWDG's clock domain (sync(): a poll
 * count, not a time; on a stopped watchdog the wait runs out, measured
 * at 355 ms, and the answer is false). The two refresh() verbs are one
 * store each, legal from any context. Wwdg::isr() is the body the
 * program's WWDG_IRQHandler calls. hard_fault_reset<P>() is the body the
 * program's fault handlers call; it never returns. Faults::read() and
 * take() are for a fault handler, before it hands over to that body.
 * This file owns no storage: the panic record is the platform's
 * (Stm32f4Platform::panic_record()), and a FaultRecord a handler banks
 * goes in storage of the program's own.
 *
 * This is the other half of the panic breadcrumb. The kernel writes a
 * PanicRecord into reset-surviving storage (kernel/panic.hpp,
 * Stm32f4Platform::panic_record) and hands over to a Reporter whose job
 * may be "reset now and report at the next boot"; panic.hpp's contract
 * then says to cross-check the target's reset-cause register for the
 * full story. `Reset::take_flags()` is that cross-check,
 * `Reset::software()` is one way of causing the reset, `Iwdg` and `Wwdg`
 * are two more, and `hard_fault_reset<P>()` is the body an app binds to
 * a fault vector so a fault leaves a note instead of a spin.
 *
 * Five facts of this silicon shape everything below.
 *
 * 1. The flags accumulate, and there is no "the cause". RCC_CSR's seven
 *    reset flags are set by hardware and every one of them is "cleared
 *    by writing to the RMVF bit" - nothing else clears them, and 7.3.21
 *    says the register is "reset by system reset, except reset flags by
 *    power reset only". So this register is a history and not a single
 *    cause, and the boot verb is read-and-clear: `take_flags()`. What a
 *    boot sees is the delta since the last clear. PINRSTF is described
 *    here as the pin's alone ("set by hardware when a reset from the
 *    NRST pin occurs"), but the pad is driven low by the internal reset
 *    sources, so a software reset raises it too (measured:
 *    docs/stm32f4/reset.md). `pin_only()` is therefore the only reading
 *    PINRSTF can be trusted for, and this file offers no `cause()` enum:
 *    with an accumulating register and a bit every source raises, the
 *    cause is not a function of the register's value.
 *
 * 2. RCC_CSR is a shared register, and the two halves have two owners.
 *    Bits 31..24 are this chapter's (the seven flags and RMVF); bits
 *    1..0 are the clock tree's (LSION/LSIRDY) and belong to
 *    stm32f4/clock.hpp's `Rcc`, which is where the LSI verbs live -
 *    the IWDG runs on that oscillator and the RTC will too. Every write
 *    on either side is a read-modify-write that preserves the other's
 *    bits, which is safe in both directions because RMVF reads as zero
 *    and writing zero to it has no effect.
 *
 * 3. The watchdogs are ST's blocks, driven by version: the independent one
 *    is version 1 (brio/st/iwdg_v1.hpp, docs/st/iwdg_v1.md) and the window
 *    one version 1 (brio/st/wwdg_v1.hpp, docs/st/wwdg_v1.md). This file
 *    binds them to the chip and gives them their names. The STM32F4's own:
 *    the IWDG has no window; the LSI it counts is 17 to 47 kHz over the
 *    full range, so a margin here is a wide one; the WWDG counts PCLK1, a
 *    quarter of the core's clock at the top rate; and Iwdg::running() is a
 *    witness, the oscillator a start forces on, and not a proof.
 *
 * 4. Four fault vectors, three of them disabled at reset. MemManage,
 *    BusFault and UsageFault are configurable exceptions (PM0214 4.3.10:
 *    SHCSR's MEMFAULTENA, BUSFAULTENA, USGFAULTENA, all clear out of
 *    reset) that escalate to HardFault while they are off - which is why
 *    a program that never touches SHCSR sees every fault at one vector,
 *    with HFSR.FORCED set. `Faults` is the switch and the status:
 *    enable() opens the three, the CCR traps turn a divide by zero and
 *    an unaligned access into UsageFaults that would otherwise be
 *    silent, and `read()` gathers CFSR / HFSR / MMFAR / BFAR into a
 *    twelve-byte `FaultRecord` a handler can bank. No storage is owned
 *    here: where the record goes across the reset is the application's
 *    (its own .noinit), exactly as the kernel's PanicRecord is the
 *    platform's.
 *
 * 5. THE BOOT CAUSE needs more than the flags (fact 1: they accumulate).
 *    A power reset - a power-on, a power-down, a brown-out, and the exit
 *    from Standby (RM0383 6.1.2) - puts RCC_CSR back to its reset value,
 *    0x0E00 0000 (6.3.18): PORRSTF, PINRSTF and BORRSTF, nothing of before.
 *    So a warm flag beside them - SFTRSTF, IWDGRSTF, WWDGRSTF, LPWRRSTF -
 *    names a reset that came AFTER the supply event, and the boot is warm;
 *    and a Standby's exit, which reads the same as a power-on, leaves
 *    PWR_CSR.SBF standing, which only a POR/PDR or CSBF clears (5.4.2):
 *    warm too. A pin reset after a power-on adds only PINRSTF, which already
 *    stands, so the power-on's flags with nothing beside them are a
 *    power-on, or a pin reset (a debugger's included) after one that no run
 *    cleared. A two-word mark in .noinit, written when the record is read
 *    and checked at the next boot, tells them apart: a system reset keeps
 *    the SRAM, a power reset's supply loss leaves it random, a Standby
 *    loses it (SBF answers then). THE RECORD IS READ BEFORE ANY PROGRAM
 *    CODE: take_flags() clears RCC_CSR at any moment the program calls it,
 *    so Reset::read_boot_record() runs from `.preinit_array` - after .data
 *    and .bss, before any constructor and main() - in every image that
 *    includes this file. boot_cause() below has the whole map.
 *
 * Errata: the IWDG's update bits are the one item all four sheets carry
 * - ES0206 Rev 24 2.8.1..2.8.4, ES0298 Rev 8 2.9.1..2.9.4, ES0287 Rev 6
 * 2.7.1..2.7.4, ES0321 Rev 14 2.10.1..2.10.4, on every silicon revision
 * of every part: RVU and PVU are
 * never cleared if the device enters Stop while one stands, or if the
 * APB clock is below twice the IWDG clock. Neither can bite here - the
 * bounded `sync()` reports instead of hanging, the APB is megahertz
 * against the LSI's kilohertz, and Stop is the power chapter's, which
 * inherits the standing advice: leave no update in flight when arming a
 * sleep. No sheet has an item for the WWDG or for the reset flags.
 *
 * Not built (docs/stm32f4/reset.md carries the list): the option bytes
 * behind this chapter - WDG_SW (a hardware IWDG started before any
 * software runs), nRST_STOP and nRST_STDBY (what LPWRRSTF reports on)
 * and the BOR level behind BORRSTF - which are FLASH_OPTCR's and belong
 * to the flash chapter, because writing that register with a wrong value
 * bricks a board; and the debug freeze bits, which are read only here
 * because they are the debugger's - a program that fights them hides the
 * behaviour a suite is trying to measure.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "kernel/panic.hpp"
#include "kernel/platform.hpp"
#include "st/iwdg_v1.hpp"
#include "st/wwdg_v1.hpp"
#include "stm32f4/boot_record.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/pwr.hpp"
#include "util/reset_cause.hpp"

namespace brio {

// =============================================================================
// The reset flags (RCC_CSR, RM0090 7.3.21)
// =============================================================================

/// One bit per reset source, exactly as RCC_CSR carries them. They
/// ACCUMULATE until RMVF is written, so these are masks and not an
/// enumeration of "the cause" (fact 1 in this file's header).
struct ResetFlag {
    /// LPWRRSTF: an illegal Stop / Standby entry, and only when the
    /// matching nRST_* option byte enables that reset.
    static constexpr uint32_t low_power = RCC_CSR_LPWRRSTF;
    /// WWDGRSTF: the window watchdog bit - the counter, or a refresh
    /// made above the window.
    static constexpr uint32_t window_watchdog = RCC_CSR_WWDGRSTF;
    /// IWDGRSTF: the independent watchdog reached zero.
    static constexpr uint32_t independent_watchdog = RCC_CSR_IWDGRSTF;
    /// SFTRSTF: the core's own SYSRESETREQ (Reset::software()).
    static constexpr uint32_t software = RCC_CSR_SFTRSTF;
    /// PORRSTF: a power-on / power-down reset.
    static constexpr uint32_t power_on = RCC_CSR_PORRSTF;
    /// PINRSTF: the NRST pin. The pad is driven low by the internal
    /// sources too, so this bit names the pin only when it stands ALONE
    /// (pin_only()).
    static constexpr uint32_t pin = RCC_CSR_PINRSTF;
    /// BORRSTF: the brown-out detector - and 7.3.21's own description
    /// says "set by hardware when a POR/PDR or BOR reset occurs", so it
    /// stands beside PORRSTF on a cold boot rather than instead of it.
    static constexpr uint32_t brown_out = RCC_CSR_BORRSTF;

    static constexpr uint32_t all = low_power | window_watchdog |
                                    independent_watchdog | software | power_on |
                                    pin | brown_out;

    /// The two watchdogs together, for a caller that only wants to know
    /// that one of them bit.
    static constexpr uint32_t watchdog = window_watchdog | independent_watchdog;

    /// The three a supply event raises together (fact 1: a cold boot is
    /// BOR + POR + PIN on this family, measured).
    static constexpr uint32_t supply = power_on | brown_out;
};

/**
 * The reset flags, and the CPU's own way of causing a reset.
 *
 * There is no reset CONTROLLER on this family: the flags live in the RCC
 * and the reset request lives in the core, so this type is the two of
 * them under one name, which is where an application looks for either.
 */
struct Reset {
    Reset() = delete;

    /// The seven flags as they stand. Non-destructive: reading changes
    /// nothing, so the boot code may sample this as often as it likes.
    static uint32_t flags() { return RCC->CSR & ResetFlag::all; }

    /// Clear every flag through RMVF, preserving the LSI bits this
    /// register shares with the clock tree (fact 2).
    ///
    /// RMVF is written set and then put back to zero, so that the next
    /// boot's read of the register is clean whichever way the silicon
    /// treats the bit (7.3.21 marks it rt_w and gives writing zero "no
    /// effect").
    static void clear_flags() {
        RCC->CSR = RCC->CSR | RCC_CSR_RMVF;
        RCC->CSR = RCC->CSR & ~RCC_CSR_RMVF;
    }

    /// Read-and-clear: the boot verb. What comes back is the history
    /// since the last clear, and the register is empty afterwards, so
    /// the NEXT boot reports only what happened in between.
    static uint32_t take_flags() {
        const uint32_t f = flags();
        clear_flags();
        return f;
    }

    /// True when `bits` (a sample of flags()) names only the NRST pin -
    /// the one reading PINRSTF can be trusted for, since the internal
    /// reset sources drive the same pad.
    static constexpr bool pin_only(uint32_t bits) {
        return (bits & ResetFlag::all) == ResetFlag::pin;
    }

    /**
     * Reset the device now, through the Cortex's SYSRESETREQ. Shows up
     * as SFTRSTF at the next boot.
     *
     * The mechanism is the core's, not the RCC's - which is why the verb
     * lives here but the code is CMSIS's. It carries the DSBs the ARM
     * ARM asks for.
     */
    [[noreturn]] static void software() {
        NVIC_SystemReset();
        for (;;) {  // NVIC_SystemReset is __NO_RETURN; this satisfies the
        }           // compiler on any CMSIS that forgets to say so.
    }

    /**
     * Why this boot happened, in util/reset_cause.hpp's vocabulary, as the
     * image's start read it (read_boot_record(), fact 5) and kept for the
     * run. Main context; one load after the first call.
     *
     * The rule is the vocabulary's: cold (`power_on`, `brown_out`) only
     * when the record proves that the supply went away AND that this boot
     * is the one that followed; every other boot is warm, since a warm
     * reading costs the USB device's first attach no more than a wait and
     * a cold one wrongly read skips a disconnect. The map (the decode is
     * stm32f4/boot_record.hpp's stm32f4_boot_cause(), which the host test
     * walks row by row):
     *
     *  - IWDGRSTF or WWDGRSTF: `watchdog`; SFTRSTF: `software` (the core's
     *    SYSRESETREQ, a debugger's reset through it included); LPWRRSTF:
     *    `other`. Each warm, whatever else stands (fact 5).
     *  - PWR_CSR.SBF: a Standby since the last power-on or CSBF, whose exit
     *    is a power reset that keeps the supply: `other`, warm.
     *  - PORRSTF with the .noinit mark absent: `power_on`, cold; BORRSTF
     *    without PORRSTF and the mark absent: `brown_out`, cold. With the
     *    mark whole either flag is the history of an earlier supply event
     *    and an image of this stratum has started since it: `pin`, warm.
     *  - PINRSTF alone: `pin` (the NRST pin, or a debugger driving it).
     *  - Nothing standing (an earlier run cleared the flags, and this start
     *    set none: a debugger that loads and starts an image without a
     *    reset): `other`, warm.
     *
     * What still reads cold that was not, each time because the mark was
     * lost while the supply stayed and the reset added no flag the
     * power-on had not set: a pin reset after a power-on (or after a
     * Standby whose SBF a program cleared) with no image that includes
     * this file started in between; and a flash by a debugger whose loader
     * runs in SRAM over .noinit and does not put back what it found, before
     * the pin reset that starts the new image. What either misreading costs
     * is the USB device's minimum detach, and no disconnect: the reset
     * resets every peripheral (6.1.2), the OTG core's transceiver with them,
     * so the pull-up is off the wire through the reset's 20 us pulse at
     * least and the image's start, far longer than the 2.5 us of SE0 after
     * which a hub calls the disconnect (USB 2.0 7.1.7.3, TDDIS). A power-on
     * that leaves the two words holding the mark and its complement by
     * chance reads warm: at random contents, one boot in 2^64.
     */
    static BootCause boot_cause() {
        read_boot_record();
        return boot_;
    }

    /**
     * The boot's record read once and decoded - RCC_CSR, PWR_CSR.SBF and
     * the .noinit mark - then the mark written for the next boot. The
     * image's start calls it (the `.preinit_array` entry below), so it has
     * run before any program code can clear a flag; a later call returns at
     * once. PWR sits behind RCC_APB1ENR.PWREN: the gate is opened for the
     * read and put back as it was found.
     */
    static void read_boot_record() {
        if (boot_read_) {
            return;
        }
        boot_read_ = true;
        const uint32_t f = flags();
        const bool pwr_was = Pwr::bus_clock();
        const bool standby = Pwr::standby_flag();
        if (!pwr_was) {
            Pwr::bus_clock(false);
        }
        boot_ = stm32f4_boot_cause(Stm32f4BootRecord{
            .watchdog = (f & ResetFlag::watchdog) != 0u,
            .software = (f & ResetFlag::software) != 0u,
            .low_power = (f & ResetFlag::low_power) != 0u,
            .power_on = (f & ResetFlag::power_on) != 0u,
            .brown_out = (f & ResetFlag::brown_out) != 0u,
            .pin = (f & ResetFlag::pin) != 0u,
            .standby = standby,
            .marked = warm_mark_[0] == warm_magic && warm_mark_[1] == ~warm_magic,
        });
        warm_mark_[0] = warm_magic;
        warm_mark_[1] = ~warm_magic;
    }

private:
    static constexpr uint32_t warm_magic = 0xB007'5EEDu;

    static inline BootCause boot_ = BootCause::other;
    static inline bool boot_read_ = false;
    // gcc 16 emits the COMDAT section for an inline variable with a custom
    // section attribute as `"awG"` without the group name and gas warns;
    // harmless in an image of one translation unit (kernel/panic.hpp).
    // Volatile, as every object in reset-surviving storage is: its
    // reader is the next boot, which the compiler does not see
    // (kernel/platform.hpp, panic_record()).
    [[gnu::section(".noinit")]] static inline volatile uint32_t warm_mark_[2];
};

static_assert(BootCauseSource<Reset>);

namespace detail {
/// The image's start reads the boot record (Reset::read_boot_record(),
/// fact 5): a pointer in `.preinit_array`, which the crt of every image of
/// this project walks after .data and .bss and before the constructors and
/// main() (stm32f4/src/glue/, the ld scripts' KEEP). Internal linkage, one
/// entry per translation unit that includes this file; the read is
/// idempotent, so a second entry returns at once. Not const: the array is
/// a writable section, and a const pointer would ask the assembler for
/// another section type.
[[gnu::used, gnu::section(".preinit_array")]] static void (*stm32f4_boot_record_at_start)() = &Reset::read_boot_record;
}  // namespace detail

// =============================================================================
// The watchdogs: brio/st/iwdg_v1.hpp and brio/st/wwdg_v1.hpp over this table
// =============================================================================

/// The STM32F4's independent watchdog (RM0090 ch. 21): version 1 of the
/// block, no window. It has no bus clock enable and answers its registers out
/// of reset.
struct Stm32f4Iwdg : Stm32f4Chip {
    using Regs = IwdgV1Regs;
    static_assert(!iwdg_has_window(), "version 1 of the block has no window register");
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(IWDG_BASE); }

    /**
     * The nearest thing this silicon has to "is the watchdog running": the
     * LSI standing ready with LSION clear, since a started IWDG forces the
     * oscillator on (7.2.9).
     *
     * A witness and not a proof: a program that set LSION itself hides the
     * evidence, and nothing here tells a watchdog started by the WDG_SW
     * option byte from one this program armed. An RTC that names the LSI
     * does not spoil it: with RTCEN set and RTCSEL on the LSI, LSIRDY was
     * measured clear on this family. A program that must know keeps its own
     * mark in memory that survives a reset.
     */
    static bool started() { return Rcc::lsi_ready() && !Rcc::lsi_enabled(); }

    /// Six steps of the slowest prescaler at the LSI's floor, 6 x 256 /
    /// 17 kHz (DS10693 table 42), are 90 ms, 16.3 million cycles at 180 MHz;
    /// a turn of sync()'s loop is at least Stm32f4Chip::poll_turn_cycles, so
    /// 4'000'000 turns are 1.7 times the crossing. On a stopped watchdog
    /// they are what sync() costs to answer false: 355 ms at 180 MHz,
    /// measured.
    static constexpr uint32_t sync_turns = 4'000'000;

    /// DBGMCU_APB1_FZ.DBG_IWDG_STOP (21.3.3). Read alone: the bit is the
    /// debugger's - OpenOCD's stm32f4x.cfg sets it at every attach - and a
    /// program that measures a time-out needs to know which way it stands.
    /// DBGMCU is in the core's private peripheral space with no clock gate
    /// in front of it, and only a power-on reset clears it (38.16).
    static bool debug_freeze() { return (DBGMCU->APB1FZ & DBGMCU_APB1_FZ_DBG_IWDG_STOP) != 0u; }
};

/// The STM32F4's window watchdog (RM0090 ch. 22): version 1 of the block.
struct Stm32f4Wwdg : Stm32f4Chip {
    using Regs = WwdgV1Regs;
    static_assert(wwdg_prescaler_codes() == 1u << Regs::Cfr::wdgtb.width,
                  "version 1 of the block has a prescaler of two bits (RM0090 22.6.2)");
    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(WWDG_BASE); }

    /// Position 0 of the vector table, the WWDG's alone on every part.
    static constexpr IRQn_Type irq() { return wwdg_irq(); }

    /// RCC_APB1ENR.WWDGEN, clear at reset, set and cleared by software
    /// (6.3.13, 7.3.13). The option bytes of this family start an
    /// independent watchdog and never a window one, so nothing but software
    /// sets it.
    static constexpr bool gate_closes = true;
    static void bus_clock(bool on) { Rcc::apb1_clock(RCC_APB1ENR_WWDGEN, on); }
    static bool bus_clock() { return (RCC->APB1ENR & RCC_APB1ENR_WWDGEN) != 0u; }

    /// DBGMCU_APB1_FZ.DBG_WWDG_STOP (22.5), read alone for the same reason.
    static bool debug_freeze() { return (DBGMCU->APB1FZ & DBGMCU_APB1_FZ_DBG_WWDG_STOP) != 0u; }
};

static_assert(IwdgV1Chip<Stm32f4Iwdg> && WwdgV1Chip<Stm32f4Wwdg>);

/// The names a program uses. iwdg_config_valid(), iwdg_divider(),
/// iwdg_nominal_ms(), wwdg_config_valid(), wwdg_step_cycles() and
/// wwdg_timeout_us() come with them (docs/st/iwdg_v1.md, wwdg_v1.md).
using Iwdg = IwdgV1<Stm32f4Iwdg>;
using IwdgConfig = Iwdg::Config;
using IwdgPrescaler = Iwdg::Prescaler;

using Wwdg = WwdgV1<Stm32f4Wwdg>;
using WwdgConfig = Wwdg::Config;
using WwdgPrescaler = Wwdg::Prescaler;

// =============================================================================
// The four fault vectors (PM0214 4.3.10 .. 4.3.15)
// =============================================================================

/// What the core recorded about a fault: the three status bytes, the
/// HardFault's own register and the faulting address. Twelve bytes, so
/// an application can bank it in the same .noinit word the panic record
/// crosses a reset in - this file owns no storage.
struct FaultRecord {
    /// SCB->CFSR: MMFSR in bits 7..0, BFSR in 15..8, UFSR in 31..16.
    uint32_t cfsr = 0;
    /// SCB->HFSR: VECTTBL, FORCED (an escalated configurable fault),
    /// DEBUGEVT (a BKPT with no debugger halted on it).
    uint32_t hfsr = 0;
    /// MMFAR or BFAR, whichever CFSR says is valid; zero when neither
    /// is (address_valid()).
    uint32_t address = 0;

    constexpr bool empty() const { return cfsr == 0u && hfsr == 0u; }
    constexpr bool mem_fault() const { return (cfsr & SCB_CFSR_MEMFAULTSR_Msk) != 0u; }
    constexpr bool bus_fault() const { return (cfsr & SCB_CFSR_BUSFAULTSR_Msk) != 0u; }
    constexpr bool usage_fault() const { return (cfsr & SCB_CFSR_USGFAULTSR_Msk) != 0u; }
    /// HFSR.FORCED: a configurable fault that was disabled (or masked)
    /// and escalated to the HardFault vector.
    constexpr bool escalated() const { return (hfsr & SCB_HFSR_FORCED_Msk) != 0u; }
    constexpr bool address_valid() const {
        return (cfsr & (SCB_CFSR_MMARVALID_Msk | SCB_CFSR_BFARVALID_Msk)) != 0u;
    }
};

/**
 * The three configurable faults: the switch, the two traps and the
 * status registers.
 *
 * They are DISABLED at reset and escalate to HardFault, which is why a
 * program that never comes here sees every fault at one vector with
 * HFSR.FORCED set. Enabling them buys two things: a handler per KIND,
 * and (with the CCR traps) two conditions the core otherwise ignores -
 * a divide by zero and an unaligned access.
 *
 * NOTHING HERE IS AUTOMATIC. The kernel promise is that no interrupt
 * nests over another (docs/design/kernel.md section 11, "Platform: what
 * the machine provides") and a fault is
 * not an interrupt: it is synchronous with the instruction that caused
 * it, so enabling these vectors changes no priority and no masking.
 */
struct Faults {
    Faults() = delete;

    /// Enable or disable the three configurable fault exceptions
    /// (SHCSR). A fault whose vector is disabled escalates to HardFault
    /// instead - the reset state, and what every brio program has seen
    /// until it calls this.
    static void enable(bool mem, bool bus, bool usage) {
        uint32_t v = SCB->SHCSR & ~(SCB_SHCSR_MEMFAULTENA_Msk |
                                    SCB_SHCSR_BUSFAULTENA_Msk |
                                    SCB_SHCSR_USGFAULTENA_Msk);
        if (mem) { v |= SCB_SHCSR_MEMFAULTENA_Msk; }
        if (bus) { v |= SCB_SHCSR_BUSFAULTENA_Msk; }
        if (usage) { v |= SCB_SHCSR_USGFAULTENA_Msk; }
        SCB->SHCSR = v;
    }
    static bool mem_enabled() { return (SCB->SHCSR & SCB_SHCSR_MEMFAULTENA_Msk) != 0u; }
    static bool bus_enabled() { return (SCB->SHCSR & SCB_SHCSR_BUSFAULTENA_Msk) != 0u; }
    static bool usage_enabled() { return (SCB->SHCSR & SCB_SHCSR_USGFAULTENA_Msk) != 0u; }

    /// CCR.DIV_0_TRP: make an integer divide by zero a UsageFault
    /// instead of a silent zero result (PM0214 4.3.6).
    static void divide_by_zero_trap(bool on) { ccr_bit(SCB_CCR_DIV_0_TRP_Msk, on); }
    static bool divide_by_zero_trap() { return (SCB->CCR & SCB_CCR_DIV_0_TRP_Msk) != 0u; }

    /// CCR.UNALIGN_TRP: make an unaligned word or halfword access a
    /// UsageFault instead of letting the bus split it. The runtime's
    /// memcpy reads its source with word and halfword loads at the
    /// source's own offset on this core (rt/rt.cpp, the one leaf): with
    /// the trap on, every copy of two bytes or more whose source is not
    /// on the boundary its loads want - a transport's run of 12 bytes or
    /// more into a ring whose head is off a word, three offsets in four -
    /// is a UsageFault. So are the OTG driver's FIFO copies (usb.hpp's
    /// push() and pop()), whose word loads and stores land at whatever
    /// offset the ring or the driver's own buffer has.
    static void unaligned_trap(bool on) { ccr_bit(SCB_CCR_UNALIGN_TRP_Msk, on); }
    static bool unaligned_trap() { return (SCB->CCR & SCB_CCR_UNALIGN_TRP_Msk) != 0u; }

    /// The status as it stands: non-destructive, so a handler may read
    /// it as often as it likes before deciding what to do.
    static FaultRecord read() {
        FaultRecord r{};
        r.cfsr = SCB->CFSR;
        r.hfsr = SCB->HFSR;
        if ((r.cfsr & SCB_CFSR_MMARVALID_Msk) != 0u) {
            r.address = SCB->MMFAR;
        } else if ((r.cfsr & SCB_CFSR_BFARVALID_Msk) != 0u) {
            r.address = SCB->BFAR;
        }
        return r;
    }

    /// Clear the sticky bits: both registers are write-one-to-clear, so
    /// writing back what was read takes down exactly what was seen.
    static void clear() {
        const uint32_t cfsr = SCB->CFSR;
        const uint32_t hfsr = SCB->HFSR;
        SCB->CFSR = cfsr;
        SCB->HFSR = hfsr;
    }

    /// Read then clear - the pair a handler wants when it banks the
    /// wreck and resets, so the next fault's record is its own.
    static FaultRecord take() {
        const FaultRecord r = read();
        clear();
        return r;
    }

private:
    static void ccr_bit(uint32_t mask, bool on) {
        SCB->CCR = on ? (SCB->CCR | mask) : (SCB->CCR & ~mask);
    }
};

// =============================================================================
// The breadcrumb across a reset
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
 * The fault handler BODY: record the wreck and reset.
 *
 * An app binds it, the driver never names a vector:
 *
 *     extern "C" void HardFault_Handler() {
 *         brio::hard_fault_reset<brio::Stm32f4Platform<>>();
 *     }
 *
 * THE SAME BODY SERVES THE OTHER THREE FAULT VECTORS where a program
 * enables them (`Faults::enable`): what it does - leave a note and
 * reboot - does not depend on which of the four the core took, and a
 * handler that wants the detail reads `Faults::read()` into storage of
 * its own BEFORE calling this.
 *
 * IT DOES NOT GO THROUGH panic(). panic() calls P::break_here(), which
 * is BKPT, and a BKPT with no debugger halted on it is a debug event
 * that escalates - taken from INSIDE a fault handler at the same
 * priority that is a LOCKUP, and a locked-up core does not reach the
 * reset. So this writes the same record panic() would, by hand, and
 * resets immediately. A debugger that IS attached halts on the fault
 * itself long before this runs.
 *
 * The record survives because .noinit is NOLOAD and the crt neither
 * loads nor zeroes it - and because the magic word makes the claim
 * checkable rather than assumed: RM0090 promises nothing about SRAM
 * across a reset.
 *
 * AN EXISTING RECORD IS NOT OVERWRITTEN, and that is what makes this
 * compose with panic(). With no debugger attached, panic()'s closing
 * BKPT escalates into exactly this handler; clobbering the record here
 * would turn every panic into a kernel_fault and throw away the code the
 * caller actually reported. So a valid record standing means the fault
 * is a CONSEQUENCE of something already diagnosed, and the only thing
 * left to do is the reset.
 */
template <Platform P>
[[noreturn]] void hard_fault_reset(uint8_t context = 0) {
    if (P::panic_record().magic != panic_magic) {
        record_panic<P>(PanicCode::kernel_fault, context);
    }
    Reset::software();
}

} // namespace brio
