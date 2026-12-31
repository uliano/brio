/*
 * reset.hpp
 *
 * Why the program is running, and how to end it on purpose (STM32H5):
 * the RCC's reset flags (RM0481 11.3, 11.8.46), the two watchdogs - the
 * independent one on the LSI (ch. 49) and the system window watchdog on
 * the bus clock (ch. 50) - the core's configurable faults (PM0264 4.3),
 * and the fault handler body that turns a crash into a message the next
 * boot can read. `Reset` reads and clears the flags and requests a reset;
 * `Iwdg` and `Wwdg` are the two watchdogs; `Faults` the fault vectors'
 * switches and status; `hard_fault_reset<P>()` and `ResetReporter` the
 * fault's and the panic's way out. `Reset::boot_cause()` answers in
 * util/reset_cause.hpp's vocabulary whether this boot followed a loss of
 * the supply (the USB device asks it, stm32h5/usb.hpp).
 *
 *     const uint32_t why = brio::Reset::take_flags();   // once, at boot
 *     if (why & brio::ResetFlag::watchdog) { ... }       // a recovery boot
 *     if (!brio::Iwdg::arm(brio::IwdgConfig{.prescaler = brio::IwdgPrescaler::div16,
 *                                           .reload = 0x07CF})) {
 *         brio::Reset::software();                       // an update did not cross
 *     }
 *     for (;;) { brio::Iwdg::refresh(); ... }            // about a second of rope
 *
 * Which context calls what. take_flags(), the two configure()s and
 * Iwdg::arm() are setup's, in main(): each is a read-modify-write or a
 * keyed sequence that a second caller could tear. boot_cause() is main
 * context and answers the same value for the whole run. Iwdg::refresh() and
 * Wwdg::refresh() are single stores and may be made from any context - an
 * active object's handler (an active object is a brio task the kernel
 * serves one event at a time) or an interrupt handler - but a refresh
 * outside the window is a reset, so the caller times it. Iwdg::configure()
 * and arm() spin, bounded, for the watchdog's own clock domain to take
 * each value (Iwdg::sync_spin_limit says how long before they give up);
 * nothing here masks interrupts. Iwdg::isr() and Wwdg::isr() are the
 * bodies the program binds to IWDG_IRQHandler and WWDG_IRQHandler;
 * hard_fault_reset<P>() is the body it binds to HardFault_Handler (and,
 * where Faults::enable() has opened them, to the other three fault
 * vectors), and runs in the fault. Reset::software() never returns; the
 * two watchdogs' force_reset() do, for the time the watchdog takes to
 * fire, and a caller that means to end there spins.
 *
 * This is the other half of the panic breadcrumb. The kernel writes a
 * PanicRecord into reset-surviving storage (kernel/panic.hpp,
 * Stm32h5Platform::panic_record) and hands over to a Reporter - the type
 * a program gives panic() to say what happens once the record is written
 * - whose job may be "reset now and report at the next boot"; panic.hpp's
 * contract then says to cross-check the target's reset-cause register.
 * Reset::take_flags() is that cross-check.
 *
 * Four facts of this silicon shape everything below.
 *
 * 1. The flags accumulate, and there is no "the cause". RCC_RSR's six
 *    flags are set by hardware and cleared only through RMVF, and the
 *    register is "reset by power-on reset only" (11.8.46). PINRSTF is a
 *    catch-all: table 118 sets it beside EVERY other source, because each
 *    internal reset drives the NRST pin low for its pulse (11.3.2), and a
 *    power-on raises BORRSTF beside it. So a lone PINRSTF is the only
 *    reading that names the pin, a lone BORRSTF+PINRSTF a power-on or a
 *    brown-out, and the verb is read-and-clear: take_flags(). The
 *    register holds nothing but the flags and RMVF, so no other owner's
 *    bits share it (the LSI lives in RCC_BDCR on this family).
 *
 * 2. The watchdogs are ST's blocks, driven by version: the independent one
 *    is version 3 (brio/st/iwdg_v1.hpp, docs/st/iwdg_v1.md) and the window
 *    one version 2 (brio/st/wwdg_v1.hpp, docs/st/wwdg_v1.md). This file
 *    binds them to the chip and gives them their names. The STM32H5's own:
 *    the IWDG has a flag that says it runs (Iwdg::running()), which a boot
 *    asks to know whether it inherited one; the WWDG counts PCLK1.
 *
 * 3. Neither watchdog can be told from software to sleep. Whether the
 *    IWDG counts in Stop and Standby is the option bytes IWDG_STOP and
 *    IWDG_STDBY's, whether either runs from reset is IWDG_SW's and
 *    WWDG_SW's (49.3, 50.3) - option bytes, read-only by this stratum's
 *    rule. The WWDG does not run in Stop at all (table 551).
 *
 * 4. THE BOOT CAUSE needs more than the flags. A power-on and a brown-out
 *    read the same (table 118 rows 1 and 3, BORRSTF with PINRSTF), and
 *    RCC_RSR's reset value is exactly those two (11.8.46): a BOR resets the
 *    register (11.3.1) and leaves nothing of before. So a warm flag beside
 *    BORRSTF - SFTRSTF, IWDGRSTF, WWDGRSTF, LPWRRSTF - names a reset that
 *    came AFTER the supply event, and the boot is warm. A pin reset adds
 *    only PINRSTF, which already stands, so BORRSTF with PINRSTF alone is a
 *    power-on, or a pin reset (a debugger's included) after one that no run
 *    cleared. A two-word mark in .noinit, written when the record is read
 *    and checked at the next boot, tells them apart. What each way out of
 *    a run leaves of it: a system reset of any source keeps SRAM1, so the
 *    mark, unless the option byte SRAM1_3_RST says erase (7.11.23: the
 *    decode reads it, and with SRAM1 erased the mark says nothing); a
 *    Standby loses every SRAM but the backup SRAM (10.8, "Standby mode"),
 *    the mark with it, and its exit is a reset of the core domain that
 *    leaves RCC_RSR alone (11.3.1, 11.8.46) and sets PWR_PMSR.SBF, which
 *    only a power-on or CSSF clears (10.11.4) - so SBF, not the mark, tells
 *    a Standby's exit: the supply never went, warm; a Stop is no reset and
 *    keeps every SRAM; a loss of the supply leaves random contents.
 *    THE RECORD IS READ BEFORE ANY PROGRAM CODE: RMVF clears RCC_RSR and
 *    CSSF clears SBF, both verbs a program may call at any moment
 *    (take_flags() here, Pwr::clear_mode_flags()), so the record is read
 *    and the mark written by Reset::read_boot_record(), which the image's
 *    start runs through `.preinit_array` - after .data and .bss, before
 *    any constructor and main() - in every image that includes this file.
 *    boot_cause() below has the whole map.
 *
 * Errata (ES0565 Rev 9, read on revision X): 2.12.1, the IWDG's early
 * wake-up interrupt does not wake the system from Stop - no workaround;
 * a program that relies on it to leave Stop does not leave it -
 * reproduced, with the counter running through the Stop and its reset
 * ending one (docs/stm32h5/pwr.md, docs/stm32h5/reset.md). 2.2.15
 * and 2.2.16 concern clearing the IWDG_SW and WWDG_SW option bits, which
 * nothing here does. ES0621 Rev 3 (the STM32H523) carries 2.12.1 as its
 * 2.11.1 and 2.2.16 as its 2.2.7, and no IWDG_SW item.
 *
 * Not built (docs/stm32h5/reset.md carries the list): writing the option
 * bytes above, the low-power security resets behind LPWRRSTF (nRST_STOP,
 * nRST_STDBY, option bytes too), the BOR level, and the SecureFault
 * (TrustZone is off on this stratum's parts).
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "kernel/panic.hpp"
#include "kernel/platform.hpp"
#include "st/iwdg_v1.hpp"
#include "st/wwdg_v1.hpp"
#include "stm32h5/boot_record.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "util/reset_cause.hpp"

namespace brio {

// =============================================================================
// The reset flags (RCC_RSR, RM0481 11.3.4, 11.8.46)
// =============================================================================

/// One bit per reset source, exactly as RCC_RSR carries them. They
/// ACCUMULATE until RMVF is written, so these are masks and not an
/// enumeration of "the cause" (fact 1).
struct ResetFlag {
    /// LPWRRSTF: a Stop or Standby entry turned into a reset by the
    /// nRST_STOP / nRST_STBY option bits.
    static constexpr uint32_t low_power = RCC_RSR_LPWRRSTF;
    /// WWDGRSTF: the window watchdog's counter fell through 0x40, or a
    /// refresh came outside the window.
    static constexpr uint32_t window_watchdog = RCC_RSR_WWDGRSTF;
    /// IWDGRSTF: the independent watchdog reached its end, or was
    /// refreshed outside its window.
    static constexpr uint32_t independent_watchdog = RCC_RSR_IWDGRSTF;
    /// SFTRSTF: the core's own SYSRESETREQ (Reset::software()).
    static constexpr uint32_t software = RCC_RSR_SFTRSTF;
    /// BORRSTF: a brown-out reset - and every power-on, which is one
    /// (table 118 rows 1 and 3 are the same reading).
    static constexpr uint32_t brownout = RCC_RSR_BORRSTF;
    /// PINRSTF: the NRST pin - OR ANY OTHER SYSTEM RESET SOURCE (table
    /// 118). It names the pin only when it stands alone.
    static constexpr uint32_t pin = RCC_RSR_PINRSTF;

    static constexpr uint32_t all =
        low_power | window_watchdog | independent_watchdog | software | brownout | pin;

    /// The two watchdogs together.
    static constexpr uint32_t watchdog = window_watchdog | independent_watchdog;
};


/**
 * The reset flags, and the CPU's own way of causing a reset. The flags
 * live in the RCC and the request in the core; this type is the two of
 * them under one name.
 */
struct Reset {
    Reset() = delete;

    /// The six flags as they stand. Non-destructive.
    static uint32_t flags() { return RCC->RSR & ResetFlag::all; }

    /// Clear every flag through RMVF. RMVF is a plain rw bit ("set and
    /// reset by software", 11.8.46), so it is set and put back to zero. The
    /// boot's record was read before the program ran (fact 4), so a clear
    /// at any moment leaves boot_cause() as it is.
    static void clear_flags() {
        RCC->RSR = RCC_RSR_RMVF;
        RCC->RSR = 0u;
    }

    /// Read-and-clear: the boot verb, called once from setup. What comes
    /// back is the history since the last clear.
    static uint32_t take_flags() {
        const uint32_t f = flags();
        clear_flags();
        return f;
    }

    /// True when `bits` (a sample of flags()) names only the NRST pin.
    static constexpr bool pin_only(uint32_t bits) {
        return (bits & ResetFlag::all) == ResetFlag::pin;
    }

    /// True when `bits` is a power-on's or a brown-out's reading (table
    /// 118 rows 1 and 3): BORRSTF and PINRSTF and nothing else.
    static constexpr bool power_on(uint32_t bits) {
        return (bits & ResetFlag::all) == (ResetFlag::brownout | ResetFlag::pin);
    }

    /**
     * Why this boot happened, in util/reset_cause.hpp's vocabulary, as the
     * image's start read it (read_boot_record(), fact 4) and kept for the
     * run. Main context; one load.
     *
     * The rule is the vocabulary's: cold (`power_on`) only when the record
     * proves that the supply went away AND that this boot is the one that
     * followed; every other boot is warm, since a warm reading costs the
     * USB device's first attach no more than a wait and a cold one wrongly
     * read skips a disconnect. The map (fact 4; the decode is
     * stm32h5/boot_record.hpp's stm32h5_boot_cause(), which the host test
     * walks row by row):
     *
     *  - IWDGRSTF or WWDGRSTF: `watchdog`; SFTRSTF: `software` (the core's
     *    SYSRESETREQ, a debugger's reset through it included); LPWRRSTF, a
     *    Stop or Standby entry the option bytes turn into a reset: `other`.
     *    Each warm, whatever else stands: RCC_RSR comes out of a BOR holding
     *    BORRSTF and PINRSTF alone (11.8.46), so any of them came after it.
     *  - PWR_PMSR.SBF: a Standby since the last power-on or CSSF (10.11.4),
     *    whose exit resets the core domain and keeps the supply (11.3.1):
     *    `other`, warm.
     *  - BORRSTF (with PINRSTF, table 118 rows 1 and 3): `power_on`, cold,
     *    only with the .noinit mark absent AND SRAM1 kept by a system reset
     *    (FLASH_OPTSR2_CUR.SRAM1_3_RST one, 7.11.23); the mark whole says an
     *    image of this stratum started since that event, so this boot is a
     *    reset that set no flag of its own but PINRSTF: `pin`. With SRAM1
     *    erased at every reset by the option byte, or on a class whose
     *    option bytes were not read, the mark can say nothing: `pin`, warm.
     *  - PINRSTF alone: `pin` (the NRST pin, or a debugger driving it).
     *  - Nothing standing (an earlier run cleared the flags, and this start
     *    set none: a debugger that loads and starts an image without a
     *    reset): `other`, warm.
     *
     * What still reads cold that was not, each time because the mark was
     * lost while the supply stayed and the pin added no flag the power-on
     * had not set:
     *  - a pin reset after a power-on, or after a Standby whose SBF a
     *    program then cleared, when no image that includes this file started
     *    in between (the mark is written by such an image's start and by
     *    nothing else);
     *  - a flash by a debugger whose loader runs in SRAM over .noinit and
     *    does not put back what it found there - OpenOCD's STM32H5 flash
     *    driver takes a work area at 0x20000000, the bottom of SRAM1 where
     *    the linker scripts place .noinit, unless the work area is backed up
     *    or .noinit lies outside it - followed by the pin reset that starts
     *    the new image. A flasher that keeps .noinit leaves the mark whole,
     *    and the boot then reads `pin`, warm.
     * What either misreading costs is the USB device's minimum detach, and
     * no disconnect: the reset itself resets every peripheral (11.3.2) and
     * drops the block's pull-up, which stays down through the reset - at
     * least the 20 us pulse of an internal source, the probe's own for the
     * NRST pin, and for a flash the whole programming - and through the
     * image's start before the first raise: far longer than the 2.5 us of
     * SE0 after which a hub calls the disconnect (USB 2.0 7.1.7.3, TDDIS);
     * what the cold reading skips is the 100 ms margin above that floor
     * (docs/design/usb.md). A power-on that leaves the two words holding
     * the mark and its complement by chance reads warm: at random contents,
     * one boot in 2^64.
     */
    static BootCause boot_cause() {
        read_boot_record();
        return boot_;
    }

    /**
     * The boot's record read once and decoded - RCC_RSR, PWR_PMSR.SBF, the
     * .noinit mark and the SRAM1 option - then the mark written for the
     * next boot. The image's start calls it (the `.preinit_array` entry
     * below), so it has run before any program code can clear a flag; a
     * later call returns at once. Opens no clock: none of the three blocks
     * it reads (RCC, PWR, FLASH) has an enable bit in the RCC.
     */
    static void read_boot_record() {
        if (boot_read_) {
            return;
        }
        boot_read_ = true;
        const uint32_t f = flags();
        boot_ = stm32h5_boot_cause(Stm32h5BootRecord{
            .watchdog = (f & ResetFlag::watchdog) != 0u,
            .software = (f & ResetFlag::software) != 0u,
            .low_power = (f & ResetFlag::low_power) != 0u,
            .brownout = (f & ResetFlag::brownout) != 0u,
            .pin = (f & ResetFlag::pin) != 0u,
            .standby = (PWR->PMSR & PWR_PMSR_SBF) != 0u,   // Pwr::standby_flag()
            .marked = warm_mark_[0] == warm_magic && warm_mark_[1] == ~warm_magic,
            .sram1_kept =
                sram1_kept_at_reset_bit != 0u && (FLASH->OPTSR2_CUR & sram1_kept_at_reset_bit) != 0u,
        });
        warm_mark_[0] = warm_magic;
        warm_mark_[1] = ~warm_magic;
    }

    /**
     * Reset the device now, through the core's SYSRESETREQ (11.3.2,
     * "Software reset"). Shows up as SFTRSTF beside PINRSTF at the next
     * boot. Callable from any context, a fault handler included; it does
     * not return. The mechanism is the core's - CMSIS's
     * NVIC_SystemReset(), with the barriers the architecture asks for.
     */
    [[noreturn]] static void software() {
        NVIC_SystemReset();
        for (;;) {  // NVIC_SystemReset is __NO_RETURN; this satisfies the
        }           // compiler on any CMSIS that forgets to say so.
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
/// fact 4): a pointer in `.preinit_array`, which the crt of every image of
/// this project walks after .data and .bss and before the constructors and
/// main() (stm32h5/src/glue/, the ld scripts' KEEP). Internal linkage, one
/// entry per translation unit that includes this file; the read is
/// idempotent, so a second entry returns at once. Not const: the array is
/// a writable section, and a const pointer would ask the assembler for
/// another section type.
[[gnu::used, gnu::section(".preinit_array")]] static void (*stm32h5_boot_record_at_start)() = &Reset::read_boot_record;
}  // namespace detail

// =============================================================================
// The watchdogs: brio/st/iwdg_v1.hpp and brio/st/wwdg_v1.hpp over this table
// =============================================================================

/// The STM32H5's independent watchdog (RM0481 ch. 49): version 3 of the
/// block, a window, an early interrupt and a flag that says it runs.
struct Stm32h5Iwdg : Stm32h5Chip {
    using Regs = IwdgV3Regs;

    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(IWDG_BASE); }
    static constexpr IRQn_Type irq() { return IWDG_IRQn; }

    /// The LSI over the whole range of junction temperature (DS14540 table
    /// 45 for the STM32H523, DS14258 table 47 for the STM32H562; the typical
    /// is 32 kHz).
    static constexpr uint32_t lsi_min_hz = 29'400;

    /// Six LSI periods at that floor are 204 us (RM0481 table 546), which at
    /// 250 MHz is 51'000 cycles, and a turn of sync()'s loop is at least
    /// two: 200'000 turns are eight times the crossing there, and a few
    /// tens of milliseconds at the reset clock.
    static constexpr uint32_t sync_turns = 200'000;

    /// Turns of at least three cycles counted at the family's 250 MHz
    /// ceiling, so a slower core waits longer and never shorter.
    static void spin_us(uint32_t us) {
        const uint32_t turns = us * (250u / 3u + 1u);
        for (uint32_t i = 0; i < turns; ++i) {
            __NOP();
        }
    }

    /// DBGMCU_APB1LFZR.DBG_IWDG_STOP (66.12.4), open to the CPU as to a
    /// debugger. A read-modify-write: setup's.
    static bool debug_freeze() { return (DBGMCU->APB1FZR1 & DBGMCU_APB1FZR1_DBG_IWDG_STOP) != 0u; }
    static void debug_freeze(bool on) {
        DBGMCU->APB1FZR1 = on ? (DBGMCU->APB1FZR1 | DBGMCU_APB1FZR1_DBG_IWDG_STOP)
                              : (DBGMCU->APB1FZR1 & ~DBGMCU_APB1FZR1_DBG_IWDG_STOP);
    }
};

/// The STM32H5's window watchdog (RM0481 ch. 50): version 2 of the block.
struct Stm32h5Wwdg : Stm32h5Chip {
    using Regs = WwdgV2Regs;

    [[gnu::always_inline]] static Regs::Block<Word>& regs() { return block_at<Regs::Block<Word>>(WWDG_BASE); }
    /// Position 0 of the vector table, the WWDG's alone.
    static constexpr IRQn_Type irq() { return WWDG_IRQn; }

    /// RCC_APB1LENR.WWDGEN, clear at reset, set and reset by software
    /// (11.8.29).
    static constexpr bool gate_closes = true;
    static void bus_clock(bool on) { Rcc::apb1l_clock(RCC_APB1LENR_WWDGEN, on); }
    static bool bus_clock() { return Rcc::apb1l_clock(RCC_APB1LENR_WWDGEN); }

    /// DBGMCU_APB1LFZR.DBG_WWDG_STOP, the other watchdog's neighbour.
    static bool debug_freeze() { return (DBGMCU->APB1FZR1 & DBGMCU_APB1FZR1_DBG_WWDG_STOP) != 0u; }
    static void debug_freeze(bool on) {
        DBGMCU->APB1FZR1 = on ? (DBGMCU->APB1FZR1 | DBGMCU_APB1FZR1_DBG_WWDG_STOP)
                              : (DBGMCU->APB1FZR1 & ~DBGMCU_APB1FZR1_DBG_WWDG_STOP);
    }
};

static_assert(IwdgV1Chip<Stm32h5Iwdg> && WwdgV1Chip<Stm32h5Wwdg>);

/// The names a program uses. iwdg_config_valid(), iwdg_divider(),
/// iwdg_nominal_ms(), wwdg_config_valid(), wwdg_step_cycles() and
/// wwdg_timeout_us() come with them (docs/st/iwdg_v1.md, wwdg_v1.md).
using Iwdg = IwdgV1<Stm32h5Iwdg>;
using IwdgConfig = Iwdg::Config;
using IwdgPrescaler = Iwdg::Prescaler;

/// It counts PCLK1, which the clock task keeps equal to HCLK and a
/// DynamicClock moves: its time-out and its window scale with the rate, so
/// a program that switches rate arms it again for the new one.
using Wwdg = WwdgV1<Stm32h5Wwdg>;
using WwdgConfig = Wwdg::Config;
using WwdgPrescaler = Wwdg::Prescaler;

// =============================================================================
// The four fault vectors (PM0264 4.3.9, 4.3.11 .. 4.3.15)
// =============================================================================

/// What the core recorded about a fault: the three status bytes, the
/// HardFault's own register and the faulting address. Twelve bytes, so an
/// application can bank it beside the panic record - this file owns no
/// storage.
struct FaultRecord {
    /// SCB->CFSR: MMFSR in bits 7..0, BFSR in 15..8, UFSR in 31..16.
    uint32_t cfsr = 0;
    /// SCB->HFSR: VECTTBL, FORCED (an escalated configurable fault),
    /// DEBUGEVT (a BKPT with no debugger halted on it).
    uint32_t hfsr = 0;
    /// MMFAR or BFAR, whichever CFSR says is valid; zero when neither is.
    uint32_t address = 0;

    constexpr bool empty() const { return cfsr == 0u && hfsr == 0u; }
    constexpr bool mem_fault() const { return (cfsr & SCB_CFSR_MEMFAULTSR_Msk) != 0u; }
    constexpr bool bus_fault() const { return (cfsr & SCB_CFSR_BUSFAULTSR_Msk) != 0u; }
    constexpr bool usage_fault() const { return (cfsr & SCB_CFSR_USGFAULTSR_Msk) != 0u; }
    constexpr bool escalated() const { return (hfsr & SCB_HFSR_FORCED_Msk) != 0u; }
    constexpr bool address_valid() const {
        return (cfsr & (SCB_CFSR_MMARVALID_Msk | SCB_CFSR_BFARVALID_Msk)) != 0u;
    }
};

/**
 * The three configurable faults of the Non-secure state: the switch, the
 * two traps and the status registers. DISABLED at reset, so every fault
 * escalates to HardFault with HFSR.FORCED set; enabling them buys a
 * handler per kind and, with the CCR traps, two conditions the core
 * otherwise lets pass. A fault is synchronous with the instruction that
 * caused it, not an interrupt, so enabling these vectors changes no
 * priority and no masking (docs/design/kernel.md section 11).
 */
struct Faults {
    Faults() = delete;

    /// SHCSR's MEMFAULTENA, BUSFAULTENA, USGFAULTENA (PM0264 4.3.11).
    static void enable(bool mem, bool bus, bool usage) {
        uint32_t v = SCB->SHCSR & ~(SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk |
                                    SCB_SHCSR_USGFAULTENA_Msk);
        if (mem) { v |= SCB_SHCSR_MEMFAULTENA_Msk; }
        if (bus) { v |= SCB_SHCSR_BUSFAULTENA_Msk; }
        if (usage) { v |= SCB_SHCSR_USGFAULTENA_Msk; }
        SCB->SHCSR = v;
    }
    static bool mem_enabled() { return (SCB->SHCSR & SCB_SHCSR_MEMFAULTENA_Msk) != 0u; }
    static bool bus_enabled() { return (SCB->SHCSR & SCB_SHCSR_BUSFAULTENA_Msk) != 0u; }
    static bool usage_enabled() { return (SCB->SHCSR & SCB_SHCSR_USGFAULTENA_Msk) != 0u; }

    /// CCR.DIV_0_TRP: an integer divide by zero becomes a UsageFault
    /// instead of a silent zero (PM0264 4.3.9).
    static void divide_by_zero_trap(bool on) { ccr_bit(SCB_CCR_DIV_0_TRP_Msk, on); }
    static bool divide_by_zero_trap() { return (SCB->CCR & SCB_CCR_DIV_0_TRP_Msk) != 0u; }

    /// CCR.UNALIGN_TRP: an unaligned word or halfword access becomes a
    /// UsageFault. The runtime's memcpy reads with word and halfword
    /// loads at the source's own offset on this core (rt/rt.cpp), so with
    /// the trap on, an unaligned copy faults.
    static void unaligned_trap(bool on) { ccr_bit(SCB_CCR_UNALIGN_TRP_Msk, on); }
    static bool unaligned_trap() { return (SCB->CCR & SCB_CCR_UNALIGN_TRP_Msk) != 0u; }

    /// The status as it stands, non-destructive.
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

    /// Clear the sticky bits (both registers are write-one-to-clear).
    static void clear() {
        const uint32_t cfsr = SCB->CFSR;
        const uint32_t hfsr = SCB->HFSR;
        SCB->CFSR = cfsr;
        SCB->HFSR = hfsr;
    }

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

/// A panic Reporter that ends the program with a system reset instead of
/// a spin, so the breadcrumb panic() has already written is reported at
/// the next boot. panic() writes the record BEFORE any reporter runs - and
/// executes its BKPT (P::break_here()) before the reporter too, which with
/// no debugger halted escalates to HardFault: this reporter is reached
/// only when a debugger resumes past the BKPT. Without one, the reset
/// comes from hard_fault_reset() bound to HardFault_Handler, which keeps
/// the record panic() wrote; a program that gives panic() this reporter
/// binds that handler too.
struct ResetReporter {
    static void report(PanicCode, uint8_t) { Reset::software(); }
};

/**
 * The fault handler BODY: record the wreck and reset. It runs in the
 * fault, reads nothing but the record's storage and never returns.
 *
 *     extern "C" void HardFault_Handler() {
 *         brio::hard_fault_reset<brio::Stm32h5Platform<>>();
 *     }
 *
 * The same body serves the other three fault vectors where Faults::enable()
 * opens them; a handler that wants the detail reads Faults::read() into
 * storage of its own first.
 *
 * It does not go through panic(): panic() calls P::break_here(), a BKPT,
 * and a BKPT with no debugger halted on it escalates to HardFault - taken
 * from inside HardFault that is a lockup, and a locked-up core does not
 * reach the reset. So this writes the same record panic() would and
 * resets. An existing record is not overwritten: with no debugger
 * attached, the BKPT panic() executes before its reporter escalates into
 * exactly this handler, and the code the caller reported is the one to
 * keep.
 *
 * The record survives because .noinit is NOLOAD, the crt neither loads
 * nor zeroes it and the bench option bytes keep SRAM across a system
 * reset (stm32h5/ld/stm32h562rg.ld says on which bits that rests); the
 * magic word makes the claim checkable rather than assumed.
 */
template <Platform P>
[[noreturn]] void hard_fault_reset(uint8_t context = 0) {
    if (P::panic_record().magic != panic_magic) {
        record_panic<P>(PanicCode::kernel_fault, context);
    }
    Reset::software();
}

} // namespace brio
