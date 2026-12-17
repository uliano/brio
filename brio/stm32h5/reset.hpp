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
 * Seven facts of this silicon shape everything below.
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
 * 2. The IWDG has a running flag. IWDG_SR.ONF is "set to 1 by hardware
 *    as soon as the IWDG is started" and stays until the IWDG is reset
 *    (49.7.4) - so, unlike the STM32G0's, a program can ask whether it
 *    inherited a running watchdog. "Once started, the IWDG can be stopped
 *    only when it is reset (iwdg_in_rst asserted)" (49.4.3). Its own
 *    time-out does it (the next boot reads ONF clear, measured); which
 *    other resets assert iwdg_in_rst the chapter does not say, and
 *    docs/stm32h5/reset.md lists the question with what would measure it.
 *
 * 3. The IWDG's prescaler goes to /1024 (PR[3:0], codes 8 and above all
 *    /1024, 49.7.2), its counter is twelve bits, and its window and early
 *    interrupt are counted against values plus or minus one: a refresh is
 *    legal while the counter is "lower than WIN[11:0] + 1 and greater
 *    than 1" (49.7.5), it must happen "before the IWDCNT down-counter
 *    reaches 1" (49.4.3), and the early interrupt fires when the counter
 *    is "lower or equal to EWIT[11:0] - 1", EWIT "bigger than 1"
 *    (49.7.6). So a window below 2 leaves no legal instant and an EWIT of
 *    0 or 1 is no interrupt; both are refused by iwdg_config_valid(). RL
 *    below 2 is "not recommended" (49.7.3) and refused as well.
 *
 * 4. The IWDG's keyed registers take their values in another clock
 *    domain. PR, RLR, WINR and EWCR are writable after the key 0x5555 and
 *    re-locked by any other key, the 0xAAAA refresh included (49.4.6);
 *    each has an update bit in IWDG_SR that stands for up to 6 LSI
 *    periods after the store (table 546), a register read while its bit
 *    stands returns the old value (49.7.2/3/5/6), and a second write to
 *    the same register must wait for the bit (49.7.4's note). Writing
 *    EWCR with the key also refreshes the counter (49.6), and a CHANGE of
 *    WINR reloads it with RL (49.4.4) - with the RL that has crossed, so
 *    configure() writes WINR only after PR, RLR and EWCR have crossed and
 *    EWCR's own refresh has completed (a refresh sent while another is
 *    crossing is ignored, 49.4.4's note to figure 680). The update
 *    path is clocked by the LSI the start key turns on, and with the
 *    watchdog stopped PR and RLR cross while WINR and EWCR do not
 *    (measured, docs/stm32h5/reset.md; on the STM32G0 nothing crosses):
 *    configure() on a stopped watchdog answers false after its bound, and
 *    arm() starts the watchdog before it configures.
 *
 * 5. The WWDG is ST's block, the STM32G0's too, so its driver is written
 *    once in the IP stratum (brio/st_wwdg/wwdg.hpp, docs/st_wwdg/README.md)
 *    and this file supplies the H5's traits and the name `Wwdg`: its bus
 *    clock gate RCC_APB1LENR.WWDGEN (11.8.29), its line WWDG_IRQn, and
 *    DBGMCU_APB1LFZR.DBG_WWDG_STOP (66.12.4). It counts PCLK1, which a
 *    DynamicClock moves at every switch, and it neither follows nor
 *    refuses one: its time-out and its window scale with the rate, so a
 *    program that switches rate re-arms it for the new one.
 *
 * 7. THE BOOT CAUSE needs more than the flags. A power-on and a brown-out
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
 * 6. Neither watchdog can be told from software to sleep. Whether the
 *    IWDG counts in Stop and Standby is the option bytes IWDG_STOP and
 *    IWDG_STDBY's, whether either runs from reset is IWDG_SW's and
 *    WWDG_SW's (49.3, 50.3) - option bytes, read-only by this stratum's
 *    rule. The WWDG does not run in Stop at all (table 551).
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
#include "st_wwdg/wwdg.hpp"
#include "stm32h5/boot_record.hpp"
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
    /// boot's record was read before the program ran (fact 7), so a clear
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
     * image's start read it (read_boot_record(), fact 7) and kept for the
     * run. Main context; one load.
     *
     * The rule is the vocabulary's: cold (`power_on`) only when the record
     * proves that the supply went away AND that this boot is the one that
     * followed; every other boot is warm, since a warm reading costs the
     * USB device's first attach no more than a wait and a cold one wrongly
     * read skips a disconnect. The map (fact 7; the decode is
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
/// fact 7): a pointer in `.preinit_array`, which the crt of every image of
/// this project walks after .data and .bss and before the constructors and
/// main() (stm32h5/src/glue/, the ld scripts' KEEP). Internal linkage, one
/// entry per translation unit that includes this file; the read is
/// idempotent, so a second entry returns at once. Not const: the array is
/// a writable section, and a const pointer would ask the assembler for
/// another section type.
[[gnu::used, gnu::section(".preinit_array")]] static void (*stm32h5_boot_record_at_start)() = &Reset::read_boot_record;
}  // namespace detail

// =============================================================================
// IWDG (RM0481 ch. 49)
// =============================================================================

/// IWDG_PR: the LSI divider ahead of the 12-bit down-counter, /4 to
/// /1024 (49.7.2). Codes 8..15 all mean /1024, so `div1024` is the only
/// spelling of that ratio and 9..15 are never written.
enum class IwdgPrescaler : uint8_t {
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

/// 4 << code - the divider a prescaler field means.
constexpr uint32_t iwdg_divider(IwdgPrescaler p) {
    return 4UL << static_cast<uint8_t>(p);
}

/// The nominal time-out of a (prescaler, reload) pair, in milliseconds,
/// at a STATED LSI rate: from a refresh, RL + 1 prescaled periods until
/// the counter reaches its end (figure 678). The rate is the caller's
/// argument: the LSI is an RC (DS14258's LSI table gives its spread), and
/// the bench weighs it against the HSE crystal. Kept in 32 bits: the
/// widest product, 1024 x 4096 x 1000, is 4194304000 and fits.
constexpr uint32_t iwdg_nominal_ms(IwdgPrescaler p, uint16_t reload,
                                   uint32_t lsi_hz = 32'000UL) {
    return static_cast<uint32_t>(
        (iwdg_divider(p) * (static_cast<uint32_t>(reload) + 1UL) * 1000UL) / lsi_hz);
}

/// A whole IWDG setting. The defaults are the silicon's reset values: RL
/// and WIN 0x0FFF (the window disabled) and no early interrupt.
struct IwdgConfig {
    IwdgPrescaler prescaler = IwdgPrescaler::div4;
    /// IWDG_RLR.RL, 12 bits: the value loaded on every refresh.
    uint16_t reload = 0x0FFF;
    /// IWDG_WINR.WIN, 12 bits. A refresh is legal only while the counter
    /// is at most WIN and above 1, so `window >= reload` (the reset
    /// value) means "no window".
    uint16_t window = 0x0FFF;
    /// IWDG_EWCR.EWIT, 12 bits: the early interrupt fires when the
    /// counter reaches early_wakeup - 1. Zero means no early interrupt
    /// (EWIE clear).
    uint16_t early_wakeup = 0;
};

/// The rules of fact 3: twelve-bit fields; RL at least 2 (49.7.3); a
/// window of at least 2, or no counter value is a legal refresh instant;
/// an early-wakeup value of 0 (off) or 2..RL, since EWIT must be "bigger
/// than 1" and one above RL + 1 would fire at every refresh.
/// Iwdg::force_reset() is how a caller asks for a reset deliberately.
constexpr bool iwdg_config_valid(const IwdgConfig& c) {
    if (c.reload > 0x0FFFu || c.window > 0x0FFFu || c.early_wakeup > 0x0FFFu) {
        return false;
    }
    if (c.reload < 2u || c.window < 2u) {
        return false;
    }
    return c.early_wakeup == 0u || (c.early_wakeup >= 2u && c.early_wakeup <= c.reload);
}

/**
 * The independent watchdog: one 12-bit down-counter on the LSI, a
 * window, an early interrupt, and no way back once it is started.
 *
 * Order, and why. 49.4.4 gives two sequences - start, unlock, PR, RLR,
 * EWCR, then either WINR (window: a change of it reloads the counter with
 * RL) or a wait and a refresh (no window). Its window sequence writes WINR
 * at once, and on the bench the counter was then not at RL: a refresh
 * 0x600 periods after an arm at RL 0x7FF and WIN 0x400 - legal had the
 * counter started at RL - reset the board every run (docs/stm32h5/
 * reset.md). So configure()
 * waits for PR, RLR and EWCR to cross and for EWCR's own refresh (2 Tk +
 * Tp, table 546) before it writes WINR, whose reload then takes the RL in
 * force. arm() is start() and configure(), and the no-window sequence's
 * closing refresh. configure() alone is how a program re-times a watchdog
 * it inherited running (ONF tells it so, fact 2); a window it writes
 * unchanged reloads nothing.
 */
struct Iwdg {
    Iwdg() = delete;

    /// The three key values (49.7.1), and the lock (any other value).
    static constexpr uint16_t key_refresh = 0xAAAAu;
    static constexpr uint16_t key_unlock = 0x5555u;
    static constexpr uint16_t key_start = 0xCCCCu;
    static constexpr uint16_t key_lock = 0x0000u;

    /// The early interrupt's line (IWDG_IRQn, the IWDG's own, not shared).
    /// This peripheral has NO bus clock enable: the RCC has no IWDGEN bit.
    static constexpr IRQn_Type irq() { return IWDG_IRQn; }

    // ---- the keys ---------------------------------------------------------

    /// Reload the counter from RLR (and re-lock PR/RLR/WINR/EWCR). One
    /// store, from any context. A refresh made while the counter is above
    /// the window is a reset (49.4.4), so the caller times it; a refresh
    /// written while the previous one is still crossing is ignored
    /// (49.4.4's note), which matters only below two prescaled periods.
    [[gnu::always_inline]] static void refresh() { IWDG->KR = key_refresh; }

    /// Open the write window on PR, RLR, WINR and EWCR.
    static void unlock() { IWDG->KR = key_unlock; }
    /// Close it (49.4.4's step 8).
    static void lock() { IWDG->KR = key_lock; }

    /// Start the watchdog: the LSI turns on by itself (11.4.7) and the
    /// counter starts from 0x0FFF. One way until the next reset (fact 2).
    static void start() { IWDG->KR = key_start; }

    /// ONF: whether this watchdog runs - started by software, or by the
    /// hardware option IWDG_SW, in which case it is always set (49.7.4).
    static bool running() { return (IWDG->SR & IWDG_SR_ONF) != 0u; }

    /**
     * Reset the device by refreshing into a closed window.
     *
     * WIN = 0 is a window no counter value is inside (a refresh is legal
     * only below WIN + 1 and above 1, fact 3), so the refresh that follows
     * the window's crossing - wait for WVU first, or the refresh lands
     * against the old window - is a reset, one prescaled period after it
     * (figure 679). Not instantaneous and not
     * [[noreturn]]: at /4 one period is 125 us of LSI plus the crossing;
     * a caller that means to end here spins.
     *
     * It starts the watchdog first: on a stopped one there is no counter
     * to compare, and on a running one the start key changes nothing.
     */
    static void force_reset() {
        start();
        (void)sync(IWDG_SR_WVU);
        unlock();
        IWDG->WINR = 0u;   // no counter value is inside it
        (void)sync(IWDG_SR_WVU);
        refresh();
    }

    // ---- the update bits (49.7.4) ------------------------------------------

    static constexpr uint32_t update_mask =
        IWDG_SR_PVU_Msk | IWDG_SR_RVU_Msk | IWDG_SR_WVU_Msk | IWDG_SR_EWU_Msk;

    static uint32_t status() { return IWDG->SR; }
    static bool busy(uint32_t mask = update_mask) { return (IWDG->SR & mask) != 0u; }

    /// Bounded wait for updates to cross into the VDD domain. Six LSI
    /// periods at the 29.4 kHz floor is 204 us (table 546, DS14258 table
    /// 47); a turn of this loop is a load and a test, at least 2 cycles,
    /// so 200000 turns are at least 1.6 ms at 250 MHz - eight times the
    /// crossing - and at most a few tens of milliseconds at the reset
    /// rate. It turns an update that never crosses (a stopped watchdog's
    /// window and early-interrupt registers, docs/stm32h5/reset.md) into
    /// a false.
    static constexpr uint32_t sync_spin_limit = 200'000UL;

    static bool sync(uint32_t mask = update_mask) {
        for (uint32_t spin = 0; spin < sync_spin_limit; ++spin) {
            if (!busy(mask)) {
                return true;
            }
        }
        return false;
    }

    // ---- readback (valid only while the register's own update bit is clear) ----

    static IwdgPrescaler prescaler() {
        const uint32_t pr = IWDG->PR & IWDG_PR_PR_Msk;
        return static_cast<IwdgPrescaler>(pr >= 8u ? 8u : pr);
    }
    static uint16_t reload() { return static_cast<uint16_t>(IWDG->RLR & IWDG_RLR_RL_Msk); }
    static uint16_t window() { return static_cast<uint16_t>(IWDG->WINR & IWDG_WINR_WIN_Msk); }
    /// EWIT, or 0 when the early interrupt is disabled.
    static uint16_t early_wakeup() {
        const uint32_t v = IWDG->EWCR;
        return (v & IWDG_EWCR_EWIE) != 0u ? static_cast<uint16_t>(v & IWDG_EWCR_EWIT_Msk) : 0u;
    }

    // ---- configuration -----------------------------------------------------

    /**
     * Write the timing, without starting the watchdog. Setup's: a keyed
     * sequence with bounded waits (sync_spin_limit), interrupts enabled.
     *
     * False - and possibly a half-written configuration - when the
     * setting is impossible or an update never crossed. The order (the
     * struct's comment says why): wait for any update in flight (a second
     * write to a register must wait for its bit), unlock, PR, RLR, EWCR
     * (with EWIC, so a stale early flag does not survive the new timing);
     * wait for those three to cross and then for EWCR's own refresh (2 Tk
     * + Tp, settle_refresh()); WINR - a change of it reloads the counter
     * with the RL now in force - then wait for it to cross and lock. Waits
     * up to three crossings of 6 LSI periods and the 2 Tk + Tp spin (about
     * 0.8 ms at /4 at the LSI's floor, 35 ms at /1024).
     */
    static bool configure(const IwdgConfig& cfg) {
        if (!iwdg_config_valid(cfg)) {
            return false;
        }
        if (!sync()) {
            return false;
        }
        unlock();
        IWDG->PR = static_cast<uint32_t>(cfg.prescaler);
        IWDG->RLR = cfg.reload;
        IWDG->EWCR = IWDG_EWCR_EWIC |
                     (cfg.early_wakeup != 0u ? (IWDG_EWCR_EWIE | cfg.early_wakeup) : 0u);
        if (!sync(IWDG_SR_PVU_Msk | IWDG_SR_RVU_Msk | IWDG_SR_EWU_Msk)) {
            lock();
            return false;
        }
        settle_refresh(cfg.prescaler);
        IWDG->WINR = cfg.window;
        const bool ok = sync();
        lock();
        return ok;
    }

    /// Compile-time twin: an impossible setting is a build error.
    template <IwdgConfig cfg>
    static bool configure() {
        static_assert(iwdg_config_valid(cfg),
                      "IwdgConfig: RL, WIN and EWIT are twelve-bit fields; RL and WIN "
                      "must be at least 2 (a refresh is legal only below WIN + 1 and "
                      "above 1), and EWIT is 0 (off) or 2..RL (RM0481 49.7.3, 49.7.5, "
                      "49.7.6). Iwdg::force_reset() is how to ask for a reset "
                      "deliberately");
        return configure(cfg);
    }

    /**
     * Start the watchdog and give it this timing - the chapter's own
     * sequence, start first (49.4.4). One way until the next reset.
     *
     * The closing refresh is issued ONLY when the window is disabled:
     * with a live window (window < reload) the WINR write, a change from
     * the reset value 0xFFF, has just reloaded the counter to RL, and an
     * immediate refresh would be made with the counter ABOVE the window -
     * a reset.
     */
    static bool arm(const IwdgConfig& cfg) {
        if (!iwdg_config_valid(cfg)) {
            return false;
        }
        start();
        if (!configure(cfg)) {
            return false;
        }
        if (cfg.window >= cfg.reload) {
            // The EWCR and WINR writes each start a refresh of their own
            // (49.6, 49.4.4), and a refresh sent while the previous one is
            // still crossing is IGNORED (49.4.4's note to figure 680; table
            // 546: TDRefresh up to 2 Tk + Tp, TDRefAuto up to Tp after WVU
            // falls). Measured: with the prescaler changed and an early
            // interrupt asked for, the closing refresh sent at once was lost
            // and the counter ran from the reset RL, 0xFFF, under the new
            // prescaler - the early flag after 4096 - EWIT periods instead
            // of RL - EWIT + 1 (docs/stm32h5/reset.md). So the closing
            // refresh waits out 2 Tk + Tp first.
            settle_refresh(cfg.prescaler);
            refresh();
        }
        return true;
    }

    /// Spin for at least 2 Tk + Tp (table 546's TDRefresh) at the LSI's
    /// floor, 29.76 kHz (DS14258 table 47): (2 + divider) LSI periods.
    /// Counted in loop turns of at least 3 cycles at the family's 250 MHz
    /// ceiling, so a slower core waits longer, never shorter: 336 us at /8,
    /// 34.5 ms at /1024 (at 250 MHz). Main context; masks nothing.
    static void settle_refresh(IwdgPrescaler p) {
        const uint32_t us = ((2u + iwdg_divider(p)) * 1'000'000u) / 29'760u + 1u;
        const uint32_t turns = us * (250u / 3u);
        for (uint32_t i = 0; i < turns; ++i) {
            __NOP();
        }
    }

    // ---- the early interrupt (49.6) ----------------------------------------

    /// EWIF: the counter reached EWIT - 1.
    static bool flag() { return (IWDG->SR & IWDG_SR_EWIF) != 0u; }

    /**
     * Acknowledge the early interrupt: EWIC written 1 in EWCR, the other
     * fields written back as they stand (a store of EWCR is a whole
     * write). No unlock key: EWIC acts on a store the key has not opened
     * (measured on the bench; the vendor's library acknowledges the same
     * way), while EWIT and EWIE, which the key protects (49.4.6), take
     * nothing from it - so the acknowledgement cannot re-time the
     * interrupt by accident. And it does NOT refresh: 49.6 says "writing
     * into the IWDG_EWCR register also triggers a refresh", and for this
     * keyless store it does not - measured, the reset coming RL + 1
     * periods after the last reload with the acknowledgement between
     * (docs/stm32h5/reset.md). One load and one store.
     */
    [[gnu::always_inline]] static void acknowledge() {
        IWDG->EWCR = (IWDG->EWCR & (IWDG_EWCR_EWIE | IWDG_EWCR_EWIT_Msk)) | IWDG_EWCR_EWIC;
    }

    /// The ISR body: the program binds IWDG_IRQHandler and calls this.
    /// True when the early warning was what fired; it acknowledges it and
    /// does not refresh (acknowledge() says why), so the reset still comes
    /// on time unless the handler refreshes - "log and let it reset" or
    /// "recover and carry on" is the application's choice (49.6).
    [[gnu::always_inline]] static bool isr() {
        if (!flag()) {
            return false;
        }
        acknowledge();
        return true;
    }

    // ---- debug -------------------------------------------------------------

    /// DBGMCU_APB1LFZR.DBG_IWDG_STOP (66.12.4): whether the counter
    /// freezes while a debugger halts the core. "Accessible to the
    /// debugger and to the CPU after successful authentication" - in the
    /// Open product state the debug port is open, and the bench suite
    /// reads back what it writes.
    static bool debug_freeze() {
        return (DBGMCU->APB1FZR1 & DBGMCU_APB1FZR1_DBG_IWDG_STOP) != 0u;
    }
    static void debug_freeze(bool on) {
        DBGMCU->APB1FZR1 = on ? (DBGMCU->APB1FZR1 | DBGMCU_APB1FZR1_DBG_IWDG_STOP)
                              : (DBGMCU->APB1FZR1 & ~DBGMCU_APB1FZR1_DBG_IWDG_STOP);
    }
};

// =============================================================================
// WWDG (RM0481 ch. 50): ST's block, written once in brio/st_wwdg/wwdg.hpp
// =============================================================================

/// What the STM32H5 owes the IP stratum's watchdog (fact 5).
struct Stm32h5Wwdg {
    Stm32h5Wwdg() = delete;

    using Regs = WWDG_TypeDef;
    using Irq = IRQn_Type;

    [[gnu::always_inline]] static WWDG_TypeDef& regs() {
        return *reinterpret_cast<WWDG_TypeDef*>(WWDG_BASE);
    }
    /// WWDG_IRQn, position 0 of the vector table, the WWDG's alone.
    static constexpr IRQn_Type irq() { return WWDG_IRQn; }

    /// RCC_APB1LENR.WWDGEN, clear at reset (11.8.29). A read-modify-write
    /// of a register the clock task shares: setup's.
    static void bus_clock(bool on) { Rcc::apb1l_clock(RCC_APB1LENR_WWDGEN, on); }
    static bool bus_clock() { return Rcc::apb1l_clock(RCC_APB1LENR_WWDGEN); }

    /// DBGMCU_APB1LFZR.DBG_WWDG_STOP, the IWDG's neighbour bit.
    static bool debug_freeze() {
        return (DBGMCU->APB1FZR1 & DBGMCU_APB1FZR1_DBG_WWDG_STOP) != 0u;
    }
    static void debug_freeze(bool on) {
        DBGMCU->APB1FZR1 = on ? (DBGMCU->APB1FZR1 | DBGMCU_APB1FZR1_DBG_WWDG_STOP)
                              : (DBGMCU->APB1FZR1 & ~DBGMCU_APB1FZR1_DBG_WWDG_STOP);
    }
};

/// The STM32H5's window watchdog: the IP's resource over the H5's facts.
/// It counts PCLK1, which the clock task keeps equal to HCLK. WwdgConfig,
/// WwdgPrescaler, wwdg_config_valid(), wwdg_step_cycles() and
/// wwdg_timeout_us() are the IP's vocabulary.
using Wwdg = StWwdg<Stm32h5Wwdg>;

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
