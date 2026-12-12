/*
 * reset.hpp
 *
 * Why the chip last started, and how to make it start again (datasheet
 * 7.1 the three tiers, 7.3 chip-level resets and their record, 7.4 the
 * power-on state machine, 12.9 the watchdog's REASON and trigger, 3.5.8
 * the rescue reset, 5.2 the bootrom) - the failing half of the platform
 * beside rp2350/platform.hpp's running half. A program reads the causes
 * at boot, ends itself with a reboot, and has a panic or a fault leave a
 * breadcrumb (kernel/panic.hpp's PanicRecord, in .noinit) that the next
 * boot reads:
 *
 *     const uint32_t causes = brio::Reset::causes();   // once, at boot
 *     const auto record = brio::take_panic_record<P>();
 *     extern "C" void isr_hardfault()       { brio::fault_reset<P>(); }   // Arm
 *     extern "C" void isr_riscv_exception() { brio::fault_reset<P>(); }   // RISC-V
 *     brio::panic<P, brio::ResetReporter>(brio::PanicCode::assert_failed, 7);
 *     brio::Reset::software();                         // the reboot, both halves
 *
 * Who calls what. causes(), rescue_flag() and double_tap() are reads,
 * from any context, and change nothing. software() and core() never
 * return, and neither waits for anything first. fault_reset<P>() runs in
 * the fault, bound by the program to the crt's fault entry (each image
 * links the name its own crt declares; an entry left unbound is the
 * crt's default spin). ResetReporter::report() runs where panic() calls
 * it, with interrupts masked. Nothing here masks interrupts itself or
 * keeps storage of the caller's.
 *
 * Three tiers, and the word that records them. Chapter 7 divides every
 * reset of this chip into chip-level (the whole device: the power-on
 * reset, brown-out, the RUN pin, a debugger's request, the rescue port, a
 * glitch, a switched-core power-down, and a watchdog event configured to
 * reach that far), system (the power-on state machine's stages, which is
 * what an ordinary reboot runs) and subsystem (the peripheral blocks,
 * rp2350/resets.hpp). The source of the last chip-level reset is recorded
 * in POWMAN's CHIP_RESET - moved there from the RP2040's LDO block and
 * widened, because the power manager is in the always-on domain and so
 * the record outlives a power-down of the core.
 *
 * And the word is not a cause. WATCHDOG.REASON names the last watchdog
 * event, TIMER or FORCE, each replacing the other. CHIP_RESET's HAD_*
 * half is the other question, and the bench answers it: a reboot does
 * not appear there at all. Measured across a `software()` reboot, a
 * watchdog time-out, a panic and a fault, the chip-level word comes out
 * of every one of them bit for bit as it went in, still naming the last
 * chip-level reset - because a watchdog event that runs the power-on
 * state machine is a system reset and not a chip-level one. What would
 * make it chip-level is POWMAN's own WDSEL (6.4, RESET_PSM and the three
 * bits under it), whose reset value is zero and which nothing in brio
 * writes. So HAD_WATCHDOG_RESET_PSM stands for a reset this framework
 * never asks for, and a program answers "what caused this boot" from
 * REASON and its own survivors, never from the chip-level half.
 *
 * One more thing clears REASON here, and not on the RP2040 (12.9's own
 * note): a debugger warm reset of either core - the Arm SYSRESETREQ or
 * the RISC-V hartreset - clears WATCHDOG.REASON, so that code loaded
 * under a probe after a time-out does not go on reading the time-out.
 * `Reset::core()` is that same signal from software, so it wipes the
 * watchdog's half of the word and leaves the chip-level half standing.
 *
 * POWMAN is read and never written here. Every register of that block up
 * to offset 0xac - CHIP_RESET among them - takes a write only with the
 * password 0x5AFE in its top half (6.4), and what those registers do is
 * the power chapter's business (rp2350/powman.hpp). The two flags a
 * program might want to clear, RESCUE_FLAG and DOUBLE_TAP, are the
 * bootrom's: it reads the rescue flag before anything else and clears it
 * to acknowledge (5.2, 3.5.8), so by the time this file runs the flag is
 * already down and `rescue_flag()` reports what is left rather than what
 * happened. What happened is `ResetCause::rescue`, the latch beside it.
 *
 * The reboot. `software()` - what ResetReporter and fault_reset() call,
 * what a program means by "reboot" - is the watchdog's trigger with the
 * power-on state machine's WDSEL selecting every stage but the two
 * oscillators (rp2350/watchdog.hpp): the whole system through the
 * bootrom, both cores, the crystal kept, REASON.FORCE at the next boot as
 * its mark. `core()` is the processor's own reset request, which exists
 * on the Cortex-M33 half alone: on Hazard3 the hart reset controls
 * (dmcontrol.hartreset, dmcontrol.ndmreset) are in the Debug Module
 * (3.8.5.3), reachable by a debugger and by no instruction, so the verb
 * is refused at compile time there rather than spelled as something it is
 * not.
 *
 * `ResetReporter` is a panic Reporter that reboots instead of spinning,
 * so the breadcrumb is read at the next boot - on either core.
 * `fault_reset<P>()` is the body an app binds to the crt's fault entry,
 * which is `isr_hardfault` on the Arm half and `isr_riscv_exception` on
 * the RISC-V one: two names because the two crts have two tables, one
 * function because the wreck is the same. A panic needs both: panic()
 * executes the platform's breakpoint before its Reporter, and with no
 * debugger attached that breakpoint is a fault, so the reboot then comes
 * through fault_reset(), which keeps the panic's breadcrumb.
 */

#pragma once

#include <stdint.h>

#include "rp2350/device.hpp"

#include "kernel/panic.hpp"
#include "kernel/platform.hpp"
#include "rp2350/boot_record.hpp"
#include "rp2350/core.hpp"
#include "rp2350/watchdog.hpp"
#include "util/reset_cause.hpp"

namespace brio {

/// The causes, as one word: POWMAN's CHIP_RESET latches and the
/// watchdog's REASON together, in 7.3.3's order of severity.
struct ResetCause {
    static constexpr uint32_t power_on = 1u << 0;        ///< CHIP_RESET.HAD_POR
    static constexpr uint32_t brown_out = 1u << 1;       ///< CHIP_RESET.HAD_BOR
    static constexpr uint32_t run_pin = 1u << 2;         ///< CHIP_RESET.HAD_RUN_LOW
    static constexpr uint32_t debug_port = 1u << 3;      ///< CHIP_RESET.HAD_DP_RESET_REQ
    static constexpr uint32_t rescue = 1u << 4;          ///< CHIP_RESET.HAD_RESCUE
    /// A watchdog event that reset the power manager, with or without
    /// clk_ref (the two POWMAN_WDSEL bits nothing in brio sets).
    static constexpr uint32_t watchdog_powman_async = 1u << 5;
    static constexpr uint32_t watchdog_powman = 1u << 6;
    /// A watchdog event that powered the switched core domain down.
    static constexpr uint32_t watchdog_swcore = 1u << 7;
    /// The switched core domain powered down for any other reason.
    static constexpr uint32_t swcore_powerdown = 1u << 8;
    static constexpr uint32_t glitch_detect = 1u << 9;   ///< CHIP_RESET.HAD_GLITCH_DETECT
    /// The RISC-V debug module's non-debug-module reset: both harts, no
    /// other hardware, and it is recorded here all the same.
    static constexpr uint32_t hazard3_sys_reset = 1u << 10;
    /// A watchdog event that ran the power-on state machine and was
    /// selected in POWMAN's own WDSEL. Not the one `software()` makes:
    /// with that register at its reset value - and nothing here writes
    /// POWMAN - a reboot leaves this bit and the whole chip-level half
    /// untouched (measured; the file header).
    static constexpr uint32_t watchdog_psm = 1u << 11;

    static constexpr uint32_t watchdog_timer = 1u << 12;  ///< WATCHDOG.REASON.TIMER
    static constexpr uint32_t watchdog_force = 1u << 13;  ///< WATCHDOG.REASON.FORCE

    /// Every bit above.
    static constexpr uint32_t all = 0x3FFFu;
    /// The chip-level half: CHIP_RESET's twelve HAD_* bits, in the
    /// always-on domain (the file header on what exactly they are).
    static constexpr uint32_t chip_level = 0x0FFFu;
    /// The watchdog's half: the two bits a debugger's warm reset, and
    /// `core()` with it, clears.
    static constexpr uint32_t watchdog = watchdog_timer | watchdog_force;
};

struct Reset {
    Reset() = delete;

private:
    /// One latch of CHIP_RESET beside the ResetCause bit it becomes: the
    /// register's order is the datasheet's, the word's is this file's,
    /// and the pairing is stated once here.
    struct CauseBit {
        uint32_t in_register;
        uint32_t cause;
    };
    static constexpr CauseBit chip_bits[] = {
        {POWMAN_CHIP_RESET_HAD_POR_BITS, ResetCause::power_on},
        {POWMAN_CHIP_RESET_HAD_BOR_BITS, ResetCause::brown_out},
        {POWMAN_CHIP_RESET_HAD_RUN_LOW_BITS, ResetCause::run_pin},
        {POWMAN_CHIP_RESET_HAD_DP_RESET_REQ_BITS, ResetCause::debug_port},
        {POWMAN_CHIP_RESET_HAD_RESCUE_BITS, ResetCause::rescue},
        {POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_ASYNC_BITS,
         ResetCause::watchdog_powman_async},
        {POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_BITS, ResetCause::watchdog_powman},
        {POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_SWCORE_BITS, ResetCause::watchdog_swcore},
        {POWMAN_CHIP_RESET_HAD_SWCORE_PD_BITS, ResetCause::swcore_powerdown},
        {POWMAN_CHIP_RESET_HAD_GLITCH_DETECT_BITS, ResetCause::glitch_detect},
        {POWMAN_CHIP_RESET_HAD_HZD_SYS_RESET_REQ_BITS, ResetCause::hazard3_sys_reset},
        {POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_PSM_BITS, ResetCause::watchdog_psm},
    };

public:
    /// ResetCause bits for this boot, read-only and unchanged by reading:
    /// CHIP_RESET's latches (the last chip-level reset, which a reboot
    /// leaves alone - the file header) and REASON's two. Any context.
    static uint32_t causes() {
        const uint32_t chip = POWMAN->CHIP_RESET;
        uint32_t c = 0;
        for (const CauseBit& b : chip_bits) {
            if ((chip & b.in_register) != 0u) {
                c |= b.cause;
            }
        }
        const uint32_t wd = WATCHDOG->REASON;
        if ((wd & WATCHDOG_REASON_TIMER_BITS) != 0u) { c |= ResetCause::watchdog_timer; }
        if ((wd & WATCHDOG_REASON_FORCE_BITS) != 0u) { c |= ResetCause::watchdog_force; }
        return c;
    }

    /// CHIP_RESET.RESCUE_FLAG, the bit a rescue reset sets to tell the
    /// bootrom to halt before user code. The bootrom clears it to
    /// acknowledge, so a program that reads this ordinarily reads false
    /// even after a rescue - `causes() & ResetCause::rescue` is what
    /// answers "was this boot a rescue".
    static bool rescue_flag() {
        return (POWMAN->CHIP_RESET & POWMAN_CHIP_RESET_RESCUE_FLAG_BITS) != 0u;
    }

    /// CHIP_RESET.DOUBLE_TAP, set by tapping the RUN pin low twice: the
    /// bootrom's alternate-boot request. Read here for the record; the
    /// flag is POWMAN's and no verb of this stratum writes it.
    static bool double_tap() {
        return (POWMAN->CHIP_RESET & POWMAN_CHIP_RESET_DOUBLE_TAP_BITS) != 0u;
    }

    /**
     * Why this boot happened, in util/reset_cause.hpp's vocabulary, as the
     * image's start read it (read_boot_record()) and kept for the run.
     * Main context; one load.
     *
     * The rule is the vocabulary's: cold (`power_on`, `brown_out`) only
     * when the record proves that the supply went away AND that this boot
     * is the one that followed; every other boot is warm, since a warm
     * reading costs a first attach no more than a wait and a cold one
     * wrongly read skips a disconnect. Three facts together:
     *
     *  - WATCHDOG.REASON standing (TIMER or FORCE) proves a watchdog
     *    reboot after the last chip-level reset, which clears the watchdog
     *    whatever its source (7.3.1, under table 560). Warm, whatever else
     *    stands: `watchdog` or `software`. (A debugger's warm reset of a
     *    core clears REASON too, 12.9; that reset then reads by the rest.)
     *  - CHIP_RESET names the last chip-level reset (6.4's table, each
     *    HAD_* "last reset was ..."), and table 560 says which of them
     *    takes the supply: only HAD_POR and HAD_BOR (the power-on reset
     *    and the brown-out detector on DVDD, 7.3.3). Every other one keeps
     *    it and is warm: HAD_RUN_LOW the RUN pin (`pin`); HAD_DP_RESET_REQ,
     *    HAD_RESCUE and HAD_HZD_SYS_RESET_REQ the debuggers (`debugger`);
     *    the four HAD_WATCHDOG_* (`watchdog`); HAD_SWCORE_PD, a power-down
     *    of the switched core domain (6.2), and HAD_GLITCH_DETECT, a glitch
     *    on the core supply (10.9) that resets the power-on state machine
     *    and "does not change the power state" (6.4) - both `other`, both
     *    warm: the always-on domain kept its supply, and the PHY's
     *    isolation latches may have held the pull-up on the wire through
     *    the power-down (rp2350/usb.hpp). No latch at all reads `other`.
     *  - A latch stands until the next chip-level reset, and a reboot
     *    leaves it alone (the file header), so HAD_POR or HAD_BOR on its
     *    own cannot say whether this boot followed it. A two-word mark in
     *    .noinit, written when the record is read and checked at the next
     *    boot, says it: the SRAM keeps the mark through a reboot and through
     *    every reset that keeps its supply. HAD_POR or HAD_BOR with the
     *    mark lost reads cold; with the mark whole, `other` (a core's own
     *    reset after it, which sets no latch).
     *
     * The record is read, and the mark written, at the image's start
     * (read_boot_record(), through `.preinit_array`): no program order can
     * move either, and the mark stands from the first instant a reset
     * could follow. What still reads cold that was not: a reset that sets
     * no latch and
     * leaves REASON clear - a core's own SYSRESETREQ, which "resets only
     * the core on which it is asserted" (the Cortex-M33's AIRCR, 3.7.5),
     * or a debugger's warm reset, which clears REASON (12.9) - after a
     * program that left no mark here (an image that does not include this
     * file, or one built with its .noinit elsewhere), the last chip-level reset having
     * been a supply event. A device whose pull-up such a program left on
     * the wire reads the block itself (rp2350/usb.hpp's cold_line(): a
     * block out of reset at boot is warm), which closes that case for the
     * USB. A power-on that leaves the two words holding the mark and its
     * complement by chance reads warm; at random contents that is one
     * boot in 2^64.
     */
    static BootCause boot_cause() {
        read_boot_record();
        return boot_;
    }

    /// The boot's record read once and decoded, then the mark written for
    /// the next boot. The image's start calls it (the `.preinit_array`
    /// entry below), before any constructor and main(), on either
    /// architecture; a later call returns at once. Core 0's crt alone runs
    /// it: core 1 never runs the image's start.
    static void read_boot_record() {
        if (boot_read_) {
            return;
        }
        boot_read_ = true;
        const uint32_t c = causes();
        boot_ = rp2350_boot_cause(Rp2350BootRecord{
            .power_on = (c & ResetCause::power_on) != 0u,
            .brown_out = (c & ResetCause::brown_out) != 0u,
            .run_pin = (c & ResetCause::run_pin) != 0u,
            .debugger = (c & (ResetCause::debug_port | ResetCause::rescue | ResetCause::hazard3_sys_reset)) != 0u,
            .chip_watchdog = (c & (ResetCause::watchdog_powman_async | ResetCause::watchdog_powman |
                                   ResetCause::watchdog_swcore | ResetCause::watchdog_psm)) != 0u,
            .watchdog_timer = (c & ResetCause::watchdog_timer) != 0u,
            .watchdog_force = (c & ResetCause::watchdog_force) != 0u,
            .marked = warm_mark_[0] == warm_magic && warm_mark_[1] == ~warm_magic,
        });
        warm_mark_[0] = warm_magic;
        warm_mark_[1] = ~warm_magic;
    }

    /// Reboot the system: the watchdog's trigger under the power-on state
    /// machine's selection (the file header) - both cores through the
    /// bootrom, the oscillators kept, the SRAM and the scratch registers
    /// untouched by the tier this takes, REASON.FORCE at the next boot.
    /// Never returns.
    [[noreturn]] static void software() { Watchdog::force_reset(); }

    /// Reset this processor through its own request. On the Cortex-M33
    /// half that is SCB.AIRCR.SYSRESETREQ, a warm reset that restarts the
    /// core through the bootrom and leaves the clock tree, the pads and
    /// every peripheral exactly as they were - and that CLEARS
    /// WATCHDOG.REASON on the way (12.9). Never returns.
    ///
    /// Refused at compile time on the Hazard3 half, where the hart's
    /// reset controls live in the Debug Module and no instruction reaches
    /// them (3.8.5.3). The guard is on the argument, so
    /// `Reset::core<CoreKind::hazard3>()` is refused by both compilers
    /// and a plain `Reset::core()` is refused by exactly the build that
    /// has not got it.
    template <CoreKind k = core_kind>
    [[noreturn]] static void core() {
        static_assert(k == CoreKind::cortex_m33,
                      "brio Reset::core(): a Hazard3 hart cannot reset itself - hartreset "
                      "and ndmreset are the Debug Module's (datasheet 3.8.5.3), a "
                      "debugger's and not a program's. Reset::software() is the reboot "
                      "both halves of this chip have");
#if defined(BRIO_RP2350_CORE_M33)
        __DSB();
        SCB->AIRCR = (0x5FAul << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk;
        __DSB();
#endif
        for (;;) {
        }
    }

private:
    static constexpr uint32_t warm_magic = 0xB007'5EEDu;

    static inline BootCause boot_ = BootCause::other;
    static inline bool boot_read_ = false;
    // gcc 16 emits the COMDAT section for an inline variable with a
    // custom section attribute as `"awG"` without the group name and gas
    // warns; harmless in an image of one translation unit (kernel/panic.hpp).
    // Volatile, as every object in reset-surviving storage is: its
    // reader is the next boot, which the compiler does not see
    // (kernel/platform.hpp, panic_record()).
    [[gnu::section(".noinit")]] static inline volatile uint32_t warm_mark_[2];
};

namespace detail {
/// The image's start reads the boot record (Reset::read_boot_record()): a
/// pointer in `.preinit_array`, which both crts walk after .data and .bss
/// and before the constructors and main() (rp2350/src/glue/, the ld
/// script's KEEP). Internal linkage, one entry per translation unit that
/// includes this file; the read is idempotent. Not const: the array is a
/// writable section.
[[gnu::used, gnu::section(".preinit_array")]] static void (*rp2350_boot_record_at_start)() = &Reset::read_boot_record;
}  // namespace detail

/// A panic Reporter that ends the program with a reboot, so the
/// breadcrumb panic() wrote is reported at the next boot - from either
/// core and on either architecture.
struct ResetReporter {
    static void report(PanicCode, uint8_t) { Reset::software(); }
};

/**
 * The fault body: record the wreck and reset. An app binds it to the
 * crt's fault entry, which is one name per architecture:
 *
 *     extern "C" void isr_hardfault()       { brio::fault_reset<P>(); }   // Arm
 *     extern "C" void isr_riscv_exception() { brio::fault_reset<P>(); }   // RISC-V
 *
 * Not through panic(): panic() ends in a breakpoint instruction, which
 * with no debugger attached escalates to the very fault this body serves
 * - a lockup on the M33 and an endless re-entry on Hazard3, where an
 * exception handler that returns re-executes the instruction that
 * faulted. An existing record is not overwritten: a valid one standing
 * means this fault is the consequence of a panic already diagnosed.
 */
template <Platform P>
[[noreturn]] void fault_reset(uint8_t context = 0) {
    if (P::panic_record().magic != panic_magic) {
        record_panic<P>(PanicCode::kernel_fault, context);
    }
    Reset::software();
}

} // namespace brio
