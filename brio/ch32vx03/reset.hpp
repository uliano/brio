/*
 * reset.hpp
 *
 * The failing half of the platform of the CH32V203 and the CH32V303:
 * which reset happened, how to cause one, and the fault body that turns
 * a crash into a note the next boot can read. A program reads the flags
 * first thing at boot and hands both trap entries the fault body, as
 * docs/ch32vx03/platform.md's "How to use it" writes it:
 *
 *     BRIO_CH32_VECTOR(fault_handler) { brio::fault_reset<P>(); }
 *     BRIO_CH32_VECTOR(breakpoint_handler) { brio::fault_reset<P>(); }
 *
 *     int main() {
 *         const uint32_t flags = brio::Reset::take_flags();    // first, and once
 *         const auto record = brio::take_panic_record<P>();    // fetch-and-clear
 *         ...
 *     }
 *
 * `P` is the program's platform type (`using P =
 * brio::Ch32vx03Platform<>;`, platform.hpp), whose panic_record() is the
 * breadcrumb in `.noinit` that survives the reset; fault_handler and
 * breakpoint_handler are the crt's names for the exception entry (index
 * 3) and the breakpoint entry (index 9) of the vector table, and both
 * are bound because an `ebreak` with no debugger arrives on the second
 * (below). take_panic_record() is kernel/panic.hpp's, the reader of the
 * record a fault_reset() or a panic() left.
 *
 * Who calls what: take_flags() is the boot verb, in main() before
 * anything else touches RCC_RSTSCKR - clear_flags() is two unguarded
 * read-modify-writes of a register it shares with the clock tree's LSI
 * bits; flags() is one load, any context; Reset::software(), from any
 * context, is one keyed store and then a spin until the reset lands,
 * never returning; the trap readers machine_cause(), machine_epc() and
 * machine_tval() are one CSR read each, meant for the top of a handler;
 * fault_reset<P>() is the body of a bound trap vector and runs in the
 * trap, writing the record by hand and resetting, never returning;
 * ResetReporter is the reporter panic() calls. Nothing here masks
 * interrupts.
 *
 * The flags accumulate. RCC_RSTSCKR (RM 3.4.10) carries one bit per
 * reset source and they stay set until the software writes RMVF, so a
 * read is a history since the last clear, not "the cause". The
 * register's own reset value states the first entry of that history:
 * 0x0C000000, PORRSTF and PINRSTF together, so at the boot after a
 * power-on the pin flag stands without a pin having been pulled low. A
 * software reset, measured, raises SFTRSTF alone and leaves the pin
 * flag where it was. Each flag therefore means what it says only for a
 * program that clears the register at every boot, which is what
 * take_flags() is for.
 *
 * The family's own sixth flag is LPWRRSTF, the low-power reset: with
 * nRST_STDBY or nRST_STOP cleared in the option bytes, the sequence
 * that would enter Standby or Stop resets the chip instead (RM 3.2.2).
 * The option bytes are the flash chapter's; the flag is read here.
 * Nothing on the bench has raised it (docs/ch32vx03/platform.md, "Not
 * covered yet").
 *
 * The reset request is the core's. There is no reset controller on this
 * family either: the request is PFIC_CFGR.RSTSYS (RM 9.5.2.10, the
 * QingKe V4 manual's PFIC_CFGR.SYSRESET), and that register takes a
 * write only with the right one of its three keys in the high half -
 * KEY3, 0xBEEF, for this bit. It shows up as SFTRSTF at the next boot.
 * PFIC_SCTLR bit 31 is the same reset with no key and has no verb here.
 *
 * The fault body does not go through panic(). panic() ends in
 * break_here(), which on this core is `ebreak`, and `ebreak` with no
 * debugger attached is taken to a vector of this same table - so a
 * fault body that called panic() would re-enter itself. It writes the
 * same record panic() would, by hand, and resets; and it never
 * overwrites a record that already stands, because with no debugger
 * panic()'s own ebreak arrives here, and clobbering the record would
 * turn every diagnosed panic into a kernel_fault.
 *
 * Which vector a trap arrives on is not the exception code. This
 * table has two entries a trap can take - the exception vector at
 * index 3 and the breakpoint one at index 9 - and an `ebreak` with no
 * debugger attached lands on the second (measured), while mcause
 * reports exception code 3, this core's number for a breakpoint. A
 * program that wants a crash recorded binds both entries to this body.
 *
 * What killed it is in mcause. The core updates mcause, mepc and mtval
 * on the way in (QingKe V4 manual 2.2): the cause register's top bit
 * says interrupt or exception and its low bits carry the code of table
 * 2-1, mepc the instruction that trapped and mtval the address or the
 * opcode behind it. The breadcrumb has one byte for the detail, so the
 * cause byte is what crosses the reset (fault_context()); a program
 * that wants the address reads mepc in its own handler, before it calls
 * anything.
 *
 * THE BOOT CAUSE needs more than the flags, and it is read before any
 * program code. `Reset::boot_cause()` answers in util/reset_cause.hpp's
 * vocabulary whether this boot followed a loss of the supply - the USB
 * device asks it (ch32vx03/usb.hpp, ch32vx03/usbfs.hpp) to decide whether
 * its first attach waits. RCC_RSTSCKR keeps its flags through every
 * system reset and only a power reset puts it back to its reset value,
 * PORRSTF with PINRSTF (RM 3.2.1, 3.2.2, 3.4.10); a power reset is a
 * power-on or power-down AND the exit from a Standby (3.2.1). So a
 * warm flag standing - IWDGRSTF, WWDGRSTF, SFTRSTF, LPWRRSTF - names a
 * reset that came after the last power reset, and the boot is warm;
 * PWR_CSR.SBF says a Standby was entered, and that register stays as it
 * was across the Standby's exit (2.4.2's note), so SBF tells a Standby's
 * exit from a power-on: the supply never went, warm. What is left is
 * PORRSTF with PINRSTF alone, which a power-on leaves and so does a pin
 * reset after it when no run cleared the flags (the pin adds only
 * PINRSTF, which already stands). A two-word mark in .noinit, written
 * when the record is read and checked at the next boot, tells them apart:
 * a system reset keeps the SRAM (the panic breadcrumb in .noinit rests on
 * the same fact, qingke/platform.hpp), so a mark found whole says an image of
 * this stratum ran since the supply came, and the boot is a reset that
 * set no flag of its own. RMVF and CSBF are verbs a program may call at
 * any moment (take_flags() here, Pwr::clear_flags()), so the record is
 * read and the mark written by Reset::read_boot_record(), which the
 * image's start runs through `.preinit_array` - after .data and .bss,
 * before any constructor and main() (ch32vx03/src/glue/'s crt) - in every
 * image that includes this file. boot_cause() below has the whole map.
 *
 * AN IMAGE WITHOUT THIS FILE reads no flag, clears none and writes no
 * mark, so a pin reset that ends it leaves PORRSTF with PINRSTF and no
 * mark: the next image that includes this file reads power_on after a warm
 * reset. Its one user, the USB device, loses nothing by it: only a program
 * with a USB driver raises the pull-up, and both drivers include this file,
 * so the line was down for that other image's whole run - and one image
 * replaces another only by a reflash, the core held by the probe meanwhile
 * with the line still down, for its erase and its write. Within one image
 * every boot writes the mark, and a pin reset reads pin.
 *
 * Not here: the two watchdogs (RM ch. 7 and 8), which reset the chip
 * too and are watchdog.hpp's - this file reads their flags and knows
 * nothing else about them - and the reset-related option bytes, which
 * are the flash chapter's.
 */

#pragma once

#include <stdint.h>

#include "ch32vx03/boot_record.hpp"
#include "ch32vx03/device.hpp"
#include "kernel/panic.hpp"
#include "kernel/platform.hpp"
#include "util/reset_cause.hpp"

namespace brio {

/// One bit per reset source, exactly as RCC_RSTSCKR carries them.
struct ResetFlag {
    static constexpr uint32_t low_power            = 1UL << 31;  ///< LPWRRSTF
    static constexpr uint32_t window_watchdog      = 1UL << 30;  ///< WWDGRSTF
    static constexpr uint32_t independent_watchdog = 1UL << 29;  ///< IWDGRSTF
    static constexpr uint32_t software             = 1UL << 28;  ///< SFTRSTF
    static constexpr uint32_t power                = 1UL << 27;  ///< PORRSTF
    static constexpr uint32_t pin                  = 1UL << 26;  ///< PINRSTF, and see the file header

    static constexpr uint32_t all = low_power | window_watchdog | independent_watchdog |
                                    software | power | pin;
    static constexpr uint32_t watchdog = window_watchdog | independent_watchdog;
};

/// RCC_RSTSCKR's own bit beside the flags. The two the register shares
/// with the clock tree (LSION, LSIRDY) are device.hpp's.
inline constexpr uint32_t rstsckr_rmvf = 1UL << 24;

/// PFIC_CFGR: the bit that resets the chip, and the key it must be
/// written with. The register accepts three keys for three groups of
/// bits (KEY1 = 0xFA05, KEY2 = 0xBCAF, KEY3 = 0xBEEF); this one is
/// KEY3's, and no other bit of the register has a user here.
inline constexpr uint32_t pfic_key3   = 0xBEEF0000UL;
inline constexpr uint32_t pfic_rstsys = 1UL << 7;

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

    /// Read-and-clear: the boot verb, called once in main() before
    /// anything else - the flags as they stood, and the register left
    /// clean for the next boot's read.
    static uint32_t take_flags() {
        const uint32_t f = flags();
        clear_flags();
        return f;
    }

    /**
     * Why this boot happened, in util/reset_cause.hpp's vocabulary, as the
     * image's start read it (read_boot_record(), the file header) and kept
     * for the run. Main context; one load after the first call.
     *
     * The rule is the vocabulary's: cold (`power_on`) only when the record
     * proves that the supply went away AND that this boot is the one that
     * followed; every other boot is warm, since a warm reading costs the
     * USB device's first attach no more than its minimum detach and a cold
     * one wrongly read skips a disconnect the host must see. The map (the
     * decode is ch32vx03/boot_record.hpp's ch32vx03_boot_cause(), which the
     * host test walks row by row):
     *
     *  - IWDGRSTF or WWDGRSTF: `watchdog`; SFTRSTF: `software`; LPWRRSTF:
     *    `other`. Each warm, whatever else stands: a power reset leaves
     *    PORRSTF with PINRSTF alone (3.4.10's reset value), so any of them
     *    came after it.
     *  - PWR_CSR.SBF: a Standby entered since the last power-on or CSBF,
     *    whose exit is a power reset that keeps the supply: `other`, warm.
     *  - PORRSTF (with PINRSTF): `power_on`, cold, only with the .noinit
     *    mark absent; the mark whole says an image of this stratum started
     *    since that power reset, so this boot is a reset that added no flag
     *    of its own but PINRSTF: `pin`.
     *  - PINRSTF alone: `pin` (the NRST pin, or a debugger driving it).
     *  - Nothing standing (an earlier run cleared the flags and this start
     *    set none: a debugger that loads and starts an image without a
     *    reset): `other`, warm.
     *
     * What still reads cold that was not, each time because the mark was
     * lost while the supply stayed and the pin added no flag the power-on
     * had not set: a pin reset after a power-on, or after a Standby whose
     * SBF a program then cleared, when no image that includes this file
     * started in between; a flash by a probe whose loader runs in SRAM over
     * .noinit (the section's address also moves from one image to the
     * next), followed by the reset that starts the new image. What either
     * costs is the USB device's minimum detach, and no disconnect: a
     * system reset resets EXTEN_CTR and every peripheral register (33.1,
     * 3.2.2), so the pull-up of either USB block is off from the reset
     * through the image's start - far longer than the 2.5 us of SE0 after
     * which a hub calls the disconnect (USB 2.0 7.1.7.3, TDDIS). A power-on
     * that leaves the two words holding the mark and its complement by
     * chance reads warm: at random contents, one boot in 2^64.
     */
    static BootCause boot_cause() {
        read_boot_record();
        return boot_;
    }

    /**
     * The boot's record read once and decoded - RCC_RSTSCKR, PWR_CSR.SBF
     * and the .noinit mark - then the mark written for the next boot. The
     * image's start calls it (the `.preinit_array` entry below), so it has
     * run before any program code can clear a flag; a later call returns
     * at once. PWR's bus clock is opened for the one read of PWR_CSR and
     * closed again when it was closed: every other driver finds the gate
     * as the boot left it.
     */
    static void read_boot_record() {
        if (boot_read_) {
            return;
        }
        boot_read_ = true;
        const uint32_t f = flags();
        const bool pwr_was = (rcc()->PB1PCENR & rcc_pb1_pwr) != 0u;
        rcc()->PB1PCENR = rcc()->PB1PCENR | rcc_pb1_pwr;
        const bool standby = (pwr()->CSR & pwr_csr_sbf) != 0u;
        if (!pwr_was) {
            rcc()->PB1PCENR = rcc()->PB1PCENR & ~rcc_pb1_pwr;
        }
        boot_ = ch32vx03_boot_cause(Ch32vx03BootRecord{
            .watchdog = (f & ResetFlag::watchdog) != 0u,
            .software = (f & ResetFlag::software) != 0u,
            .low_power = (f & ResetFlag::low_power) != 0u,
            .power = (f & ResetFlag::power) != 0u,
            .pin = (f & ResetFlag::pin) != 0u,
            .standby = standby,
            .marked = warm_mark_[0] == warm_magic && warm_mark_[1] == ~warm_magic,
        });
        warm_mark_[0] = warm_magic;
        warm_mark_[1] = ~warm_magic;
    }

    /// Reset the device now. Shows up as SFTRSTF at the next boot,
    /// beside whatever the flags already carried. The spin after the
    /// store is for the compiler and for the few cycles the request
    /// takes to land.
    [[noreturn]] static void software() {
        pfic()->CFGR = pfic_key3 | pfic_rstsys;
        for (;;) {
        }
    }

private:
    /// PWR_CSR.SBF (RM 2.4.2), named here because pwr.hpp is a stratum
    /// header this file does not include.
    static constexpr uint32_t pwr_csr_sbf = 1UL << 1;
    static constexpr uint32_t warm_magic = 0xB007'5EEDu;

    static inline BootCause boot_ = BootCause::other;
    static inline bool boot_read_ = false;
    // A section of its own under .noinit (the ld scripts take .noinit.*):
    // an inline variable's COMDAT section beside a program's plain .noinit
    // object in one translation unit is a section type conflict for gcc.
    // Volatile, as every object in reset-surviving storage is: its
    // reader is the next boot, which the compiler does not see
    // (kernel/platform.hpp, panic_record()).
    [[gnu::section(".noinit.brio_boot_mark")]] static inline volatile uint32_t warm_mark_[2];
};

static_assert(BootCauseSource<Reset>);

namespace detail {
/// The image's start reads the boot record (Reset::read_boot_record(), the
/// file header): a pointer in `.preinit_array`, which the crt of every
/// image of this project walks after .data and .bss and before the
/// constructors and main() (ch32vx03/src/glue/startup_ch32vx03.S, the ld
/// scripts' KEEP). Internal linkage, one entry per translation unit that
/// includes this file; the read is idempotent, so a second entry returns
/// at once.
[[gnu::used, gnu::section(".preinit_array")]] static void (*ch32vx03_boot_record_at_start)() =
    &Reset::read_boot_record;
}  // namespace detail

// =============================================================================
// The trap registers (QingKe V4 manual 2.2 and 8.2)
// =============================================================================

/// mcause[31]: set for an interrupt, clear for an exception.
inline constexpr uint32_t mcause_interrupt = 1UL << 31;

/// The exception codes of this core (manual table 2-1), which are what
/// mcause[30:0] carries when mcause[31] is clear. With mcause[31] set
/// the same field is the interrupt number instead - an `Irq`.
enum class FaultCause : uint8_t {
    instruction_misaligned = 0,
    instruction_access     = 1,
    illegal_instruction    = 2,
    breakpoint             = 3,
    load_misaligned        = 4,
    load_access            = 5,
    store_misaligned       = 6,
    store_access           = 7,
    ecall_user             = 8,
    ecall_machine          = 11,
};

/// Why the core trapped, where it was, and the value behind it. Read
/// them at the top of a handler: what they hold is the last trap's, so
/// a second one on the way to reading them is what loses the first.
inline uint32_t machine_cause() {
    uint32_t v;
    __asm__ volatile("csrr %0, mcause" : "=r"(v));
    return v;
}
inline uint32_t machine_epc() {
    uint32_t v;
    __asm__ volatile("csrr %0, mepc" : "=r"(v));
    return v;
}
inline uint32_t machine_tval() {
    uint32_t v;
    __asm__ volatile("csrr %0, mtval" : "=r"(v));
    return v;
}

/// The breadcrumb's one detail byte, packed: bit 7 is mcause[31] and
/// the seven below it are the code. Every exception code of this core
/// fits, and so does every interrupt number of this family's vector
/// tables (103 at most, the CH32V303's); a number above 127 would not,
/// and this silicon has none.
inline constexpr uint8_t fault_interrupt_bit = 0x80;

inline uint8_t fault_context() {
    const uint32_t cause = machine_cause();
    return static_cast<uint8_t>(((cause >> 24) & fault_interrupt_bit) |
                                static_cast<uint8_t>(cause & 0x7FUL));
}

constexpr bool fault_was_interrupt(uint8_t context) {
    return (context & fault_interrupt_bit) != 0u;
}
constexpr uint8_t fault_code(uint8_t context) {
    return static_cast<uint8_t>(context & 0x7Fu);
}

/// The cause byte as a word for a console line. An interrupt number and
/// a code this core does not define both answer "unknown": the number
/// is in the byte either way.
inline const char* fault_cause_name(uint8_t context) {
    if (fault_was_interrupt(context)) {
        return "interrupt";
    }
    switch (static_cast<FaultCause>(fault_code(context))) {
        case FaultCause::instruction_misaligned: return "instruction misaligned";
        case FaultCause::instruction_access:     return "instruction access";
        case FaultCause::illegal_instruction:    return "illegal instruction";
        case FaultCause::breakpoint:             return "breakpoint";
        case FaultCause::load_misaligned:        return "load misaligned";
        case FaultCause::load_access:            return "load access";
        case FaultCause::store_misaligned:       return "store misaligned";
        case FaultCause::store_access:           return "store access";
        case FaultCause::ecall_user:             return "ecall from user mode";
        case FaultCause::ecall_machine:          return "ecall from machine mode";
    }
    return "unknown";
}

/// The panic Reporter that ends in a reset instead of a halt: the
/// breadcrumb is written by panic() before this runs, and the next boot
/// takes it.
struct ResetReporter {
    static void report(PanicCode, uint8_t) { Reset::software(); }
};

/**
 * The fault vector's body: record the wreck and reset. An app binds it
 * to the vectors an exception can arrive on -
 *
 *     BRIO_CH32_VECTOR(fault_handler) {
 *         brio::fault_reset<brio::Ch32vx03Platform<>>();
 *     }
 *
 * - and the record carries the core's own account of the cause
 * (fault_context()). The overload taking a byte is for a handler that
 * has something better to say than mcause: the vector it was bound to,
 * an application state, a subsystem id.
 *
 * An existing record is not overwritten (see the file header). It runs
 * in the trap, in the vector's own context, and never returns: the
 * record is written in place in P::panic_record() and
 * Reset::software() follows.
 */
template <Platform P>
[[noreturn]] void fault_reset(uint8_t context) {
    if (P::panic_record().magic != panic_magic) {
        record_panic<P>(PanicCode::kernel_fault, context);
    }
    Reset::software();
}

template <Platform P>
[[noreturn]] void fault_reset() {
    fault_reset<P>(fault_context());
}

} // namespace brio
