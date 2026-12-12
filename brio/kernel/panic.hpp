/*
 * panic.hpp
 *
 * panic(): what a program calls when it cannot continue. It never
 * returns. In order, it masks interrupts for good, writes a breadcrumb
 * (the code and a byte of context) into storage the platform keeps
 * across a reset, runs the Reporter's persist() if it has one (the part
 * that must happen whether or not a debugger is attached: a record into
 * flash or EEPROM, a trace, a console drained - bounded), executes the
 * platform's break_here(), and hands over to the Reporter's report()
 * (the part that may wait for the breakpoint: a reset, a blinker). The
 * Reporter the application chooses:
 *
 *  - HaltReporter, the default defined here: report() returns and
 *    panic() spins forever with interrupts masked;
 *  - an LED blinker or a watchdog reset is target or application code,
 *    since the kernel knows no LED. A reporter that resets the chip is a
 *    `ResetReporter` in the reset header of the target strata that have
 *    one; the avrxt and ch32x035 strata have none, and a program there
 *    writes its own;
 *  - "blink then reset" and "reset now, report at next boot" compose
 *    freely, because the breadcrumb is written before any reporter runs
 *    and survives whatever the reporter does.
 *
 * What break_here() does with no debugger attached is the core's
 * business, not promised here (kernel/platform.hpp): a no-op on the AVR,
 * a HardFault on the Cortex-M families, a breakpoint exception on the
 * QingKe cores. That is why persist() runs before it: report() is
 * reached only where the instruction returns; where it faults, the
 * fault handler is the path that runs, and the target's reset header
 * says what it does with the breadcrumb.
 *
 * At boot the application calls take_panic_record<P>(): a valid record
 * is returned once and cleared. The target's reset-cause register tells
 * the rest of the story.
 *
 * The record is written by record_panic<P>(), panic()'s own write and
 * the one a target's fault handler makes before its reset: through the
 * volatile object the platform hands out (kernel/platform.hpp says why
 * it is volatile), the magic cleared first and set last, so that a
 * reset cutting the write short leaves no valid record rather than a
 * valid one with a code from one failure and a context from another.
 *
 * Where the record lives is each platform's business: a static inline
 * volatile member of the platform type placed with
 * gnu::section(".noinit"), a section the crt neither loads nor zeroes.
 * That member is a COMDAT variable, and gcc 16 emits its section as
 * `.noinit,"awG"` with no group name on every backend brio builds with
 * (RISC-V, Arm, AVR): the assembler warns "group name for SHF_GROUP not
 * specified", drops the group and places the record in a plain .noinit
 * as a weak symbol - harmless in an image of one translation unit, which
 * every brio image is (a second unit instantiating the platform would
 * add its own copy's bytes to .noinit, the one weak symbol resolving to
 * one of them). The
 * warning is not silenced by gnu::noinit, which WCH's RISC-V gcc ignores
 * and lets the record fall into .sbss, where the crt zeroes it; nor by a
 * section name of its own, which that gcc and Arm's type PROGBITS with a
 * warning of their own. A definition outside any template, one per
 * image, would end it and is a design question, not a comment's.
 */

#pragma once

#include <stdint.h>
#include <optional>

#include "kernel/platform.hpp"

namespace brio {

enum class PanicCode : uint8_t {
    none = 0,
    queue_overflow = 1,   ///< context: producer-defined queue/AO id
    assert_failed = 2,
    kernel_fault = 3,
};

/// Marks a PanicRecord as valid ("brio" flavored, unlikely in cold RAM).
inline constexpr uint16_t panic_magic = 0xB210;

/// The minimal reporter: report() returns and panic() falls into its
/// final forever-loop, interrupts masked.
struct HaltReporter {
    static void report(PanicCode, uint8_t) {}
};

/// A reporter's persisting half, when it has one: what a chaining
/// reporter calls for the reporter it hands over to.
template <typename Reporter>
[[gnu::always_inline]] inline void panic_persist(PanicCode code, uint8_t context) {
    if constexpr (requires { Reporter::persist(code, context); }) {
        Reporter::persist(code, context);
    }
}

/// Write a valid record into the platform's reset-surviving storage:
/// the magic cleared, the code and the context stored, the magic set -
/// four stores through the volatile object, in that order (the header's
/// opening). Any context; it masks nothing, so a caller that must not be
/// interrupted between its own test of the record and this write holds
/// its guard (panic() and the fault handlers run masked).
template <Platform P>
[[gnu::always_inline]] inline void record_panic(PanicCode code, uint8_t context) {
    volatile PanicRecord& r = P::panic_record();
    r.magic = 0;
    r.code = static_cast<uint8_t>(code);
    r.context = context;
    r.magic = panic_magic;
}

/// Unrecoverable failure: breadcrumb, the reporter's persist(), then
/// break_here(), then its report(). Never returns; interrupts stay masked
/// from here on. Any context.
template <Platform P, typename Reporter = HaltReporter>
[[noreturn]] void panic(PanicCode code, uint8_t context = 0) {
    typename P::CriticalSection cs;  // masked for good: never destroyed
    record_panic<P>(code, context);
    panic_persist<Reporter>(code, context);
    P::break_here();
    Reporter::report(code, context);
    for (;;) {
    }
}

/// At boot: the breadcrumb of a previous panic, if any, returned once
/// and cleared. Empty when the stored record carries no valid magic.
template <Platform P>
std::optional<PanicRecord> take_panic_record() {
    volatile PanicRecord& r = P::panic_record();
    if (r.magic != panic_magic) {
        return std::nullopt;
    }
    const PanicRecord copy{panic_magic, r.code, r.context};
    r.magic = 0;
    return copy;
}

} // namespace brio
