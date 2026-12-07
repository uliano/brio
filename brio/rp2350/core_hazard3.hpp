/*
 * core_hazard3.hpp
 *
 * The RISC-V half of this target's core names: what rp2350/core.hpp
 * provides when the image is built for the Hazard3 pair. A program never
 * includes this file; it includes core.hpp and uses the names listed
 * there (InterruptGuard, enable_interrupts(), Irq, wait_for_interrupt(),
 * debug_break(), ...), which this half and rp2350/core_m33.hpp both
 * export, so the same source compiles on both.
 *
 * The core: a pair of Hazard3 harts (a hart is a RISC-V hardware thread,
 * here one per core; RV32IMA with Zicsr/Zifencei, the Zba/Zbb/Zbs/Zbkb
 * bit manipulation sets and the Zca/Zcb/Zcmp compressed ones -
 * datasheet 3.8.1), with three custom extensions of which one matters
 * here: Xh3irq, the interrupt controller that multiplexes the chip's 52
 * system interrupt lines onto the standard external interrupt
 * (3.8.6.1).
 *
 * Nobody includes this file directly: rp2350/core.hpp does, when the
 * processor in the socket is a hart, and that is the one place in the
 * stratum where the architecture is asked. The names below are the same
 * names core_m33.hpp exports, so a driver that includes core.hpp cannot
 * tell which half answered.
 *
 * Which context calls what. InterruptGuard may be opened from any context
 * and nests; it masks this hart alone. enable_interrupts() and
 * disable_interrupts() are main-context calls. Irq's verbs are CSR
 * instructions on this hart's own arrays - one each, bar enable(), which
 * also sets mie.MEIE, a second - legal from any context, none waiting.
 * The three machine_*_interrupt() verbs belong to whoever owns that
 * source (the controller below for the external one, the ticker for the
 * timer; nothing in this stratum arms the software one).
 * wait_for_interrupt() is the platform's idle path, entered masked;
 * sleep_releases_power_request() is the sleep site's; debug_break() the
 * panic path's.
 *
 * The interrupt numbers are the Arm ones (3.8.4.2): the system IRQ
 * numbering is shared between the two architectures, so this controller
 * takes the device header's `IRQn_Type` enumerators - `UART0_IRQ_IRQn`
 * means line 33 on a hart as it does on an M33 - and the vector an app
 * binds has the same name on both (the crts: rp2350/src/glue/).
 *
 * The array CSR idiom (3.8.6.1.1). Xh3irq holds one bit per line in
 * arrays too wide for a CSR (a control and status register, the
 * architecture's own register file reached by csr instructions), so each
 * array answers at one CSR address as a 16-bit window: the low half of
 * the value written selects which window, the high half is the data. A
 * set is `csrs`, a clear is `csrc`, and a read is a `csrrs` of the index
 * alone (whose high half is zero, so it sets nothing). Three arrays are
 * used here - the enables MEIEA, the pending bits MEIPA and the FORCE
 * bits MEIFA, which are how a line is made pending in software.
 *
 * The priority array MEIPRA is left at its reset value, as every other
 * target of this project leaves its own: the kernel's promise is that no
 * interrupt nests over another (design/kernel.md sections 1, The model
 * in one page, and 11, Platform: what the machine provides), and here
 * that is kept structurally - the crt's dispatch never sets mstatus.MIE
 * inside a handler, so nothing can preempt whatever the numbers say.
 * Note for a reader who knows the SDK: in the hardware, numerically
 * higher means more urgent, the opposite of the Arm convention and of
 * the SDK's own irq_set_priority(). That is exactly why `Irq` carries no
 * priority verb.
 *
 * MSLEEP.DEEPSLEEP is never written. Hazard3's Xh3power extension can
 * make a WFI gate the core's clock (MSLEEP.DEEPSLEEP) or release its
 * power request (MSLEEP.POWERDOWN); erratum RP2350-E4 makes the first of
 * those a trap on core 1 - with DEEPSLEEP set, a debugger's system-bus
 * reads stall until that core wakes - and the datasheet's own note is
 * that the saving over a plain WFI is minimal. So `wait_for_interrupt()`
 * is a bare wfi. The second bit is the sleep chapter's and has a verb of
 * its own below: without it this half never reaches the chip's SLEEP
 * state at all, where a Cortex-M33 reaches it on any WFI.
 *
 * WFI here is not the QingKe's WFI (the trap the ch32v00x stratum
 * carries): 3.8.1.23 states that wfi ignores mstatus.MIE and respects
 * every other interrupt control, so a wfi executed with interrupts
 * masked and a pending enabled line falls through immediately. That is
 * what makes the kernel's idle path - mask, look at the queues, sleep,
 * unmask - free of a lost-wakeup window on this half, exactly as on the
 * Arm one.
 */

#pragma once

#include <stdint.h>

#include "rp2350/device.hpp"

namespace brio {

/// mstatus.MIE, the one global interrupt enable of this architecture.
inline constexpr uint32_t mstatus_mie = 1UL << 3;

/// Read a CSR named by number (the assembler knows none of Hazard3's
/// names, and the pico-sdk's rvcsr.h is where the numbers come from).
/// One instruction, any context.
template <uint32_t csr>
[[gnu::always_inline]] inline uint32_t csr_read() {
    uint32_t value;
    __asm__ volatile("csrr %0, %1" : "=r"(value) : "i"(csr));
    return value;
}

/// Set bits in a CSR, atomically with respect to interrupts.
template <uint32_t csr>
[[gnu::always_inline]] inline void csr_set(uint32_t bits) {
    __asm__ volatile("csrs %0, %1" :: "i"(csr), "r"(bits) : "memory");
}

/// Clear bits in a CSR, atomically with respect to interrupts.
template <uint32_t csr>
[[gnu::always_inline]] inline void csr_clear(uint32_t bits) {
    __asm__ volatile("csrc %0, %1" :: "i"(csr), "r"(bits) : "memory");
}

/// Set bits and return what was there: one instruction, which is what
/// makes it safe against an interrupt between the halves - and the
/// documented way to READ an array CSR's window (the bits written are
/// the window index alone, and setting them sets nothing in the data).
template <uint32_t csr>
[[gnu::always_inline]] inline uint32_t csr_read_set(uint32_t bits) {
    uint32_t old;
    __asm__ volatile("csrrs %0, %1, %2" : "=r"(old) : "i"(csr), "r"(bits) : "memory");
    return old;
}

inline bool interrupts_enabled() {
    return (csr_read<RVCSR_MSTATUS_OFFSET>() & mstatus_mie) != 0u;
}

/// Whether the caller runs inside a trap handler, read as mstatus.MIE
/// clear: a trap's entry saves MIE into MPIE and clears it (the RISC-V
/// privileged architecture, 3.1.6.1), the crt's dispatch never sets it
/// again before the mret (the header, "kept structurally"), and the
/// mret restores it. So MIE is clear in every handler and set in thread
/// context - except inside an InterruptGuard, which clears it too: a
/// service that asks this from a guarded section is told it runs in a
/// handler, which is why no service asks under a guard. The platform's
/// in_handler() (kernel/platform.hpp's optional member) is this read.
inline bool in_handler() {
    return (csr_read<RVCSR_MSTATUS_OFFSET>() & mstatus_mie) == 0u;
}

/// Unmask interrupts globally. What an app calls once, at the end of
/// main()'s setup, before handing control to the kernel.
inline void enable_interrupts() { __asm__ volatile("csrsi mstatus, 8" ::: "memory"); }

/// Mask interrupts globally. Prefer InterruptGuard: a bare disable has
/// no matching restore and does not nest.
inline void disable_interrupts() { __asm__ volatile("csrci mstatus, 8" ::: "memory"); }

/**
 * The kernel's CriticalSection on this half.
 *
 * The constructor clears mstatus.MIE and keeps what it found; the
 * destructor sets the bit again only if it was set, so an inner guard
 * inside an outer one leaves interrupts masked on the way out. `csrrci`
 * does the read and the clear in ONE instruction, which is what makes
 * the guard correct against an interrupt arriving between the read and
 * the clear. Both halves carry a "memory" clobber, the barrier the Platform
 * concept asks for: data shared with a handler needs no volatile of its
 * own inside a guarded region.
 *
 * And it is per core, as PRIMASK is on the other half: mstatus belongs
 * to the hart that writes it, so a critical section excludes this core's
 * handlers and nothing that runs on the other core.
 */
class InterruptGuard {
public:
    /// A guard type for kernel/shared.hpp: it masks interrupts for its lifetime.
    static constexpr bool masks_interrupts = true;

    [[gnu::always_inline]] InterruptGuard() {
        __asm__ volatile("csrrci %0, mstatus, 8" : "=r"(saved_) :: "memory");
    }

    [[gnu::always_inline]] ~InterruptGuard() {
        if ((saved_ & mstatus_mie) != 0u) {
            __asm__ volatile("csrsi mstatus, 8" ::: "memory");
        }
    }

    InterruptGuard(const InterruptGuard&) = delete;
    InterruptGuard& operator=(const InterruptGuard&) = delete;

private:
    uint32_t saved_;
};

/// The three interrupt sources of the architecture itself, in mie: the
/// external one (every system line, through Xh3irq), the machine timer
/// (the SIO's MTIME against this core's MTIMECMP) and the machine
/// software interrupt (the SIO's RISCV_SOFTIRQ bit for this core). Each
/// is armed by whoever owns it - the interrupt controller below with its
/// first line, the ticker once a deadline is in MTIMECMP - and not by
/// the crt, which leaves mie empty: MTIME runs out of reset, so a
/// blanket arm would take a timer trap on the spot.
inline void machine_external_interrupt(bool on) {
    if (on) { csr_set<RVCSR_MIE_OFFSET>(RVCSR_MIE_MEIE_BITS); }
    else { csr_clear<RVCSR_MIE_OFFSET>(RVCSR_MIE_MEIE_BITS); }
}
inline void machine_timer_interrupt(bool on) {
    if (on) { csr_set<RVCSR_MIE_OFFSET>(RVCSR_MIE_MTIE_BITS); }
    else { csr_clear<RVCSR_MIE_OFFSET>(RVCSR_MIE_MTIE_BITS); }
}
inline void machine_software_interrupt(bool on) {
    if (on) { csr_set<RVCSR_MIE_OFFSET>(RVCSR_MIE_MSIE_BITS); }
    else { csr_clear<RVCSR_MIE_OFFSET>(RVCSR_MIE_MSIE_BITS); }
}

/// Number of distinct interrupt priority levels: sixteen, as on the M33
/// half - and unused on both, since nothing nests.
inline constexpr uint8_t irq_priority_levels = 16;

/**
 * The per-line interrupt controller, under the name both architectures
 * answer to: Xh3irq's enable, pending and force arrays, addressed by the
 * device header's IRQn_Type. There is one controller per hart, each with
 * its own arrays, and every system line reaches both - so a line is
 * enabled by exactly one core, the rule this stratum keeps.
 */
struct Irq {
    Irq() = delete;

    /// Enable a line, and with the first one the architecture's external
    /// interrupt itself. A number outside the chip's 52 lines (a core
    /// exception of the other half, say) does nothing.
    static void enable(IRQn_Type irq) {
        if (!valid(irq)) {
            return;
        }
        csr_set<RVCSR_MEIEA_OFFSET>(window(irq));
        machine_external_interrupt(true);
    }

    /// Enable a line and let a vector pending on it run before the next
    /// instruction, when nothing masks or outranks it: enable() itself.
    /// Its last instruction writes mie, and the privileged architecture
    /// (Privileged Architecture 20211203, 3.1.9, the version datasheet
    /// 3.8.1.1 names) evaluates the conditions for an interrupt trap
    /// "immediately following ... an explicit write to a CSR on which these
    /// interrupt trap conditions expressly depend (including mip, mie,
    /// mstatus, and mideleg)"; Xh3irq drives mip.MEIP from the arrays and
    /// keeps every standard rule (3.8.6.1). No barrier instruction is
    /// asked; the CSR writes' memory clobbers keep the compiler from moving
    /// a load of what the vector writes above them. The Cortex-M33 half's
    /// verb of the same name adds a DSB and an ISB.
    static void enable_now(IRQn_Type irq) { enable(irq); }

    /// Disable a line, off from the next instruction: the MEIEA clear is
    /// one CSR write, and a hart takes or declines an interrupt between two
    /// instructions against its enables as they stand then (the
    /// privileged rule above), so a caller adds no barrier; the write's
    /// memory clobber orders the compiler. mie.MEIE is left as it is: the
    /// per-line enable is the gate, and the other lines are not this one's
    /// business.
    static void disable(IRQn_Type irq) {
        if (!valid(irq)) {
            return;
        }
        csr_clear<RVCSR_MEIEA_OFFSET>(window(irq));
    }

    static bool enabled(IRQn_Type irq) {
        return valid(irq) && (read_array<RVCSR_MEIEA_OFFSET>(irq) != 0u);
    }

    /// Is the line asserted? MEIPA shows a line whether or not it is
    /// enabled, and whether or not its priority lets it in.
    static bool pending(IRQn_Type irq) {
        return valid(irq) && (read_array<RVCSR_MEIPA_OFFSET>(irq) != 0u);
    }

    /// Raise a line in software, from any context: the FORCE array, which
    /// makes MEIPA read as asserted although the peripheral is silent.
    /// The six spare lines (46..51) exist for exactly this and reach no
    /// hardware.
    static void set_pending(IRQn_Type irq) {
        if (!valid(irq)) {
            return;
        }
        csr_set<RVCSR_MEIFA_OFFSET>(window(irq));
    }

    /// Withdraw a forced line. What a peripheral asserts is not
    /// withdrawable here - it clears when the peripheral stops asserting
    /// it - and a forced bit also clears by itself when the dispatch
    /// samples it, so this verb is for a force that has not been taken
    /// yet.
    static void clear_pending(IRQn_Type irq) {
        if (!valid(irq)) {
            return;
        }
        csr_clear<RVCSR_MEIFA_OFFSET>(window(irq));
    }

private:
    static constexpr bool valid(IRQn_Type irq) {
        return static_cast<int32_t>(irq) >= 0 && static_cast<uint32_t>(irq) < NUM_IRQS;
    }

    /// The window index in the low half, the line's bit in the high one.
    static constexpr uint32_t window(IRQn_Type irq) {
        const uint32_t n = static_cast<uint32_t>(irq);
        return (n >> 4) | (1UL << ((n & 15u) + 16u));
    }

    template <uint32_t csr>
    static uint32_t read_array(IRQn_Type irq) {
        const uint32_t n = static_cast<uint32_t>(irq);
        const uint32_t value = csr_read_set<csr>(n >> 4);
        return (value >> 16) & (1UL << (n & 15u));
    }
};

/// Sleep until an interrupt is pending: the platform's idle path, called
/// with interrupts masked (rp2350/platform.hpp). mstatus.MIE is ignored
/// by this instruction and every other interrupt control is respected
/// (3.8.1.23), so a wake that is already pending does not sleep at all -
/// the lost-wakeup window the kernel's idle path would otherwise have.
[[gnu::always_inline]] inline void wait_for_interrupt() {
    __asm__ volatile("wfi" ::: "memory");
}

/**
 * Whether a sleeping core releases its power request, which is half of
 * datasheet 6.5.2's condition for the chip's SLEEP state. Set and read
 * by the sleep site (rp2350/sleep.hpp), main context; one CSR
 * instruction, this hart's alone.
 *
 * MSLEEP.POWERDOWN, and this half of the chip has to be asked. 3.8.9's
 * description of the bit is "release the external power request when
 * going to sleep - the function of this is platform-defined"; on this
 * platform it is what tells the clock controller a processor is asleep,
 * and measured (docs/rp2350/sleep.md) a wfi without it leaves the chip
 * out of the SLEEP state altogether, the SLEEP_ENx masks never applied.
 * A Cortex-M33 asserts the same signal by itself, which is why its half
 * of this pair is empty.
 *
 * It is not MSLEEP.DEEPSLEEP, the bit erratum RP2350-E4 makes a trap on
 * core 1 and which this stratum never sets: that one gates the core's
 * own clock and saves little over a plain wfi. The price of POWERDOWN is
 * in the same entry of 3.8.9 - the core reasserts its power-up
 * request on the way out and fetches nothing until it is acknowledged,
 * which is latency and not a hazard.
 */
[[gnu::always_inline]] inline void sleep_releases_power_request(bool on) {
    if (on) {
        csr_set<RVCSR_MSLEEP_OFFSET>(RVCSR_MSLEEP_POWERDOWN_BITS);
    } else {
        csr_clear<RVCSR_MSLEEP_OFFSET>(RVCSR_MSLEEP_POWERDOWN_BITS);
    }
}
[[gnu::always_inline]] inline bool sleep_releases_power_request() {
    return (csr_read<RVCSR_MSLEEP_OFFSET>() & RVCSR_MSLEEP_POWERDOWN_BITS) != 0u;
}

/// Halt in the debugger: the panic path's breakpoint, from any context.
/// With no debugger attached this raises a
/// breakpoint exception, which lands in the crt's exception trap - the
/// legible wreck a panic wants.
[[gnu::always_inline]] inline void debug_break() { __asm__ volatile("ebreak"); }

} // namespace brio
