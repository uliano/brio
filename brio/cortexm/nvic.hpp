/*
 * nvic.hpp - the CORE stratum, first file.
 *
 * Interrupt control on any Cortex-M core: the core's own NVIC (enable /
 * disable / pend one peripheral line, and its priority) plus the single
 * global mask every brio critical section rides on, PRIMASK. Nothing in
 * this file knows a vendor: it is the part of a Cortex-M target that ARM
 * designed, the same programmer's model on ARMv6-M (the M0/M0+), on
 * ARMv7-M (the M4) and on ARMv8-M Mainline (the M33). Each family's own
 * nvic.hpp - `samc21/nvic.hpp`, `stm32g0/nvic.hpp`, `rp2040/nvic.hpp`,
 * `stm32f4/nvic.hpp`, `stm32h5/nvic.hpp` - is the include that selects
 * the device, and then this file.
 *
 * WHAT A FAMILY OWES BEFORE INCLUDING THIS: its device header. The
 * CMSIS core header this file relies on (core_cm0plus.h: the PRIMASK
 * intrinsics, the NVIC_* functions, IRQn_Type, __NVIC_PRIO_BITS) is
 * itself included BY the device header, after the device has declared
 * its IRQn enumerators and priority width - so a family's nvic.hpp
 * includes "sam.h" or "stm32g0xx.h" and then this file, and this file
 * refuses to be included first. That is the one include-order contract
 * of the cortexm stratum, and every file here states it.
 *
 * ONE FAMILY REACHES THIS FILE UNDER A CONDITION: the RP2350 carries a
 * Cortex-M33 pair AND a RISC-V pair over one set of peripherals, so the
 * file that includes this one (rp2350/core_m33.hpp) is itself the Arm
 * half of that stratum's one architecture question. Nothing changes
 * here for it but the core revision the guard below accepts.
 *
 * PRIMASK and nothing else: ARMv6-M has no BASEPRI, so masking there is
 * all-or-nothing - there is no "mask everything below priority N" - and
 * where the core has one (ARMv7-M) brio does not use it, so that the
 * kernel's promise reads the same on every family. The NVIC priorities
 * below therefore order PREEMPTION between handlers, never the reach of
 * a critical section.
 *
 * NOT here (declared, not built): the fault/exception configuration,
 * NVIC_SystemReset and the vector-table relocation - they belong with
 * each family's reset and panic handling (a system reset request is core,
 * the reset CAUSE is the vendor's).
 */

#pragma once

#include <stdint.h>

#if !defined(__CM0PLUS_REV) && !defined(__CM0_REV) && !defined(__CM4_REV) && !defined(__CM33_REV)
#error "cortexm/nvic.hpp: include the family's device header first (samc21/nvic.hpp, stm32g0/nvic.hpp, rp2040/nvic.hpp, stm32f4/nvic.hpp, stm32h5/nvic.hpp and rp2350/core_m33.hpp do) - the CMSIS core header it brings is what this file is written against"
#endif

namespace brio {

/// Number of distinct NVIC priority levels: the core implements
/// __NVIC_PRIO_BITS high bits of an 8-bit field (2 on the M0+ families
/// -> four levels, 4 on the M4 and the STM32H5's M33 -> sixteen; 0 the
/// most urgent). The
/// device header is the authority.
inline constexpr uint8_t irq_priority_levels = 1u << __NVIC_PRIO_BITS;

/**
 * RAII interrupt guard: the constructor masks every maskable interrupt,
 * the destructor restores the PREVIOUS PRIMASK, so guards nest and an
 * inner one never re-enables interrupts an outer one had masked. This is
 * what each family's Platform::CriticalSection is.
 *
 * Both CMSIS intrinsics used here carry a "memory" clobber (cpsid i on
 * entry, msr primask on exit), which is exactly the compiler barrier the
 * Platform contract asks for: data shared with a handler needs no
 * volatile inside a guarded section. No extra asm barrier is emitted -
 * one that adds nothing would only claim to.
 */
class InterruptGuard {
public:
    /// A guard type for kernel/shared.hpp: it masks interrupts for its lifetime.
    static constexpr bool masks_interrupts = true;

    [[gnu::always_inline]] InterruptGuard() : saved_(__get_PRIMASK()) { __disable_irq(); }
    [[gnu::always_inline]] ~InterruptGuard() { __set_PRIMASK(saved_); }

    InterruptGuard(const InterruptGuard&) = delete;
    InterruptGuard& operator=(const InterruptGuard&) = delete;

private:
    uint32_t saved_;
};

/// Unmask interrupts globally (PRIMASK = 0). What an app calls once, at
/// the end of main()'s setup, before handing control to the kernel - the
/// sei() of these targets.
inline void enable_interrupts() { __enable_irq(); }

/// Mask interrupts globally. Prefer InterruptGuard: a bare disable has
/// no matching restore and does not nest.
inline void disable_interrupts() { __disable_irq(); }

/// PRIMASK readback: true when interrupts are not masked.
inline bool interrupts_enabled() { return __get_PRIMASK() == 0u; }

/// Whether the caller runs inside an exception handler: IPSR holds the
/// exception number being served and zero in thread mode (ARMv6-M ARM
/// B1.4.2, ARMv7-M ARM B1.4.2, ARMv8-M ARM B3.7), the same on every core
/// of the stratum. The platform's in_handler() (kernel/platform.hpp's
/// optional member) is this read.
inline bool in_handler() { return __get_IPSR() != 0u; }

/**
 * The NVIC as a monostate resource. `irq` is always the device header's
 * IRQn_Type value; the core exceptions (negative values, SysTick_IRQn
 * among them) accept priority() and nothing else - they have no enable
 * bit, being enabled by the peripheral that raises them (SysTick's own
 * TICKINT).
 *
 * A LINE MAY BE SHARED by several peripherals (the rule on the STM32G0,
 * one line on the SAM C21): enabling it enables it for all of them, and
 * the app's handler for that vector calls each owner's ISR body in turn.
 */
struct Nvic {
    Nvic() = delete;

    /// Enable a line: one ISER store. A vector already pending on it is
    /// taken some instructions later - up to two on the cores in view
    /// (Arm's memory-barrier guide for M-profile, DAI 0321A, 4.5) - so code
    /// that relies on that vector having run calls enable_now().
    static void enable(IRQn_Type irq) { NVIC_EnableIRQ(irq); }

    /// Enable a line and let a vector pending on it run before the next
    /// instruction, when nothing masks or outranks it: the ISER store, then
    /// a DSB, so that the store has completed (an SCS write takes effect
    /// when it completes), then an ISB, so that the next instruction is
    /// fetched after the pending interrupt is recognised. That pair is
    /// what the architecture asks when the instructions after the enable
    /// depend on the pended interrupt's result (DAI 0321A, 3.3 and 4.5).
    /// For a scope that held the line off and whose next code reads what
    /// the vector did.
    static void enable_now(IRQn_Type irq) {
        NVIC_EnableIRQ(irq);
        __DSB();
        __ISB();
    }

    /// Disable a line: the ICER store, then a DSB and an ISB (the body of
    /// CMSIS's NVIC_DisableIRQ, third_party/cmsis-core), so the line is off
    /// from the next instruction - the architecture's requirement when no
    /// interrupt may follow the disable (DAI 0321A, 4.6). A caller adds no
    /// barrier of its own.
    static void disable(IRQn_Type irq) { NVIC_DisableIRQ(irq); }
    static bool enabled(IRQn_Type irq) { return NVIC_GetEnableIRQ(irq) != 0u; }

    /// Raise the line in software (the pending bit is the same one the
    /// peripheral sets; clearing it drops an interrupt that has not run).
    static void set_pending(IRQn_Type irq) { NVIC_SetPendingIRQ(irq); }
    /// The same, and the vector taken before the next instruction when the
    /// line is enabled and nothing masks or outranks it: the ISPR store, then
    /// a DSB so that it has completed and an ISB so that the next instruction
    /// is fetched after the pending interrupt is recognised - DAI 0321A 3.3's
    /// rule for an SCS write that later code relies on, the parallel of 4.5's
    /// for enable_now()'s ISER store. For code whose next instruction relies
    /// on the vector having run.
    static void set_pending_now(IRQn_Type irq) {
        NVIC_SetPendingIRQ(irq);
        __DSB();
        __ISB();
    }
    static void clear_pending(IRQn_Type irq) { NVIC_ClearPendingIRQ(irq); }
    static bool pending(IRQn_Type irq) { return NVIC_GetPendingIRQ(irq) != 0u; }

    /// Preemption priority, 0 (most urgent) .. irq_priority_levels - 1.
    /// Returns false and changes nothing when the level does not exist on
    /// this core, rather than silently truncating it.
    static bool priority(IRQn_Type irq, uint8_t level) {
        if (level >= irq_priority_levels) {
            return false;
        }
        NVIC_SetPriority(irq, level);
        return true;
    }
    static uint8_t priority(IRQn_Type irq) {
        return static_cast<uint8_t>(NVIC_GetPriority(irq));
    }
};

} // namespace brio
