/*
 * platform.hpp
 *
 * What the brio kernel stands on when it runs on an STM32G4: the
 * STM32G4 (Cortex-M4F) realization of the kernel's Platform concept,
 * the compiler-checked set of requirements kernel/platform.hpp states.
 * A program names it once, as the first argument of its Tenuto, and
 * every kernel template is instantiated with it:
 *
 *     using P = brio::Stm32g4Platform<>;
 *     brio::Tenuto<P, Blinker, Supervisor>::run();
 *
 * It gives the kernel a critical section (interrupts masked for a
 * scope), an idle that sleeps until the next interrupt without losing
 * one that arrives at the wrong moment, the program's source of time, a
 * breakpoint for a panic and the storage a panic record survives a reset
 * in. Who calls what: the kernel loop calls idle() in main-loop context,
 * with interrupts already masked, and nothing else should; now() and
 * ticks_per_second may be read from any context; CriticalSection may be
 * opened from any context and nests; break_here() is the panic path's
 * and panic_record() the panic path's and the next boot's. A program
 * binds the timebase's interrupt vector itself (SysTick_Handler to
 * Ticker::tick()); the kernel binds no vector, and the crt's
 * SysTick_Handler is a weak alias of its Default_Handler spin, so a
 * program that forgets the binding stops at its first tick.
 *
 * One class, its timebase a parameter. The template parameter is the
 * kernel timebase, and the default is the SysTick BasicTicker of
 * stm32g4/ticker.hpp (`Ticker`, 1000 Hz). This stratum has no timebase
 * that counts through Stop and no Stop site, so the kernel's optional
 * idle_until() hook is not offered; the preemptive kernel, Rubato, has
 * no platform on this family yet (docs/stm32g4/platform.md, "Not covered
 * yet").
 *
 * CriticalSection is stm32g4/nvic.hpp's InterruptGuard: save PRIMASK,
 * cpsid i, restore on scope exit. Nesting-correct, and the CMSIS
 * intrinsics behind it carry the "memory" clobbers the concept asks for.
 * This core has BASEPRI, and this platform does not use it: the kernel
 * promise that no interrupt nests over another is kept by every line
 * sitting at one priority and PRIMASK being the one mask
 * (stm32g4/nvic.hpp).
 *
 * This header provides the storage the panic record lives in, and the
 * linker script the .noinit section it needs (ld/stm32g474ce.ld: the top
 * of SRAM2, where no parity bit guards a word nothing wrote).
 */
#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "kernel/platform.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/ticker.hpp"

namespace brio {

template <class TB = Ticker>
struct Stm32g4Platform {
    using CriticalSection = InterruptGuard;

    /// The kernel timebase this program runs on - what now() reads and
    /// where the tick rate comes from.
    using Timebase = TB;

    /// The kernel's idle: entered by the loop, in main-loop context, with
    /// interrupts masked and nothing to do; sleeps until the next
    /// interrupt and returns with interrupts enabled. Not for a program
    /// to call.
    ///
    /// WFI first, unmask after. On Cortex-M a pending interrupt wakes
    /// WFI even with PRIMASK set - the handler simply does not run until
    /// PRIMASK clears. So sleeping before unmasking closes the
    /// lost-wakeup window by construction: an interrupt that becomes
    /// pending between the caller's queue check and the WFI does not put
    /// the core to sleep at all.
    ///
    /// Whatever is armed. This family selects the deeper modes with
    /// SCR.SLEEPDEEP plus PWR_CR1.LPMS (RM0440 6.3.3), and this hook never
    /// writes either: out of reset SLEEPDEEP is 0, so a WFI here is
    /// Sleep - the CPU clock stops, HCLK, SysTick and every peripheral
    /// keep running (6.3.4).
    ///
    /// The DSB is the ARM recommendation for WFI: it retires the posted
    /// writes before the core stops. The ISB after it is ES0430 2.2.7's
    /// workaround: with DBGMCU_CR.DBG_SLEEP or DBG_STOP set - a debugger's
    /// doing, OpenOCD's target script sets both - and interrupts masked at
    /// the WFI, which is exactly this hook's state, the core may fetch
    /// wrong instructions from flash on the wake-up. The erratum's other
    /// cure, FLASHSMEN left set in RCC_AHB1SMENR, holds at reset and covers
    /// Sleep only; the ISB covers both, for one cycle a wake-up.
    static void idle() {
        __DSB();
        __WFI();
        __ISB();
        __enable_irq();
    }

    /// PRIMASK readback: the one bit CriticalSection saves and restores.
    static bool interrupts_enabled() { return brio::interrupts_enabled(); }

    /// Whether the caller runs inside an exception handler: IPSR's
    /// exception number, zero in thread mode (cortexm/nvic.hpp's
    /// in_handler(); the optional member of kernel/platform.hpp).
    static bool in_handler() { return brio::in_handler(); }

    /// Halt in the debugger.
    ///
    /// Unconditional. A BKPT enters Debug state (PM0214 3.11.1); with no
    /// debugger enabled the debug monitor's handler is off and the event
    /// escalates to the hard fault (PM0214 2.4.2: a fault whose handler is
    /// not enabled), so it reaches HardFault_Handler, which the crt
    /// provides as a distinct spin loop so the wreck is legible in a
    /// backtrace; with C_DEBUGEN left set by a flashing tool the core
    /// HALTS here in silence, which is why every upload clears DHCSR.
    static void break_here() { __BKPT(0); }

    static uint32_t now() { return TB::ticks(); }

    /// Tick rate of the timebase: 1000 Hz on SysTick (stm32g4/ticker.hpp).
    static constexpr uint32_t ticks_per_second = TB::ticks_per_second;

    /// 32-bit core: an aligned word moves in one uninterruptible access,
    /// which is what lets util/ring.hpp take its lock-free path here.
    static constexpr unsigned atomic_width = 4;

    /// Panic breadcrumb in .noinit: the linker script marks the section
    /// NOLOAD and the crt neither loads nor zeroes it, so the record
    /// survives a warm reset and can be reported at the next boot. The
    /// magic word take_panic_record() checks is what makes a cold word
    /// harmless.
    static volatile PanicRecord& panic_record() { return panic_record_; }

private:
    // gcc 16 emits the COMDAT section for an inline variable with a
    // custom section attribute as `"awG"` without the group name and gas
    // warns; harmless.
    [[gnu::section(".noinit")]] static inline volatile PanicRecord panic_record_;
};

static_assert(Platform<Stm32g4Platform<>>);

} // namespace brio
