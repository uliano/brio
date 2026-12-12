/*
 * platform.hpp
 *
 * What the brio kernel stands on when it runs on an STM32H5: the STM32H5
 * (Cortex-M33) realization of the kernel's Platform concept, the
 * compiler-checked set of requirements kernel/platform.hpp states. A
 * program names it once, as the first argument of its Tenuto, and every
 * kernel template is instantiated with it:
 *
 *     using P = brio::Stm32h5Platform<>;
 *     brio::Tenuto<P, Blinker, Supervisor>::run();
 *
 * It gives the kernel a critical section (interrupts masked for a scope),
 * an idle that sleeps until the next interrupt without losing one that
 * arrives at the wrong moment, the program's source of time, a breakpoint
 * for a panic and the storage a panic record survives a reset in. Who
 * calls what: the kernel loop calls idle() in main-loop context, with
 * interrupts already masked, and nothing else should; now() and
 * ticks_per_second may be read from any context; CriticalSection may be
 * opened from any context and nests; break_here() is the panic path's and
 * panic_record() the panic path's and the next boot's. A program binds the
 * timebase's interrupt vector itself (SysTick_Handler to Ticker::tick(),
 * or the LPTIM's vector to LptimTicker::isr()); the kernel binds no
 * vector, and the crt's handlers are weak aliases of its Default_Handler
 * spin, so a program that forgets the binding stops at its first tick.
 * idle_until(), where offered, is the kernel loop's like idle().
 *
 * One class, two timebases. The template parameter is the kernel
 * timebase, and the default is the SysTick BasicTicker of
 * stm32h5/ticker.hpp (`Ticker`, 1000 Hz), which rides HCLK and stops in
 * Stop mode. The other argument is stm32h5/lptim_ticker.hpp's
 * `LptimTicker`: kernel time counted on a low-power timer clocked from the
 * LSE crystal, which keeps counting through Stop. That timebase is
 * tickless - no periodic interrupt at all - and this platform then
 * provides the kernel's optional idle_until() hook (kernel/platform.hpp):
 * the loop hands it the nearest armed deadline, the timebase places its
 * wake there, and one WFI covers the whole wait. SysTick keeps running
 * interrupt-less as cortexm/delay.hpp's cycle counter. The WFI is Sleep
 * unless a sleep site of stm32h5/sleep.hpp has armed a Stop, which this
 * platform's idle path lets stand on either timebase; on the SysTick one
 * a Stop freezes kernel time, which that header's timed site repairs.
 * The preemptive kernel's platform (Rubato) is not here
 * (docs/stm32h5/platform.md, "Not covered yet").
 *
 * CriticalSection is stm32h5/nvic.hpp's InterruptGuard: save PRIMASK,
 * cpsid i, restore on scope exit. Nesting-correct, and the CMSIS
 * intrinsics behind it carry the "memory" clobbers the concept asks for.
 * The core has BASEPRI, and this platform does not use it: the kernel
 * promise that no interrupt nests over another is kept by every line
 * sitting at one priority and PRIMASK being the one mask
 * (stm32h5/nvic.hpp).
 *
 * The idle hook writes neither SCB->SCR.SLEEPDEEP nor PWR's low-power
 * selection (RM0481 10.8.3), so its WFI takes whatever somebody else
 * armed; out of reset that is Sleep, and the only thing in this stratum
 * that arms deeper is a sleep site of stm32h5/sleep.hpp (through
 * stm32h5/pwr.hpp, the one writer of SLEEPDEEP). This header provides the storage the panic record
 * lives in, and the linker script the .noinit section it needs, placed
 * where a reset does not clear it (stm32h5/ld/stm32h562rg.ld says where
 * and on which option bits that rests). The image's linker scripts carry
 * `.fast_text` in SRAM, which is what `places_fast_text` below says
 * (util/placement.hpp).
 */
#pragma once

#include <stdint.h>

#include <concepts>
#include <optional>

#include "stm32h5xx.h"

#include "kernel/platform.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/ticker.hpp"

namespace brio {

/// A timebase that can place a wake of its own: what turns on the
/// kernel's idle_until(). `arm_wake(now, deadline)` is called with
/// interrupts masked, `now` the timebase's own reading a moment earlier and
/// `deadline` strictly ahead of it; true means "the wake is in place,
/// sleep", false "do not sleep this turn". `park()` is the same call with
/// no deadline. The SysTick BasicTicker is not one: it has no wake to place
/// and stops with the core in Stop.
template <class TB>
concept Tickless = requires(uint32_t now, uint32_t deadline) {
    { TB::ticks() } -> std::same_as<uint32_t>;
    requires TB::ticks_per_second > 0u;
    { TB::arm_wake(now, deadline) } -> std::same_as<bool>;
    { TB::park() } -> std::same_as<bool>;
};

template <class TB = Ticker>
struct Stm32h5Platform {
    using CriticalSection = InterruptGuard;

    /// The kernel timebase this program runs on - what now() reads and
    /// where the tick rate comes from.
    using Timebase = TB;

    /// The kernel's idle: entered by the loop, in main-loop context, with
    /// interrupts masked and nothing to do; sleeps until the next
    /// interrupt and returns with interrupts enabled. Not for a program to
    /// call.
    ///
    /// WFI first, unmask after. On Cortex-M a pending interrupt wakes WFI
    /// even with PRIMASK set - the handler simply does not run until
    /// PRIMASK clears (PM0264 2.7.2.1, the wake-up from WFI). So
    /// sleeping before unmasking closes the lost-wakeup window by
    /// construction: an interrupt that becomes pending between the
    /// caller's queue check and the WFI does not put the core to sleep at
    /// all.
    ///
    /// Whatever is armed: out of reset SLEEPDEEP is 0, so a WFI here is
    /// Sleep - the CPU clock stops, HCLK, SysTick and every peripheral keep
    /// running (RM0481 10.8.4); with a sleep site's Stop armed it is that
    /// Stop (stm32h5/sleep.hpp).
    ///
    /// The DSB is the ARM recommendation for WFI: it retires the posted
    /// writes before the core stops.
    static void idle() {
        __DSB();
        __WFI();
        __enable_irq();
    }

    /// The kernel's optional hook (kernel/platform.hpp), present only on a
    /// Tickless timebase: sleep until `deadline` - the absolute tick of the
    /// nearest armed time event - or any other interrupt, whichever comes
    /// first; with no deadline, until any interrupt. Entered masked like
    /// idle(). A deadline already due, or one the timebase could not place
    /// this turn, means no sleep: interrupts back on and return, and the
    /// loop's next turn fires what is due or places what was declined.
    /// Never past the deadline: the wake is the same counter the deadline
    /// was written in, and its contract is "at or after".
    static void idle_until(std::optional<uint32_t> deadline)
        requires Tickless<TB>
    {
        if (deadline.has_value()) {
            const uint32_t now = TB::ticks();
            if (static_cast<int32_t>(*deadline - now) <= 0 || !TB::arm_wake(now, *deadline)) {
                __enable_irq();
                return;
            }
        } else if (!TB::park()) {
            __enable_irq();
            return;
        }
        idle();
    }

    /// PRIMASK readback: the one bit CriticalSection saves and restores.
    static bool interrupts_enabled() { return brio::interrupts_enabled(); }

    /// Whether the caller runs inside an exception handler: IPSR's
    /// exception number, zero in thread mode (cortexm/nvic.hpp's
    /// in_handler(); the optional member of kernel/platform.hpp).
    static bool in_handler() { return brio::in_handler(); }

    /// Halt in the debugger.
    ///
    /// Unconditional, as on the other Cortex-M families: with no debugger
    /// halted on it a BKPT escalates to HardFault_Handler, which the crt
    /// provides as a distinct spin loop so the wreck is legible in a
    /// backtrace; with C_DEBUGEN left set by a flashing tool the core HALTS
    /// here in silence, which is why bin/brio clears DHCSR after every
    /// flash.
    static void break_here() { __BKPT(0); }

    static uint32_t now() { return TB::ticks(); }

    /// Tick rate of the timebase: 1000 Hz on SysTick (stm32h5/ticker.hpp),
    /// 1024 Hz on the default LptimTicker (stm32h5/lptim_ticker.hpp).
    static constexpr uint32_t ticks_per_second = TB::ticks_per_second;

    /// 32-bit core: an aligned word moves in one uninterruptible access,
    /// which is what lets util/ring.hpp take its lock-free path here.
    static constexpr unsigned atomic_width = 4;

    /// The linker scripts copy `.fast_text` to SRAM with `.data`
    /// (util/placement.hpp's InRam is legal on this family).
    static constexpr bool places_fast_text = true;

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

static_assert(Platform<Stm32h5Platform<>>);

} // namespace brio
