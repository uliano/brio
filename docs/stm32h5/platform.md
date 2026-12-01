# Platform - what the kernel stands on (STM32H5)

This document is for a programmer putting a brio program on an STM32H5.
It describes what the kernel stands on here, the platform, and the
timebase a program runs its time events on. A brio kernel asks the chip
for a handful of things, stated by the kernel's `Platform` concept (a
concept is a compiler-checked set of requirements on a type;
[design/kernel.md, "Platform: what the machine provides"](../design/kernel.md#11-platform-what-the-machine-provides-kernelplatformhpp)):
a way to mask interrupts for a critical section, a way to sleep until
the next interrupt without losing one that arrives at the wrong moment,
a source of time, a breakpoint for a panic, and a record a panic leaves
for the next boot. `Stm32h5Platform<TB>` is this family's answer, and
`TB` is its timebase: the SysTick `Ticker`, a 1000 Hz interrupt from the
core's own timer. The Cortex-M33 has BASEPRI and sixteen priority
levels, and the platform uses neither: every interrupt line stays at one
priority, so no handler runs inside another, which is what the kernel is
written against ([design/kernel.md, "The model in one page"](../design/kernel.md#1-the-model-in-one-page)).

The smallest use, the glue of the maintained example `blink`
(`stm32h5/src/apps/blink.cpp`, two active objects over it), here with
the clock's and the ticker's answers acted on - an excerpt, `MyAo`
standing for the program's active objects:

```cpp
#include "board.hpp"                 // board::Clock: PLL1 from the 8 MHz crystal to 250 MHz
#include "kernel/tenuto.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/ticker.hpp"

using P = brio::Stm32h5Platform<>;
using SysClock = board::Clock;
constexpr SysClock clock;

extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    if (!SysClock::init() || !brio::Ticker::init(clock)) { for (;;) {} }
    brio::enable_interrupts();
    brio::Tenuto<P, MyAo>::run();   // WFI between events, woken by the tick
}
```

`P` names the platform with its default timebase; `SysClock` is the
board's clock task and `clock` its tag, which the drivers take to read
the rate; the `extern "C"` function is the SysTick handler under the
name ST's startup gives the vector, its body the ticker's; `main()`
brings the clock up, programs SysTick from the clock's rate, enables
interrupts and hands the core to the kernel. `Tenuto` takes the platform
first and the program's active objects after it, from the highest
priority to the lowest (an active object is a component of a brio
program with its own event queue, served one event at a time by the
kernel, [../learn/introduction.md](../learn/introduction.md)); `run()`
never returns.

Three things decide whether that works. The clock task runs first:
`Ticker::init()` computes SysTick's reload from the rate the clock type
claims, not from the hardware, so a ticker initialized while the chip
still runs at its 32 MHz reset rate under a 250 MHz clock type ticks
nearly eight times too slowly, and nothing refuses it. The SysTick
vector is bound to `Ticker::tick()` by the program: the kernel binds no
vector, and the crt's `SysTick_Handler` is a weak alias of a silent spin.
And interrupts are enabled before `run()`, since the kernel sleeps
between events and the tick is what brings it back.

## Documents of record

PM0264 Rev 8 (the Cortex-M33 as ST integrates it: 2.4.2 the exception
types, 2.7 the sleep modes and 2.7.2.1 the wake from WFI under PRIMASK,
4.2 the NVIC, 4.3.1 the coprocessor access, 4.4 SysTick, 4.5.9 to
4.5.19 the MPU, 4.6 the FPU); RM0481 Rev 6 2.3 and 6.3 (the SRAMs), 7.11.24
(the option bits that decide whether a reset clears them), 10.8.4 (Sleep
mode), 66.6 (the DWT); ES0565 Rev 9 2.2.14 (SRAM2 erased by a
backup-domain reset). Drivers: `stm32h5/platform.hpp`
(`Stm32h5Platform<TB>`), `stm32h5/nvic.hpp`, `stm32h5/ticker.hpp`,
`stm32h5/delay.hpp`, `stm32h5/dwt.hpp` - each the device header and the
`cortexm/` core stratum's file ([../cortexm/README.md](../cortexm/README.md))
- and the crt, `stm32h5/src/glue/startup_stm32h562.cpp`, with the linker
scripts `stm32h5/ld/`. The family fixture is
`test/family_stm32h5/platform.cpp`; the reference suite is
`test_stm32h5_platform`.

## What the silicon does

**One mask, one priority.** The critical section is PRIMASK
(`InterruptGuard`: save, `cpsid i`, restore - it nests); every NVIC line
stays at its reset priority, 0, so no handler preempts another. BASEPRI,
which would let urgent lines through a critical section, is not used.

**The vector table is the device header's**: 16 core entries
(SecureFault at 7, never taken with TrustZone off) and 131 lines, 0
(WWDG) to 130 (LPTIM6), each named `<line>_IRQHandler` as ST's startup
spells it, each a weak alias of the crt's spin; eight positions are
holes. The core boots at 0x0800_0000 (the option bytes' NSBOOTADD0 with
TrustZone off) and reads the table there; the crt leaves VTOR at that
reset value. Before any C++ the crt gives the FPU full access (CP10 and
CP11), because under the hard-float ABI a float may sit in an s register
anywhere, then copies `.data` (with the code that runs from SRAM in it),
zeroes `.bss`, runs the constructors and calls `main()`.

**The faults** escalate to `HardFault_Handler`, the crt's distinct weak
spin: MemManage, BusFault, UsageFault and SecureFault are disabled at
reset. A BKPT with no debugger attached ends there too, which is where
every `panic()` ends (`break_here()`); with C_DEBUGEN left set by a
flashing tool the core halts on the BKPT instead, which is why the upload
clears DHCSR.

**The idle hook**: DSB, WFI, then `cpsie i` - WFI first, with interrupts
still masked: a pending interrupt wakes WFI even with PRIMASK set
(PM0264 2.7.2.1), so one that arrives between the kernel's empty-queue
check and the WFI does not put the core to sleep at all. The hook writes
neither SLEEPDEEP nor PWR's mode, so its WFI is Sleep: the CPU clock
stops, HCLK, SysTick and the peripherals run (RM0481 10.8.4).

**SysTick** counts HCLK (CLKSOURCE = 1, the processor clock) with a
24-bit reload of HCLK / 1000 - 249999 at 250 MHz. Its other source,
the "external" clock RCC_CCIPR4.SYSTICKSEL picks (HCLK / 8, the LSI or
the LSE), is not the kernel's; the platform suite borrows it, with the
LSE, as the independent ruler for the clock's rate
([clock.md](clock.md)). **`delay_us()`** spins on SysTick's VAL, so it
needs the counter running and never its interrupt, and refuses a wait of
a millisecond or more (a time event's job).

**The DWT's cycle counter** (RM0481 66.6) counts HCLK, 4 ns a count at
250 MHz; the suite times everything with it.

**The panic record** lives in `.noinit`, which the crt neither loads nor
zeroes, and which the linker scripts place first in RAM: at the bottom
of SRAM1, the one SRAM with no ECC and that neither a tamper event nor a
backup-domain reset clears (SRAM2 is, ES0565 2.2.14). Whether a system
reset clears SRAM1 is the option bit SRAM1_3_RST (RM0481 7.11.24); both
bench chips read 1 (not cleared, FLASH_OPTSR2 0xC300017C), and on a part
provisioned otherwise the record does not survive a reset.

**Code in SRAM.** The linker scripts carry `.fast_text` (code a driver
may place in SRAM for speed, `util/placement.hpp`'s `InRam`) and
`.ram_text` (code that must run there: the clock's voltage-scale switch)
in `.data`, so the platform says `places_fast_text`. On this family the
case for placing a hot path in SRAM is weak: the SRAMs sit on the system
bus, not the code bus, and the instruction cache already serves a loop
from flash at zero wait states ([clock.md](clock.md)).

The silicon's offer, each item used or declined:

| feature | | why |
|---|---|---|
| PRIMASK | used | the critical section |
| BASEPRI and the sixteen priority levels | declined | the kernel promise: no handler runs inside another |
| WFI, Sleep | used | the idle hook |
| WFE, SLEEPONEXIT, the deeper modes | declined | Stop and Standby are the power chapter's (the next phase); the idle hook arms nothing |
| SysTick on HCLK | used | the kernel timebase |
| SysTick on its external clock (LSE) | used by the suite only | the clock letter's ruler |
| a timebase that counts through Stop (an LPTIM) | not yet | the LPTIM chapter is the next phase; no `idle_until()` without it |
| the DWT cycle counter | used | the suite's ruler |
| the MPU | used for one region | the instruction cache's requirement ([clock.md](clock.md)); the rest of the map is the architecture's default |
| the SAU, the Secure state, TrustZone | declined | TrustZone is disabled on these parts and no brio program needs it |
| PendSV and SVC for a preemptive kernel | not yet | Tenuto only; the Rubato platform type is a stated gap |

## Types and verbs

- `Stm32h5Platform<TB = Ticker>` - `CriticalSection` (= `InterruptGuard`),
  `Timebase`, `idle()`, `interrupts_enabled()`, `in_handler()`,
  `break_here()`, `now()`, `ticks_per_second`, `atomic_width` (4),
  `places_fast_text` (true), `panic_record()`.
- `Ticker` (= `BasicTicker<1000>`, cortexm/ticker.hpp) - `init(clock)`,
  `tick()`, `ticks()`, `millis()`, `secs()`, `now(TimeStamp&)`,
  `cycles()`, `advance(n)`, `rebase(hz)`.
- `delay_us(clock, us)`, `delay_rate(hz)` (cortexm/delay.hpp).
- `CycleCounter` - `init()`, `now()` (cortexm/dwt.hpp).
- `InterruptGuard`, `enable_interrupts()`, `disable_interrupts()`,
  `interrupts_enabled()`, `Nvic` (cortexm/nvic.hpp).

## How to use it

The block above is the whole of it. A short wait inside a handler is
`delay_us()`, whose answer says whether it waited:

```cpp
if (!brio::delay_us(clock, 20)) {
    // a millisecond or more, or no SysTick running: a time event's job
}
```

(an excerpt: `clock` is the program's clock tag, the ticker started).

## Bench findings

`test_stm32h5_platform`, letters a, b, c, d, g, m and t, on both boards
(the STM32H562RGT6 and the STM32H562VGT6, revision X), PLL1 at 250 MHz
with the instruction cache on, the whole suite run fifteen times on each board, every run green:

- **The identity** (letter a): DEV_ID 0x484, REV_ID 0x1007, 1024 KB
  in the flash size register, the package code equal to the build's (0
  on the STM32H562RGT6, 2 on the STM32H562VGT6), the unique ID read with
  the instruction cache on (through the MPU region the cache puts in
  front of the read-only area, [clock.md](clock.md)), no breadcrumb
  pending at a clean start.
- **The critical section** (letter b) masks, nests and restores PRIMASK
  rather than clearing it; five SysTick periods spent under the mask
  advance the tick by 1 (29 runs of 30) or 2, the pending bit
  coalescing the rest. With the console silent, one `idle()` call
  reaches the next tick: the core sleeps and the tick wakes it.
- **SysTick** (letter c): the reload 249999, CLKSOURCE, TICKINT and
  ENABLE set; over 200 ticks (50 million cycles) the VAL-delta
  accumulation `delay_us()` is built on matches the interrupt count to
  4..73 cycles.
- **`delay_us()`** (letter d) never ends early on its own counter:
  `delay_us(5)` took 1306..1317 cycles (5.3 us), `delay_us(900)`
  225050..225051 (900.2 us); a thousand 100 us waits are 100 ms of
  kernel time on every run; a millisecond or more is refused.
- **What the platform costs** (letter m), in cycles at 250 MHz, the same
  on every run: a critical section's open and close 3 (the `mrs`, the
  `cpsid`, the `msr`, measured against an empty span); the tick
  handler's body 20; an `idle()` returned at once by a pending line 56,
  the tick's handler included.
- **The breadcrumb** (letter g) sits at 0x20000000, the bottom of SRAM1,
  and is taken once.
- **The runtime's seven functions** (letter t) pass rt/selftest.hpp's
  cases against the symbols the image links.

## Not covered yet

Driver gaps:

- **The preemptive kernel's platform** (Rubato, `kernel/rubato.hpp`):
  Tenuto only on this family; the Rubato platform type, PendSV and SVC
  over `cortexm/schedule.hpp`, is born with its first program.
- **A timebase that counts through Stop**, and with it the kernel's
  `idle_until()`: the LPTIM and the power modes are the stratum's next
  phase.
- **The reset cause, the software reset and the fault record** (a
  `reset.hpp`, RCC_RSR, the configurable fault vectors): the watchdogs'
  chapter, the next phase.
