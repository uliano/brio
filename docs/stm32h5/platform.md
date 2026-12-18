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
core's own timer, by default; or `LptimTicker`, kernel time on LPTIM1 and
the LSE crystal with no periodic interrupt at all, which turns on the
kernel's `idle_until()` ([lptim.md](lptim.md), "The tickless
timebase"). The Cortex-M33 has BASEPRI, and ST builds it with four
priority bits, sixteen levels (the device header's `__NVIC_PRIO_BITS`);
the platform uses neither: every interrupt line stays at one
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
interrupts and hands the core to the kernel. `Tenuto` is brio's
cooperative kernel (`kernel/tenuto.hpp`: every active object's handler
runs to completion before the next starts, in priority order); it takes
the platform first and the program's active objects after it, from the highest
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
4.5.19 the MPU, 4.6 the FPU); RM0481 Rev 6 2.1 (the buses: 2.1.1 the
fast C-bus, 2.1.3 the S-bus), 2.3.3 and 6.3 (the SRAMs and their two
aliases), 7.11.23 and 7.11.24 (the option bits that decide whether a
reset clears them, as read and as programmed), 10.8.4 (Sleep mode),
66.6 (the DWT); ES0565 Rev 9 2.2.14 (SRAM2 erased by a backup-domain
reset) and 2.2.4 (the cache's refill from SRAM after a bus error),
ES0621 Rev 3's 2.2.6 and 2.2.3 on the STM32H523. Drivers: `stm32h5/platform.hpp`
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
a millisecond or more (a time event's job) - and, under a dynamic clock,
one asked while the rate is not settled: from a handler during a switch,
or after a Stop's wake before the sleep site's `disarm()`
([the Cortex-M stratum page](../cortexm/README.md), "A wait when the rate
moves under it").

**The DWT's cycle counter** (RM0481 66.6) counts HCLK, 4 ns a count at
250 MHz; the suite times everything with it.

**The panic record** - the breadcrumb a `panic()` leaves for the next
boot to read - lives in `.noinit`, which the crt neither loads nor
zeroes, and which the linker scripts place first in RAM: at the bottom
of SRAM1. Three facts choose SRAM1: it has no ECC at all (RM0481 2.3.3:
SRAM2 has ECC and SRAM3 optional ECC), a tamper event erases SRAM2 and
not SRAM1 (table 43), and on these parts a backup-domain reset erases
SRAM2 as well (ES0565 2.2.14). Whether a system reset clears SRAM1 is
the option bit SRAM1_3_RST (programmed through RM0481 7.11.24, read back
in 7.11.23 as SRAM13_RST); the three bench chips read 1 (not cleared;
FLASH_OPTSR2_CUR 0xC300017C on the two STM32H562s, 0xC300015C on the
STM32H523, whose bit 5 is reserved), and on a part provisioned otherwise the
record does not survive a reset - nothing checks the bit ("Not covered
yet").

**Code in SRAM.** The linker scripts carry `.fast_text` (code a driver
may place in SRAM for speed, `util/placement.hpp`'s `InRam`) and
`.ram_text` (code that must run there: the clock's voltage-scale switch)
in `.data`, so the platform says `places_fast_text`. The SRAMs answer at
two addresses (RM0481 2.3.3): at 0x2000_0000 over the core's system bus
(2.1.3), and at 0x0A00_0000 over the fast C-bus (2.1.1), the code bus
the instruction cache sits on. The image links all of RAM, `.data` and
with it the code in SRAM, at 0x2000_0000, which the cache does not see
(it caches the code region below 0x2000_0000 alone, 8.4.6): code in
SRAM runs uncached over the system bus. So the case for `InRam` on this
family is weak - the cache already serves a loop from flash at zero wait
states ([clock.md](clock.md)) - and the C-bus alias, which would let the
cache serve code in SRAM, is declined (below).

The silicon's offer, each item used or declined:

| feature | | why |
|---|---|---|
| PRIMASK | used | the critical section |
| BASEPRI and the sixteen priority levels | declined | the kernel promise: no handler runs inside another |
| WFI, Sleep | used | the idle hook |
| Stop and Standby | used through a site | the idle hook arms nothing and takes what is armed: a sleep site of `stm32h5/sleep.hpp` arms a Stop, Standby is a one-shot off the kernel's ladder ([pwr.md](pwr.md)) |
| WFE, SLEEPONEXIT | declined for the idle | the kernel's loop is what sleeps, on a WFI; `stm32h5/pwr.hpp` offers both ([pwr.md](pwr.md)) |
| SysTick on HCLK | used | the kernel timebase |
| SysTick on its external clock (LSE) | used by the suite only | the clock letter's ruler |
| a timebase that counts through Stop (an LPTIM) | used when chosen | `Stm32h5Platform<LptimTicker<>>`: `idle_until()` places each deadline in the LPTIM's compare; verified in Sleep and through Stop, with the plain sleep site ([lptim.md](lptim.md), [pwr.md](pwr.md)) |
| the DWT cycle counter | used | the suite's ruler |
| the MPU | used for one region | the instruction cache's requirement ([clock.md](clock.md)); the rest of the map is the architecture's default |
| the SRAMs at their C-bus alias, 0x0A00_0000, cached | declined | `.data` (with `.fast_text` and `.ram_text` in it) is linked at the system-bus address; running code from the alias needs a second link address for those sections, and buys a hot path nothing over the cached flash it already runs from at zero wait states (68 cycles for the 64-add loop, [clock.md](clock.md)); the voltage-scale switch, the one code that must run in SRAM, runs once per rate change with interrupts masked, where its speed does not matter. ES0565 2.2.4 (the cache's refill from SRAM after a bus error) would apply there, and it is the first option to measure for a hot path that misses the cache |
| the SAU, the Secure state, TrustZone | declined | TrustZone is disabled on these parts and no brio program needs it |
| PendSV and SVC for a preemptive kernel | not yet | Tenuto only; the Rubato platform type is a stated gap |

## Types and verbs

- `Stm32h5Platform<TB = Ticker>` - `CriticalSection` (= `InterruptGuard`),
  `Timebase`, `idle()`, `idle_until(deadline)` (only on a `Tickless`
  timebase, the concept beside the platform), `interrupts_enabled()`, `in_handler()`,
  `break_here()`, `now()`, `ticks_per_second`, `atomic_width` (4),
  `places_fast_text` (true), `panic_record()`.
- `Ticker` (= `BasicTicker<1000>`, cortexm/ticker.hpp) - `init(clock)`,
  `tick()`, `ticks()`, `millis()`, `secs()`, `now(TimeStamp&)`,
  `cycles()`, `advance(n)`, `pause()`, `resume()`, `commit(hz)`.
- `delay_us(clock, us)`, `delay_rate(hz)` (cortexm/delay.hpp).
- `CycleCounter` - `init()`, `now()` (cortexm/dwt.hpp).
- `InterruptGuard`, `enable_interrupts()`, `disable_interrupts()`,
  `interrupts_enabled()`, `Nvic` (cortexm/nvic.hpp).

## How to use it

The block above is the whole of it. A short wait inside an active
object's handler or a driver's setup (never an interrupt handler's
business: it spins) is `delay_us()`, whose answer says whether it
waited:

```cpp
if (!brio::delay_us(clock, 20)) {
    // a millisecond or more, no SysTick running, or a dynamic clock's
    // rate not settled (a switch in progress, a Stop's wake before disarm())
}
```

(an excerpt: `clock` is the program's clock tag, the ticker started).

## Bench findings

`test_stm32h5_platform`, letters a, b, c, d, g, m and t (a suite is a
test program driven over the console, each of its tests named by a
letter, [README.md](README.md), "Build"), on both STM32H562 boards (the
STM32H562RGT6 and the STM32H562VGT6, revision X), PLL1 at 250 MHz with
the instruction cache on, the whole suite run fifteen times on each
board, every run green:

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
- **The breadcrumb** (letter g) sits in `.noinit` at the bottom of SRAM1,
  after the linker script's eight-byte landing, and is taken once. A `panic()` with no debugger attached escalates its
  BKPT to HardFault, and the record crosses the reset the handler makes
  (`test_stm32h5_reset`, [reset.md](reset.md), "The breadcrumb
  crosses").
- **The runtime's six testable functions** (letter t) - `memcpy`,
  `memmove`, `memset`, `memcmp`, `strlen` and `memchr`, `abort` being
  the seventh - pass rt/selftest.hpp's cases against the symbols the
  image links.

## Not covered yet

Driver gaps:

- **The preemptive kernel's platform** (Rubato, `kernel/rubato.hpp`):
  Tenuto only on this family; the Rubato platform type, PendSV and SVC
  over `cortexm/schedule.hpp`, is born with its first program.
- **A part provisioned otherwise than the bench chips**: nothing reads
  the option bytes at boot, so a part with TrustZone enabled (TZEN not
  0xC3, the core booting Secure) or with SRAM1_3_RST at 0 (the panic
  record erased by every system reset) is not refused, and what an image
  does there has not been seen; a check of FLASH_OPTSR2_CUR (which
  holds both, RM0481 7.11.23) at boot, turned into a panic, would make
  each a refusal.

Implemented but not bench-verified:

- **`Ticker::commit(hz)`**: compiled, run by no letter (no clock task
  here changes rate at run time); a letter that commits the tick under a
  second clock would measure it. `pause()`, `resume()` and `advance()`
  are run across every Stop of the power suite ([pwr.md](pwr.md)).
- **A driver's hot path in SRAM** (`InRam`, `.fast_text`): the section is
  linked and the voltage-scale switch runs from `.ram_text` (letter m),
  but no `.fast_text` path is placed or timed; letter s's transmit
  interrupt timed under `InRam` would measure what the uncached system
  bus costs against the cached flash.
