# Platform - what the kernel stands on (STM32G4)

This document is for a programmer putting a brio program on an STM32G4.
It describes the platform - what the kernel asks of the chip - and the
timebase a program's time events run on. The kernel's `Platform`
concept (a compiler-checked set of requirements on a type;
[design/kernel.md, "Platform: what the machine provides"](../design/kernel.md#11-platform-what-the-machine-provides-kernelplatformhpp))
asks for a way to mask interrupts for a critical section, a way to sleep
until the next interrupt without losing one, a source of time, a
breakpoint for a panic and a record a panic leaves for the next boot.
`Stm32g4Platform<TB>` is this family's answer; `TB` is its timebase,
the SysTick `Ticker` at 1000 Hz, the one this stratum offers. Every
interrupt line stays at one priority, so no handler runs inside another,
which is what the kernel is written against
([design/kernel.md, "The model in one page"](../design/kernel.md#1-the-model-in-one-page)).

The glue of the maintained example `blink`
(`stm32g4/src/apps/blink.cpp`), quoted as it stands; `board::Clock` is
the board file's clock (the PLL from the 8 MHz crystal to 170 MHz), and
`Blinker` and `Supervisor` are blink's two active objects, defined above
this glue in the file:

```cpp
using P = brio::Stm32g4Platform<>;
using SysClock = board::Clock;
constexpr SysClock clock;

// ---- target glue ------------------------------------------------------------
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }  // tick + idle wakeup

int main()
{
    // HSE -> PLL -> 170 MHz, the flash's fetch aids on. The answer is not
    // acted on: with a root down the LED blinks at the wrong pace (or not
    // at all), which is this program's only output anyway.
    (void)SysClock::init();
    // SysTick timebase (runs through WFI sleep). False only for a reload
    // past SysTick's 24 bits, which no rate of this family makes (170 MHz /
    // 1000 is 170000).
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();

    brio::Tenuto<P, Blinker, Supervisor>::run();  // never returns
}
```

A program with another output than the LED tests both answers and stops
on a false one (`if (!SysClock::init()) { for (;;) {} }`), as
[clock.md](clock.md)'s example does.

`Tenuto` is brio's cooperative kernel (`kernel/tenuto.hpp`): every
active object's handler runs to completion before the next starts, in
priority order, the platform first among its arguments and the active
objects after it from the highest priority to the lowest. The clock task
runs before the ticker, because `Ticker::init()` computes SysTick's
reload from the rate the clock type claims, not from the hardware; the
SysTick vector is bound by the program (the crt's `SysTick_Handler` is a
weak alias of a silent spin); interrupts are enabled before `run()`.

## Documents of record

- PM0214 Rev 10 (the Cortex-M4 programming manual): 2.3 (the exception
  model, PRIMASK), 4.4.6 (SCR.SLEEPDEEP), 4.5 (SysTick).
- The Arm Cortex-M4 r0p1 Technical Reference Manual (Arm 100166), 3.3.1
  and its table 3-1 (the instruction timings) and 3.9.2 (the exception
  entry's 12 cycles and return's 10, 27 with a floating-point frame):
  what the cost bounds are derived from.
- RM0440 Rev 9: 6.3.3 and 6.3.4 (the low-power modes, Sleep), 47.13 (the
  DWT), 47.16 (DBGMCU), 2.4 (the SRAMs and the CCM SRAM).
- ES0430 Rev 10: the core's 2.1.1 to 2.1.3 and the system's 2.2.1 to
  2.2.9, inventoried below ("The errata").

## What the silicon does

- **The core** is a Cortex-M4 r0p1 with the single-precision FPU, which
  the crt enables before the first C++ instruction (the hard-float ABI);
  the FPU's lazy stacking (FPCCR.ASPEN and LSPEN) is left on, its reset
  state: a handler that uses no floating-point instruction pushes no FP
  register.
- **PRIMASK** is the critical section: `CriticalSection` saves it, sets
  it and restores it, so nesting is free. BASEPRI exists (four priority
  bits, sixteen levels) and is not used.
- **Sleep** (6.3.4): `idle()` is DSB, WFI, ISB, CPSIE with interrupts
  masked at the WFI - a pending interrupt wakes WFI under PRIMASK, so no
  wake-up is lost. The ISB is ES0430 2.2.7's workaround (a debugger's
  DBG_SLEEP or DBG_STOP with interrupts masked at the WFI). SLEEPDEEP is
  never written: the idle is Sleep, never Stop.
- **SysTick** takes HCLK (or HCLK / 8): `Ticker` runs on HCLK, reload
  `hz / 1000 - 1`.
- **The DWT's cycle counter** exists on this core: `CycleCounter` turns
  it on and reads it; it counts while interrupts are masked.
- **The RAM**: SRAM1 (80 KB at 0x20000000) and SRAM2 (16 KB at
  0x20014000) are one 96 KB region for the image; the panic record and
  the bench's crumbs are in `.noinit`, the top 256 bytes of SRAM2
  (`stm32g4/ld/stm32g474ce.ld`), below which the stack starts. The CCM
  SRAM (32 KB at 0x10000000, aliased at 0x20018000) is not used: an
  option bit may erase it at every system reset (FLASH_OPTR.CCMSRAM_RST
  clear, RM0440 2.4.4; the bench chip's is set, no erase), so nothing
  that must survive a reset belongs there, and it is the likely home of
  code run from RAM. ES0430 2.2.6's workaround - two stores and three reads, one in
  each SRAM, before anything else - is the crt's first instructions
  (`stm32g4/src/glue/startup_stm32g474.cpp`).

## The errata

ES0430 Rev 10's items for the blocks this stratum uses, each with what it
asks and what is done:

| item | what it asks | here |
|---|---|---|
| 2.1.1 interrupted load to SP | no `LDR SP, ...`: an interrupt in its data phase repeats it | none in the image: the compiler does not emit it and the crt sets SP from the vector table only |
| 2.1.2 VDIV/VSQRT under very short handlers | with the FPU on and lazy stacking on (both, here), a VDIV or VSQRT to s0..s15 whose result is lost if a handler of one or two instructions with no FP instruction returns within 14 cycles; workaround: clear LSPEN, or no handler that short | no handler of the stratum is that short (SysTick's has 18 instructions); a program that binds a vector body of one or two instructions and divides floats clears LSPEN itself |
| 2.1.3 store overlapping an exception return | a store with immediate offset to a bufferable location, wait-stated two cycles past the handler's return, while two other lines are pending, can run the lower one's handler twice and drop the higher one's pending bit (re-raised, as STM32 lines are level-held); workaround: ACTLR.DISDEFWBUF (no MPU) or a DSB before the return | NOT worked around: listed in "Not covered yet" |
| 2.2.1 4-wire JTAG with PB4 used | the JTAG connection lost if NJTRST's pad is reused | the bench debugs over SWD; [port.md](port.md) states PB4's jobs |
| 2.2.2 D-cache and read-while-write | dual bank: a read from one bank while the other is written can corrupt the D-cache | no flash write on this stratum ([clock.md](clock.md), "Not covered yet") |
| 2.2.3 FLASH_ECCR after a reset during a write | erase the page | no flash write on this stratum |
| 2.2.4 unstable LSI | when the LSI clocks the RTC or the LSE's CSS | neither is used: no verb of the stratum starts the LSI ([rtc.md](rtc.md)) |
| 2.2.5 missed backup-domain reset | the backup domain unpredictable, LSCO perhaps driven on PA2 | declared in [clock.md](clock.md), "Not covered yet", with its remedy, `RtcDomain::reset()` |
| 2.2.6 SRAM write error | a write right after a reset may be lost: two stores and three reads, one per SRAM, first | the crt's first instructions |
| 2.2.7 wrong fetch after WFI | with DBG_SLEEP or DBG_STOP set and the WFI masked: an ISB after the WFI | `idle()`'s ISB |
| 2.2.8 PC13 disturbs the LSE | no workaround | no test drives PC13; the board page says so |
| 2.2.9 no Standby on the HSE in bypass | switch to the HSI16 first | no Standby on this stratum |

The DMA's and the DMAMUX's items have not been read
([dma.md](dma.md)), nor the RTC's and the TAMP's ([rtc.md](rtc.md)). The other blocks' (FMC, QUADSPI, ADC, VREFBUF, COMP,
OPAMP, HRTIM, LPTIM, I2C, SPI, FDCAN, USB, UCPD) are their drivers' to
answer, each on its own page as it is written; the timers' (2.12.x) are read in
[clock.md](clock.md), the USART's and LPUART's (2.16.x, 2.17.1) in
[usart.md](usart.md).

## Types and verbs

| name | what it is |
|---|---|
| `Stm32g4Platform<TB = Ticker>` | `CriticalSection`, `idle()`, `interrupts_enabled()`, `in_handler()`, `break_here()`, `now()`, `ticks_per_second`, `atomic_width`, `panic_record()` |
| `Ticker` | SysTick at 1000 Hz: `init(clock)`, `tick()`, `ticks()`, `millis()`, `secs()`, `now()` |
| `delay_us(clock, us)` | the microsecond busy-wait on SysTick's counter, refused from one tick up |
| `CycleCounter` | the DWT's CYCCNT: `init()`, `now()` |
| `Nvic`, `InterruptGuard` | the interrupt controller's verbs |

Under a dynamic clock ([clock.md](clock.md), "A dynamic clock") the
`Ticker` is one of the clock's users, refused at compile time when the
clock's list leaves it out: SysTick is stopped while a switch runs and
restarted with the new rate's reload, so the tick in progress and the
switch's own time are lost to kernel time - late, never early
(`cortexm/ticker.hpp`). `delay_us(clock, us)` reads the rate in
force through a table of the pack's rates built at compile time, so no
division runs at wait time; it is no user and needs no listing. A
crystal's failure that lands inside a delay restarts the tick under it;
the delay sees the clock's count of its rate's moves change and starts
again at the new rate, so it ends late, never early. A delay asked while
a switch is in progress - from a handler that interrupts the power
manager's round - is refused instead, false and no time spent: the
clock's record names the new rate before SYSCLK runs it
([clock.md](clock.md), "A dynamic clock").

## Bench findings

Measured by `test_stm32g4_platform` - the platform's bench suite, a
menu of single-letter tests over the console, each a LETTER - with its
letters b, c, d and m, on the STM32G474CEU6 at 170 MHz, twenty runs of
`z` (every letter), every one green. Each cost is judged against a bound
derived from the release disassembly and the TRM's timings, the
arithmetic beside the verdict:

- **A critical section's open and close: 5 cycles** (mrs, cpsid, msr;
  bound 8), with the stamps' own spacing removed.
- **The tick's handler body: 21 cycles**, stamped inside the vector:
  `BasicTicker::tick()`'s 16 instructions (bound 84, every line of it
  missed in the caches).
- **idle() with SysTick pending under the mask: 67 cycles**, the least
  of eight: the call, DSB, a WFI that does not sleep, ISB, CPSIE - and
  the pended SysTick, taken at the CPSIE before `idle()` returns: its
  entry, its whole handler and its return (bound 102).
- With the console silent, one `idle()` call reaches the next tick
  (bound 13: the tick, and a byte arriving on RX at most every 87 us).
- SysTick's reload 169999; 200 ticks read within 99 cycles of
  34,000,000 by VAL deltas and within 49 by the DWT (bound: under one
  period, and 256).
- `delay_us()` is never early on its own counter; a thousand 100 us
  waits are 101 ms of kernel time (bound 99..102).
- Five SysTick periods under the mask deliver one tick when it lifts.

## Not covered yet

Driver gaps:

- **The tickless timebase** (kernel time on an LPTIM and the LSE, the
  kernel's `idle_until()`) and **Stop, Standby and Shutdown**: no ticker
  over the LPTIM ([lptim.md](lptim.md)) and no sleep site on this stratum
  yet.
- **`Rubato`, the preemptive kernel**: the cooperative kernel only.
- **Code in RAM** (`places_fast_text`): the CCM SRAM is its likely home,
  born with the first fast path that needs it.
- **ES0430 2.1.3** (a store overlapping an exception return): not worked
  around. Its window needs two more lines pending while a handler ends
  on a store that the bus accepts two cycles after the return - a store
  to a slow peripheral as a handler's last act - and its effect is one
  handler run twice and another delayed until its line, held, re-pends
  it. Both workarounds cost on every program: ACTLR.DISDEFWBUF stalls
  every store until the bus accepts it, a DSB at the end of every vector
  body costs each interrupt its drain. The choice is the project's
  (pending).
