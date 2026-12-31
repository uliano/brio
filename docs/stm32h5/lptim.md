# Low-power timers and the tickless timebase (STM32H5)

The STM32H5's LPTIM is version 2a of ST's block, and its driver and its
document are the version's: **read [../st/lptim_v2a.md](../st/lptim_v2a.md)
first**, for what the silicon does, the types and verbs, the examples and
the bench findings. This page holds two things: what the STM32H5 decides
around the block - which instances a part has, their clocks, triggers,
capture sources, interrupt and wake lines, the pads - and the kernel
timebase built on one of them, `LptimTicker`, which lets the kernel's time
run with no periodic interrupt.

A program includes `stm32h5/lptim.hpp` and writes `Lptim<n>`,
`LptimPad<sel>` and the tasks. Two facts of this page decide whether it
works: the kernel clock it names must be running, and only the LSE and the
LSI run through a Stop; and the pads are named with the alternate function
numbers of the part's data sheet, which nothing in the code can check.

And the tickless kernel: the platform type the kernel is given changes,
the timebase is started in `main()` and its vector bound (an excerpt;
`clock` is the board's clock type, `board::Clock`, and `Blinker` an
active object of the program's):

```cpp
// At file scope:
using Tb = brio::LptimTicker<>;                 // LPTIM1 on the LSE, 1024 ticks a second
using P = brio::Stm32h5Platform<Tb>;            // the platform, with idle_until()
extern "C" void LPTIM1_IRQHandler() { (void)Tb::isr(); }

// In main(), after the clock's init(), before interrupts are enabled:
if (!Tb::init(clock)) {                         // no crystal: no kernel time
    brio::panic<P>(brio::PanicCode::assert_failed);
}
brio::enable_interrupts();
brio::Tenuto<P, Blinker>::run();                // never returns
```

The kernel's time events count ticks, so the tick rate is part of every
duration: this timebase gives 1024 ticks a second where the SysTick
timebase gives 1000. A program that writes its durations through
`brio::ticks_from_ms<P>()` (kernel/time.hpp) keeps them when it changes
timebase, since the conversion reads `P::ticks_per_second`; a duration
written as a raw count of ticks lasts 2.3 % less here.

## Documents of record

- RM0481 Rev 6: 48.3 table 527 (the instances), 48.4.3 tables 532 to 538
  (triggers, inputs, input captures), 48.5 table 542 (low-power modes);
  11.4.9 (the clocks in Stop), 11.8.41 (RCC_CCIPR2.LPTIMnSEL), 18.3.2
  table 157 (the wake lines).
- ES0565 Rev 9 (STM32H562, revision X): 2.11.5 and 2.2.32, around the
  block; 2.11.1 to 2.11.3 are the block's, on the version's page; 2.11.4 is
  marked for revision A only.
- ES0621 Rev 3 (STM32H523, revision A): 2.10.4 and 2.2.17, the same two
  items.
- DS14258 Rev 6: table 47 (the LSI, 29.76..33.6 kHz for a junction at
  -40..110 C, 29.4 kHz the floor to 130 C), table 110 (the LPTIM kernel
  clock, up to 250 MHz), tables 15/16 (the pads).

Code: `stm32h5/lptim.hpp`, the family's table of facts and the names, over
`stm32h5/device_tables.hpp`; `stm32h5/lptim_ticker.hpp`, the timebase.
Family fixture: `test/family_stm32h5/lptim.cpp` and the units that must not
compile, under `brio check stm32h5`. Test suites: the version's,
`test_st_lptim_v2a`, which no STM32H5 has run
([../st/lptim_v2a.md](../st/lptim_v2a.md), "The suite"), and
`test_stm32h5_tickless` and `test_stm32h5_tickless_lsi` for the timebase.

## The instances

| | LPTIM1 | LPTIM2 | LPTIM3, 5, 6 | LPTIM4 |
|---|---|---|---|---|
| on which parts | all of RM0481's | all of RM0481's | H56x, H57x | H56x, H57x |
| channels | 2 | 2 | 2 | none: one compare, one output |
| capture, encoder | yes | yes | yes | no |
| PCLK is | PCLK3 | PCLK1 | PCLK3 | PCLK3 |
| wake line | EXTI 38 | EXTI 39 | EXTI 54, 56, 57 | EXTI 55 |
| capture 2 inside the chip | LSI, LSE | HSI/1024, CSI/128, HSI/8 | none | none |

A verb that names what an instance has not got refuses, and a task does not
compile on it. The wake lines are direct and unmasked out of reset.

- **Kernel clock** (LPTIMnSEL): PCLK (the APB clock: PCLK3, or PCLK1
  for LPTIM2), the LSE, the LSI and per_ck (the RCC's peripheral clock,
  CKPERSEL's choice of the HSI, the CSI or the HSE) used;
  PLL2P refused (ES0565 2.11.5: no kernel clock reaches the LPTIM); PLL3R
  used where the program's `Clock` type runs it (`PllOutputs`,
  [clock.md](clock.md)): `Lptim<n>::kernel_clock<LptimClock::pll3_r>(clock)`
  checks the type at compile time and answers the rate the counter's
  kernel runs at, while the plain `kernel_clock(LptimClock)`, which cannot
  know the type, writes the code as it writes the others. PLL3R stops in
  Stop, so a timer on it does not run through one; on the H543/H553,
  which have no PLL3, LPTIM1's and LPTIM2's code is reserved and the type
  cannot run PLL3. The LSE and the LSI run in Stop with no condition
  (11.4.9). Measured: LPTIM1 on PLL3's R at 30 MHz through PRESC / 128,
  counted across 250 ms of the LSE, reads the crystal's rate within one
  count (`test_stm32h5_pll` letter b, [clock.md](clock.md)). Under a
  `DynamicClock` the checked form refuses PCLK at compile time - the bus
  clock moves with the rate and a timer follows none
  (`neg/lptim_bus_clock_on_a_dynamic_clock.cpp`) - and answers PLL3R's
  rate from the pack, which holds PLL3 still through every switch. The
  plain `kernel_clock(LptimClock::pclk)`, which knows no clock type,
  refuses nothing: under a `DynamicClock` a counter it puts on the bus
  clock counts at whatever rate the last switch left.
- **Trigger rows 4 and 5** are different signals on different instances
  (table 532): `LptimTrigger` names each for its signal, and a
  configuration that asks an instance for a row of another is refused.
- **LPTIM2's internal captures** need RCC_CCIPR1.TIMICSEL,
  `tim_internal_capture_clocks()` of `stm32h5/tim.hpp`. The HSI there is
  the HSI after HSIDIV: 32 MHz from reset, not the 64 MHz oscillator.
- **LPTIM2's channel 1 as an output masks EXTI line 49**: unmasked at
  reset, the line can hold a wake request that keeps the system out of low
  power (ES0565 2.2.32, ES0621 2.2.17). `channel()` masks it.

## The tickless timebase

`LptimTicker<cfg>` counts the crystal undivided on LPTIM1 (or another
instance, or the LSI at a rate the program states) and makes the kernel
tick the count shifted right by 5: 1024 ticks a second. The 16-bit
counter wraps every two seconds - a lap - and the ARRM interrupt at each
wrap carries the high word of the tick.

**What the program must keep: no window with interrupts masked longer
than one second.** A tick read with interrupts masked sees a wrap the
handler has not served yet by the standing ARRM flag, and that works
for one missed wrap, so a masked window must stay under half a lap. The
LSI rate stated in `lsi_hz` (for a board without a crystal) is the
second duty: the default is table 47's ceiling, 33600 Hz, so the ticks
are never early, at most 13 % late; the header refuses a rate outside
the table or not a whole number of ticks a second.

**What the ticker does for the program**, each rule written in
lptim_ticker.hpp with its sections: one compare write in flight at a
time, the flag cleared right before each store; a deadline nearer than
six counts is not slept for (a write lands within three); before a Stop
a stored compare must have landed, so the store answers "not yet" and
the kernel's loop runs once more with interrupts on before it sleeps (a
declined turn); a deadline a lap or more away is left to the lap's own
interrupt, the compare parked at 0xFFFE - the highest value below ARR
that 48.7.13 allows - so a lap with nothing armed costs two interrupts
30.5 us apart. SysTick keeps running with its interrupt off, so
`delay_us` works; nothing is bound to SysTick_Handler.

The platform gains `idle_until(deadline)`: the kernel's loop hands it
the nearest deadline, the ticker places the compare, one WFI covers the
wait - a Sleep, or a Stop when the plain sleep site of
`stm32h5/sleep.hpp` has armed one ([pwr.md](pwr.md)). A compare stored
with SLEEPDEEP set is let land before the WFI (the ticker's rule 3): the
turn that stores it declines the sleep, the next one sleeps. Through
Stop the deadline's wake lands at its first count, as in Sleep (the
tickless suite's letter d), and LPTIM1 on the LSE wakes a Stop at SVOS4
and SVOS5 too, which RM0481 table 108 does not promise and the site
therefore does not use ([pwr.md](pwr.md)).

The LSI rate and the lap are the program's two duties; the rest of the
timebase's reference is the header's opening comment. Its verbs `arm_wake()`
and `park()` are the platform's alone and never wait. The handshake waits of
the timer itself are bounded by `write_spins`, 2,000,000 polls of at least
four cycles, at least 32 ms at 250 MHz.

## Bench findings

On both STM32H562 boards at 250 MHz, release build. The block's own are on
the version's page.

- **The HSI's kernel output** through LPTIM2's HSI/1024: 32.004 MHz on one
  chip and 32.082 MHz on the other, +0.01 % and +0.26 %.
- **LPTIM3 to LPTIM6** each counted 4096 periods of the crystal at +63 to
  +66 ppm over ten runs on each board, as LPTIM1 does.
- LPTIM2's channel 1 as an output masked line 49.
- **The tickless timebase** (LPTIM1 on the LSE, 1024 ticks a second),
  `test_stm32h5_tickless` with its Sleep letters a b c e g and its Stop
  letters d and f: every run `ALL: 40 pass, 0 fail`, 3 runs on the
  STM32H562VGT6 and 2 on the STM32H562RGT6; the Sleep figures that
  follow are the STM32H562RGT6's over 15 runs of those letters. 1024 ticks in a second of HCLK to +65..+66 ppm; monotonic under
  a hundred thousand reads and across the wrap, in a loop and with
  PRIMASK held across it (655 counts in 20 ms, the carry once, after the
  mask); naps of 3, 10, 100 and 1000 ticks by `idle_until()` each ended
  by one compare interrupt in the deadline's own tick, never before, the
  nap's length in HCLK cycles exceeding n ticks by the two crystals' 65
  ppm and nothing more (6 us of 100 ticks, 63 us of 1000); masked before
  the WFI, a `ticks()` read costs 90 cycles and an `arm_wake()` that
  stores a compare 191. In a real kernel, three periodic events of 7, 30
  and 250 ticks for three seconds fired 438, 102 and 12 times, none early,
  none past its own tick, with 535..536 LPTIM interrupts for 533 distinct
  deadlines (the laps' ARRM and parked compare the rest); the SysTick
  handler never ran, and `delay_us` on the interrupt-less SysTick was
  never early.
- **The tickless timebase on the LSI** (LPTIM2, 1050 ticks a second),
  `test_stm32h5_tickless_lsi`, the same letters: ten runs on each board,
  every run `ALL: 41 pass, 0 fail`. The rate is stated against table
  47's highest LSI, 33.6 kHz, so a second's worth of ticks is never short:
  with the LSI weighed at 32374 Hz on the STM32H562RGT6 and 31957 Hz on
  the STM32H562VGT6 it lasts 3.8 to 5.2 % long. Every nap woke in its
  deadline's tick on one compare interrupt, in Sleep and through Stop at
  both deep rungs; the masked `ticks()` costs 101 cycles and an
  `arm_wake()` 193; the 7, 30 and 250-tick events fired 449, 104 and 12
  times in three seconds, none early, none late, awake and through Stop.

## Not covered yet

- The version's suite on an STM32H5: its program `test_st_lptim_v2a` is
  built for the STM32H562 and the STM32H523 and has not run.
- per_ck as a kernel clock: no letter.
- The internal triggers (the RTC's alarms, TAMP, the GPDMA's transfer
  complete): no letter.
- LPTIM2's CSI/128 and HSI/8 capture sources: only the HSI/1024 was run.
- The DMA requests: the version's page.
