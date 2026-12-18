# Low-power timers and the tickless timebase (STM32H5)

This document is for a programmer who needs a timer that keeps working
while the STM32H5 sleeps - a periodic wake, a PWM off the 32.768 kHz
crystal, the capture of a slow clock, a pulse or quadrature counter - or
who wants the kernel's time to run on one, with no periodic interrupt.
`brio/stm32h5/lptim.hpp` drives the six LPTIMs of RM0481 ch. 48:
`Lptim<n>` is one instance, and `LptimPwm`, `LptimPeriodicTick`,
`LptimCounter`, `LptimCapture` and `LptimEncoder` are the tasks over it
- a task being a type that sets a timer up for one job and gives that
job's verbs (the driver's functions: `setup()`, `duty()`, ...).
`brio/stm32h5/lptim_ticker.hpp`'s `LptimTicker` is the kernel timebase
built on LPTIM1 and the LSE, which turns on the platform's `idle_until()`
(stm32h5/platform.hpp).

The smallest use, a 1 Hz interrupt off the crystal that would keep
running in Stop, an excerpt that assumes the LSE has been started
(`brio::Rcc::lse_enable(brio::LseDrive::medium_high)`, ready about 2 s
later, [clock.md](clock.md)):

```cpp
#include "stm32h5/lptim.hpp"

using Beat = brio::LptimPeriodicTick<brio::Lptim<1>>;

void beat_setup() {
    brio::Lptim<1>::init();                                // bus clock on, block reset
    brio::Lptim<1>::kernel_clock(brio::LptimClock::lse);   // RCC_CCIPR2.LPTIM1SEL
    (void)Beat::setup(brio::LptimPrescaler::div32, 1023);  // 32768 / 32 / 1024 = 1 Hz
    brio::Nvic::enable(brio::Lptim<1>::irq());
}

extern "C" void LPTIM1_IRQHandler() { (void)brio::Lptim<1>::isr(); }
```

`setup()` answers `false` when a write handshake does not complete -
with no kernel clock running, for one.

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

**The prerequisite that decides correctness: this block's registers
take a write only on one side of ENABLE, and a write is not done when
the store returns.** CFGR is written with the timer disabled; DIER, ARR,
RCR and the compares only with it enabled. A write to ARR, RCR or a
compare lands about three kernel clocks later (90 us on the LSE; 48.4.16
gives REPOK's path, and ARR and the compares measure the same), a write
to DIER six and a half to seven and a half (measured; the manual gives
no figure), and none
of the five may be followed by a second write to the same register
before its OK flag (48.4.11, 48.7.9). The driver refuses a write on the
wrong side and the tasks spend the handshakes; a program that writes
the registers itself owns both rules.

## Documents of record

- RM0481 Rev 6, ch. 48 (LPTIM): 48.3 table 527 (the instances), 48.4.3
  tables 532..538 (triggers, inputs, input captures), 48.4.11 and
  48.4.16 (the write handshakes), 48.4.14 (the counter's two reads and
  its two resets), 48.4.15 (encoder),
  48.4.18 table 541 (the capture offset), 48.4.19 (PWM), 48.5 table 542
  (low-power modes), 48.7 (registers); 11.4.9 (the clocks in Stop),
  11.8.41 (RCC_CCIPR2.LPTIMnSEL), 18.3.2 table 157 (the wake lines).
- ES0565 Rev 9, revision X: 2.11.1, 2.11.2, 2.11.3, 2.11.5 and 2.2.32
  apply; 2.11.4 is marked for revision A only.
- ES0621 Rev 3 (the STM32H523, revision A): 2.10.1 to 2.10.4 and 2.2.17
  are the five items above, word for word, met the same way; no
  overcapture item. The STM32H523 has LPTIM1 and LPTIM2 alone (DS14540),
  so the suite's LPTIM3 to LPTIM6 legs are compiled out there with a
  printed line.
- DS14258 Rev 6: table 47 (the LSI, 29.76..33.6 kHz for a junction at
  -40..110 C, 29.4 kHz the floor to 130 C), table 110 (the LPTIM kernel
  clock, up to 250 MHz), tables 15/16 (the pads).

## What the silicon does

A 16-bit up-counter on a kernel clock of its own, a 3-bit power-of-two
prescaler, an auto-reload, a repetition counter, two capture/compare
channels (PWM or input capture with filter and prescaler), encoder mode,
eight trigger inputs, glitch filters, and eleven interrupt sources. Six
instances on the H56x/H57x (LPTIM1 and LPTIM2 on the other RM0481
classes); LPTIM4 has no capture, no encoder and no second channel - one
compare and one output, keeping its inputs and triggers (table 527).

The inventory, each feature used or declined:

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
- **Never clear ENABLE** (ES0565 2.11.1): `disable()` is an RCC reset
  pulse; no verb stores a zero into ENABLE.
- **The write handshakes** (ARROK, CMP1OK, CMP2OK, REPOK, DIEROK): the
  store and the wait are separate verbs; every task spends them.
- **ES0565 2.11.3** (a DIER write clears the flag it changes): stated on
  `interrupts()`; the tasks and the ticker write DIER once, at setup.
- **The counter's double read** (48.4.14): `count()` returns two agreeing
  reads; `count_raw()` the single one RSTARE allows.
- **Prescaler, continuous and one-shot, triggers with their edges and
  filter, timeout, set-once, preload, repetition**: used - `LptimConfig`,
  `start_continuous()`, `start_single()`, `set_repetition()`. ES0565
  2.11.2 (one-shot with an odd repetition value and an APB clock slower
  than the kernel clock: ARR and the compare at least KER / (2 x APB))
  is the caller's check, which `lptim_one_shot_safe()` computes;
  `start_single()` does not call it, knowing neither clock's rate. With
  PCLK, the LSE or the LSI as the kernel clock the erratum cannot bite
  (the APB clock is HCLK under this stratum's clock task). It can wherever
  the kernel outruns the system clock: per_ck (the HSI) under a system
  clock on the CSI or the HSE, and PLL3's R output under any type slower
  than it - 30 MHz beside an 8 MHz `hsi` system, 100 MHz beside 64 - where
  the caller runs the check.
- **Capture/compare channels** (CCMR1, CCR1/CCR2): used -
  `channel()` writes a channel's fields and its enable in one store
  (48.7.17: a second CCMR1 write needs PRESC x 3 kernel clocks);
  `LptimPwm`, `LptimCapture`. The capture offset of table 541 is
  `lptim_capture_offset()` (it cancels in an interval).
- **Input capture 2's internal sources**: LPTIM1's LSI and LSE, LPTIM2's
  HSI/1024, CSI/128 and HSI/8 (behind RCC_CCIPR1.TIMICSEL,
  `tim_internal_capture_clocks()`): used - `LptimCapture2Source`.
- **Encoder mode** (IN1/IN2, CKPOL as the sub-mode, UP/DOWN flags): used -
  `LptimEncoder`; LPTIM4 refused at compile time.
- **External clock on IN1** (CKSEL, COUNTMODE): used - `LptimConfig`;
  the first five edges after enable are lost (48.4.12).
- **COUNTRST and RSTARE** (the two counter resets, 48.4.14):
  used. Nothing inside the LPTIM keeps them apart (48.4.14's warning), so
  the driver does: `reset_count()` is refused while RSTARE is set or a
  COUNTRST is still pending, and `reset_on_read(true)` while a COUNTRST
  is pending.
- **The wake line** (table 157: 38, 39, 54..57, direct): `wake_line()`;
  ES0565 2.2.32 - `channel()` masks EXTI line 49 whenever it enables
  LPTIM2's channel-1 output.
- **DMA requests** (update, two captures): not used; born with the
  first task that streams its captures or its updates through the GPDMA
  ("Not covered yet").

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

## Types and verbs

`brio/stm32h5/lptim.hpp` and `brio/stm32h5/lptim_ticker.hpp` are the
reference: `LptimClock`, `LptimPrescaler`, `LptimClockPolarity`,
`LptimFilter`, `LptimTrigger` (rows 4 and 5 named per instance),
`LptimCapture2Source`, `LptimConfig`, `LptimChannelConfig`, `LptimFlag`,
`Lptim<n>`, `LptimPad<sel>`, `lptim_bring_up()` and the tasks;
`LptimTickerConfig` and `LptimTicker`. Channels count from 0 in every
verb and task: 0 is CH1, 1 is CH2.

Contexts: the bring-up verbs are called from setup in `main()` or from
an active object's handler (an active object is a brio task the kernel
serves one event at a time), never from an interrupt handler; the
handshake waits are bounded (`write_spins`: 2,000,000 polls of at least
four cycles, at least 32 ms at 250 MHz); `isr()` and `clear_flags()`
are single accesses; the ticker's `arm_wake()` and `park()` are the
platform's alone and never wait. `LptimCounter::count32()` may be called
from any context: it reads the lap count, ARRM, CNT, ARRM and the lap
count again, and counts a wrap whose interrupt has not run yet, so it is
right in another handler and under a mask shorter than half a lap.

## How to use it

A PWM off the crystal on PB4 (LPTIM1_CH2, AF4), 100 counts a period, a
quarter high - an excerpt from setup, the LSE running:

```cpp
using Pwm = brio::LptimPwm<brio::Lptim<1>, 1, 99>;   // channel 1 is CH2
brio::Lptim<1>::init();
brio::Lptim<1>::kernel_clock(brio::LptimClock::lse);
brio::LptimPad<brio::PinSel{'B', 4, brio::PinFunction::af4}>::claim();
if (!Pwm::setup() || !Pwm::duty(25)) {   // high while CNT > 74: CNT 75..99, 25 counts
    // the timer did not come up, or the write never landed: no output
}
```

The output can be neither always low nor always high: ARR must stay
above the compare (48.4.10, 48.7.13), so `duty(0)` gives one count high
a period (the compare at ARR - 1) and `duty(99)` 99 counts of 100.

The LSE weighed against the core with no pad - LPTIM1's kernel on PCLK3
divided by 16, channel 2 on the LSE, a capture every eighth edge (an
excerpt from setup):

```cpp
using Lse = brio::LptimCapture<brio::Lptim<1>, 1>;   // channel 1 is CH2
brio::Lptim<1>::init();
brio::Lptim<1>::kernel_clock(brio::LptimClock::pclk);
// divider code 3: a capture every eighth edge (CCMR1's IC2PSC)
const bool ok = Lse::setup(brio::LptimPrescaler::div16, brio::LptimCapture2Source::lptim1_lse, 3);
// Lse::interval(): eight LSE periods in 15.625 MHz counts, 3814.7 nominal
```

## Bench findings

On both STM32H562 boards at 250 MHz, release build, unless a finding names one.
The suite `test_stm32h5_lptim` (a menu of single-letter tests over the
console, `z` running every letter) with letters a b c d e f g i: every
run of `z` `ALL: 34 pass, 0 fail`, and the figures below the spread over
at least ten runs of each letter on each board. The tickless timebase is
`test_stm32h5_tickless`'s, the last item.

- **The handshakes on the LSE**: ARROK, CMP1OK and REPOK 22874..22900
  cycles after their stores - three LSE periods (22888), 48.4.16's three
  kernel clocks; **DIEROK 50805..57480 cycles, six and a half to seven
  and a half LSE periods**, more than twice the others (the chapter
  gives no figure for DIER's path). CNTSTRT to the first count:
  30506..30524 cycles, four periods (48.4.7's three kernel clocks and
  one count).
- **The two counter resets kept apart**: with RSTARE set `reset_count()`
  was refused; a COUNTRST taken, `reset_on_read(true)` was refused while
  it stood and taken once it had landed, three LSE periods later, every
  run.
- **ES0565 2.11.3 reproduced**: with ARRM standing, writing its enable
  bit cleared it, on every run.
- **The rate**: 4096 LSE counts in 31251986..31251998 cycles (+63 ppm,
  STM32H562VGT6) and 31252040..31252063 (+65..+66 ppm, STM32H562RGT6)
  against HCLK - each board's crystal pair as [clock.md](clock.md) and
  [tim.md](tim.md) see it.
- **Captures with no pad**: the LSE on LPTIM1's channel 2, 512 periods in
  244156 counts of 15.625 MHz (+62 ppm); the LSI through the capture and
  counted on LPTIM2, 31970..31974 Hz on the STM32H562VGT6 and
  32345..32350 Hz on the STM32H562RGT6 - each chip's own, inside table
  47; the HSI's kernel output through LPTIM2's HSI/1024, 32.004 MHz and
  32.082 MHz - the HSI after HSIDIV (32 MHz from reset), not the 64 MHz
  oscillator, +0.01 % and +0.26 %.
- **The PWM on PB4**: 25 LSE periods high and 100 a period, timed on the
  pad's EXTI line, in every run (high time 190735..190762 cycles: the
  crystal's jitter over 25 periods, tens of cycles): 48.4.19's
  "high while CNT > CCRx, low from the ARR match" confirmed to the count.
  `duty(0)` stored CCR2 = 98 (ARR - 1) and gave one LSE period high a
  period, every run.
- **The encoder** on IN1/IN2 walked by their pulls: ten cycles forward 40
  counts (sub-mode 3, x4), ten back home, a direction flag on the way.
- **THE 32-BIT COUNT ACROSS A WRAP, UNDER A MASK** (letter g, ten runs on
  each board). `LptimCounter` on LPTIM2, its kernel on PCLK1 /16, read
  under a mask from the top quarter of a lap to a quarter past the wrap,
  where the ARRM vector cannot run: 3119 to 3120 readings a run, not one
  below the one before it, the high word one more at the end while the
  lap count had not moved; and the count after the unmask, when the vector
  ran and counted the lap, 29 to 37 counts ahead of the last masked one -
  the lap counted once. A read of the high word and CNT alone would, by
  its arithmetic (not run), fall a whole lap, 65536 counts, at that wrap.
- **The errata as code**: `disable()` leaves nothing configured; LPTIM2's
  channel-1 output masked line 49.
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
- **LPTIM3 to LPTIM6** (letter c): each counted 4096 LSE periods against
  HCLK at +63 to +66 ppm over ten runs on each board, as LPTIM1 does.
## Not covered yet

Driver gaps:

- The DMA requests (the update and the two captures): no task streams
  its captures or its updates through the GPDMA; born with the first
  that does.

Implemented, not bench-verified:

- The triggers (ETR pad, RTC alarms, TAMP, the GPDMA transfer-complete
  rows), the timeout function, one-shot and set-once modes, the
  repetition counter's update event, the external clock on IN1: compiled
  on every header, no letter.
- per_ck as a kernel clock, and the encoder's x2 sub-modes (sub-mode 3,
  x4, is the one run): no letter.
- LPTIM3..LPTIM6 beyond letter c's count of the LSE (LPTIM4's reduced
  set included): their other modes are the same code over another base
  address.
- LPTIM2's CSI/128 and HSI/8 capture sources: only the HSI/1024 was run.
