# Low-power timers and the tickless timebase (STM32H5)

This document is for a programmer who needs a timer that keeps working
while the STM32H5 sleeps - a periodic wake, a PWM off the 32.768 kHz
crystal, the capture of a slow clock, a pulse or quadrature counter - or
who wants the kernel's time to run on one, with no periodic interrupt.
`brio/stm32h5/lptim.hpp` drives the six LPTIMs of RM0481 ch. 48:
`Lptim<n>` is one instance, and `LptimPwm`, `LptimPeriodicTick`,
`LptimCounter`, `LptimCapture` and `LptimEncoder` are the shapes over it.
`brio/stm32h5/lptim_ticker.hpp`'s `LptimTicker` is the kernel timebase
built on LPTIM1 and the LSE, which turns on the platform's `idle_until()`
(stm32h5/platform.hpp).

The smallest use, a 1 Hz interrupt off the crystal that would keep
running in Stop, an excerpt that assumes the LSE has been started
(`brio::Rcc::lse_enable()`, ready about 2 s later):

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

And the tickless kernel, the whole change a program makes:

```cpp
using Tb = brio::LptimTicker<>;                 // LPTIM1 on the LSE, 1024 ticks a second
using P = brio::Stm32h5Platform<Tb>;            // idle_until() offered
// in main(), after the clock's init(), before interrupts are enabled:
if (!Tb::init(clock)) { /* no crystal: no timebase */ }
extern "C" void LPTIM1_IRQHandler() { (void)Tb::isr(); }
```

**The prerequisite that decides correctness: this block's registers
take a write only on one side of ENABLE, and a write is not done when
the store returns.** CFGR is written with the timer disabled; DIER, ARR,
RCR and the compares only with it enabled; each of those five writes
lands three kernel clocks later (90 us on the LSE) and must not be
followed by a second write before its OK flag (48.4.11). The driver
refuses a write on the wrong side and the tasks spend the handshakes; a
program that writes the registers itself owns both rules.

## Documents of record

- RM0481 Rev 6, ch. 48 (LPTIM): 48.3 table 527 (the instances), 48.4.3
  tables 532..538 (triggers, inputs, input captures), 48.4.11 (the write
  handshakes), 48.4.14 (the counter's two reads), 48.4.15 (encoder),
  48.4.18 table 541 (the capture offset), 48.4.19 (PWM), 48.5 table 542
  (low-power modes), 48.7 (registers); 11.4.9 (the clocks in Stop),
  11.8.41 (RCC_CCIPR2.LPTIMnSEL), 18.3.2 table 157 (the wake lines).
- ES0565 Rev 9, revision X: 2.11.1, 2.11.2, 2.11.3, 2.11.5 and 2.2.32
  apply; 2.11.4 is marked for revision A only.
- DS14258 Rev 6: table 47 (the LSI, 29.76..33.6 kHz), table 110 (the
  LPTIM kernel clock, up to 250 MHz), tables 15/16 (the pads).

## What the silicon does

A 16-bit up-counter on a kernel clock of its own, a 3-bit power-of-two
prescaler, an auto-reload, a repetition counter, two capture/compare
channels (PWM or input capture with filter and prescaler), encoder mode,
eight trigger inputs, glitch filters, and eleven interrupt sources. Six
instances on the H56x/H57x (LPTIM1 and LPTIM2 on the other RM0481
classes); LPTIM4 has one compare and one output and nothing else (table
527).

The inventory, each feature used or declined:

- **Kernel clock** (LPTIMnSEL): PCLK, the LSE, the LSI and per_ck used;
  PLL2P refused (ES0565 2.11.5: no kernel clock reaches the LPTIM), PLL3R
  refused (this stratum's clock does not run PLL3). The LSE and the LSI
  run in Stop with no condition (11.4.9).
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
  than the kernel clock) is `lptim_one_shot_safe()`'s check; under this
  stratum's clock the APB clock is HCLK and no LPTIM kernel clock is
  faster.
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
- **COUNTRST and RSTARE**: used, refused while the other is pending.
- **The wake line** (table 157: 38, 39, 54..57, direct): `wake_line()`;
  ES0565 2.2.32 - `channel()` masks EXTI line 49 whenever it enables
  LPTIM2's channel-1 output.
- **DMA requests** (update, two captures): wait for this stratum's GPDMA
  chapter.

## The tickless timebase

`LptimTicker<cfg>` counts the crystal undivided on LPTIM1 (or another
instance, or the LSI at a stated rate) and makes the kernel tick the
count shifted right by 5: 1024 ticks a second. Its rules, written in the
header with their sections: one compare write in flight at a time, the
flag cleared right before each store; a deadline nearer than six counts
not slept for; a store before a Stop waited for by declined turns; a
deadline a lap or more away left to the lap's own interrupt, the compare
parked at 0xFFFE - the highest value below ARR that 48.7.13 allows, so a
lap with nothing armed costs two interrupts 30.5 us apart. The high word
is carried by the ARRM handler, and a read under PRIMASK sees a wrap the
handler has not served through the standing flag; no masked window may
exceed one second. SysTick keeps running with its interrupt off, so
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
`LptimTickerConfig` and `LptimTicker`. Contexts: the bring-up verbs are
setup's; the waits are bounded (`write_spins`, about 8 ms); `isr()` and
`clear_flags()` are single accesses; the ticker's `arm_wake()` and
`park()` are the platform's alone and never wait.

## How to use it

A PWM off the crystal on PB4 (LPTIM1_CH2, AF4), 100 counts a period, a
quarter high - an excerpt:

```cpp
using Pwm = brio::LptimPwm<brio::Lptim<1>, 1, 99>;
brio::Lptim<1>::init();
brio::Lptim<1>::kernel_clock(brio::LptimClock::lse);
brio::LptimPad<brio::PinSel{'B', 4, brio::PinFunction::af4}>::claim();
(void)Pwm::setup();
Pwm::duty(25);     // high while CNT > 74: CNT 75..99, 25 counts
```

The LSE weighed against the core with no pad - LPTIM1's kernel on PCLK3
divided by 16, channel 2 on the LSE, a capture every eighth edge (an
excerpt):

```cpp
using Lse = brio::LptimCapture<brio::Lptim<1>, 1>;
brio::Lptim<1>::init();
brio::Lptim<1>::kernel_clock(brio::LptimClock::pclk);
(void)Lse::setup(brio::LptimPrescaler::div16, brio::LptimCapture2Source::lptim1_lse, 3);
// Lse::interval(): eight LSE periods in 15.625 MHz counts, 3814.7 nominal
```

## Bench findings

On the STM32H562RGT6 at 250 MHz, release build. `test_stm32h5_lptim`
letters a b c d e f i: 15 runs with the final image (and 15 before its
PWM verdicts were judged in LSE periods), every run `ALL: 28 pass, 0
fail`. `test_stm32h5_tickless` letters a b c e g: the last item.

- **The handshakes on the LSE**: ARROK, CMP1OK and REPOK 22883..22895
  cycles after their stores - three LSE periods, 48.4.16's three kernel
  clocks; **DIEROK 49811..54053 cycles, six to seven LSE periods**, twice
  the others (the chapter gives no figure for DIER's path). CNTSTRT to the
  first count: 30519 cycles, four periods (48.4.7's three kernel clocks
  and one count).
- **ES0565 2.11.3 reproduced**: with ARRM standing, writing its enable
  bit cleared it, on every run.
- **The rate**: 4096 LSE counts in 31252042..31252052 cycles, +65..+66
  ppm against HCLK - the same crystal pair as [clock.md](clock.md) and
  [tim.md](tim.md) see.
- **Captures with no pad**: the LSE on LPTIM1's channel 2, 512 periods in
  244156..244157 counts of 15.625 MHz (+62..+67 ppm); the LSI 32331..32335
  Hz through the capture and 32334 Hz counted directly on LPTIM2; the
  HSI's kernel output through LPTIM2's HSI/1024, **32.078 MHz** - the HSI
  after HSIDIV (32 MHz from reset), not the 64 MHz oscillator, +0.25 %.
- **The PWM on PB4**: 25 LSE periods high and 100 a period, timed on the
  pad's EXTI line, in every run (high time 190737..190762 cycles over 15
  runs: the crystal's jitter over 25 periods, tens of cycles): 48.4.19's
  "high while CNT > CCRx, low from the ARR match" confirmed to the count.
- **The encoder** on IN1/IN2 walked by their pulls: ten cycles forward 40
  counts (sub-mode 3, x4), ten back home, a direction flag on the way.
- **The errata as code**: `disable()` leaves nothing configured; LPTIM2's
  channel-1 output masked line 49.
- **The tickless timebase** (Sleep, LPTIM1 on the LSE, 1024 ticks a
  second), `test_stm32h5_tickless`, 15 runs, every run `ALL: 21 pass, 0
  fail`: 1024 ticks in a second of HCLK to +65..+66 ppm; monotonic under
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

## Not covered yet

Driver gaps:

- The DMA requests: the GPDMA chapter, the next phase of this stratum.
- PLL3R as a kernel clock: born with a clock task that runs PLL3.

Implemented, not bench-verified:

- The triggers (ETR pad, RTC alarms, TAMP, the GPDMA transfer-complete
  rows), the timeout function, one-shot and set-once modes, the
  repetition counter's update event, COUNTRST and RSTARE, the external
  clock on IN1: compiled on every header, no letter.
- LPTIM3..LPTIM6 on the silicon (LPTIM4's reduced set included): no
  letter drives them.
- LPTIM2's CSI/128 and HSI/8 capture sources: only the HSI/1024 was run.
- The STM32H562VGT6 (the 100-pin board): not run in this lane.
