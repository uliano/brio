# TIM (CH32V00x)

TIM1 and TIM2 of the CH32V003 and the CH32V006 are version 1 of ST's block, and
their driver and their document are the version's: **read
[../st/timer_v1.md](../st/timer_v1.md) first**, for what the silicon does, the
functions, the tasks, the examples and what a CH32 does otherwise ("On a CH32").
This page holds what the two parts decide around the block: what each timer has,
the pads, the vectors, the triggers and the DMA requests, TIM2's own dead time,
WCH's bits of CTLR1, TIM3, which is another block with a driver of its own, and
what was measured.

A program includes `ch32v00x/tim.hpp` and writes `Tim<1>`, `Tim<2>`, `Tim3`,
`TimPad<pad>` and the tasks. The kernel's time events need none of them: they run
on the STK ([platform.md](platform.md)). The smallest use, a 1 kHz PWM on TIM1's
channel 1:

```cpp
using Pwm = brio::TimPwm<brio::Tim<1>, 0, 999>;      // TIM1 CH1 on PD2
using Pad = brio::TimPad<brio::tim_default_pads::tim1_ch1>;

brio::Tim<1>::init();
Pad::claim();
(void)Pwm::setup(47);    // 48 MHz / 48 / 1000 = 1 kHz
Pwm::duty(250);          // a quarter, glitch-free (the compare is preloaded)
```

Three facts of this page decide whether it works. The clock task comes first
([clock.md](clock.md)): the 47 is 48 MHz's arithmetic, a count is an HCLK cycle
over the prescaler, and `tim_clock_hz(clock)` takes a static clock only. The pads
are columns: the default one is `tim_default_pads`, another is written by
`Tim<n>::remap(code)`. And TIM1's channel 3 has its complement on PD1 by default,
SWDIO's pad: a program that claims it loses the probe.

A handler is bound under the startup code's names, `tim1_up_handler`,
`tim1_cc_handler`, `tim1_trg_com_handler`, `tim1_brk_handler` and
`tim2_handler`, and calls `Tim<n>::isr()`.

## Documents of record

The CH32V00X reference manual V1.5 (11.2 and 11.3 for the structure and the
modes, 11.4 for TIM1's registers, 12.2.2 for what TIM2 lacks, 12.3.9 and 12.4.17
for TIM2's dead-time pairs, 13.2 and 13.4 for TIM3, table 8-2 for the DMA
channels), the CH32V003 reference manual V1.9 (10.4 and 11.2 for what that part
has not), the CH32V006 datasheet V2.0 (table 2-1-1 for the default pads).

Code: [brio/ch32v00x/tim.hpp](../../brio/ch32v00x/tim.hpp). Family fixture:
`test/family_ch32v00x/tim.cpp`, under `brio check ch32v00x`. Test suite:
`test_ch32_tim`, with no wire, which judges the reset values and the refusals,
the links between the two timers, their vectors, the bits of CTLR1 that
`configure()` keeps, and TIM3. The version's suite has no program here.

## What each timer has

| | TIM1 | TIM2 | TIM3 |
|---|---|---|---|
| on | both parts | both parts | the CH32V006 |
| design | version 1, advanced | version 1, general-purpose | another (chapter 13) |
| repetition counter, break unit | yes | - | - |
| complements | 3, under the break unit | the CH32V006's, two pairs with a dead time of their own; none on the CH32V003 | - |
| pads | nine | four, ETR on channel 1's | none |

- **A TIM2 pair costs two channels.** TIM2_DTCR makes channel 3's pad the
  complement of channel 1 and channel 4's that of channel 2, each pair with a
  dead time of 1 to 16 clocks and two polarities (12.3.9): `pair_dead_time(pair,
  {.ticks = ...})`, or `TimPairPwm<Tim<2>, ch, top>`, whose dead time counts
  those ticks and is refused past 16. TIM1's is the version's, with four ranges and a break. The
  CH32V003's TIM2 has no such register, and a `TimPairPwm` over it does not
  compile.
- **WCH's bits of CTLR1** (11.4.1): `capture_extras(level, overflow)` is CAPLVL,
  the captured level in bit 16 of the capture's register, which
  `captured_level(ch)` reads, and CAPOV, a capture after an overflow reads
  0xFFFF. `outputs_float_when_stopped(on)` is OE_MODE, the CH32V006's; on the
  CH32V003 the bit is reserved. `configure()` keeps all three.
- **The internal triggers** (table 11-2): TIM1's ITR1 is TIM2's trigger output,
  TIM2's ITR0 is TIM1's; TIM3 counts TIM1's alone (table 13-1).
- **The manuals disagree on the encoder's modes 1 and 2**: the CH32V00X's 11.4.3
  and the CH32V003's 10.4.3 give mode 1 the edges of TI2, while the driver's
  names give it TI1's, and no CH32 has been measured
  ([../st/timer_v1.md](../st/timer_v1.md), "On a CH32"). Mode 3 counts both.
- **The DMA requests** are wired to channels (table 8-2): TIM1's CH2 on channel
  3 and CH3 on 6, and TIM3's CH3 and CH4 on 1 and 4 among them
  ([dma.md](dma.md)).
- **The default pads on the CH32V006**: TIM1 CH1..4 on PD2, PA1, PC3,
  PC4, CH1N..3N on PD0, PA2, PD1 (SWDIO's pad), BKIN on PC2, ETR on
  PC5; TIM2 CH1/ETR on PD4, CH2..4 on PD3, PC0, PD7. The remap columns
  are AFIO's tables 7-8 and 7-9-1 (`Tim<n>::remap(code)`, the pads
  `afio_tim1_pads()`/`afio_tim2_pads()` name): TIM1's code 0100 puts CH4
  on PD1, the SWIO pad, and 0110 (CH2 PB0, CH3 PB1, CH4 PB2) keeps every
  TIM1 signal off the debug port - a signal is claimed only by its
  channel's enable.

**TIM3** is a 16-bit counter with no prescaler, four compare registers, no
capture, no pad and no interrupt. Its channel 1 and 2 matches are pulses inside
the chip, the ADC's triggers; its channel 3 and 4 matches are DMA requests; it
counts HCLK or TIM1's trigger. `Tim3::configure(Config)` takes the period, the
direction, the alignment and `clocked_by_tim1`; `enable()`, `count()`,
`set_compare()`, `compare_preload()` and `dma_request(ch, on)` are the rest.
**Its DMA request is one-shot** (measured on the CH32V006K8U6): a match serves
exactly one transfer after a reset of the block and never another - not the
compare rewritten, not CCxDE toggled, not CEN toggled, not the counter zeroed,
not the register read; only the RCC reset pulse re-arms it. TIM2's same request
paces a channel every period.

**`init()` comes before a second task on one timer.** A slave mode outlives every
verb that does not name it, `configure()` included: the reset on TI1 that a period
meter arms would reset the counter at each edge of the next task, whose intervals
would then all read zero.

## How to use it

A frequency measured with no wire: TIM1 publishing its update on TRGO, TIM2
counting it.

```cpp
brio::Tim<1>::init();
brio::Tim<2>::init();
(void)brio::Tim<1>::configure({.prescaler = 47, .period = 99});   // 10 kHz
(void)brio::Tim<1>::master(brio::TimMasterMode::update);
(void)brio::TimEventCounter<brio::Tim<2>>::setup(brio::TimTrigger::itr0);
brio::Tim<1>::enable(true);
// ... 100 ms later: Tim<2>::count() == 1000
```

## Bench findings

Taken with the family's own driver, which the version's has replaced, on the
CH32V006K8U6 at 48 MHz unless a line names the CH32V003F4P6; the captures on the
jumper PD2 to PD4.

- **The time base is exact**: TIM2 at 1 MHz against the STK, 100001
  counts in 100001 us; a TimPeriodicTick at 1 kHz delivers 199..200
  updates in 200 ms; an edge-aligned period is ATRLR + 1 counts (1000
  updates in a 100 ms window at 10 kHz), the repetition counter
  divides them by RPTCR + 1.
- **A centre-aligned period is 2 x ATRLR**: 1010 updates in 100 ms
  with ATRLR 99 at 1 MHz, two updates a period of 198 counts.
- **UDIS turns a UG into no update at all, the shadows included**
  (11.4.1): with UDIS stored after `configure()`'s own UG a time base
  asked for UDIS has its prescaler - 48.3 cycles a count for PSC 47 (ten
  runs); stored before it, the counter ran at the previous PSC (three
  runs of three).
- **A UG reinitializes a RUNNING counter only**: from 500, a UG gives 999 = ATRLR
  to a down counter that runs and leaves a stopped one at 500. With the start
  written by `configure()` the first underflow of a down counter comes 48116 to
  48162 cycles after `enable()`, a whole period of 48000 (ten runs); left to its
  UG it came after ONE count (180 cycles).
- **A stopped counter holds its outputs** (the note under OE_MODE, 11.4.1): a pad
  handed to TIM1's channel 2, forced high on a timer that had not run since its
  reset, was driven low until the counter started.
- **One timer measures another with no wire**: TIM2 counts TIM1's
  update on ITR0 (1000 in 100 ms), TIM1 counts TIM2's on ITR1 (500),
  and TIM2 gated by TIM1's OC1REF at 25% counts a quarter of a 10 ms
  window (54398 for 54464 after one wrap).
- **TIM3** counts TIM1's trigger in external clock mode 1 (1000 in
  100 ms) and HCLK undivided on CK_INT (24086 counts in 500 us); its
  channel 3 match reached DMA channel 1 with the sink holding the
  source - once, the one-shot request above, probed nine ways.
- **The captures, on the jumper**: TimPeriodMeter reads TIM1's 10 kHz
  PWM to the count at three duties (period 4799, widths 1199, 2399
  and 4319 for 1200, 2400 and 4320; about 202 captures in 20 ms);
  TimIntervalMeter reads seven intervals of exactly 4800 counts; a
  CHCVR read clears the channel's capture flag, which is what lets a
  poller wait on the flag and take the value in one verb.
- **One pulse, fired by software and captured**: 101 us for 100 asked after a 50
  us delay, the counter stopped by OPM: that driver's period was a count longer
  than the version's. A preloaded compare that has seen no update is zero in the
  shadow, and PWM mode 2 is then active from the first count, so the pulse runs
  from the trigger to the period (measured).
- **A compare channel paces DMA one item a match** (TIM1's CH2 request
  on channel 3 and CH3's on 6, table 8-2): the serial peer's edge lists -
  absolute compare values streamed into CHxCVR by a DmaTxEngine of
  32-bit beats, the channel in toggle mode, preload off - put 8N1 frames
  at 9600 on PB0 and PB1 that a second chip's USART received byte for
  byte, a cell stretched by 10 to 70 per cent, a 13-bit break ahead of a
  frame and breaks of 9 to 20 bits; one item a match and no CPU between
  edges, the list ended by a value half the counter away that the last
  edge's request moves and no match reaches.
- **The break, staged from the pad's own pull**: PC2 pulled down with
  BKP active-high leaves MOE set; pulled up, MOE drops by hardware and
  BIF rises - and stands, unclearable, while the input does; under
  AOE the outputs come back by themselves when the pad is pulled down
  again.

## Not covered yet

Driver gaps, each with its reason:

- **TIM3's matches as ADC triggers**: the ADC's page.
- **TIM3 on the version's driver**: its registers are not the version's, and it
  stays a small driver of its own.

Implemented but not bench-verified, each with what would measure it:

- **Everything, in this form**: no CH32 has run the version's driver, and the
  figures above are the family's earlier one's. This family has no program of the
  version's suite: its two timers cannot be the source, the meter and the counter
  at once.
- The complementary outputs and their dead time on both timers, the idle states,
  the polarities: two pads on a scope or a logic analyser.
- The external trigger and the external clock mode 2: a signal on PC5.
- The encoder, the DMA burst and the commutation event, which came with the
  version's driver: a rotating input, a DMA channel, a bridge.
- CAPLVL's level bit and CAPOV's overflow marker: a capture on the jumper PD2 to
  PD4, and a slow input for the overflow.
