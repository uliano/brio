# Timers (STM32H5)

This document is for a programmer who needs a timer on an STM32H5: a
PWM output, a complementary pair with dead time, a measured period or
interval, an event counter, a periodic interrupt, a one-shot pulse or a
quadrature encoder with its index. `brio/stm32h5/tim.hpp` drives the
fourteen timers of RM0481 ch. 43 to 47: `Tim<n>` is one instance, one
function per register fact; the tasks (`TimPwm`, `TimPairPwm`,
`TimPeriodMeter`, `TimIntervalMeter`, `TimEventCounter`,
`TimGatedCounter`, `TimPeriodicTick`, `TimOnePulse`, `TimEncoder`) are
ready-made shapes over it - a task being a type that sets a timer up for
one job and gives that job's verbs - the driver's functions -
(`setup()`, `duty()`, `interval()`).
The kernel's own time is the platform's (stm32h5/ticker.hpp, or the
LPTIM timebase of [lptim.md](lptim.md)).

The smallest use, a 10 kHz PWM on PA0 at the WeAct boards' 250 MHz, an
excerpt that assumes the board's clock is set:

```cpp
#include "board.hpp"
#include "stm32h5/tim.hpp"

constexpr board::Clock clock;
constexpr brio::PinSel wave{'A', 0, brio::PinFunction::af1};    // TIM2_CH1, DS14258 table 15
using Wave = brio::Tim<2>;
using Lamp = brio::TimPwm<Wave, 0, 999>;                        // CH1, 1000 steps

void lamp_setup() {
    Wave::init();                                               // bus clock on, block reset
    brio::TimPad<wave>::claim();
    (void)Lamp::setup(Wave::clock_hz(clock) / 1000u / 10'000u - 1u);   // prescaler 24
    Lamp::duty(250);                                            // a quarter
}
```

`setup()` answers `false` only for a configuration the timer refuses,
which this one is not. `PinSel`, `PinFunction` and the pad claim are the
port's ([port.md](port.md)). The channel argument counts from 0, in every
task and verb: 0 is the chapter's CH1, so `TimPwm<Wave, 1, 999>` would
drive CH2's pad.

**The prerequisite that decides correctness: the counter counts HCLK.**
With every bus prescaler at 1 and RCC_CFGR1.TIMPRE clear - what
stm32h5/clock.hpp's `Clock` leaves - a timer counts the core's rate, and
`clock_hz(clock)` is that number; `Tim<n>::clock_ok()` reads the silicon
to confirm. A period computed against a clock the program never set
runs at the wrong rate and nothing can see it. And not every timer of
the STM32H5 is the same timer: what an instance has - its counter width,
channels, break inputs, encoder - is in the reserve (the family's table
of what each part and instance has, `brio/stm32h5/device_tables.hpp`),
and a verb that names something the instance lacks answers false and
writes nothing.

## Documents of record

- RM0481 Rev 6: ch. 43 (TIM1/TIM8), 44 (TIM2..TIM5), 45 (TIM6/TIM7), 46
  (TIM12..TIM14), 47 (TIM15..TIM17); the interconnect tables 452..461,
  473, 476..481, 500..502, 512..517; 11.8.5 (RCC_CFGR1.TIMPRE), 11.8.40
  (RCC_CCIPR1.TIMICSEL).
- DS14258 Rev 6, tables 15 and 16 (the alternate functions).
- ES0565 Rev 9, revision X: 2.10.1 (bidirectional break with short
  pulses), 2.10.2 (TIM2/TIM5 ITR12, the USB SOF).
- For the STM32H523: DS14540 Rev 3, tables 14 and 15; ES0621 Rev 3,
  2.9.1 and 2.9.3 (ES0565's 2.10.1 and 2.10.2, word for word) and 2.9.2
  (below).
- The device headers (`TIM_TypeDef`, presence by `TIMn_BASE`).

## What the silicon does

Five kinds of timer, one register map:

| Kind | Instances on the H562 | Counter | Channels | Complementary | Slave / master | Break | Encoder, index, ETR | DMA |
|---|---|---|---|---|---|---|---|---|
| advanced (ch. 43) | TIM1, TIM8 | 16 | 6 (5, 6 internal, output only) | CH1N..CH4N | both, TRGO2 | two inputs, RCR 16 bits | yes | burst |
| general (ch. 44) | TIM2, TIM5 / TIM3, TIM4 | 32 / 16 | 4 | - | both | - | yes | burst |
| basic (ch. 45) | TIM6, TIM7 | 16 | 0 | - | master | - | - | update only |
| general (ch. 46) | TIM12 / TIM13, TIM14 | 16 | 2 / 1 | - | both / OC1 on ITR | - | - | none |
| general (ch. 47) | TIM15 / TIM16, TIM17 | 16 | 2 / 1 | CH1N | both / OC1 on ITR | one input, RCR 8 bits | - | burst |

The H523/533 and H543/553 have TIM1 to TIM8, TIM12 and TIM15 and none
of TIM13, TIM14, TIM16 and TIM17; the table is RM0481's and is refused
by name on the H503 and the H5Ex/H5Fx, whose manuals were not read
(`neg/tim_manual_unread.cpp`).

The inventory, each feature used or declined:

- **Time base** (PSC, ARR with ARPE, CR1's modes, UIFREMAP): used -
  `configure()` writes it and loads the shadows with EGR.UG.
- **Dithering** (CR1.DITHEN, new in this generation): used -
  `TimConfig::dithering`; the period and every compare then carry four
  fraction bits, spread over sixteen periods. On a 16-bit timer ARR and
  CCRx are 20 bits wide (44.5.15), the limit 0xFFFEF; on TIM2/5,
  0xFFFFFFEF.
- **Capture/compare** (CCMR1..3, CCER, CCR1..6, preload, fast, OCREF
  clear): used, channels 5/6 included; every output channel the driver
  configures has its compare preloaded (CCyPE set, so a new duty takes
  effect at the next update and cannot cut a pulse short), and
  `TimChannelConfig::preload = false` gives the unbuffered register.
- **Output modes** incl. retriggerable one-pulse, combined and asymmetric
  PWM, and the newer **pulse on compare** and **direction output** (codes
  1010/1011, channels 3 and 4 of the encoder timers): used, refused
  elsewhere; the pulse width is `pulse_generator()` (ECR.PW/PWPRSC).
- **Group channel 5** (CCR5.GC5C1..3, combined three-phase PWM): used -
  `group_with_channel5()`.
- **Slave controller** (SMS four bits, TS five bits: ITR0..ITR15, MSM,
  the SMS preload SMSPE/SMSPS): used - `slave()`, refusing a reserved
  ITR, an encoder mode on a timer without one, gated mode on TI1F_ED, and
  ITR12 on TIM2/TIM5 (ES0565 2.10.2).
- **Master outputs** (MMS four bits incl. the encoder clock, MMS2 on
  TIM1/8): used - `master()`, `master2()`.
- **Encoder** (quadrature x1/x2/x4, clock plus direction, directional
  clock) and its **index** on ETR (ECR: IE, IDIR, IBLK, FIDX, IPOS): used -
  `TimEncoder`, `index()`; the direction flag DIRF and the index flags
  IDXF/IERRF/TERRF with their enables.
- **External trigger** (ETP, ETPS, ETF, ECE; AF1.ETRSEL's multiplexer):
  used - `external_trigger()`, `external_trigger_select()` with the raw
  code of tables 457/481.
- **Input multiplexer** TISEL: used - `input_select()`, the raw code of
  the timer's table (`TimInput` names the codes the reference suite
  uses: TIM16's LSE and LSI, TIM15's LSE and the TIM2_CH1 pad; any other
  is the table's raw code); `tim_internal_capture_clocks()`
  opens TIMICSEL's HSI/1024, HSI/8 and CSI/128.
- **Break and dead time** (BDTR with both break inputs, their filters,
  polarities, bidirectional mode and disarm; DTR2's asymmetric dead time
  and its preload; AF1/AF2's break-input enables and polarities): used -
  `break_dead_time()`, `break_inputs()`, `disarm_break()`; DTR2 is
  written before BDTR because LOCK freezes it too. The comparator and PLAY
  break sources exist on the H543/H553 only - three on TIM1/TIM8, two on
  TIM15 (tables 458, 515) - and are refused elsewhere.
- **Hall-sensor XOR** (CR2.TI1S) and **six-step** commutation (CCPC,
  CCUS, COMG): used - `input_xor()`, `preload_control()`,
  `commutation_event()`.
- **DMA burst** (DCR with DBSS, DMAR): the timer's half is written -
  `dma_burst()`; the channel that serves it is the GPDMA's
  ([dma.md](dma.md)), which offers no engine paced by a timer yet ("Not
  covered yet").
- **OCREF clear from ETR** (SMCR.OCCS): used. AF2.OCRSEL's other
  sources are comparators, present on the H543/H553 alone (table 461),
  and no verb selects them ("Not covered yet"). On the STM32H523/H533,
  ES0621 2.9.2: in the combined PWM mode 1 and the two asymmetric PWM
  modes, ocref_clr may enable or disable the output unexpectedly, with
  no workaround; `output_channel()` answers false for
  `clear_on_ocref_clr` with any of those three modes on that class, and
  `output_mode()` answers false for those three modes while the
  channel's OCyCE is set.
- **TIM17_OR1** (the HSE/1 MHz input's RTCPRE gate): declined - born with
  its first user.

The header's opening comment states the seven facts that shape the
driver (the instances' differences, the status register cleared by
writing zero, the shadowed prescaler and auto-reload, the preloaded
compares, the counter on HCLK, the pad map nobody checks, the internal
links that let one timer measure another). On top of them, the
measurements below found: a timer reads a pad that its own AF does not
claim - another timer's ETR pad through ETRSEL, another timer's
channel-1 pad through TISEL - as long as the pad is in alternate mode,
while a GPIO output on the pad does not reach a timer input (as on the
STM32F4).

## Types and verbs

`brio/stm32h5/tim.hpp` is the reference: the vocabulary (`TimConfig`,
`TimChannelConfig`, `TimCaptureConfig`, `TimSlaveConfig`, `TimEtrConfig`,
`TimBreakDeadTime`, `TimBreakInputs`, `TimIndexConfig`,
`TimEncoderConfig`, the mode enums, `tim_itr(k)`,
`tim_trigger_index_for(slave, master)`, `tim_dead_time_code(ticks)`),
`Tim<n>` with its capability constants (`counter_bits`, `channels`,
`complementary_channels`, `has_encoder`, `break_comparator_inputs`,
...), `TimPad<sel>` and the tasks. Channels count from 0 everywhere (0
is CH1; on TIM1/TIM8, 4 and 5 are CH5 and CH6).

The configuring verbs (`init()`, `configure()`, the channel, slave,
master, break and multiplexer verbs, every task's `setup()`) are called
from setup in `main()` or from an active object's handler (an active
object is a brio task the kernel serves one event at a time), never
from an interrupt handler. `set_compare()` - and so a task's `duty()` -
is a load of CR1 and one store, legal from any context, except on
TIM1/TIM8's CH5, where it is a read-modify-write of CCR5 that keeps the
group bits and must not race `group_with_channel5()`; `set_count()`,
`flags()` and `clear_flags()` are single accesses. `isr(mask)` is the
interrupt handler's, with `vector_flags(irq)` on TIM1/TIM8, whose four
vectors split the flags (table 470).

## How to use it

A complementary pair with an asymmetric dead time, the falling edge's
three times the rising edge's (an excerpt from setup, at 250 MHz; pads
PA8 TIM1_CH1 and PA7 TIM1_CH1N, AF1):

```cpp
using Bridge = brio::TimPairPwm<brio::Tim<1>, 0, 999>;           // CH1 and CH1N
brio::Tim<1>::init();
brio::TimPad<brio::PinSel{'A', 8, brio::PinFunction::af1}>::claim(brio::PinSpeed::high);
brio::TimPad<brio::PinSel{'A', 7, brio::PinFunction::af1}>::claim(brio::PinSpeed::high);
// Prescaler 249: 1 MHz counts, 1000 a period, a 1 kHz PWM. The dead times
// count tDTS, four timer clocks with CKD /4: 125 ticks (2 us) rising,
// 375 falling, which the code rounds up to 376 (6.016 us).
if (Bridge::setup(249, brio::tim_dead_time_code(125), brio::tim_dead_time_code(375),
                  brio::TimClockDivision::div4)) {
    Bridge::duty(500);
}
```

A capture weighing the LSE against the core with no pad (an excerpt
from setup):

```cpp
using T = brio::Tim<16>;
using Lse = brio::TimIntervalMeter<T, 0>;                       // CH1
T::init();
// prescaler 0 (HCLK counts), input filter 0 (none), every eighth rising edge
const bool ok = T::input_select(0, brio::TimInput::tim16_lse) &&   // table 512, code 2
                Lse::setup(0, 0, brio::TimCapturePolarity::rising, brio::TimCapturePrescaler::every8);
// each interval: eight LSE periods in HCLK counts (61035 at 250 MHz)
```

A duty measured with no pad and no CPU: a master's OC1REF on TRGO, a
32-bit slave in gated mode on the ITR that reaches it (an excerpt; TIM2's
CH1 is already a PWM output with its compare loaded, as in the smallest
use):

```cpp
const bool ok = brio::Tim<2>::master(brio::TimMasterMode::oc1ref) &&
                brio::TimGatedCounter<brio::Tim<5>>::setup(brio::tim_itr(1));   // ITR1 of TIM5 is TIM2's TRGO
```

## Bench findings

On the STM32H562RGT6 at 250 MHz, release build, the suite
`test_stm32h5_tim` (a menu of single-letter tests over the console, `z`
running every letter) with letters a b c d e f g h o p: 17 runs, every
run `ALL: 43 pass, 0 fail`; on the STM32H562VGT6 3 runs, the same. With
letter p on the seven other timers too (below), `z` holds 64 verdicts
and ran ten times on each board, every run green. The figures below are
the STM32H562RGT6's.

- **Widths**: TIM2's counter holds 32 bits, TIM3's 16; TIM3's ARR holds 20
  bits (the dithering format, 44.5.15) whatever DITHEN says.
- **The LSE through TISEL**, TIM16 and TIM15 capturing the same crystal at
  the same time, 512 periods each: HCLK +63..+69 ppm against the LSE over
  15 runs, the two witnesses within 0..3 counts of 3.9 million of each
  other - a second witness for [clock.md](clock.md)'s rates (+60..+66 ppm
  for the crystal roots against the same LSE). The LSI read 32328..32336
  Hz. The witnesses' agreement is judged against twice the run's own
  spread of an eight-period interval plus a count: a fixed 5 counts failed
  once in ten runs, the witnesses 9 counts apart; in twenty runs on the
  two boards the spread was 21 to 38 counts (the bound 43 to 77) and the
  witnesses 0 or 1 count apart, 10 in one run.
- **A PWM read back through another timer's view of its pad** (TIM2 on
  PA0, TIM15's TI1 = TIM2_CH1): period 998 and width 248 counts for 1000
  and 250 - both short by the two timer clocks the slave controller's
  reset takes to cross TI1's resynchronizer (43.3.30's note on reset
  mode), on every run.
- **Internal triggers**: in a window of 1,000,000 cycles timed on the
  core (1000 TIM2 periods), TIM3 counted 1001 TIM2 updates, every run;
  the extra one is consistent with the update event that `configure()`
  raises (EGR.UG) before `master(update)` is written, which TIM2's
  trigger output carries in its reset-value master mode (MMS 000: "the
  UG bit ... is used as trigger output"). TIM5 gated by TIM2's OC1REF
  (high for the first 250 counts of each period) counted 250052..250057
  for 250000: TIM2 runs a little longer than the window - the loop's
  exit and the stopping store - and those 52 to 57 cycles are the start
  of a 1001st period, where OC1REF is high. The verdicts allow one
  update and 250 counts either way.
- **Dithering, exact**: over 1600 periods in PWM mode 2, a compare of
  300 + 0/16 gave 1,120,000 high counts and 300 + 5/16 gave 1,119,500 -
  five sixteenths of a count per period, found to the count in every run.
- **The encoder**: ten forward quadrature cycles of the timer's own forced
  outputs counted 40 (x4) and ten back returned home, DIR and DIRF
  following. A GPIO output on the same pads, AF nibble unchanged, moved
  the counter by nothing: a timer input sees a pad in alternate mode
  only. `output_channel()` disables a channel before it writes its mode,
  because CCxS is writable only with CCxE clear (43.6.7) and a channel
  still enabled as an input ignores the write - which this letter, which
  turns its inputs into forced outputs, depends on.
- **The index**: with the index on ETR (the TIM5_ETR pad, PA4, walked by
  its pull, read by TIM2 through ETRSEL code 11), the counter is reset at
  the transition INTO the AB state IPOS names (to 0 counting up), IDXF
  set; at any other state the step is counted. The index acts only on
  encoder transitions (43.3.25's figures): a level on ETR with the
  encoder at rest resets nothing.
- **Asymmetric dead time**, timestamped on both pads by EXTI handlers
  entered from a NOP: 500 cycles rising (DTG 125, tDTS = 4 cycles) and
  1504 falling (DTGF 0xCF, 376 ticks), exact in every run. A software
  break clears MOE and raises BIF.
- **One pulse**: fire() to the rising edge 2552 cycles (2500 counts, the
  counter's start, the fire() stores and the 27-cycle EXTI entry), width
  5000 cycles exactly, with the handler warmed first; a cold handler
  entered up to 8 cycles late on the first edge.
- **TIM6 at 10 kHz**: 1001 interrupts in 100 ms; the handler's body
  (`isr()` with its two timestamps) 22 cycles - DIER and SR loaded, SR
  stored. TIM4, TIM7, TIM8, TIM12, TIM13, TIM14 and TIM17 the same - 1001
  interrupts, 22 cycles - on both STM32H562 boards.

## Not covered yet

Driver gaps:

- The DMA requests and the burst engine's channel: the GPDMA driver
  ([dma.md](dma.md)) has no timer engine and no trigger input yet; both
  are born with the first transfer paced by a timer.
- TIM17_OR1 (the HSE/1 MHz input's gate): born with its first user.
- AF2.OCRSEL's comparator sources for OCREF clear (the H543/H553, table
  461): no verb, no such part on the bench.

Implemented, not bench-verified:

- The break inputs' comparator and PLAY sources (`break_inputs()` on the
  H543/H553): compiled on those headers, no such part on the bench.
- The break pads (BKIN, BKIN2) and the bidirectional break: no wire and
  no peer board for them; ES0565 2.10.1 says a pulse under two kernel
  clocks - a software break included - never reaches a bidirectional
  pad, so a measurement needs a pad and a second board.
- Centre-aligned counting, retriggerable one-pulse, combined and
  asymmetric PWM, pulse on compare, direction output, the Hall XOR,
  six-step commutation, the SMS preload, TRGO2 (`master2()`, an ADC
  trigger on TIM1 and TIM8; the ADC is measured on TIM2's compare instead,
  [adc.md](adc.md)): compiled on every header, no letter.
- TIM4, TIM7, TIM8, TIM12, TIM13, TIM14 and TIM17 beyond the periodic
  interrupt letter p runs on each: their other verbs are the same code
  over another base address, the reserve's rows read off the chapters.
- Capture of TIM12's and TIM15's internal clocks (HSI/1024, CSI/128):
  TIMICSEL is verified through LPTIM2 ([lptim.md](lptim.md)), not through
  the TIMs.
