# Timers (STM32H5)

This document is for a programmer who needs a timer on an STM32H5: a
PWM output, a complementary pair with dead time, a measured period or
interval, an event counter, a periodic interrupt, a one-shot pulse or a
quadrature encoder with its index. `brio/stm32h5/tim.hpp` drives the
fourteen timers of RM0481 ch. 43 to 47: `Tim<n>` is one instance, one
function per register fact; the tasks (`TimPwm`, `TimPairPwm`,
`TimPeriodMeter`, `TimIntervalMeter`, `TimEventCounter`,
`TimGatedCounter`, `TimPeriodicTick`, `TimOnePulse`, `TimEncoder`) are
ready-made shapes over it. The kernel's own time is the platform's
(stm32h5/ticker.hpp, or the LPTIM timebase of [lptim.md](lptim.md)).

The smallest use, a 10 kHz PWM on PA0 at the WeAct boards' 250 MHz, an
excerpt that assumes the board's clock is set:

```cpp
#include "board.hpp"
#include "stm32h5/tim.hpp"

constexpr board::Clock clock;
constexpr brio::PinSel wave{'A', 0, brio::PinFunction::af1};    // TIM2_CH1, DS14258 table 15
using Wave = brio::Tim<2>;
using Lamp = brio::TimPwm<Wave, 0, 999>;                        // 1000 steps

void lamp_setup() {
    Wave::init();                                               // bus clock on, block reset
    brio::TimPad<wave>::claim();
    (void)Lamp::setup(Wave::clock_hz(clock) / 1000u / 10'000u - 1u);   // prescaler 24
    Lamp::duty(250);                                            // a quarter
}
```

`setup()` answers `false` only for a configuration the timer refuses,
which this one is not.

**The prerequisite that decides correctness: the counter counts HCLK.**
With every bus prescaler at 1 and RCC_CFGR1.TIMPRE clear - what
stm32h5/clock.hpp's `Clock` leaves - a timer counts the core's rate, and
`clock_hz(clock)` is that number; `Tim<n>::clock_ok()` reads the silicon
to confirm. A period computed against a clock the program never set
runs at the wrong rate and nothing can see it. And every timer of the
STM32H5 is not the same timer: what an instance has is in the reserve,
and a verb that names something it lacks refuses (fact 1 of the header).

## Documents of record

- RM0481 Rev 6: ch. 43 (TIM1/TIM8), 44 (TIM2..TIM5), 45 (TIM6/TIM7), 46
  (TIM12..TIM14), 47 (TIM15..TIM17); the interconnect tables 452..461,
  473, 476..481, 500..502, 512..517; 11.8.20 (RCC_CFGR1.TIMPRE), 11.8.40
  (RCC_CCIPR1.TIMICSEL).
- DS14258 Rev 6, tables 15 and 16 (the alternate functions).
- ES0565 Rev 9, revision X: 2.10.1 (bidirectional break with short
  pulses), 2.10.2 (TIM2/TIM5 ITR12, the USB SOF).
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

The H523..H553 classes have TIM1..TIM8, TIM12 and TIM15; the table is
RM0481's and is refused by name on the H503 and the H5Ex/H5Fx, whose
manuals were not read (`neg/tim_manual_unread.cpp`).

The inventory, each feature used or declined:

- **Time base** (PSC, ARR with ARPE, CR1's modes, UIFREMAP): used -
  `configure()` writes it and loads the shadows with EGR.UG.
- **Dithering** (CR1.DITHEN, new in this generation): used -
  `TimConfig::dithering`; the period and every compare then carry four
  fraction bits, spread over sixteen periods. On a 16-bit timer ARR and
  CCRx are 20 bits wide (44.5.15), the limit 0xFFFEF; on TIM2/5,
  0xFFFFFFEF.
- **Capture/compare** (CCMR1..3, CCER, CCR1..6, preload, fast, OCREF
  clear): used, channels 5/6 included; preloaded by default (fact 4).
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
  the timer's table (`TimInput` names the suite's: TIM16's LSE and LSI,
  TIM15's LSE and the TIM2_CH1 pad); `tim_internal_capture_clocks()`
  opens TIMICSEL's HSI/1024, HSI/8 and CSI/128.
- **Break and dead time** (BDTR with both break inputs, their filters,
  polarities, bidirectional mode and disarm; DTR2's asymmetric dead time
  and its preload; AF1/AF2's break-input enables and polarities): used -
  `break_dead_time()`, `break_inputs()`, `disarm_break()`; DTR2 is
  written before BDTR because LOCK freezes it too. The comparator and PLAY
  break sources exist on the H543/H553 only and are refused elsewhere.
- **Hall-sensor XOR** (CR2.TI1S) and **six-step** commutation (CCPC,
  CCUS, COMG): used - `input_xor()`, `preload_control()`,
  `commutation_event()`.
- **DMA burst** (DCR with DBSS, DMAR): the timer's half is written -
  `dma_burst()`; the channel that serves it is the GPDMA's, not yet in
  this stratum.
- **OCREF clear from ETR** (SMCR.OCCS): used; AF2.OCRSEL's sources are
  comparators the H562 has not got, so no verb selects them.
- **TIM17_OR1** (the HSE/1 MHz input's RTCPRE gate): declined - born with
  its first user.

Facts that shape the driver are the header's seven; on top of them, the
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
`complementary_channels`, `has_encoder`, ...), `TimPad<sel>` and the
tasks. Configuring verbs are setup's; `set_compare()`, `set_count()`,
`flags()`, `clear_flags()` single accesses; `isr(mask)` the handler's,
with `vector_flags(irq)` on TIM1/TIM8, whose four vectors split the flags
(table 470).

## How to use it

A complementary pair with an asymmetric dead time, the falling edge's
three times the rising edge's (an excerpt; pads PA8 TIM1_CH1 and PA7
TIM1_CH1N, AF1):

```cpp
using Bridge = brio::TimPairPwm<brio::Tim<1>, 0, 999>;
brio::Tim<1>::init();
brio::TimPad<brio::PinSel{'A', 8, brio::PinFunction::af1}>::claim(brio::PinSpeed::high);
brio::TimPad<brio::PinSel{'A', 7, brio::PinFunction::af1}>::claim(brio::PinSpeed::high);
// tDTS = 4 timer clocks (CKD /4): 125 ticks rising, 375 falling (rounded up to 376)
(void)Bridge::setup(249, brio::tim_dead_time_code(125), brio::tim_dead_time_code(375),
                    brio::TimClockDivision::div4);
Bridge::duty(500);
```

A capture weighing the LSE against the core with no pad (an excerpt):

```cpp
using T = brio::Tim<16>;
using Lse = brio::TimIntervalMeter<T, 0>;
T::init();
(void)T::input_select(0, brio::TimInput::tim16_lse);           // table 512, code 2
(void)Lse::setup(0, 0, brio::TimCapturePolarity::rising, brio::TimCapturePrescaler::every8);
// each interval: eight LSE periods in HCLK counts (61035 at 250 MHz)
```

A duty measured with no pad and no CPU: a master's OC1REF on TRGO, a
32-bit slave in gated mode on the ITR that reaches it (an excerpt):

```cpp
(void)brio::Tim<2>::master(brio::TimMasterMode::oc1ref);
(void)brio::TimGatedCounter<brio::Tim<5>>::setup(brio::tim_itr(1));   // ITR1 of TIM5 is TIM2's TRGO
```

## Bench findings

On the STM32H562RGT6 at 250 MHz, release build, `test_stm32h5_tim`
letters a b c d e f g h o p, 15 runs with the final image, every run
`ALL: 43 pass, 0 fail` (and every letter in earlier runs while it was
brought up).

- **Widths**: TIM2's counter holds 32 bits, TIM3's 16; TIM3's ARR holds 20
  bits (the dithering format, 44.5.15) whatever DITHEN says.
- **The LSE through TISEL**, TIM16 and TIM15 capturing the same crystal at
  the same time, 512 periods each: HCLK +63..+69 ppm against the LSE over
  15 runs, the two witnesses within 0..3 counts of 3.9 million of each
  other - a second witness for [clock.md](clock.md)'s rates (+60..+66 ppm
  for the crystal roots against the same LSE). The LSI read 32328..32336
  Hz.
- **A PWM read back through another timer's view of its pad** (TIM2 on
  PA0, TIM15's TI1 = TIM2_CH1): period 998 and width 248 counts for 1000
  and 250 - both short by the two timer clocks the slave controller's
  reset takes to cross TI1's resynchronizer (43.3.30's note on reset
  mode), on every run.
- **Internal triggers**: TIM3 counted 1001 TIM2 updates in a window of
  1000 periods; TIM5 gated by TIM2's OC1REF counted 250052..250057 for
  250000.
- **Dithering, exact**: over 1600 periods in PWM mode 2, a compare of
  300 + 0/16 gave 1,120,000 high counts and 300 + 5/16 gave 1,119,500 -
  five sixteenths of a count per period, found to the count in every run.
- **The encoder**: ten forward quadrature cycles of the timer's own forced
  outputs counted 40 (x4) and ten back returned home, DIR and DIRF
  following. A GPIO output on the same pads, AF nibble unchanged, moved
  the counter by nothing: a timer input sees a pad in alternate mode
  only. The driver bug this letter found - `output_channel()` writing a
  channel's mode while it was still enabled as an input, which the
  silicon ignores (CCxS is writable only with CCxE clear, 43.6.7) - is
  fixed: the channel is disabled first.
- **The index**: with the index on ETR (the TIM5_ETR pad, PA4, walked by
  its pull, read by TIM2 through ETRSEL code 11), the counter is reset at
  the transition INTO the AB state IPOS names (to 0 counting up), IDXF
  set; at any other state the step is counted. An index level with the
  encoder at rest resets nothing (an earlier form of the letter, the LSE
  on ETR with no motion, reset the counter in 3 of 12 tries, only when a
  pad glitch made a transition): the index acts on encoder transitions
  (43.3.25's figures).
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
  stored.

## Not covered yet

Driver gaps:

- The DMA requests and the burst engine's channel: the GPDMA chapter, the
  next phase of this stratum.
- TIM17_OR1 (the HSE/1 MHz input's gate): born with its first user.
- The ADC triggers (TRGO2 and the compare channels as ADC triggers): born
  with the ADC driver.
- The break inputs' comparator and PLAY sources: the H543/H553 only, no
  such part on the desk.

Implemented, not bench-verified:

- The break pads (BKIN, BKIN2) and the bidirectional break: no wire on
  the desk tonight; ES0565 2.10.1 says a pulse under two kernel clocks -
  a software break included - never reaches a bidirectional pad, so a
  measurement needs a pad and a second board.
- Centre-aligned counting, retriggerable one-pulse, combined and
  asymmetric PWM, pulse on compare, direction output, the Hall XOR,
  six-step commutation, the SMS preload, TRGO2: compiled on every header,
  no letter.
- TIM4, TIM7, TIM8, TIM12, TIM13, TIM14 and TIM17 on the silicon: their
  verbs are the same code over another base address, the reserve's rows
  read off the chapters; no letter drives them.
- The STM32H562VGT6 (the 100-pin board): not run in this lane.
- Capture of TIM12's and TIM15's internal clocks (HSI/1024, CSI/128):
  TIMICSEL is verified through LPTIM2 ([lptim.md](lptim.md)), not through
  the TIMs.
