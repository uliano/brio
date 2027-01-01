# Timers (STM32H5)

The STM32H5's timers are version 2 of ST's block, and their driver and their
document are the version's: **read [../st/timer_v1.md](../st/timer_v1.md)
first**, for what the silicon does, the functions, the tasks and the examples.
This page holds what the STM32H5 decides around the block: which timers a part
has and what each is, the clock they count, what is behind the internal
triggers and the input codes, the errata, and what was measured.

A program includes `stm32h5/tim.hpp` and writes `Tim<n>`, `TimPad<sel>` and
the tasks. Two facts of this page decide whether it works. The counter counts
HCLK: with every bus prescaler at 1 and RCC_CFGR1.TIMPRE clear, what
stm32h5/clock.hpp's `Clock` leaves, `clock_hz(clock)` is the core's rate, and
`Tim<n>::clock_ok()` reads the silicon to confirm. And the pads are named with
the alternate function numbers of the data sheet, which nothing in the code
can check.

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
- The device headers (presence by `TIMn_BASE`).

Code: `stm32h5/tim.hpp`, the family's table of facts and the names, over
`stm32h5/device_tables.hpp`. Family fixture: `test/family_stm32h5/tim.cpp` and
the units that must not compile, under `brio check stm32h5`. Test suite: the
version's, `test_st_timer_v1`, which passes on the STM32H562RGT6.

## The instances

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

TIM1 and TIM8 have four vectors each - break, update, trigger and
commutation, capture and compare - and every other timer one, shared with
nothing. Their handlers give `isr()` the flags of their own line
(`vector_flags(irq)`).

TIM12, TIM13 and TIM14 raise no DMA request, TIM15's second channel none of
its own, and TIM6 and TIM7 the update's alone. A burst names the request that
starts it (`TimBurstSource`), a field this family has.

## What is behind the inputs

- **The internal triggers** are tables 456, 480, 502 and 514:
  `tim_internal_trigger(slave, k)` says which timer is behind ITRk, and
  `tim_trigger_index_for(slave, master)` the trigger code of a link, 0xFF for
  none. TIM13, 14, 16 and 17 have no trigger output: what a slave sees of them
  is their channel 1. ITR12 on TIM2 and TIM5, the USB start of frame, is
  refused (ES0565 2.10.2).
- **The input multiplexer** (`input_select()`) takes the raw code of the
  timer's table, and `TimInput` names some: TIM16's LSE and LSI, TIM15's LSE
  and the channel-1 pads of TIM2, TIM3 and TIM4.
  `tim_internal_capture_clocks()` opens the divided HSI and CSI behind
  RCC_CCIPR1.TIMICSEL.
- **ETR's sources** (`external_trigger_select()`) are the codes of tables 457
  and 481; `TimEtrSource` names TIM2's LSE and the TIM5_ETR pad.
- **The breaks' comparators** exist on the STM32H543 and STM32H553 alone,
  three on TIM1 and TIM8 and two on TIM15 (tables 458, 515), and are refused
  elsewhere.

A timer reads a pad that its own alternate function does not claim - another
timer's ETR pad through ETRSEL, another's channel-1 pad through TISEL - as long
as the pad is in alternate mode, while a GPIO output on the pad does not reach
a timer input.

## The errata

- **A break pulse shorter than two timer clocks**, a software break among
  them, is not reflected on a bidirectional break pad (ES0565 2.10.1, ES0621
  2.9.1). No workaround; the sheet's mitigation is the break interrupt, the
  core forcing the pad.
- **The USB start of frame on ITR12** of TIM2 and TIM5 may not be properly
  synchronized (2.10.2, 2.9.3): `slave()` refuses it. The way round is a wire
  from PA8 to the ETR pad.
- **OCREF_CLR in the combined PWM mode 1 and the asymmetric modes** may switch
  the output unexpectedly on the STM32H523 and STM32H533 (ES0621 2.9.2, no
  workaround): there `output_channel()` refuses `clear_on_ocref_clr` with those
  modes, and `output_mode()` refuses them on a channel that has it.

## Bench findings

Taken with the family's own driver, which the version's has replaced, on the
STM32H562RGT6 at 250 MHz, release build: 17 runs, and 3 on the STM32H562VGT6,
every verdict green.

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
  only.
- **The index**: with the index on ETR (the TIM5_ETR pad, PA4, walked by
  its pull, read by TIM2 through ETRSEL code 11), the counter is reset at
  the transition INTO the AB state IPOS names (to 0 counting up), IDXF
  set; at any other state the step is counted. With the encoder at rest
  an index acts in that one state alone
  ([../st/timer_v1.md](../st/timer_v1.md), "Bench findings").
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

The driver's own gaps are on the version's page
([../st/timer_v1.md](../st/timer_v1.md), "Not covered yet"). This family's:

Driver gaps:

- The DMA requests and the burst engine's channel: the GPDMA driver
  ([dma.md](dma.md)) has no timer engine and no trigger input yet; both
  are born with the first transfer paced by a timer.
- TIM17_OR1 (the HSE/1 MHz input's gate): born with its first user.
- AF2.OCRSEL's comparator sources for OCREF clear (the H543/H553, table
  461): no verb, no such part on the bench.

Implemented, not bench-verified:

- The version's driver and its suite, on any STM32H5: three jumpers on an
  STM32H562 would run it (the application's opening comment).
- The break inputs' comparator and PLAY sources (`break_inputs()` on the
  H543/H553): compiled on those headers, no such part on the bench.
- The break pads and the bidirectional break: ES0565 2.10.1 says a pulse under
  two kernel clocks never reaches a bidirectional pad, so a measurement needs a
  pad and a second board.
- Capture of TIM12's and TIM15's internal clocks (HSI/1024, CSI/128):
  TIMICSEL is verified through LPTIM2 ([lptim.md](lptim.md)), not through
  the TIMs.
