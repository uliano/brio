# Timers (STM32G0)

The STM32G0's timers are version 3 of ST's block, and their driver and their
document are the version's: **read [../st/timer_v1.md](../st/timer_v1.md)
first**, for what the silicon does, the functions, the tasks and the examples.
This page holds what the STM32G0 decides around the block: which timers a part
has and what each is, the clock they count, the vectors they share, what is
behind the internal triggers and the input codes, the DMA requests, the errata,
and what was measured on each chip.

A program includes `stm32g0/tim.hpp` and writes `Tim<n>`, `TimPad<sel>` and
the tasks. The kernel's time events run on SysTick or the low-power timer
([platform.md](platform.md), [lptim.md](lptim.md)). Two facts of this page
decide whether a program works: several timers share a vector with another
block, so a handler calls the body of each; and the pads are named with the
alternate function numbers of the data sheet, which nothing in the code can
check. The timers take a static clock.

## Documents of record

RM0444 Rev 6 - TIM1 ch. 21, TIM2/TIM3/TIM4 ch. 22,
TIM6/TIM7 ch. 23, TIM14 ch. 24, TIM15/TIM16/TIM17 ch. 25, the timer
clock 5.2.13, the interrupt table 12.3 (table 61); DS13560 Rev 5 table 7
(the timer feature comparison) and tables 13..24 (the AF numbers of the
channel pads); errata ES0548 Rev 3 items 2.7.1..2.7.3, read on the bench
chip's revision Z column.

Code: `stm32g0/tim.hpp`, the family's table of facts and the names, over
`stm32g0/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32g0/tim.cpp` and the units that must
not compile, under `brio check stm32g0`. Test suite: the version's,
`test_st_timer_v1`, which no STM32G0 has run.

## The instances

What a timer has is the documents' (DS13560 table 7 and each chapter's main
features), for the device header has one struct for all ten:

| | counter | channels | complementary | slave | master TRGO | BDTR/RCR | up/down + centre | TISEL |
|---|---|---|---|---|---|---|---|---|
| TIM1 | 16-bit | 6 (5 and 6 have no pad and no capture) | 3 | yes | yes | yes | yes | yes |
| TIM2 | **32-bit** | 4 | - | yes | yes | - | yes | yes |
| TIM3, TIM4 | 16-bit | 4 | - | yes | yes | - | yes | yes |
| TIM6, TIM7 | 16-bit | - | - | - | yes | - | - | - |
| TIM14 | 16-bit | 1 | - | - | - | - | - | yes |
| TIM15 | 16-bit | 2 | 1 | yes | yes | yes | - | yes |
| TIM16, TIM17 | 16-bit | 1 | 1 | - | - | yes | - | yes |

Which of them a part bonds IS the header's, three ways over (`TIMn_BASE`,
the RCC enable/reset masks, the IRQn enumerators): the G0B1/G0C1 has all
ten, the G071 class all but TIM4, the G031 class TIM1, TIM2, TIM3,
TIM14, TIM16 and TIM17 - and the x0 value line has no TIM2 at all
(the G0B0 keeps TIM4, the G070 and G050 have the basic timers and TIM15,
the G030 the G031's set less TIM2). The vectors follow what shares them:
TIM3's is `TIM3_TIM4_IRQn` where there is a TIM4, TIM6's is
`TIM6_DAC_LPTIM1_IRQn` where there is a DAC or an LPTIM and `TIM6_IRQn`
where there is neither, TIM16's is `TIM16_FDCAN_IT0_IRQn` where there is
an FDCAN. A program binds the names of `stm32g0/device_tables.hpp`
(`BRIO_STM32G0_TIM3_HANDLER` and its siblings), which are whichever vector the
part has.

TIM1 has the second break and a repetition counter of 16 bits, TIM15, TIM16 and
TIM17 one of 8 (21.4.15, 25.5.13); TIM1 to TIM4 have the encoder.

**Shared vectors are the rule** (table 61): TIM3 shares its line with
TIM4 on the G0B1 class, TIM6 with the DAC and LPTIM1, TIM7 with LPTIM2,
TIM16 and TIM17 with the two FDCAN interrupt lines - and TIM1 alone has
TWO vectors, its capture/compare events reporting separately from its
update, trigger, commutation and break. A handler is therefore a
dispatcher: it calls one `isr()` body per owner and each answers only
for the flags its own DIER enabled.

**The timer clock is PCLK here.** TIMPCLK is PCLK when the APB prescaler
is 1 and twice PCLK otherwise (5.2.13); `stm32g0/clock.hpp`'s `Clock<>`
pins that prescaler at 1, so TIMPCLK == `pclk_hz` == `hz` and
`tim_clock_hz(clock)` is that one number. `Tim<n>::clock_ok()` asks the
silicon whether the assumption still holds.

**The input multiplexer is what makes a capture measurable with no pad.**
Each `TIMx_TISEL` selects the source of TIy: code 0 is always the
channel's own pad, and above that the choice is per timer - TIM16
reaches LSI, LSE and the RTC wake-up (25.6.18), TIM17 HSI48/256, HSE/32
and the MCOs, TIM14 the RTC clock, HSE/32 and the MCOs, TIM1/2/3/4 the
comparator outputs, and TIM15's TI2 the capture signals of TIM2 and
TIM3. The driver exposes the raw code and names no source: the
vocabulary of what code 1 means belongs to the peripheral that owns the
signal, and half of these have no driver in this stratum yet.

**Errata.** All three TIM items of ES0548 Rev 3 apply to revision Z.
2.7.1 (a one-pulse trigger lost in master-slave reset + trigger with MSM
set) has no workaround, and the sheet advises keeping MSM reset unless
cycle-level synchronization is mandatory, which is this driver's
default - `TimSlaveConfig::master_slave` is false, and a caller that
sets it is told what it costs. 2.7.2 (a consecutive compare event
missed) has no workaround and is STAGED at the bench, see below. 2.7.3
(output compare clear with an external counter reset) is reachable
through `TimChannelConfig::clear_on_ocref_clr`, and the obligation is
stated on the verb.

## What is behind the inputs

- **The internal triggers** are tables 119, 123 and 130, ITR0 to ITR3:
  `tim_internal_trigger(slave, k)` says which timer is behind each, and
  `tim_trigger_index_for(slave, master)` the index of a link, 0xFF for none,
  which `tim_itr()` turns into the trigger code. TIM4 is behind none. TIM14,
  TIM16 and TIM17 have no trigger output: what a slave sees of them is their
  channel 1 (`tim_internal_trigger_is_oc1()`).
- **ETR's sources** (`external_trigger_select()`, the raw code): TIM2 takes
  its pad, COMP1, COMP2 and LSE, and on the G0B1 and G0C1 MCO, MCO2 and COMP3
  (codes 4 to 6, 22.4.25); TIM3 and TIM4 the pad and the comparators only.
  Measured: MCO = HSI16/64 into TIM2 in external clock mode 2 is a 250 kHz
  counter with no pad, within HSI16's 1 % of the crystal, and MCO = HSI16/8
  into it a 2 MHz counter that runs only while the part is awake
  ([clock.md](clock.md), [platform.md](platform.md)); TIM3 on code 4 counts
  nothing.

## Bench findings

Taken with the family's own driver, which the version's has replaced, on the
STM32G0B1RE, with no wire on the board. Four techniques carry it - a timer
counting a timer over an ITR link, a pad read while a peripheral drives it,
a capture fed from LSI through TISEL, and a capture pad walked by its own
pull.

**The time base is exact.** A free-running 32-bit TIM2 counted 640115
ticks in 640176 CPU cycles (10 ms) - tick for tick, and past sixteen
bits, which only TIM2 can do. PSC = 63 gave 10002 counts where 10002
were due, so the divisor is PSC + 1 exactly. An edge-aligned period
measured 1000.0 counter ticks for ARR = 999 (below).

**The shadow registers, both of them, are measurable.** A new
prescaler written under a running counter changed NOTHING - 1002 counts
in the millisecond after the write, against 1 in the millisecond after
`EGR.UG` loaded the shadow. With ARPE set, ARR moved from 20000 to 100
left the counter free to walk past 101 until the update, after which it
topped out at exactly 100.

**`CR1.URS` keeps a SOFTWARE update out of the flag**: `EGR.UG` with URS
set raised no UIF, and with URS clear it did.

**PWM read back through its own pad.** LD4 on PA5 at 64 kHz, sampled
60000 times through GPIOA's IDR: duties asked 0 / 250 / 500 / 750 / 1000
per mille read back 0 / 250 / 499 / 750 / 1000. **A sampling loop must
not branch on what it reads**: a branch makes the loop's own duration
depend on the sampled state and the slower state is then counted fewer
times, which reads a 50 % complementary pair as 566 and 383 per mille.
Shifted-and-added, the same pair reads 469 and 467.

**An EXTI line sees a pad a PERIPHERAL is driving.** Line 5 counted 200
rising edges of TIM2's waveform in 200002 us - one every 1000 us, the
frequency TIMPCLK / (PSC + 1) / (ARR + 1) predicts - with PA5 in
alternate-function mode. 7.3.12's live input buffer holds for AF mode too.

**One timer counts another, exactly.** TIM2 publishing its update on
TRGO and TIM3 clocked from ITR1 counted 6400 updates in 6400156 CPU
cycles: **1000 cycles per update where ARR + 1 = 1000**, with no pad, no
wire and no interrupt.

**A duty cycle measured inside the chip.** With TRGO = OC1REF the
trigger IS the waveform, and TIM3 in gated mode counts only its high
time: duties asked 250 / 500 / 750 per mille came back 250 / 500 / 749 -
the same numbers the pad's own sampling gives, from a mechanism that
shares nothing with it. **OC1REF exists whether or not CCER lets it
reach a pad**, but the channel has to be a waveform generator first: a
frozen channel publishes a constant, the gate never opens and the count
comes back zero.

**A capture that needs no pad anywhere.** TIM16 with TI1SEL = LSI captured
sixteen consecutive intervals of 1964 ticks (1963..1966), which puts **LSI
at 32586 Hz** - inside DS13560 table 46's 29.5..34 kHz and within 0.2 % of
the 32536 Hz measured through the watchdog, two instruments sharing no
mechanism. The capture prescaler multiplied the interval exactly (3931 /
7861 / 15719 ticks for /2, /4, /8 against 3928 / 7856 / 15712 due), `CCyOF`
marked a capture that landed on an unread one, and an input filter of 15
(eight samples at fDTS/32) left the interval unchanged at 1964 ticks - a
filter delays both edges alike.

**A polling capture loop must have the console DRAINED first.** A
transmit interrupt walking through the loop makes it miss an edge, and a
missed edge reads as an interval that is a MULTIPLE of the true one:
undrained, that window reports means of 11514 and 6536 ticks where 3928
and 1964 are due. `CCyOF`, read out with each capture, tells a run that
did miss.

**PWM input mode**, on a TIM3_CH1 pad walked by its own pull (a capture
channel does not drive its pad, and PUPDR still does): captured period
1012 ticks and width 305 ticks against 1010 us and 305 us on the cycle
stopwatch. **The counter is reset ON the rising edge and the capture is
taken AT it, so a period reads as its own tick count and not one less** -
the opposite of the SAM C21's TC capture, which clears and latches
together and always reads one short.

**The complementary pair and its dead time.** 60000 paired samples of
ONE IDR read: CH1 high 469 per mille, CH1N 467, **both high ZERO times**,
neither high 3840 (64 per mille). The two duties sum to 936 per mille
where 936 is 1000 less twice a 2 us dead time in a 62.5 us period, which
puts the **measured dead time at 2000 ns against the 2000 ns DTG = 128
asks for**. The dead time is counted in tDTS - the UNDIVIDED timer clock
over CKD - so it does not move with the prescaler.

**MOE, the break and AOE.** Clearing MOE took both outputs away at once
(0 of 20000 samples high on either pad; with OSSR clear the pads go back
to the GPIO and rest on their pulls), and raising it handed them back.
`EGR.BG` raised BIF and cleared MOE with no pad and no BKE. **The break
INPUT on a pad works out of the box**: `TIM1_AF1` comes up with BKINE
set, so PA6 at AF2 is already wired into the break logic, and with BKP
clear (active low) a pull-down on it raised BIF and cleared MOE. With AOE
set the silicon raised MOE again by itself at the next update.

**The repetition counter** divided the update event by RCR + 1: 801
updates in 50 ms at RCR 0 against 201 at RCR 3.

**Two timers on one vector, and one timer on two.** TIM3 at 1 kHz and
TIM4 at 2 kHz on the shared line gave 100 and 200 updates in 100 ms,
each answered by its own ISR body and neither consuming the other's
flags. TIM1 at 1 kHz gave 50 calls on the BRK/UP/TRG/COM vector and 49
on the CC vector in 50 ms. **A timer flag stands with its interrupt
masked** and is readable by a poller - where this same family's EXTI
keeps no pending bit for a masked line at all (exti.md).

**`TIMx_SR` really is rc_w0.** `EGR.UG` plus `EGR.CC1G` left SR = 0x3,
and a store of `~UIF` left 0x2: one flag goes and its neighbour stays,
with no read-modify-write to lose an arrival.

**A CENTRE-ALIGNED PERIOD IS 2 x ARR.** Counting the waveform's own rising
edges gave 12800 periods in 12800151 cycles edge-aligned (**1000.0 ticks
where ARR + 1 = 1000**) and 6406 periods in 12800139 cycles centre-aligned
(**1998.1 ticks where 2 x ARR = 1998 and 2 x (ARR + 1) = 2000**), so the
measurement tells the two candidate formulas apart - its own resolution,
derived from one edge of count and the reads around the window, is 3 tenths
of a tick edge-aligned and 5 centre-aligned, where the two formulas are 20
apart - and 21.3.2's sequence, from 0 up to ARR - 1 and from ARR down to 1,
is right. The three CMS codes differ only in WHEN the compare flag rises:
100 flags in 100 ms counting up, 200 counting both.

**`MeterSampler` in a real kernel, over `util/meter_sampler.hpp` exactly
as written.** TIM16 capturing LSI through its interrupt for
one second: **32535 capture interrupts, 9 samples published, 9 received**,
values 1964..1966 ticks, the latch's `missed()` 32524 and one reading
left fresh. **published + missed + leftover = 32534 = the number of
stores** exactly - a latch discards, and says exactly how much. (The
stores are one fewer than the captures: the first edge has no previous
one to measure an interval from.)

**ES0548 2.7.2 did NOT reproduce** (whether an erratum reproduces is a
fact about one die). Staged eight times with the
prescaler at its maximum so one counter tick is 1.024 ms: a match at
CNT = CCR = ARR, then CCR moved to 0 inside that tick so the wrap makes a
second match in the very next counter cycle. The first match fired eight
times, the counter wrapped eight times, and **the second match raised its
flag and toggled its output all eight times** - with a control (CCR = 0
set well in advance) proving the instrument sensitive on both halves.
The erratum stands unrefuted rather than disproved: its own description
is of a REPEATING pattern driven at the counter's rate, where this staging
drives it once per period from software. 2.7.1 and 2.7.3 are named with
their reasons and not staged - 2.7.1 needs a trigger placed exactly at
CNT = ARR of a cascaded master, 2.7.3 needs an ocref_clr source (ETR or a
comparator) this stratum has neither a wire nor a driver for.

**Tasks and modes** (ten runs of ten):

- `TimPeriodicTick` on TIM14 at 1 kHz (PSC 63, ARR 999): 100 update
  interrupts in 100 kernel ticks, and `stop()` stops them.
- **`TimOnePulse`** writes its compare unbuffered and sets ARR to
  `delay + width - 1`, both of which a measurement asked for: with the
  compare preloaded the shadow still held 0 and the first `fire()` rose at
  once, and with ARR at `delay + width` a 100-count width came out 101. On
  PA6 at 10 us a count, 500 us of delay and 1000 us of width, the pulse
  rises 500 us after `fire()` and is high 999 us (a polling turn is 84
  cycles); armed on TIM2's update over ITR1 it rises 1501 us after TIM2
  starts (TIM2's 1000 us, then the delay) with the same width, and both
  counters stop themselves.
- **Capture on BOTH edges** (CCyP = CCyNP = 1): five pull-walks of PA6
  are ten captures, where rising and falling take five each.
- **UIFREMAP** copies UIF into CNT bit 31: 0 before the update of a
  one-pulse TIM3, 1 after it, 0 once UIF is cleared - and `count()`
  masks it away.
- **OSSI and OSSR** on TIM1's pair, both pads pulled UP: with MOE clear
  OSSI 0 releases both pads (2000 of 2000 reads high) and OSSI 1 drives
  them to their idle level 0 (none high); with MOE set and only CH1
  enabled, OSSR 0 releases CH1N and OSSR 1 drives it inactive while CH1
  keeps running (21.4.20, table 120).
- **`BDTR.LOCK`'s three levels**, each undone by the peripheral reset:
  every level keeps DTG at its locked 10 against a write of 20 and keeps
  LOCK itself against a write of 0; level 1 still lets OSSI move, level
  2 freezes it, and only level 3 freezes the channel's output mode
  (`lock_level()`, `dead_time_code()`, `off_state_idle()`,
  `output_mode()` read them back).

## The DMA requests a timer publishes

`TIMx_DIER`'s `UDE`, `TDE` and `CCxDE` bits are what makes a timer ASSERT
a DMA request; the NUMBER a channel has to listen for is RM0444 table
55's, and `Tim<n>` publishes it - `dma_update_request()`,
`dma_compare_request(ch)`, `dma_trigger_request()`, with
`ccr_address(ch)` for the register a stream writes into or reads out of.
The numbers live here and not in `stm32g0/device_tables.hpp` because no
device header of this pack declares one (the `DMAMUX_REQ_*` spellings are
ST's HAL/LL), and because of the rule this stratum keeps for
TISEL and for the EXTI's lines above 15: a fabric driver owns the fabric,
a peripheral owns its own vocabulary. **TIM14 has no DMA request of any
kind** (DS13560 table 7), so every verb answers `dma_request_none` for it
and `has_dma_request` is false.

Measured on the STM32G0B1RE, and repeated by no test: an eight-entry duty
table played into TIM2's CCR1 on its own update request, at a 16 kHz PWM,
reads 521..522 per mille off LD4's pad against the table's mean of 525, with
the CPU touching not one compare value; and TIM16's capture of the LSI -
reached through TISEL with no pad - streamed out by a ping-pong engine, four
blocks of 32 with every consecutive pair 30 us apart.

### The DMA burst engine

`TIMx_DCR` and `TIMx_DMAR` turn ONE request into a walk of consecutive
registers, all reached through the single address `DMAR`, so a DMA
channel whose peripheral address never moves rewrites a whole waveform
per period. `Tim<n>::dma_burst(TimBurstBase, length)` writes the pair -
**the argument is the LENGTH and `DBL` is the length minus one**, which
is the off-by-one this driver refuses to make a caller carry - and
`dmar_address()` is the one address a channel is pointed at.

**THE MAP HAS HOLES AND THE WALK DOES NOT SKIP THEM.** `DBA` is a WORD
OFFSET from `TIMx_CR1` (21.4.21's own example list), so "ARR then CCR1
then CCR2" is not a burst of three but a burst of FOUR: offset 12
between `ARR` and `CCR1` is the repetition counter, which TIM2 does not
implement. A table meaning those three registers carries a zero there.

Measured on TIM2 driving LD4, four rows of four words played in a
circle off the update request, each row's `CCR1` at exactly half its own
`ARR`: **the pad reads 499 per mille whatever the period is doing**, and
the three registers stop coherent (`CCR1` exactly `(ARR+1)/2`, `CCR2`
exactly `(ARR+1)/4`). The CONTROL is the same four periods played one
word at a time into `ARR` alone with `CCR1` left at 500, where the
time-weighted duty is `4 x 500 / 10000`: **199 per mille measured
against 200 predicted**. The only difference between the two legs is
`DCR`'s length field.

`Tim<14>` has no burst engine (DS13560 table 7's "DMA request
generation" column, which is what `tim_has_dma_burst()` reads), so every
verb refuses on it and `dmar_address()` is null.

## The other six instances

The figures above are of TIM1, TIM2, TIM3 and TIM16. TIM4, TIM6, TIM7,
TIM14, TIM15 and TIM17 were each asked the same questions: the rate, the
vector, and the pads where there are channels.

**Every one of them counts PCLK at the prescaler it was given.** At
`PSC = 63` - a 1 MHz counter out of a 64 MHz PCLK - a 10 ms window gives
10000 or 10001 counts against SysTick's own 10000 or 10001, 0 per mille
off on all six. (Both instruments ride HCLK, so what this proves is the
divider and the enable, not the oscillator.)

**And every one of them reaches ITS OWN VECTOR**, which is the question
worth asking because four of the six are on lines they do not own alone:
`ARR = 999` on that same 1 MHz counter is 1 kHz, and a 20 ms window
served 21 updates on each - TIM4 on NVIC line 16 (shared with TIM3),
TIM6 on 17 (with the DAC and LPTIM1), TIM7 on 18 (with LPTIM2), TIM14 on
19, TIM15 on 20 and TIM17 on 22 (with the second FDCAN interrupt).

**The four with channels drive pads.** TIM4's FOUR at once, all on port
B so one sampling loop reaches them: PB6/PB7/PB8/PB9 at AF9 read
200/400/601/801 per mille against 200/400/600/800 asked (198..801 over
the runs; the samplers read a duty to 17 per mille - their loops' phase
lattice on the 1000-cycle waveform and the kernel tick's handler,
always at the same phase - and that is the band judged). TIM14's single
channel on **PA7 at AF4 - the very pad TIM1_CH1N has at
AF2** - reads 351 against 350, which is the alternate-function
multiplexer made visible: one pad, two timers, the AF number choosing,
and the only check the device header cannot make. TIM15 drives a
complementary pair (PB14/PB13 at AF5) AND its second channel (PB15)
beside it, TIM17 its own pair (PB9/PB7 at AF2).

**A COMPLEMENTARY PAIR'S DEAD TIME IS TAKEN OFF BOTH HALVES**, and the
arithmetic is exact rather than approximate: at `CKD = 1` one DTG tick is
one timer clock tick, so 64 ticks out of a 1000-count period are 64 per
mille off EACH output. TIM15 at duty 300 reads 236 and 635 (due 236 and
636), TIM17 at 450 reads 385 and 487 (due 386 and 486) - the two sum to a
thousand less TWICE the dead time, and in 40000 samples of one instant
neither pair was ever both high.

**TIM6 and TIM7 are what 23.2 says and no more**: `CR2.MMS` accepted on
both, no channel, no slave controller, and `output_channel`/`set_compare`
refused. Their TRGO's only consumers on this part are the DAC and the
ADC, as converter triggers: `test_stm32_analog` letter `k` drives both
from TIM6 ([adc.md](adc.md)), and `test_st_dac_v2` letter `g` fires each
at the DAC ([../st/dac_v2.md](../st/dac_v2.md)).

## On the STM32G071RB

On the Nucleo-G071RB (DEV_ID 0x460, REV_ID 0x2000) every verdict of the
STM32G0B1RE's held but those on TIM4:

- **NINE TIMERS, NOT TEN.** `tim_present(4)` is false, so `Tim<4>` does
  not compile there; TIM1, TIM2, TIM3, TIM6, TIM7, TIM14, TIM15, TIM16
  and TIM17 are every instance and each behaves exactly as on the G0B1.
- **TIM3 HAS ITS VECTOR TO ITSELF**, which is the reserve's derivation
  working in the other direction: `tim_irq(3)` is `TIM3_TIM4_IRQn` where
  the header declares a TIM4 and `TIM3_IRQn` where it does not, and the
  handler is bound through `BRIO_STM32G0_TIM3_HANDLER`. Likewise TIM16
  and TIM17, whose lines carry no FDCAN interrupt on a part with no FDCAN
  (`BRIO_STM32G0_TIM16_HANDLER` / `..._TIM17_HANDLER`).
- LSI, captured on TIM16's TISEL with no pad anywhere, measures **32339
  Hz** on this die against the G0B1's 32586 - both inside DS13560 table
  46's 29.5..34 kHz window, and both the oscillator's own number rather
  than the capture's.

**One cell of a table differs between the parts**: RM0444 22.4.25's ETRSEL
list gives codes 0100 (MCO), 0101 (MCO2) and 0110 (COMP3) to the G0B1/G0C1
sales types ALONE, while 0011 (LSE) is every part's. `tim_etrsel_has_mco(n)`
states it, probed through `RCC_CFGR_MCO2SEL_Pos` - the second clock output
that same class has. Nothing in any TIM register differs between the headers
(one `TIM_TypeDef` serves every instance on every part), so a timer told to
take MCO on a smaller part simply does not count, in silence.

ES0418 2.8.6 (TIM16/TIM17 clocked by SYSCLK rather than TIMPCLK) is
UNOBSERVABLE here by construction: this stratum pins HPRE and PPRE at 1,
so SYSCLK and TIMPCLK are the same clock. 2.8.4 (bidirectional break with
short pulses) was not staged, and 2.8.5 (a sync trigger missed with a
faster master clock) cannot arise where one clock feeds every timer.

## On the STM32G031K8

On the Nucleo-G031K8 (DEV_ID 0x466, REV_ID 0x1003) every verdict the part
has the timers for held. WHAT THIS PART HAS NOT GOT is four of the ten
instances - TIM4, TIM6, TIM7 and TIM15 - and the LQFP32 bonds none of
PB13, PB14 and PB15.

The PWM read back through its own pad was PC6 = TIM2_CH3, watched by EXTI
line 6 (DS12992 table 16): 0/250/500/750/1000 per mille exactly, and 200
rising edges in 200002 us - an EXTI line sees a pad a PERIPHERAL is
driving on this die and on a second port.

**The twin of 2.7.2 is ES0487 2.6.2** (revision Y, no workaround;
[vendor/README.md](vendor/README.md)). Measured on this die: the second
compare of two consecutive counter cycles raised its flag and toggled its
output all eight rounds, so the described behaviour did not reproduce here
either - unrefuted, not disproved. 2.6.1 and 2.6.3 (the G0B1's 2.7.1 and
2.7.3) stay stated and unreachable, the second one doubly so: this part has
no comparator to drive `ocref_clr` with; 2.6.4 - TIM1's synchronization
trigger missed by a slower slave, an item with no G0B1 twin - is not staged;
and 2.6.5 (TIM16/TIM17 clocked by SYSCLK) is revision Z's alone.

LSI on TIM16's capture reads **31434 Hz** here (the G0B1RE 32586, the
G071RB 32339), against the watchdog-timed figure of the same die (31400).

## Not covered yet

The driver's own gaps are on the version's page
([../st/timer_v1.md](../st/timer_v1.md), "Not covered yet"). This family's:

Driver gaps:

- The TIM1/TIM15 kernel-clock choice of PLLQCLK (RCC_CCIPR, 5.2.13):
  this stratum's PLL drives the R output only ([clock.md](clock.md)).

Implemented, not bench-verified:

- The version's driver and its suite, on any STM32G0: three jumpers on an
  STM32G0B1CB would run it (the application's opening comment).
- Whether TIM15's second channel raises a DMA request. Table 55 gives it line
  41 and 25.5.4 no enable for it; the driver follows the register, and
  `dma_compare_request(1)` still answers the table's number.
- `TimSlaveConfig::master_slave` (MSM), whose default is ES0548 2.7.1's
  own workaround: it wants two slaves started by one master and their counts
  compared to the cycle.
- The ETR input from the comparators, and the `TISEL` codes no program
  selects: TIM16's TI1 takes LSI, LSE and the RTC wake-up on silicon
  ([rtc.md](rtc.md)) and TIM1's TI1 COMP1's output ([comp.md](comp.md)).
