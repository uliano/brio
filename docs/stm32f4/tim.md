# Timers (STM32F4)

The STM32F4's timers are version 1 of ST's block, and their driver and their
document are the version's: **read [../st/timer_v1.md](../st/timer_v1.md)
first**, for what the silicon does, the functions, the tasks and the examples.
This page holds what the STM32F4 decides around the block: which timers a part
has and what each is, the clock they count, the vectors they share, the option
registers, the errata, and what was measured on each chip.

A program includes `stm32f4/tim.hpp` and writes `Tim<n>`, `TimPad<sel>` and
the tasks. Two facts of this page decide whether it works. The timer's
counting rate is not its bus clock: on a divided APB the timer counts twice
the bus rate (four times with RCC_DCKCFGR's TIMPRE), so a prescaler is computed
from `Tim<n>::clock_hz(clock)` and never from `pclk1_hz`; that is the rate the
clock type claims, so the clock task runs first. And the pads are named with
the alternate function numbers of the data sheet, which nothing in the code
can check.

## Documents of record

RM0090 Rev 22 - ch. 17 the advanced-control TIM1 and
TIM8, ch. 18 the general-purpose TIM2..TIM5, ch. 19 TIM9..TIM14, ch. 20 the
basic TIM6 and TIM7 - with their twins RM0390 Rev 6 (ch. 15..18) and
RM0383 Rev 4 (ch. 12..14, which has no TIM8 and no basic timer). The
alternate-function numbers are the datasheets': DS10314 Rev 8 table 9,
DS10693 Rev 11 table 11, DocID024030 Rev 10 table 12. Errata: ES0287 Rev 6
2.6, ES0206 Rev 24 2.7 and ES0298 Rev 8 2.6 carry the same four items, so
they are the family's and are below.

Code: `stm32f4/tim.hpp`, the family's table of facts and the names, over
`stm32f4/device_tables.hpp`. Family fixture: `test/family_stm32f4/tim.cpp` and
the units that must not compile, under `brio check stm32f4`. Test suite: the
version's, `test_st_timer_v1`, which no STM32F4 has run.

## The instances

| | counter | channels | complementary | slave | encoder | master TRGO | BDTR | RCR | ETR | DMA | option reg |
|---|---|---|---|---|---|---|---|---|---|---|---|
| TIM1, TIM8 | 16 | 4 | 3 | yes | yes | yes | yes | yes | yes | burst | - |
| TIM2, TIM5 | **32** | 4 | - | yes | yes | yes | - | - | yes | burst | yes |
| TIM3, TIM4 | 16 | 4 | - | yes | yes | yes | - | - | yes | burst | - |
| TIM9, TIM12 | 16 | 2 | - | yes | **no** | **no** | - | - | **no** | **none** | - |
| TIM10, TIM11, TIM13, TIM14 | 16 | 1 | - | **no** | no | no | - | - | no | none | TIM11 |
| TIM6, TIM7 | 16 | **0** | - | no | no | yes | - | - | no | request only | - |

Two of those columns are easy to get wrong. TIM9 and TIM12 have a slave
controller and no quadrature interface: SMS codes 001..011 are Reserved
there (RM0383 14.4.2), and so is TS = 111, the external trigger. And
TIM9..TIM14 have **no CR2 at all** - their register map goes straight from
CR1 to SMCR - so they publish nothing on TRGO, which is why the entries
that reach them in another timer's trigger table are their channel outputs
and not a TRGO.

**Which instances exist is the header's**, three ways over (`TIMn_BASE`,
the RCC masks, the IRQn enumerators): the F42x/F43x, F446, F405 class,
F412, F413/F423 and F469/F479 carry all fourteen; the F401 and F411 have
TIM1..TIM5 and TIM9..TIM11; the F410 has TIM1, TIM5, TIM6, TIM9 and TIM11
alone. Every verb that names a register an instance does not implement
returns false and writes nothing, and the tasks static_assert instead.

**The counter's clock is not the bus clock.** RM0383 6.2 and RM0090 7.2:
with a timer's APB prescaler at 1 the timer counts HCLK; with the bus
divided it counts **twice** its APB clock. And on every part but the
F405/F407/F415/F417 a bit of RCC_DCKCFGR, TIMPRE, changes that rule to
"HCLK at a prescaler of 1 or 2, four times PCLK beyond". So a timer on a
divided APB1 runs faster than the bus that carries it, and a period
computed from `pclk1_hz` is wrong by a factor of two. `tim_clock_hz()` and
`Tim<n>::clock_hz(clock)` do that arithmetic from the clock task's own
constexpr dividers; `clock_hz_now(hclk)` reads it back out of RCC_CFGR and
RCC_DCKCFGR, which is the witness a constexpr cannot be.

**The vectors: four lines for two timers, one line for everyone else.** TIM1
and TIM8 split their events over four NVIC lines - break, update,
trigger/commutation, capture/compare - and three of the four are shared with
a small general-purpose timer: TIM1_BRK_TIM9, TIM1_UP_TIM10,
TIM1_TRG_COM_TIM11 and the TIM8 twins with TIM12, TIM13 and TIM14. TIM6
shares with the DAC where the part has one (the F412 has TIM6 and no DAC,
and its header spells `TIM6_IRQn` for it). The reserve
(`stm32f4/device_tables.hpp`, the table of what each part has, read off the
device header) derives every name from presence - `TIM1_UP_TIM10_IRQn` where
the part has a TIM10 and `TIM1_UP_IRQn` where it has not - and never from a
device name.

## What is behind the inputs

**The internal triggers** are RM0090 tables 94, 98 and 101, ITR0 to ITR3; the
other manuals' tables are the same but for the entries naming TIM8, reserved
where there is no TIM8. `tim_internal_trigger(slave, k)` says which timer is
behind each and `tim_trigger_index_for(slave, master)` the index of a link,
0xFF for none, which `tim_itr()` turns into the trigger code.

**Three timers have an option register.** TIM5_OR's TI4_RMP routes the LSI,
the LSE or the RTC wake-up into TIM5's channel 4; TIM11_OR's TI1_RMP routes
HSE_RTC (the HSE divided by RCC_CFGR's RTCPRE) into TIM11's channel 1;
TIM2_OR's ITR1_RMP moves TIM2's ITR1 off TIM8's TRGO onto the Ethernet PTP
trigger or a USB start-of-frame. RM0383 6.2.11 names the first two as the
intended way to weigh an oscillator against the core clock.

**A GPIO in output mode does not reach a timer's input** - measured, and
the opposite of what the EXTI does with the same pad (see
[exti.md](exti.md)). The alternate-function input multiplexer is opened by
MODER, not by the AF nibble alone: sixteen edges written on a pad in output
mode whose AFR already names the timer produced zero captures. What does
work is the pad in alternate mode with the timer's own output stage driving
it - the chapter's **forced output mode** (17.3.7), where OCyREF follows
CCMRx and not the counter. The program writes a level into OCyM, the pad
follows, and TI1/TI2 see it, because the timer's input path is live for a
channel whether CCyS calls it an input or not. That is how a capture and a
quadrature interface are exercised on a board with no wire.

## The errata

**The errata, four items, the same on all four sheets** (ES0321's
2.9.1..2.9.4 for the F469/F479, in the same order).

- *PWM re-enabled in automatic output enable mode despite of system break*
  (ES0287 2.6.1). With BDTR.AOE set the outputs come back at the next
  update, and a system break - the clock security system's - is not
  latched, so it comes back too. The workaround is the item's own: leave
  AOE clear and use OCyCE for cycle-by-cycle control. `TimBreakDeadTime`
  defaults `automatic_output_enable` false for that reason and the verb
  says so.
- *TRGO and TRGO2 trigger output failure* (2.6.2), which the sheet itself
  calls a documentation issue: the slave's clock must be enabled before the
  master's first pulse and must not change while triggers are arriving.
  Stated on `master()` and obeyed by every task here that cascades.
- *Consecutive compare event missed in specific conditions* (2.6.3): two
  matches in adjacent counter cycles lose the second, which in toggle mode
  costs the short pulse and in centre mode costs the interrupt. No
  workaround; not staged here.
- *Output compare clear not working with external counter reset* (2.6.4):
  OCyCE together with a slave reset, combined reset or combined gated mode
  leaves the output inactive one extra PWM cycle. The driver exposes both
  halves, so the combination is reachable and the obligation is stated on
  the verb.

## What the family adds

- **The rate**: `Tim<n>::clock_hz(clock, timpre)` from the clock task's own
  dividers, and `clock_hz_now(hclk)`, the same read back from the silicon.
- **The option register**: `option(code)` raw, and `trigger1_source()` on TIM2,
  `input4_source()` on TIM5 and `input1_source()` on TIM11, by name.
- **A pad driven by the program**: `TimPad<sel>::drive()`, `set()`, `clear()`
  and `read()`, a GPIO output with the timer's function number kept.

An oscillator weighed against the core clock with nothing attached (an
excerpt; `latch` is the program's):

```cpp
using Meter = brio::Tim<5>;                 // 32-bit, and TI4_RMP reaches the LSE
Meter::init();
Meter::input4_source(brio::Tim5Input4::lse);
using Crystal = brio::TimIntervalMeter<Meter, 3>;
Crystal::setup(0, 0, brio::TimCapturePolarity::rising,
               brio::TimCapturePrescaler::every8);
// in the capture handler, or a polling loop:
if (Meter::flag(Crystal::capture_flag)) {
    if (auto d = Crystal::interval()) { latch.store(*d); }   // 8 crystal periods
}
```

## Bench findings

Taken with the family's own driver, which the version's has replaced, with
no wire, on an STM32F411CE (DEV_ID 0x431, REV_ID 0x1000) at 100 MHz from its
25 MHz crystal, with an LSE fitted. The pads driven are PA6 (TIM3_CH1), PA8
and PB13 (TIM1_CH1 and CH1N) and PB6/PB7 (TIM4_CH1 and CH2); the console
(PA9/PA10) and the SWD pads are avoided, and nothing is attached to any of
them. The same verdicts on the 32F469IDISCOVERY at 180 MHz, with the
quadrature pair on PD12/PD13 (PB6 and PB7 being the QSPI flash's select and
the USB power switch's over-current flag there).

**The reset state.** Every timer's bus clock is CLOSED out of reset, and
behind a closed gate every register of the block - ARR included, which is
all ones once clocked - reads zero. `init()`'s reset pulse puts them back
to the register map's values.

**TIMxCLK measured against the core clock.** With PCLK1 at 50 MHz (the APB1
prescaler at 2) an APB1 timer counts **99 999 753 Hz** and an APB2 timer
**99 976 539 Hz** - both HCLK, and both what `tim_clock_hz()` derives, judged
inside the bracket the readings allow (each end reads the counter between
two cycle stamps under the mask, and the count is good to one prescaler
step: a few tenths of a ppm for TIM2 undivided, about 280 ppm for TIM9
counted at /5000; the two clocks share the PLL, so no crystal enters); the
APB1 number is the doubling rule caught in the act, since twice a halved
PCLK1 is HCLK again. Setting TIMPRE changes nothing on this part, and the
rule says why: a prescaler of 1 or 2 is HCLK either way.

**The prescaler's shadow.** PSC written to 9999 under a running counter
left it counting at the old rate - 20 058 ticks in 200 us - and the next
update event dropped it to 2 in the same 200 us.

**One timer counting another, exactly.** A master publishing its RESET
event on TRGO and a slave in external clock mode 1 on the ITRx the table
names: 100 software update events, **100 counts**, not 99 and not 101 - and
zero on any other ITRx. Free-running, a 1000-tick master over 99 734 us
gave 9974 update events against 9973 expected.

**A duty cycle measured inside the chip.** A master on OC1REF and a slave
in gated mode: with a compare of 250 out of 1000 the gate stood open
2 499 500 of 9 998 379 counter ticks, **249 per mille**; at a compare of
zero it never opened and at a compare of 1000 it never closed.

**A PWM read back on its own pad.** 100 000 reads of PA6's IDR while
TIM3_CH1 drove it at 10 kHz (Nucleo-F446RE): 0 high at a compare of 0,
**50 113..50 136** at 500 and 99 793..99 808 at 999 - the waveform's one
low count in 1000 read as about two per mille, some 36 cycles of an
18 004-cycle period where a count is 18 (the low-speed pad's two edges
through the input threshold the candidate). PWM mode 2 gave 49 891..49 905
on the same compare and an active-low pad at a compare of 250 gave
75 081..75 093 - two independent inversions. **THE READS ARE DITHERED,
AND HAVE TO BE**: a tight polling loop runs off the oscillator the timer
does, so the two periods stand in a fixed ratio - a transition-stamping
loop on the F446 LOCKED onto the PWM and stopped seeing its 27-cycle low
after four periods, and the plain counting loop read 98 954 high at 999
(1 % low against the 0.1 % drawn), the few hundred periods it covered
visiting a few phases only. A pseudo-random spin of 0..31 turns between
reads spreads them over every phase.

**The repetition counter.** 50 ms of a 1000-tick TIM1 at RCR 0, 1, 3 and 7:
**5000 / 2500 / 1250 / 625** update events, exactly the four halvings, once
the measuring window was aligned to a tick at both ends.

**The dead time in nanoseconds.** DTG 0xFF decodes to 1008 tDTS ticks;
at CKD /4 on a 100 MHz timer that is 40 320 ns, and the two pads say
**39 900 ns** with the polling loop's own 400 ns subtracted - one per cent.
200 000 reads of the pair caught them both high **zero** times and both low
2669 times, which is the dead time itself.

**The break.** A software break (EGR.BG) cleared MOE and, with OSSI set,
parked the pad at its idle level: 49 644 high samples before, **0** after.
Raising MOE again brought the waveform straight back. With AOE set MOE came
back on its own within four reads of the register - the automatic re-enable
the errata's first item is about.

**One-pulse mode** (Nucleo-F446RE, counted in 10 us steps so one count too
many stands out of a polling turn of 17 cycles): fire to rise 200 us against
200 asked, high for **499 us** against 500, and CEN clear afterwards.
`TimOnePulse` sets ARR to delay + width - 1, for the counter runs 0..ARR and
PWM mode 2 is active from CCR to ARR: with delay + width the pulse came out
one count wide, 509 us here. **ARMED** in trigger mode on ITR1 with TIM2 -
one-pulse itself, 1000 us, TRGO on its update - as the master, the pulse
rose 1200 us after TIM2 started and was 500 us wide, and both counters
stopped. **THE MASTER IS CONFIGURED FIRST**: its `configure()` ends in
EGR.UG, and with MMS still at its reset code (000) a UG is itself a TRGO;
armed before it, the pulse rose 199 us after TIM2 was enabled instead of
1200 - why at the enable and not at that UG was not chased.

**The oscillators through TIM5's option register.** The 32768 Hz crystal
weighs **32 769.167 Hz, +35 ppm** against the core clock (2048 captures of
eight crystal periods, about half a second), and `TimIntervalMeter` on the
same source gives 32 769.152 Hz - the two agree to half a part per million,
and both agree with the RTC chapter's own +36 ppm ([rtc.md](rtc.md)),
measured by a completely different instrument. The crystal's figures are
printed and not judged: the ruler is the HSE's crystal, whose tolerance no
document at hand states. The LSI weighs **32 119 to 32 136 Hz** run to run,
about 2 per cent below nominal and inside RM0383's 17..47 kHz window; the
RTC chapter's 32 124 Hz sits in the same band.

**HSE_RTC through TIM11's option register** (freeing RTCPRE means resetting
the backup domain, and that costs the calendar and the twenty backup
registers). With RTCPRE at 25 the input weighs **1 000 000 Hz exactly** on a
16-bit counter, so the HSE is 25.000 MHz - the whole clock tree checked
against itself, the PLL's ratio included, with no instrument.

**A GPIO output does not reach a timer's input.** Sixteen edges written on
PB6 in output mode, its AF nibble already naming TIM4: **0 captures**. The
EXTI sees the same pad ([exti.md](exti.md)); the timer's alternate-function
input multiplexer does not, so MODER and not the nibble is what opens it.

**The encoder, on pads the timer drives itself.** Both channels in
alternate function with their output stage in forced mode: ten quadrature
cycles written by the CPU are **40 counts** in encoder mode 3 and 20 in
modes 1 and 2, ten backwards undo them exactly, CR1.DIR follows, and with
ARR at 39 a full forty counts came back to 0 while four counts below zero
landed on 36.

**A timer capturing its own output.** Channel 1 driving a 1000 us PWM and
channel 2 reading the SAME input through the INDIRECT mapping - PWM input
mode's own pairing - captured high times of **300 / 700 / 120 us** for
compares of 300, 700 and 120, to the microsecond; with the slave controller
reinitializing the counter on TI1's rising edge the same capture read 300.

**The vectors.** 200 us of a 100-tick TIM1 delivered 202 update calls and
200 compare calls on two DIFFERENT lines; the break vector ran once with
`0x80` in its mask and the trigger/commutation vector twice, once per
event. On the line TIM1's break SHARES with TIM9, both bodies ran and each
served only its own flags. A flag whose interrupt is not enabled is left
standing for a poller, which is what makes every measurement above possible
with no handler at all.

**On the STM32F446** (Nucleo-F446RE, 180 MHz, APB1 at /4 with TIMPRE):
every verdict of the F411's held. Its APB1
timers count 179 999 614 Hz with TIMPRE set (the header's 180 000 000).
**THE SIX INSTANCES THE F411 HAS NOT**: TIM6, TIM7, TIM12,
TIM13 and TIM14 as `TimPeriodicTick`s at 10 kHz, all at once, each at its
own line - TIM12..14 on lines they share with TIM8 - count **1000 updates
in 100 kernel ticks** each, and TIM8's bodies on the shared lines answer
for none of it. TIM8's four event groups reach its four vectors (36
update and 35 compare calls in 200 us of a 5.6 us period, the break once,
the trigger/commutation line twice) - at PSC 0, a 550 ns period, two
interrupts a period each asking two owners took every cycle the thread
had and the board stopped answering, so it was run at PSC 9. Its
third pair, CH3 on PC8 and CH3N on PB1, at 50 % with DTG 100 (556 ns of a
5556 ns period): never both high in 100 000 dithered reads, the duties
summing to **800 per mille** - 1000 less twice the dead time. The two pads
are on two ports, so a sample is two reads: unmasked, the tick landing
between them paired two instants a dead time apart and read both high
once in 100 000 (two runs of ten); each pair of reads is now masked, and
1 200 000 samples in twelve runs have read none. TIM13 on
PA6 and TIM14 on PA7 at 250 and 750 of 1000: 24 943 and 75 029 high of
100 000. **THE COUNTING MODES** (TIM3 at 1 MHz, ARR 1000,
CCR 300, 20 ms polled): CMS 1 raised CC1IF only counting DOWN (0 up, 9
down), CMS 2 only UP (9/0), CMS 3 both (9/10); each updated 19 times,
twice a centred period of 2 x ARR; the edge-aligned DOWN-counter saw all
20 matches counting down and 19 updates (the window's phase takes one
of each). **BDTR.LOCK**, one level at a time on TIM1 and each undone by
the RCC reset: every level kept DTG at its locked 10 against a write of
20 and LOCK itself against a write of 0; level 1 let OSSI move, level 2
froze it, and only level 3 froze channel 1's output mode
(`lock_level()`, `dead_time_code()`, `off_state_idle()`,
`output_mode()` read them back).

## Not covered yet

The driver's own gaps are on the version's page
([../st/timer_v1.md](../st/timer_v1.md), "Not covered yet"). This family's:

Driver gaps:

- **Which stream and channel serve a timer's request** (RM0090 tables 43 and
  44, RM0390 28 and 29, RM0383 27 and 28): no table here says it, and a
  program that points a stream at `ccr_address()` or `dmar_address()` reads
  the manual's. It is born with the first task that names a DMA engine.

Implemented, not bench-verified:

- **The version's driver and its suite, on any STM32F4**: three wires on an
  STM32F411CE would run it (the application's opening comment). With them
  would run for the first time on this family the ETR input, the break from
  its pad, PWM input mode as `TimPeriodMeter`, the XOR of the inputs and the
  DMA burst.
- **TIM8, TIM6/TIM7 and TIM12..TIM14 on the STM32F429 and the STM32F469**:
  they are measured on the F446 alone.
