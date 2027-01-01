# The general timer, versions 1, 2 and 3 of ST's block

This page is for a programmer who needs a timer of an STM32, or of a CH32,
for something other than the kernel's time: a PWM output, a complementary pair with dead
time, a measured period or interval, an event counter, a periodic
interrupt, a one-shot pulse, a quadrature encoder. The kernel's own time
runs on each family's timebase, and the low-power timers are another block.

The versions are one design that grew, and one driver,
`brio/st/timer_v1.hpp`, serves the three ([README.md](README.md) says what a
version is and how its description is proven):

| Version | Families | What it has beyond the one before |
|---|---|---|
| 1 | STM32F4; WCH's CH32V003, V006, V203, V303 and X035 ("On a CH32" below) | - |
| 3 | STM32G0 | output modes of four bits (retriggerable one-pulse, combined and asymmetric PWM), a combined reset and trigger mode, channels 5 and 6, a second break, break filters, the input and trigger multiplexers (TISEL, AF1), the update flag copied into the count |
| 2 | STM32G4, STM32H5 | dithering, the encoder's further modes and its index, the pulse on compare and the direction output, a dead time for each edge, the slave mode's preload |

(The numbers are the order the versions were met in, not an order of
growth.) Section numbers 43.n to 47.n on this page are RM0481's, the
STM32H5's manual, whose chapters have the whole line; the older manuals
describe what they have in the same words.

What a chip decides around the block - which timers it has, their addresses,
clocks, vectors, DMA requests, what is behind an internal trigger or an input
code - is on the family's page: [the STM32F4's](../stm32f4/tim.md), [the
STM32G0's](../stm32g0/tim.md), [the STM32G4's](../stm32g4/tim.md), [the
STM32H5's](../stm32h5/tim.md), [the CH32V203's and CH32V303's](../ch32vx03/tim.md),
[the CH32V003's and CH32V006's](../ch32v00x/tim.md) and [the
CH32X035's](../ch32x035/tim.md).

A program includes its family's `tim.hpp` and writes the names that header
gives: `Tim<n>` is one timer, one function per register fact; `TimPad<sel>`
a pad handed to a timer channel; and nine tasks over a timer, a task being a
type that sets a timer up for one job and gives that job's functions
(`TimPwm`, `TimPairPwm`, `TimPeriodMeter`, `TimIntervalMeter`,
`TimEventCounter`, `TimGatedCounter`, `TimPeriodicTick`, `TimOnePulse`,
`TimEncoder`).

The smallest use, a 10 kHz PWM on a pad (the pad is the STM32H5's and the
STM32G4's; `clock` is the object of the program's clock type):

```cpp
constexpr brio::PinSel wave{'A', 0, brio::PinFunction::af1};       // TIM2_CH1
using Wave = brio::Tim<2>;
using Lamp = brio::TimPwm<Wave, 0, 999>;                           // CH1, 1000 steps

Wave::init();                                                      // bus clock on, block reset
brio::TimPad<wave>::claim();
(void)Lamp::setup(Wave::clock_hz(clock) / 1000u / 10'000u - 1u);   // the prescaler
Lamp::duty(250);                                                   // a quarter
```

`setup()` answers false only for a configuration the timer refuses, which
this one is not. Channels count from 0 in every function and task: 0 is the
manual's CH1, so `TimPwm<Wave, 1, 999>` drives CH2's pad. What decides
correctness even here: the chip's clock set before the prescaler is computed
from it; `init()` before anything else, for a timer's registers behind a
closed clock gate read zero and take nothing; and the pad's alternate
function number, which is the data sheet's and which nothing in the code can
check.

(On an STM32G0 the counting rate is `brio::tim_clock_hz(clock)`.)

## Documents of record

| Document | What it gives here |
|---|---|
| RM0481 Rev 6, chapters 43 to 47 (STM32H5) | version 2; the section numbers of this page |
| RM0440 Rev 9, chapters 29 to 32 (STM32G4) | version 2 |
| RM0444 Rev 6, chapters 21 to 25 (STM32G0) | version 3 |
| RM0090 Rev 22, chapters 17 to 20; RM0390 Rev 6, 15 to 18; RM0383 Rev 4, 12 to 14 (STM32F4) | version 1 |

The errata sheets are per chip: the family's page has the items and what the
driver does about each.

Driver: `brio/st/timer_v1.hpp`, over the register descriptions
`brio/st/regs/timer_v1.hpp`, `timer_v2.hpp` and `timer_v3.hpp`;
`brio/st/timer_v1_features.hpp` says what one instance has of them. Test
suite: `test/st/timer_v1_suite.hpp` ("The suite" below).

## What the silicon does

**One register map, timers of several sizes.** An advanced-control timer has
six channels, two breaks and a repetition counter; a basic one only counts.
All of them share one register struct, so nothing stops a program from
writing a register its timer has not got. A chip's table therefore gives each
instance a row (`TimerV1Features`): the counter's width, its channels, which
of them capture and which have a complement, the slave controller, the
encoder, the breaks, the DMA requests. A function that names something the
instance or the version lacks answers false and writes nothing; a task that
needs it does not compile.

**The status register is cleared by writing zero** (43.6.5, rc_w0): a one has
no effect, so `clear_flags()` is one store of the complement, and a flag that
arrives between a read and the store survives. The EXTI beside it takes a
one instead.

**The prescaler and the period are shadowed.** PSC is taken at the next
update event (43.3.3), and so is ARR with the preload on
(`auto_reload_preload`); without it ARR acts at once. `configure()` ends with
an update by software, which loads both, and clears the flag it raised. The
update disable (`TimConfig::update_disable`, CR1.UDIS) is stored after that
update, for with it set an update loads no shadow (43.6.1).

**An event by software comes a few clocks after its store.** The manual gives
no figure; on the STM32H562, whose core, bus and timers run at one clock, a
store of SR straight behind EGR.UG comes before the update flag, which then
stands, a store of CNT there is lost under the update's 0, and a load there
finds the old capture and no flag ("Bench findings" has the clocks).
`configure()`, `update()`, `capture_compare_event()` and `commutation_event()`
therefore end their store of EGR with one load of SR, which lasts longer: when
they return the event is done, and a program needs no wait of its own between
`update()` and `set_count()`, or between `capture_compare_event()` and
`compare()`. Code that writes EGR by itself puts a load of any register of the
timer between the two. A trigger or a break by software
(`trigger_event()`, `break_event()`) is there at the next access.

**A compare value is preloaded, by choice.** The preload is off out of reset
and a write to a compare register then acts at once and can cut a pulse
short. Every output `output_channel()` configures has it on, so a duty is
taken at the next update; `TimChannelConfig::preload = false` gives the
register without it. `TimOnePulse` uses that: a one-pulse timer sees no
update between its configuration and its trigger, and a preloaded compare
would make the pulse from the old value. It refuses a delay of 0: its output
is active from the compare value on (43.6.8), which would then be the count at
rest.

**The dithering is left in an order** (43.3.13): the preload of ARR off and
the four low bits of ARR at 0, then DITHEN, then the compare flags cleared.
`configure()` does it when it finds the timer dithering and is asked for a
plain period. While a timer dithers ARR and the compare registers hold
sixteenths of a count, and the STM32G4 shifts them by itself when DITHEN moves
(RM0440 29.3.13), so a program writes its compare values again after a
`configure()` that changes the dithering.

**The copy of the update flag takes a bit of the count.**
`TimConfig::uif_remap` shows UIF in bit 31 of CNT. In a counter of 32 bits
that is the count's own top bit (44.5.13), and `configure()` refuses it there.

**Channels 5 and 6 have a flag and nothing more.** No interrupt and no DMA
request: `compare_interrupt()` and `compare_dma()` are 0 for them, and a
program polls `compare_flag()`.

**A timer with a break unit shows nothing until its main output is on.**
`BDTR.MOE` is clear out of reset. The tasks raise it; a program that calls
`output_channel()` by itself calls `main_output(true)` too. A break clears it.

**BDTR reads back late.** The outputs obey a store to `BDTR.MOE` at once, but
software reads that bit through a resynchronization, and the enables and
polarities of the breaks take effect one clock of the bus after their store
(43.3.18, 43.6.20). So `main_output()` read at once after `main_output(true)`,
or after a break, may still say the old level: let a bus clock pass, one
instruction that does something else, before believing it. The same holds
before `main_output(true)` just after a `break_dead_time()` that enabled a
break: the function stores back the BDTR it reads.

**Two fields are frozen by others.** A channel's direction is writable only
with the channel off (43.6.7), so `output_channel()` and `capture_channel()`
switch it off first. The trigger selection may change only while no slave
mode is set (43.6.3), so `slave()` clears the mode first when the trigger
moves.

**LOCK is once** (43.6.20): it can be written one time after a reset, and
level 1 and above freeze the dead time, the breaks and the idle levels, level
2 also OSSI, OSSR and the outputs' polarities, level 3 also the outputs'
modes. A store to a frozen bit does nothing and nothing tells of it. The
first write of BDTR counts as that one time, even with level 0: a program
that wants a LOCK level calls `break_dead_time()` before `main_output()` and
before a task's `setup()`.

**A centre-aligned period is 2 x ARR** counts and an edge-aligned one ARR + 1.

**Gated with a reset leaves nothing to read.** In
`TimSlaveMode::combined_gated_reset` the counter runs while the trigger is
high and goes back to 0 when it falls (43.6.3), so its count is there only
while the gate is open: the mode is for a compare or an overflow that tells a
pulse longer than it should be. To read how long a gate was open, use `gated`.

**The encoder's index acts in one state.** Counting up, the counter goes to 0 on
the step into the state that `position` names; counting down, to the period on
the step out of it (43.3.25), which is the same position of the shaft. An
index that comes and goes while the encoder stands still counts only in that
state (STM32H562): reached counting up, the counter goes to 0 at once; reached
counting down, the index is kept and the counter goes to the period at the step
out. In the three other states it does nothing, and nothing remembers it.
With `TimIndexConfig::first_only` one index acts and the rest do not; the same
`index()` called again waits for the next first one.

**An internal trigger needs its slave ready.** A master's trigger output
reaches a slave on ITRx; the slave's clock is on before the master sends
(43.6.2's note), and the master's configuration ends in an update by software
that is itself a trigger while its MMS field reads 0. So the slave is set up
first, or the master is configured before the slave listens.

## Types and verbs

The headers' comments are the reference; this is the map.

| Group | Functions of `Tim<n>` |
|---|---|
| what it is | `counter_bits`, `max_period`, `channels`, `capture_channels`, `complementary_channels`, `repetition_bits`, `has_slave_mode`, `has_master_mode`, `has_encoder`, `has_break`, `has_break2`, `has_dtr2`, `has_external_trigger`, `has_tisel`, `has_dma_burst`, and the whole row, `features` |
| bring-up | `init()`, `release()`, `bus_clock()`, `reset()`, `clock_ok()` |
| the time base | `configure(TimConfig)`, `config_valid()`, `enable()`, `count()`, `set_count()`, `set_prescaler()`, `set_period()`, `set_repetition()`, `direction()`, `count_update_flag()` |
| events and flags | `update()`, `capture_compare_event()`, `trigger_event()`, `commutation_event()`, `break_event()`, `flags()`, `flag()`, `clear_flags()`, the constants `update_flag`, `compare_flag(ch)`, `overcapture_flag(ch)`, `trigger_flag`, `break_flag`... |
| interrupts and DMA requests | `interrupts(mask, on)`, `isr(mask)`, `vector_flags(irq)`, `irq()`, `cc_irq()`, `trigger_irq()`, `break_irq()`, `update_dma`, `compare_dma(ch)`, `trigger_dma` |
| channels | `output_channel(ch, TimChannelConfig)`, `output_mode()`, `set_compare()`, `compare()`, `capture_channel(ch, TimCaptureConfig)`, `channel_enable()`, `complementary_enable()`, `group_with_channel5()` |
| timers together | `slave(TimSlaveConfig)`, `master(TimMasterMode)`, `master2()`, `external_trigger(TimEtrConfig)`, `external_trigger_select()`, `ocref_clear_from_etr()` |
| inputs | `input_select(ch, code)`, `input_xor()` |
| break and dead time | `break_dead_time(TimBreakDeadTime)`, `break_inputs(TimBreakInputs)`, `main_output()`, `disarm_break()`, `lock_level()`, `dead_time_ticks()`, `preload_control()` |
| version 2 alone | `index(TimIndexConfig)`, `pulse_generator()`, `TimConfig::dithering`, `TimSlaveConfig::mode_preload` (the timers with an encoder and TIM15, which takes the new mode at the update alone) |
| the DMA's half | `dma_burst()`, `dma_burst_off()`, `dmar_address()`, `ccr_address(ch)` |

A function that names something this timer has not got answers false and
writes nothing. The functions that name a channel (`output_channel()`,
`capture_channel()`, `compare()`...) do not compile on a timer that has none, a
basic one, and neither does a task over it.

Free functions: `tim_itr(k)` the trigger code of ITRk, `tim_itr_index()` its
inverse, `tim_dead_time_ticks(code)` and `tim_dead_time_code(ticks)`, which
finds the shortest dead time not under the one asked for. `TimPairPwm::setup()`
takes that code, and refuses a value past its eight bits.

**Who calls what.** The configuring functions and every task's `setup()` are
called from `main()` or an active object's handler, never from an interrupt:
they read, change and write back registers with no guard. `set_compare()`,
and so a task's `duty()`, is one store after at most one load and is legal
from any context - except on channel 4 (CH5), which shares its register with
the group bits. `flags()`, `clear_flags()` and `set_count()` are single
accesses. `interrupts(mask, on)` is not: a handler and the loop that both use
it race. Nothing in the driver waits or masks interrupts.

**The interrupt body.** A timer's handler calls `isr()`, which takes the
flags that are both raised and enabled, clears those and returns them; a flag
whose interrupt is off stays for a poller. Where one line serves two timers,
the handler calls both bodies. Where one timer has several lines, each handler
passes the flags of its own:

```cpp
extern "C" void TIM1_CC_IRQHandler() {
    const uint32_t hit = brio::Tim<1>::isr(brio::Tim<1>::vector_flags(TIM1_CC_IRQn));
    if ((hit & brio::Tim<1>::compare_flag(0)) != 0u) { /* channel 1 */ }
}
```

**The DMA's half.** The timer raises a request with `update_dma` or
`compare_dma(ch)` in `interrupts()`, and a channel writes or reads
`ccr_address(ch)`; which request number that is, the family's page says. The
burst turns one request into a walk of several registers, all through
`dmar_address()`: `dma_burst(base, length)`, with the source of the request
where the chip has the field (the STM32H5). The map has holes and the walk
does not skip them: from ARR to CCR1 there is RCR.

## How to use it

A complementary pair, dead times of 2 us and 6 us (from setup, the timer's
clock at 250 MHz):

```cpp
using Bridge = brio::TimPairPwm<brio::Tim<1>, 0, 999>;           // CH1 and CH1N
brio::Tim<1>::init();
// 1 MHz counts, a 1 kHz PWM. A dead time counts four timer clocks a tick
// with the division by 4: 125 are 2 us, 375 round up to 376. The second dead
// time is version 2's; without it one serves both edges.
if (Bridge::setup(249, brio::tim_dead_time_code(125), brio::tim_dead_time_code(375),
                  brio::TimClockDivision::div4)) {
    Bridge::duty(500);
}
```

One timer counting another, with no pad and no interrupt. The program names
the two timers and the family's table finds the link:

```cpp
constexpr brio::TimTrigger from_tim2 = brio::tim_itr(1);          // TIM2, seen from TIM3
brio::Tim<2>::init();
brio::Tim<3>::init();
(void)brio::Tim<2>::configure({.period = 999});
(void)brio::Tim<2>::master(brio::TimMasterMode::update);
(void)brio::TimEventCounter<brio::Tim<3>>::setup(from_tim2);
brio::Tim<2>::enable(true);
const uint32_t periods = brio::TimEventCounter<brio::Tim<3>>::count();
```

With the master on `oc1ref` and `TimGatedCounter` in place of the event
counter, the count is the high time of TIM2's channel 1: a duty measured
inside the chip.

A capture in an interrupt:

```cpp
using Edges = brio::TimIntervalMeter<brio::Tim<3>, 0>;           // TI1, on its pad
brio::Tim<3>::init();
(void)Edges::setup();
brio::Tim<3>::interrupts(Edges::capture_interrupt, true);

extern "C" void TIM3_IRQHandler() {
    if ((brio::Tim<3>::isr() & Edges::capture_flag) != 0u) {
        if (const auto ticks = Edges::interval()) { /* the time since the last edge */ }
    }
}
```

Excerpts: the vector's name is the family's, and it is enabled with
`brio::Nvic::enable(brio::Tim<3>::irq())`.

## The suite

One suite judges the driver for the three versions,
`test/st/timer_v1_suite.hpp`. **It passes on the block's model and,
for version 2, on an STM32H562.**

Timers judge timers: one makes a wave or an event, another, running free,
takes its count at each, and the verdict is a number of timer ticks with a
bound derived from the grid and the two paths. No verdict is a time the core
measured, so none depends on the core. A letter is one group of verdicts, and
on a board one command key of the console:

| Letter | What it judges |
|---|---|
| `a` | every timer of the chip against its row: the reset values, each bit it should have |
| `b` | the time base: up, down, centre-aligned, the prescaler |
| `c` | the shadows of the period, the prescaler and the compare; UDIS and URS |
| `d` | PWM on a wire: period and high time, both modes, an active-low pad |
| `e` | captures: edges, both of them or their refusal, prescaler, filter, overcapture, the meters |
| `f` | one pulse, triggered, fired by hand and retriggerable, a delay of 0 refused |
| `g` | the repetition counter, counting up and centre-aligned |
| `h` | the slave controller: counting, gated, reset, trigger, the combined modes |
| `i` | ETR as a clock, and an output cleared by OCREF_CLR |
| `j` | the encoder in each mode, both ways, inverted, filtered, at speed |
| `k` | the encoder's index: at a step, at rest, in each direction, at the state asked, the first alone and the first again |
| `l` | the complementary pair, seven dead times and one for each edge |
| `m` | the break from a pad and by software, the idle level, AOE, OSSI and OSSR against a pull, what each LOCK level freezes and lets move, the second break |
| `n` | the other output modes |
| `o` | interrupts: a tick, the mask of `isr()`, the lines of an advanced timer, each flag on its own, two timers on one line |
| `p` | the DMA burst at the update |
| `q` | dithering, and the way out of it |
| `r` | an input taken from inside the chip, the XOR of the inputs |
| `s` | the commutation event |
| `t` | `release()`, and what a timer refuses |
| `u` | the bits each function writes, and that it leaves its neighbours' alone |

A letter a version or a desk has nothing for skips itself with its reason.

**On a PC** the pads, the DMA and the interrupts are simulated too, and the
model (`brio/host/sim_timer_v1.hpp`) is written from the manual. The suite
runs on it for the three versions, and for version 1 with a CH32's habits, at
six core speeds, from a register access a cycle to one every two hundred, once
more with a pull-up on the first wire, and once with the letters in a row on a
console as slow as a board's, and
the model lists each rule of the manual the driver breaks on the way: one is a
failure. What this proves is the driver
against the description, not the silicon. The suite's own strength
was measured by breaking the driver on purpose: of 148 changes it told 147, and
the last made no difference.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_timer_v1)
build-cmake/host/test_st_timer_v1
```

**On a board** the suite is the application `test_st_timer_v1` of the family's
project, on three wires whose pads its opening comment lists. On an STM32 they
are nets of the board's table of wires (`test/st/nets_<family>.hpp`), the same
jumpers the other suites use, and one more on the STM32G474CE. Letters `a`,
`b`, `g`, `h`, `o`, `p`, `q`, `t` and `u` need none. `brio flash` writes it,
and `brio run <board> z` runs every letter and counts the verdicts. The desks
written are the STM32H562's (version 2), the STM32G474CE's (version 2), the
STM32G0B1CB's (version 3), and version 1's the STM32F411CE's and the CH32V203's
and CH32V303's.

**On a CH32 the board's own jumpers and its wires to another board come off the
suite's nets first.** The program's opening comment names them:

| Board | What comes off |
|---|---|
| WeAct CH32V203C8 | PA8-PA6 and PA8-PA7, which join the two nets; PB0-PA3; the pair's wires on PB6, PB12, PB13 |
| WeAct CH32V303CB | PA8-PA6 and PA8-PA7, which join the two nets; the pair's wires on PB6, PB12, PB13 |
| CH32V303VC board | PA6-PA1, which joins the two nets; PC6-PB8, PB12-PA15, PB13-PB3, the KEY's jumper on PA0; the pair's wires on PB6, PB0 |

On every desk nothing drives the meter's third input: letter `r` holds it low by
a pull-down, for the XOR takes it in. It is PB0, and on the STM32G474CE PA9 and
on the STM32F411CE PA2.

On the STM32G474CE the waves leave the first two channels of the source: the
jumpers the suites of that board share bring out no others. The direction output and the pulse at the match exist on channels 3 and 4 alone,
so there four verdicts of letter `n` are skipped; the STM32H562's desk judges
them.

**What it leaves out**: the second trigger output, which goes to the
converters alone; a bidirectional break driving its pad; the comparators and
the oscillators behind a multiplexer; the system break; `OCxFE`; the errata.

## On a CH32

The timers of WCH's CH32V003, CH32V006, CH32V203, CH32V303 and CH32X035 are
version 1: the registers, their places and their bits are the ones described
above, under other names (CTLR1, CTLR2, SMCFGR, DMAINTENR, INTFR, SWEVGR,
CHCTLR1 and 2, ATRLR, RPTCR, CHxCVR, DMACFGR and DMAADR for CR1, CR2, SMCR,
DIER, SR, EGR, CCMR1 and 2, ARR, RCR, CCRx, DCR and DMAR). This page and the
driver write ST's names. The description is held against WCH's device headers by
`test/wch_registers/compare.py`, which reads them from the directory
`$BRIO_WCH_HEADERS` names, for they may not be kept here, and is skipped without
it. Two timers are of another design and are not this driver's: TIM3 of the
CH32V006, which has a driver of its own ([its page](../ch32v00x/tim.md)), and
TIM3 of the CH32X035, which has none.

What a CH32 has not, its table says, and the driver asks while the program
compiles: 32-bit counters, but for the CH32V203RB's TIM5; the option register;
channel 4's complementary polarity (CC4NP); and a capture at both edges, for
CCxNP is a complementary output's polarity there and nothing else, so
`capture_channel()` refuses `TimCapturePolarity::both`. Two channels on one
input give the two edges. The pads of a timer move together, by one field of the
AFIO: `Tim<n>::remap(code)` of the family's header writes it, and a `TimPad` is
claimed with no function number.

### What it does otherwise

Its manuals say little of what follows, or the contrary. Each was measured on
the part named, with the driver the family had before this one.

| | an STM32, by its manual | a CH32, measured |
|---|---|---|
| an output while the counter is stopped | follows a forced mode at once | holds: one that has run keeps the level it had, one that never ran since its reset stays low, and a mode written meanwhile waits for the counter (CH32V203C8, V303VC, V006K8, X035F8) |
| `update()` on a stopped counter | sets the count to its start | loads the shadows and leaves the count (CH32V006K8, X035F8) |
| `capture_compare_event()` on an output channel | raises its flag, its interrupt and its DMA request | nothing (CH32X035F8, where the manual says it does, 12.4.6) |
| a channel's output while the timer is an encoder | - | does not reach the pad (CH32V203C8, V303CB, V303VC) |
| a pad in plain output mode | does not reach the timer (the STM32F4: [its page](../stm32f4/tim.md)) | reaches it: the port can make the edges a capture, an external clock or a break sees (CH32V203C8, V303CB, V303VC) |
| CR1 after a reset | 0 | 0x2000 on the CH32X035F8: bit 13, which its manual calls reserved |

What follows from them for a program:

- **A level is forced with the counter running**, and the pad is claimed after
  `enable(true)`: claimed before, it is driven low until the counter runs. The
  tasks start the counter in `setup()`.
- **A down counter starts at its period** because `configure()` writes the count
  itself and does not leave it to the update.
- **`configure()` keeps the bits of CR1 that the description has not got**, the
  CH32X035's bit 13 and the capture extras of the CH32V00x among them.
- **A break that stands holds its flag.** BIF rises again as soon as it is
  cleared while the input is at its active level (CH32V006K8, V303VC): a handler
  that only clears it is entered again at once, for ever. It masks the break
  interrupt until the input has returned.

**The encoder's modes 1 and 2 may be the other way round.** Every one of WCH's
manuals gives mode 1 the edges of TI2 and mode 2 those of TI1 (CH32V003 10.4.3,
CH32V00X 11.4.3, CH32FV2x_V3x 14.4.3, CH32X035 12.4.3). Of ST's, RM0390 says that
too, while RM0090, RM0383 and RM0481 say the contrary, which is what
`TimSlaveMode` and the suite's letter `j` take. No measurement here tells which
one a chip does. Mode 3, `TimEncoder`'s default, counts both inputs and is
not touched; the first two count two a cycle on either reading, in the same
direction, and differ only in which input's edges they count.

### What is WCH's own

| | where | the verb |
|---|---|---|
| dead time without a break unit | the CH32V006's TIM2 (DTCR, at BDTR's place) | `Tim<2>::pair_dead_time()`, and `TimPairPwm` over it |
| the captured level in bit 16 of CCRx, and 0xFFFF for a capture after an overflow (CAPLVL, CAPOV) | the CH32V003, V006 and X035 | `capture_extras()`, `captured_level()` on the CH32V00x; none on the CH32X035 |
| outputs that float while the counter is stopped (OE_MODE) | the CH32V006 | `outputs_float_when_stopped()` |
| both edges of a pulse in one register (AUX, at OR's place) | the CH32V303, on some lots | `dual_edge_capture()`, which asks the die |
| a comparator as a break input (CMP_BK), an alternate output (SPEC) | the CH32X035 | none |

### What it costs

`isr()` and a duty are what they are on an STM32: on the CH32V003 a tick's
handler body is fifteen instructions, its counter and its return included, with
one load of DIER, one of SR and one store of SR. The registers are read and
written as words; WCH's own header describes most of them as halfwords at every
fourth address, and the figures measured on these chips were taken through
halfwords.

**No CH32 has run this driver yet.** On a board the suite is
`ch32vx03/src/apps/test_st_timer_v1.cpp`, for the CH32V203 and the CH32V303; the
other two families keep a short suite of what is WCH's own.

## Bench findings

What was measured belongs to the chip it was measured on and is on the
family's page: PWM, dead time, breaks, encoder, meters and interrupts on
[the STM32F4's](../stm32f4/tim.md), [the STM32G0's](../stm32g0/tim.md) and
[the STM32H5's](../stm32h5/tim.md), and on the CH32's three. Those figures were taken with each
family's own driver before this one replaced it; this driver has passed the suite
on the STM32H562RG.

Measured on the block itself, on the STM32H562RG at 250 MHz, every bus
undivided:

- **An event by software**, in no-operations of the core between the store of
  EGR and what follows, two of them to a cycle, 0 being the one right behind
  the other (TIM1, TIM2 and TIM3; the flag of UG on TIM6 and TIM15 too):

  | What follows | comes too early behind | is in time from |
  |---|---|---|
  | UG, then a store of SR: the flag stands | 0 to 3 (TIM2: 0 to 2) | 4 (TIM2: 3) |
  | UG, then a store of CNT: it is lost | 0 and 1 (TIM2: 0) | 2 (TIM2: 1) |
  | CC1G, then a load of CCR1: the old capture | 0 to 3 | 4 |
  | UG, CC1G or COMG, then loads of SR: no flag | the first load | the second |

  The prescaler in force does not move them (TIM2 at 0 and at 999). A store of
  SR straight behind CC1G, COMG, TG, BG or B2G clears their flag, and a load
  straight behind TG, BG or B2G finds it. With one load of SR between, no flag
  was left and no count lost in 2000 tries on each of the fourteen timers, and
  no old capture read on the twelve that capture; the store, the load and the
  store behind it are 11 cycles, the reading of the cycle counter included.
- **UDIS or CEN stored straight behind UG** does not stop the prescaler from
  being loaded.
- **The index at rest**, its line raised and lowered while the encoder stands,
  in each of the four states, for each `position`, reached either way: the
  count moves in the state named and in no other, as "The encoder's index acts
  in one state" tells.

**What it costs.** `isr()` is a load of DIER, a load of SR and one store of
SR, a duty is one store after at most one load, and an update, a capture or a
commutation by software one store and one load, on every family.

## Not covered yet

Driver gaps:

- **A task over the DMA**: a duty table played into a compare register or a
  run of captures harvested. The requests, the addresses and the burst are
  here; the task is born with its first user.
- **The debugger's freeze bits** (DBGMCU), which stop a counter while the core
  is halted: another block's register.
- **What a CH32 has with no verb**: CMP_BK and SPEC of the CH32X035, and its
  capture extras, each with its reason on [its page](../ch32x035/tim.md).
- **`TIMx_OR1`** where a chip has one and its family's page names no function
  for it.

Implemented, not bench-verified: versions 1 and 3 in this form, and
on a CH32 which input the encoder's modes 1 and 2 count. Of version 2,
the pulse on compare, channels 5 and 6,
the second break from its pad, the bidirectional breaks, the slave mode's
preload and the trigger outputs' second half are judged by their register bits
alone, or only compiled where "What it leaves out" names them.
