# The general timer, versions 1, 2 and 3 of ST's block

This page is for a programmer who needs a timer of an STM32 for something
other than the kernel's time: a PWM output, a complementary pair with dead
time, a measured period or interval, an event counter, a periodic
interrupt, a one-shot pulse, a quadrature encoder. The kernel's own time
runs on each family's timebase, and the low-power timers are another block.

The versions are one design that grew, and one driver,
`brio/st/timer_v1.hpp`, serves the three ([README.md](README.md) says what a
version is and how its description is proven):

| Version | Families | What it has beyond the one before |
|---|---|---|
| 1 | STM32F4 | - |
| 3 | STM32G0 | output modes of four bits (retriggerable one-pulse, combined and asymmetric PWM), a combined reset and trigger mode, channels 5 and 6, a second break, break filters, the input and trigger multiplexers (TISEL, AF1), the update flag copied into the count |
| 2 | STM32G4, STM32H5 | dithering, the encoder's further modes and its index, the pulse on compare and the direction output, a dead time for each edge, the slave mode's preload |

(The numbers are the order the versions were met in, not an order of
growth.) Section numbers 43.n to 47.n on this page are RM0481's, the
STM32H5's manual, whose chapters have the whole line; the older manuals
describe what they have in the same words.

What a chip decides around the block - which timers it has, their addresses,
clocks, vectors, DMA requests, what is behind an internal trigger or an input
code - is on the family's page: [the STM32F4's](../stm32f4/tim.md), [the
STM32G0's](../stm32g0/tim.md), [the STM32G4's](../stm32g4/tim.md) and [the
STM32H5's](../stm32h5/tim.md).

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
an update by software, which loads both, and clears the flag it raised.

**A compare value is preloaded, by choice.** The preload is off out of reset
and a write to a compare register then acts at once and can cut a pulse
short. Every output `output_channel()` configures has it on, so a duty is
taken at the next update; `TimChannelConfig::preload = false` gives the
register without it. `TimOnePulse` uses that: a one-pulse timer sees no
update between its configuration and its trigger, and a preloaded compare
would make the pulse from the old value.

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

**The encoder's index acts on a step.** Counting up, the counter goes to 0 on
the step into the state that `position` names; counting down, to the period on
the step out of it (43.3.25), which is the same position of the shaft. An
index that comes and goes while the encoder stands still reset nothing on the
STM32H562 ([its page](../stm32h5/tim.md)).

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
| version 2 alone | `index(TimIndexConfig)`, `pulse_generator()`, `TimConfig::dithering` |
| the DMA's half | `dma_burst()`, `dma_burst_off()`, `dmar_address()`, `ccr_address(ch)` |

Free functions: `tim_itr(k)` the trigger code of ITRk, `tim_itr_index()` its
inverse, `tim_dead_time_ticks(code)` and `tim_dead_time_code(ticks)`, which
finds the shortest dead time not under the one asked for.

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
`test/st/timer_v1_suite.hpp`. **No board has run it: it has run on the
block's model only.**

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
| `e` | captures: edges, prescaler, filter, overcapture, the meters |
| `f` | one pulse, triggered, fired by hand and retriggerable |
| `g` | the repetition counter, counting up and centre-aligned |
| `h` | the slave controller: counting, gated, reset, trigger, the combined modes |
| `i` | ETR as a clock, and an output cleared by OCREF_CLR |
| `j` | the encoder in each mode, both ways, inverted, filtered, at speed |
| `k` | the encoder's index: at a step, in each direction, at the state asked, the first alone |
| `l` | the complementary pair, seven dead times and one for each edge |
| `m` | the break from a pad and by software, the idle level, AOE, OSSI and OSSR against a pull, what each LOCK level freezes and lets move, the second break |
| `n` | the other output modes |
| `o` | interrupts: a tick, the mask of `isr()`, the lines of an advanced timer, each flag on its own, two timers on one line |
| `p` | the DMA burst at the update |
| `q` | dithering |
| `r` | an input taken from inside the chip, the XOR of the inputs |
| `s` | the commutation event |
| `t` | `release()`, and what a timer refuses |
| `u` | the bits each function writes, and that it leaves its neighbours' alone |

A letter a version or a desk has nothing for skips itself with its reason.

**On a PC** the pads, the DMA and the interrupts are simulated too, and the
model (`brio/host/sim_timer_v1.hpp`) is written from the manual. The suite
runs on it for the three versions, at six core speeds, from a register access
a cycle to one every two hundred, and the model lists each rule of the manual
the driver breaks on the way: one is a failure. What this proves is the driver
against the description, not the silicon. Of 134 changes made to the driver on
purpose the suite tells 133, and the last, the count left to the software
update that zeroes it anyway, makes no difference.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_timer_v1)
build-cmake/host/test_st_timer_v1
```

**On a board** the suite is the application `test_st_timer_v1` of the family's
project, on three wires whose pads its opening comment lists. Letters `a`,
`b`, `g`, `h`, `o`, `p`, `q`, `t` and `u` need none. `brio flash` writes it,
and `brio run <board> z` runs every letter and counts the verdicts. The desks
written are the STM32H562's (version 2), the STM32G474CE's (version 2), the
STM32G0B1CB's (version 3) and the STM32F411CE's (version 1).

**What it leaves out**: the second trigger output, which goes to the
converters alone; a bidirectional break driving its pad; the comparators and
the oscillators behind a multiplexer; the system break; `OCxFE`; the errata.

## Bench findings

What was measured belongs to the chip it was measured on and is on the
family's page: PWM, dead time, breaks, encoder, meters and interrupts on
[the STM32F4's](../stm32f4/tim.md), [the STM32G0's](../stm32g0/tim.md) and
[the STM32H5's](../stm32h5/tim.md). Those figures were taken with each
family's own driver before this one replaced it: **this driver has run on no
silicon.**

**What it costs.** `isr()` is a load of DIER, a load of SR and one store of
SR, and a duty is one store after at most one load, on every family.

## Not covered yet

Driver gaps:

- **A task over the DMA**: a duty table played into a compare register or a
  run of captures harvested. The requests, the addresses and the burst are
  here; the task is born with its first user.
- **The debugger's freeze bits** (DBGMCU), which stop a counter while the core
  is halted: another block's register.
- **`TIMx_OR1`** where a chip has one and its family's page names no function
  for it.

Implemented, not bench-verified: everything on this page in its new form. Of
the parts no family's earlier driver ran either, the combined and asymmetric
PWM modes, the pulse on compare, the retriggerable pulse, channels 5 and 6,
the second break from its pad, the bidirectional breaks, the slave mode's
preload and the trigger outputs' second half are judged on the model alone, or
only compiled where "What it leaves out" names them.
