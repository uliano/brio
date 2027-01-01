# Low-power timer, version 1b of ST's block

This page is for a programmer who needs a timer that keeps working while
the chip sleeps: a periodic wake from Stop, a PWM that runs off the
32.768 kHz crystal, a pulse counter that needs no oscillator at all, a
timeout that a hardware trigger keeps feeding, a quadrature input. The
block is version 1b of ST's LPTIM: a 16-bit up-counter with a power-of-two
prescaler, one autoreload, one compare value and one output. The STM32G0
and the STM32G4 carry it, and one driver, `brio/st/lptim_v1b.hpp`, serves
both ([README.md](README.md) says what a version is and how its
description is proven). The STM32H5's timer is version 2a, with channels
and captures and the opposite rule for its interrupt enables: another
driver and another page, [lptim_v2a.md](lptim_v2a.md).

Section numbers 26.n on this page are RM0444's, the STM32G0's manual. In
RM0440, the STM32G4's, section 26.4.n is 33.4.(n - 1) and the register
26.7.n is 33.7.n. The two parts' registers differ in one place, where an
input's source is chosen: CFGR2 on the STM32G0, OR on the STM32G4; and the
STM32G4's trigger selection has a fourth bit.

What a chip decides around the block - its instances, their clocks,
triggers, input sources, interrupt lines, wake lines and pads - is on the
family's page: [the STM32G0's](../stm32g0/lptim.md) and
[the STM32G4's](../stm32g4/lptim.md).

A program includes its family's `lptim.hpp` and writes the names that
header gives. `Lptim<n>` is the instance, one function per register fact.
The tasks over it are the shapes a program uses, a task being a type that
sets the timer up for one job and gives that job's verbs: `LptimPwm`,
`LptimPeriodicTick`, `LptimCounter`, `LptimPulseCounter`, `LptimTimeout`,
`LptimEncoder`. They are aliases of this driver's `LptimV1b...` classes
over the family's table, and a program names neither the classes nor the
table.

The smallest use, a periodic interrupt on the crystal that keeps running
in Stop (the vector's name is the STM32G0B1's):

```cpp
using Beat = brio::LptimPeriodicTick<brio::Lptim<1>>;

brio::Lptim<1>::init();                                   // bus clock on, the block reset
brio::Lptim<1>::kernel_clock(brio::LptimClock::lse);      // the crystal already running
if (!Beat::setup(brio::LptimPrescaler::div32, 1023)) {    // 1 Hz: 32768 / 32 / 1024
    // no kernel clock, or the timer was already enabled: no beat
}
(void)brio::Lptim<1>::wake_line(true);                    // or the interrupt does not end a Stop
brio::Nvic::enable(brio::Lptim<1>::irq());

extern "C" void TIM6_DAC_LPTIM1_IRQHandler() { (void)brio::Lptim<1>::isr(); }
```

What decides correctness even there. The kernel clock is chosen before
the configuration, and the oscillator it names must be running. The
configuration is written while the timer is disabled, the compare and the
autoreload while it is enabled, and a write to those two is not finished
when the store returns. `disable()` is a peripheral reset and forgets the
configuration. Flags are cleared in the interrupt handler, which
`isr()` does in the order an erratum asks for.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0444 Rev 6, chapter 26 (STM32G0) | the block; the section numbers of this page |
| RM0440 Rev 9, chapter 33 (STM32G4) | the same chapter |
| ES0548 Rev 3, 2.8.1 and 2.8.2 (STM32G0B1/C1) | the device may not enter Stop after ENABLE is cleared; the interrupt line may stay high after a flag is cleared |
| ES0418 Rev 5, 2.9.1 and 2.9.2 (STM32G071/081) | the same two items |
| ES0487 Rev 6, 2.7.1 and 2.7.2 (STM32G031/041) | the same two items |

The STM32G4's errata sheet was not read for this block: whether it lists
the two items is not known here, and the driver answers both on every chip.

Driver: `brio/st/lptim_v1b.hpp`, over `brio/st/lptim_common.hpp`, the half
it shares with version 2a, and the register descriptions
`brio/st/regs/lptim_v1b.hpp` and `brio/st/regs/lptim_v1b_g4.hpp`; the
family's names in `stm32g0/lptim.hpp` and `stm32g4/lptim.hpp`. On the
STM32G0 two headers build on it: the kernel's tickless timebase
(`stm32g0/lptim_ticker.hpp`, [platform.md](../stm32g0/platform.md)) and a
sleep site ([pwr.md](../stm32g0/pwr.md)).

Test suite: `test/st/lptim_v1b_suite.hpp`, one for every chip that carries
the block ("The suite" below).

## What the silicon does

**The counter's clock is chosen twice.** The RCC picks the kernel clock,
one of four on both families. Then CFGR.CKSEL decides whether the counter
counts that clock or the edges of its own Input1. With Input1 as the
clock no oscillator has to run (26.4.4): the pulse counter. With the
kernel clock and COUNTMODE set, Input1 is sampled instead, which loses
nothing at the start and needs a kernel clock faster than the input and
the prescaler at 1 (26.4.12).

**The two halves have opposite rules.** The bus's side and the counter's
side are different clock domains, and each register is written on one side
of ENABLE only:

| register | written | section |
|---|---|---|
| CFGR, the inputs' source (CFGR2 or OR), IER | while disabled | 26.7.4, 26.7.9, 26.7.3 |
| CMP, ARR | while enabled | 26.7.6, 26.7.7 |
| the start and reset bits of CR | while enabled; the hardware discards them otherwise | 26.4.7, 26.7.5 |

The silicon does not enforce the first row: a CFGR store under ENABLE
lands (measured on the STM32G0B1), and what the chapter forbids is what
the counter then does with it. So every verb checks its side and refuses,
writing nothing.

**A write to CMP or ARR crosses.** 26.4.11 forbids a second write before
CMPOK or ARROK has risen, with "unpredictable results" otherwise. The
store (`set_cmp`, `set_arr`) and the observation (`cmp_ok`, `arr_ok`, the
bounded `wait_...`) are separate verbs, and every task spends them, but for
the pulse counter clocked by its input.

A flag left standing by the write before says nothing of the new one, so it
is cleared before the store. With an interrupt enabled only the handler may
clear it (the second erratum below), and there are two ways. With ARROK's or
CMPOK's own interrupt enabled too, `isr()` returns the flag once for each
write that lands. Without it, the program lets the time pass: a write lands
within four counts of the counter. `LptimPeriodicTick::set_period()` is the
second case: another `set_period()` comes after two ticks at least, a whole
period lying between them, where both periods are of 3 or more.

**With Input1 as the clock, a write lands with the edges.** The input
then clocks the kernel logic as well as the counter (26.4.12), so ARROK
and CMPOK rise only once edges arrive, and the first five of them are
lost to the count. The setup therefore writes each register once and
returns without waiting. A program that writes ARR or CMP again waits
for the flag first, which is to wait for edges. A glitch filter is the
exception to "no oscillator": it is sampled by an internal clock, which
must be running (26.4.5, 26.4.12), and `configure()` refuses the filter
without one.

**Two errata are answered by construction.** Clearing ENABLE near an
interrupt can freeze the wake-up signal, after which the device cannot
enter Stop (ES0548 2.8.1); the workaround is to reset the block through
the RCC, so no verb writes a zero into ENABLE and `disable()` is that
reset. And with an interrupt enabled, a flag whose interrupt is not
enabled, cleared at the instant of a new event, leaves the interrupt line
"permanently stuck high" (2.8.2); the workaround is to clear flags in the
interrupt routine alone, those not enabled first. So `isr()` clears in
that order, and `clear_flags()` refuses outside a handler while any
interrupt is enabled. With none enabled a flag is cleared anywhere, which
is what the polled tasks do.

**The counter is read twice.** On a kernel clock asynchronous to the bus,
a read may fall on a change, and 26.7.8 asks for two reads that agree:
`count()`. With the counter at one count per core cycle the two never
agree, the value having moved, and `count_raw()` is the reader there; it is
also the only one under RSTARE, where a read resets the counter.

**The output** is high while the counter is above CMP and falls at the
autoreload match (26.4.10): high for ARR - CMP counts in a period of
ARR + 1. The chapter says it in words and gives neither number. It also
says that signals "up to the LPTIM clock frequency divided by 2 can be
generated", which settles the first: that is ARR = 1 with CMP = 0, high for
one count of two, where ARR - CMP + 1 would be an output that never falls.
The chapter wants CMP below ARR; equal to it, the match flag still rises every period and
the output stays low, which `LptimPwm` uses for a duty of zero.

What the block offers and brio does not use: nothing of its registers. Its
output can also feed a DMA request generator or another timer, which is
the chip's wiring.

## Types and verbs

`Lptim<n>` is the resource:

- `init()`, `release()`, `reset()`, `disable()`: the bus clock and the
  RCC's reset pulse. `bus_clock(on)`, `kernel_clock(LptimClock)` and its
  readback, `kernel_clock_running()`, `irq()`, `exti_line`, `regs()`.
- `configure(const LptimConfig&)`: CFGR, the inputs' source and IER, three
  stores. False, nothing written, while enabled, for a configuration
  `lptim_config_valid()` rejects, or for a filter with no kernel clock
  running (26.4.5). `configure<cfg>()` is the same with the configuration
  a constant: a wrong one does not compile. `interrupts(mask, on)` is IER
  alone.
- `enable()`, `enabled()`, `start_continuous()`, `start_single()`.
- `set_arr`, `arr`, `arr_ok`, `wait_arr_ok`; `set_cmp`, `cmp`, `cmp_ok`,
  `wait_cmp_ok`.
- `count()` (an `std::optional`, empty when no two reads agreed),
  `count_raw()`; `reset_count()` (COUNTRST, refused while one is pending
  and under RSTARE) and `reset_on_read(bool)` (RSTARE, refused while a
  COUNTRST is pending): 26.4.14 forbids using both and nothing in the
  silicon prevents it.
- `status()`, `clear_flags(mask)`, `clear_flags_raw(mask)`, `isr()`.
- `wake_line(bool)`, `pending_wake()`, and `debug_freeze(bool)` where the
  family's table has it.

`lptim_config_valid(n, cfg)` refuses CKPOL = 11; both edges of an external
clock; a sampled input or the encoder with a divided clock; the encoder
with an external clock or on an instance without it; a trigger or an input
source the instance or the part has not got; and an interrupt enable that
does not exist there.

`LptimPad<sel>` hands a pad to IN1, IN2, ETR or OUT. The alternate
function number is the data sheet's, and nothing in the code can check it.

The tasks:

| Task | What it is |
|---|---|
| `LptimPwm<L, top>` | a `PwmChannel` (util/pwm_channel.hpp) on the one output: `setup()`, `duty(v)`, `duty()`, `max` |
| `LptimPeriodicTick<L>` | an ARRM interrupt every `period + 1` counts; `set_period()` changes it under way |
| `LptimCounter<L>` | a free-running count carried to 32 bits by the ARRM interrupt |
| `LptimPulseCounter<L>` | the edges of Input1, as the clock or sampled |
| `LptimTimeout<L>` | a compare match when no trigger came in time (26.4.9) |
| `LptimEncoder<L>` | a position from IN1 and IN2 (26.4.15), where the instance has it |

**Contexts.** Everything that brings a timer up is setup's, in `main()` or
in an active object's handler (an active object is a brio task the kernel
serves one event at a time), never an interrupt handler's. The verbs that
wait are bounded by polls (`write_spins`, `read_spins`). Nothing masks
interrupts. `isr()` is two loads and at most two stores.
`LptimCounter::count32()` may be called from any context: it brackets the
count with the lap word and ARRM, and counts a wrap whose interrupt has not
run, so it is right under a mask shorter than half a period.

## How to use it

A PWM output (the pad and its function are the STM32G0B1's):

```cpp
constexpr brio::PinSel out{'B', 0, brio::PinFunction::af5};   // LPTIM1_OUT
using Lamp = brio::LptimPwm<brio::Lptim<1>, 999>;

brio::Lptim<1>::init();
brio::Lptim<1>::kernel_clock(brio::LptimClock::pclk);
brio::LptimPad<out>::claim();
if (!Lamp::setup(brio::LptimPrescaler::div128) ||
    !Lamp::duty(250)) {     // 250 counts in 1000, from the next period
    // the timer did not come up, or the write never landed: no lamp
}
```

A pulse counter with every oscillator off, the input being the clock
(`in1` is a pad's `PinSel`, and the program binds the vector to
`Pulses::isr()`):

```cpp
using Pulses = brio::LptimPulseCounter<brio::Lptim<1>>;

brio::Lptim<1>::init();
brio::LptimPad<in1>::claim_input(brio::PinPull::up);
if (!Pulses::setup_external(brio::LptimClockPolarity::falling)) {
    // the timer was already enabled: nothing is counted
}
// True says that the registers are written; no edge has been waited for.
// The first five active edges after the enable are lost (26.4.12).
const auto n = Pulses::count32();
```

A timeout that the RTC's alarm keeps feeding, 10000 counts long:

```cpp
using Watch = brio::LptimTimeout<brio::Lptim<1>>;

(void)Watch::setup(brio::LptimTrigger::rtc_alarm_a, brio::LptimTriggerEdge::rising, 10'000);
```

A software start cannot feed a timeout: `setup()` refuses it.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/lptim_v1b_suite.hpp`, over the letters it shares with version 2a
(`test/st/lptim_suite_parts.hpp`). **No board has run it: it has run on the
block's model only.** It needs no wire. Every input is walked by its own
pad's pull and the output is read back on its own pad, so nothing may hold
those pads. Most letters time the counter on the crystal, in whole periods,
against the desk's cycle counter.

| Letter | What it judges |
|---|---|
| `a` | the reset values, each field of CFGR where the chapter draws it, every refusal, what each side of ENABLE takes, the kernel clock's selection, the wake line, `disable()` and `release()` |
| `b` | the inputs' source register, the interrupt enables, a flag refused outside the handler while an interrupt is enabled |
| `c` | ARROK, CMPOK and the start in kernel clocks; COUNTRST and RSTARE, and each kept from the other; a compare's latency under a divided clock |
| `e` | the count over each of the eight dividers, on the bus clock, and the rate on the crystal, on every instance, on the LSI and on the HSI16 |
| `f` | the autoreload and the compare rewritten under way, with the preload and without |
| `g` | the output: high time and period at four duties, inverted, one pulse, set-once, a compare equal to the autoreload |
| `h` | one-shot, continuous, and from one to the other |
| `i` | the trigger's edges, its filter, a trigger ignored while the counter runs, the time-out and its interrupt; whether set-once discards a second trigger is printed |
| `j` | with Input1 as the clock, the setup's answer before the first edge and, apart, 15 counted of 20 edges; sampled, 20, or 40 on both edges, the filter, a source inside the chip |
| `k` | the encoder's three sub-modes, forward, back and through zero, UP and DOWN |
| `o` | one interrupt entry for each event, the order in which flags are cleared, the periodic tick |
| `p` | the 32-bit count through three periods and across a wrap under a mask |

A family adds a letter `t` for the connections its table names.

**On a PC** the suite runs on the block's model
(`brio/host/sim_lptim_v1b.hpp`), in both of the version's forms, at six
core speeds; the model lists each rule of the manual the driver breaks on
the way, and one is a failure. It runs there once more letter after letter
with a console that takes a serial line's time, so that a verdict that rests
on how soon the one before it was printed fails. Beside the letters the
program stages what no board can: an oscillator that stops, a comparator's edge on an input or
a trigger, a pulse counter with every clock stopped, a read begun at every
distance from a wrap.

The suite's own strength was measured by breaking the driver on purpose: of
109 changes, each in a place a person gets wrong, the suite and those cases
tell 107, and the other two make no difference: both are the test for a duty
at or past the longest one, which gives the same value one count further on.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_lptim_v1b)
build-cmake/host/test_st_lptim_v1b
```

## Bench findings

Measured on the STM32G0B1RE at 64 MHz, with an earlier form of this
driver whose register sequences are these, unless a finding names another
chip. None was measured on an STM32G4.

- **The latencies are kernel clocks.** On the crystal, the enable and the
  first ARR write to ARROK take 125 to 152 us, and CNTSTRT to the
  counter's first move 122 us; on PCLK the same steps take 2 us and 1 us.
  A window opened on the first read after a start counts the late start as
  missing pulses.
- **A compare lands two to three counts after its store, in counts of the
  prescaled clock**: 72 to 93 us on the crystal at a divider of 1, 2.0 to
  2.8 ms at 32. A compare placed three counts ahead at 32 is missed for a
  whole period.
- **The match flag rises one count after the counter equals CMP**, at
  every distance tried (4, 5, 6, 10, 40 counts); a compare that lands on
  top of its own equality fires at CMP + 2. A compare equal to ARR matches
  like any other.
- **A period is ARR + 1 counts**: 64000 cycles at ARR = 499 on PCLK / 128,
  within 64 over two hundred periods.
- **The high time follows CMP**: 1000, 750 to 753, 500 to 502, 249 to 252
  and 100 to 102 per mille for CMP = 0, 249, 499, 749 and 899 at
  ARR = 999, by a sampler that resolves 14 per mille. That alone does not
  tell ARR - CMP counts from ARR - CMP + 1; the output at half the kernel
  clock, below, does.
- **CMP = ARR gives a flat low**, to the same sampler.
- **A later trigger is not discarded by set-once**, against 26.4.8: a
  second edge after the first cycle has stopped starts the counter again.
  What set-once keeps is the output's level.
- **The output reaches half the kernel clock**: ARR = 1 with CMP = 0 on the
  crystal gave 3277 rising edges in 200 ms, counted by a DMA channel, on
  both instances. So with CMP = 0 the output falls in every period: it is
  high for ARR - CMP counts, one of the two here, and not for
  ARR - CMP + 1.
- **The lost edges are exactly five** with Input1 as the clock, on the
  rising edge and on the falling one; none when it is sampled.
- **Both filters are thresholds**: at one sample every 30.5 us, eight
  samples reject ten pulses of 60 us and pass ten of 2 ms.
- **A trigger while the counter runs is ignored and does not set EXTTRIG**
  (26.7.1).
- **The encoder counts as table 144 says**: 32 steps give 16, 16 and 32
  counts in the three sub-modes, both ways, and UP and DOWN mark each
  change of direction.
- **A pad handed to an input of the timer still follows its own pull**,
  which is what lets the suite do without wires.
- **A compare match is an event of every period**: a compare left standing
  wakes the chip for ever. And CMP is zero out of reset, so a counter
  started before the compare is placed matches on its first count.
- **A flag's clear lands at once** even with a 32 kHz kernel clock: ISR
  reads it gone in the instruction after the store.
- **CFGR2 keeps eight bits** on the STM32G0B1: each input's field is four
  bits wide, as the device header declares it, where 26.7.9 draws two. The
  two upper codes of each name nothing.

## Not covered yet

- **On silicon, this form of the driver**: no STM32G0 and no STM32G4 has
  run the suite. The STM32G4 has run nothing of this block.
- The high time to the count, but for ARR = 1 with CMP = 0. The suite's
  letter `g` times it at three duties in a period of 50, to the nearest
  count, and prints what it finds: a count more than the duty would be
  ARR - CMP + 1. Version 2a was found to be ARR - CMP there, on an
  STM32H562 ([lptim_v2a.md](lptim_v2a.md)).
- The latency of a write on the STM32G4, and whether set-once discards a
  second trigger there.
- `debug_freeze()`: the bit is written and read back; nothing here halts a
  core to watch the counter stop.
- ES0548 2.8.1 is not staged: it needs the ENABLE clear this driver has no
  verb for, and its failure is a chip that cannot enter Stop.
- The start verbs read CR and write it back, so a start issued while a
  COUNTRST is pending writes COUNTRST again, against 26.7.5's caution. A
  program that resets a counter waits for `count_reset_pending()` to fall
  before it starts it again.
