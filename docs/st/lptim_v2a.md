# Low-power timer, version 2a of ST's block

This page is for a programmer who needs a timer that keeps working while
the chip sleeps: a periodic wake, a PWM off the 32.768 kHz crystal, the
capture of a slow clock, a pulse or quadrature counter. The block is
version 2a of ST's LPTIM: a 16-bit up-counter with a power-of-two
prescaler, an autoreload, a repetition counter and up to two channels, each
a compare output or an input capture. The STM32H5 carries it, and its
driver is `brio/st/lptim_v2a.hpp` ([README.md](README.md) says what a
version is and how its description is proven). The timer of the STM32G0 and
the STM32G4 is version 1b, one compare value and the opposite rule for the
interrupt enables: another driver and another page,
[lptim_v1b.md](lptim_v1b.md).

Section numbers 48.n on this page are RM0481's, the STM32H5's manual. What
the chip decides around the block - its instances, their clocks, triggers,
capture sources, interrupt and wake lines - is on the family's page,
[the STM32H5's](../stm32h5/lptim.md), which also holds the kernel's tickless
timebase built on this timer.

A program includes its family's `lptim.hpp` and writes the names that
header gives. `Lptim<n>` is the instance, one function per register fact.
The tasks over it - a task being a type that sets the timer up for one job
and gives that job's verbs - are `LptimPwm`, `LptimPeriodicTick`,
`LptimCounter`, `LptimCapture` and `LptimEncoder`. They are aliases of this
driver's `LptimV2a...` classes over the family's table, and a program names
neither the classes nor the table.

The smallest use, a periodic interrupt on the crystal that keeps running
in Stop:

```cpp
using Beat = brio::LptimPeriodicTick<brio::Lptim<1>>;

brio::Lptim<1>::init();                                   // bus clock on, the block reset
brio::Lptim<1>::kernel_clock(brio::LptimClock::lse);      // the crystal already running
if (!Beat::setup(brio::LptimPrescaler::div32, 1023)) {    // 1 Hz: 32768 / 32 / 1024
    // no kernel clock, or the timer was already enabled: no beat
}
brio::Nvic::enable(brio::Lptim<1>::irq());

extern "C" void LPTIM1_IRQHandler() { (void)brio::Lptim<1>::isr(); }
```

**What decides correctness: the registers take a write only on one side of
ENABLE, and a write is not done when the store returns.** CFGR is written
with the timer disabled; DIER, ARR, RCR and the compares only with it
enabled. None of those five may be written a second time before its OK flag
has risen (48.4.11, 48.7.9). The driver refuses a write on the wrong side
and the tasks spend the handshakes.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0481 Rev 6, chapter 48 (STM32H5) | the block; the section numbers of this page |
| ES0565 Rev 9, 2.11.1, 2.11.2, 2.11.3 (STM32H562, revision X) | the device may not enter Stop after ENABLE is cleared; the one-shot with an odd repetition; a DIER write clears the flag it changes |
| ES0621 Rev 3, 2.10.1, 2.10.2, 2.10.3 (STM32H523, revision A) | the same three |

Driver: `brio/st/lptim_v2a.hpp`, over `brio/st/lptim_common.hpp`, the half
it shares with version 1b, and the register description
`brio/st/regs/lptim_v2a.hpp`; the family's names in `stm32h5/lptim.hpp`.

Test suite: `test/st/lptim_v2a_suite.hpp` ("The suite" below).

## What the silicon does

**Three sides with three rules.** CFGR and CFGR2 are written while
disabled (48.7.10, 48.7.15); DIER, CCR1, CCR2, ARR and RCR while enabled;
a channel's fields in CCMR1 while that channel is not (48.7.17). Every verb
checks its side and refuses, writing nothing.

**Five writes cross into the kernel clock's domain**: ARR, RCR, CCR1, CCR2
and DIER, with ARROK, REPOK, CMP1OK, CMP2OK and DIEROK for the landing. The
store and the observation are separate verbs. CCMR1 has a rule in time
instead: a second write no sooner than three prescaled kernel clocks after
the first, which is why `channel()` writes every field of a channel, its
enable included, in one store. Two `channel()` calls in a row on a timer
already enabled are the caller's to space.

**With Input1 as the clock, a write lands with the edges.** The input
then clocks the kernel logic as well as the counter (48.4.12), so ARROK,
DIEROK and the others rise only once edges arrive, and the first five of
them are lost to the count. The setup therefore writes each register
once and returns without waiting. A program that writes one of them
again waits for its flag first, which is to wait for edges. A glitch
filter is the exception to "no oscillator": it is sampled by an internal
clock, which must be running (48.4.5, 48.4.12), and `configure()`
refuses the filter without one.

**Writing an enable clears its flag** (ES0565 2.11.3), and an enable set
after its flag has risen asserts no interrupt (the note of 48.6). So
`interrupts()` is setup's, before the events it arms can happen, and the
tasks write DIER once.

**ENABLE is never cleared.** ES0565 2.11.1: the wake-up signal may freeze
and keep the device out of Stop. `disable()` is an RCC reset pulse and
forgets the configuration.

**The one-shot with an odd repetition.** ES0565 2.11.2: with an APB clock
slower than the kernel clock, the autoreload and the compare must be at
least KER / (2 x APB). `lptim_one_shot_safe()` computes it;
`start_single()` does not call it, knowing neither rate.

**The counter is read twice** (48.4.14): `count()` returns two reads that
agree, `count_raw()` one, which is all RSTARE allows, a read being a reset
there.

**The output** is high while the counter is above the channel's compare
value and falls at the autoreload match (48.4.19); a period is ARR + 1
counts. The compare must stay below ARR (48.4.10, 48.7.13), so the output
can be neither always low nor always high.

**The capture** takes the count some counts after the edge, more with a
filter: table 541, `lptim_capture_offset()`. The offset cancels in an
interval between two captures.

**An instance may lack a part**: LPTIM4 of the STM32H562 has no channels,
one compare value, an output whose polarity is WAVPOL's, no capture and no
encoder (table 527). Every instance has the same register map, so the
chip's table says it, and a verb that names a missing part refuses.

What the block offers and brio does not use: the three DMA requests, of the
update and of each capture.

## Types and verbs

`Lptim<n>` is the resource. Channels count from 0 in every verb and task:
0 is CH1, 1 is CH2.

- `init()`, `release()`, `reset()`, `disable()`, `bus_clock(on)`,
  `kernel_clock(...)`, `kernel_clock_running()`, `irq()`, `exti_line`,
  `regs()`.
- `configure(const LptimConfig&)`: CFGR and CFGR2, refused while enabled,
  for what `lptim_config_valid()` rejects, and for a filter with no kernel
  clock running (48.4.5).
- `channel(ch, const LptimChannelConfig&)`: one channel, an output or a
  capture, refused while it is enabled.
- `enable()`, `enabled()`, `start_continuous()`, `start_single()`.
- The enabled side: `interrupts(mask, on)`, `set_arr`, `set_compare(ch, v)`,
  `set_repetition`, each with its `..._ok()` and its bounded `wait_...`.
- `count()`, `count_raw()`, `reset_count()`, `reset_on_read(bool)`: the
  last two are kept apart, which 48.4.14 asks and nothing in the silicon
  does.
- `status()`, `clear_flags(mask)`, `isr()`, `wake_line(bool)`.

`lptim_bring_up<L>(config, interrupts, arr, channel_1, channel_2)` is the
sequence every task's `setup()` runs, for a program with a shape of its
own.

| Task | What it is |
|---|---|
| `LptimPwm<L, ch, top>` | a `PwmChannel` (util/pwm_channel.hpp) on one channel |
| `LptimPeriodicTick<L>` | an ARRM interrupt every `period + 1` counts |
| `LptimCounter<L>` | a free-running count carried to 32 bits by the ARRM interrupt |
| `LptimCapture<L, ch>` | the interval between captures of a pad or of a clock inside the chip |
| `LptimEncoder<L>` | a position from IN1 and IN2 |

**Contexts.** Everything that brings a timer up is setup's, in `main()` or
in an active object's handler (an active object is a brio task the kernel
serves one event at a time), never an interrupt handler's. The waits are
bounded by polls (`write_spins`, `read_spins`). Nothing masks interrupts.
`isr()` is two loads and one store, `clear_flags()` one store, legal
anywhere. `LptimCounter::count32()` may be called from any context: it
brackets the count with the lap word and ARRM, and counts a wrap whose
interrupt has not run, so it is right under a mask shorter than half a
period.

## How to use it

A PWM off the crystal on PB4 (LPTIM1_CH2 of the STM32H562, AF4), 100 counts
a period, a quarter high:

```cpp
using Pwm = brio::LptimPwm<brio::Lptim<1>, 1, 99>;   // channel 1 is CH2
brio::Lptim<1>::init();
brio::Lptim<1>::kernel_clock(brio::LptimClock::lse);
brio::LptimPad<brio::PinSel{'B', 4, brio::PinFunction::af4}>::claim();
if (!Pwm::setup() || !Pwm::duty(25)) {   // high while CNT > 74: CNT 75..99, 25 counts
    // the timer did not come up, or the write never landed: no output
}
```

`duty(0)` gives one count high a period (the compare at ARR - 1) and
`duty(99)` 99 counts of 100.

The LSE weighed against the bus clock with no pad, channel 2 capturing
every eighth edge:

```cpp
using Lse = brio::LptimCapture<brio::Lptim<1>, 1>;   // channel 1 is CH2
brio::Lptim<1>::init();
brio::Lptim<1>::kernel_clock(brio::LptimClock::pclk);
// divider code 3: a capture every eighth edge (CCMR1's IC2PSC)
const bool ok = Lse::setup(brio::LptimPrescaler::div16, brio::LptimCapture2Source::lptim1_lse, 3);
// Lse::interval(): eight LSE periods in 15.625 MHz counts at 250 MHz, 3814.7 nominal
```

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/lptim_v2a_suite.hpp`, over the letters it shares with version 1b
(`test/st/lptim_suite_parts.hpp`). **No board has run it: it has run on the
block's model only.** It needs no wire. Every input is walked by its own
pad's pull, the output is read back on its own pad, and the captures reach
the two slow oscillators inside the chip. Most letters time the counter on
the crystal, in whole periods, against the desk's cycle counter.

| Letter | What it judges |
|---|---|
| `a` | the reset values, each field of CFGR where the chapter draws it, every refusal, what each side of ENABLE takes, the kernel clock's selection, the wake line, `disable()` and `release()` |
| `b` | CCMR1 and CFGR2 bit by bit, two compare values with two flags, the repetition, an instance without channels |
| `c` | ARROK, CMPxOK and the start in kernel clocks; COUNTRST and RSTARE, and each kept from the other |
| `d` | the interrupt enables and DIEROK |
| `e` | the count over each of the eight dividers, on the bus clock, and the rate on the crystal, on every instance, and on the LSI |
| `f` | the autoreload and the compare rewritten under way, with the preload and without |
| `g` | the output: high time and period at four duties, inverted, one pulse, set-once |
| `h` | one-shot, continuous, and from one to the other |
| `i` | the trigger's edges, its filter, a trigger ignored while the counter runs, the time-out; skipped where the board has no pad for it |
| `j` | with Input1 as the clock, the setup's answer before the first edge and, apart, 15 counted of 20 edges; sampled, 20, or 40 on both edges, and the filter |
| `k` | the encoder's three sub-modes, forward, back and through zero, UP and DOWN |
| `l` | the crystal and the LSI captured inside the chip, with and without a divider |
| `m` | a pad captured: each choice of edges, the offset of table 541 for each filter, one edge in two, the overcapture |
| `n` | the repetition counter in one-shot, in continuous and with the preload |
| `o` | one interrupt entry for each event, for every flag that has an enable but the trigger's |
| `p` | the 32-bit count through three periods and across a wrap under a mask |

A family adds a letter `t` for the connections its table names.

**On a PC** the suite runs on the block's model
(`brio/host/sim_lptim_v2a.hpp`), on two arrangements of the pads, at six
core speeds; the model lists each rule of the manual the driver breaks on
the way, and one is a failure. Beside the letters the program stages what
no board can: an oscillator that stops, an edge on a trigger inside the
chip, a counter on Input1 with every clock stopped, a read begun at every
distance from a wrap.

The suite's own strength was measured by breaking the driver on purpose: of
118 changes, each in a place a person gets wrong, the suite and those cases
tell 114. Three of the other four make no difference: a wait and a check that
another one repeats, and a flag cleared that nothing had raised. The fourth
takes away what guards `count32()` against ARRM seen before the count has
wrapped, which the model never shows: there the two fall together.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_lptim_v2a)
build-cmake/host/test_st_lptim_v2a
```

## Bench findings

Measured on two STM32H562 boards at 250 MHz, with an earlier form of this
driver whose register sequences are these.

- **The handshakes on the LSE**: ARROK, CMP1OK and REPOK come 22874 to
  22900 cycles after their stores, three periods of the crystal (22888) and
  48.4.16's three kernel clocks. **DIEROK takes 50805 to 57480 cycles, six
  and a half to seven and a half periods**; the chapter gives no figure for
  it. It was the first store after ENABLE, so the two counter clocks that the
  enable takes (48.4.13) are in it. CNTSTRT to the first count: 30506 to 30524 cycles, four periods.
- **The two counter resets kept apart**: `reset_count()` refused under
  RSTARE, `reset_on_read(true)` refused while a COUNTRST stood and taken
  once it had landed, three periods later.
- **ES0565 2.11.3 reproduced**: with ARRM standing, writing its enable bit
  cleared it, every time.
- **The rate**: 4096 periods of the crystal in 31251986 to 31251998 cycles
  on one board and 31252040 to 31252063 on the other, 63 to 66 ppm, the
  boards' two crystals.
- **Captures with no pad**: 512 periods of the crystal in 244156 counts of
  15.625 MHz; the LSI at 31970 to 31974 Hz on one chip and 32345 to 32350
  on the other.
- **The PWM on PB4**: 25 periods of the crystal high and 100 a period, by
  the pad's EXTI line, to the count: the output is high while CNT > CCRx.
  `duty(0)` gave one period high.
- **The encoder**, its inputs walked by their pulls: ten cycles forward
  gave 40 counts in the sub-mode of both edges, ten back gave zero.
- **The 32-bit count across a wrap under a mask**: 3119 to 3120 readings a
  run from the top quarter of a lap to a quarter past the wrap, none below
  the one before it, the lap counted once when the vector ran.

## Not covered yet

- **On silicon, this form of the driver**: no board has run the suite. Of
  the block, the triggers, the time-out, one-shot, set-once, the
  repetition counter's update, Input1 as the clock and the encoder's other
  two sub-modes have never run on a chip.
- The DMA requests of the update and the two captures: no task streams
  them.
- What set-once does with a second trigger: 48.4.8 says it is discarded;
  the suite does not ask.
- ES0565 2.11.1 is not staged: it needs the ENABLE clear this driver has no
  verb for. Nor is 2.11.2, which needs a kernel clock faster than the bus.
- The start verbs read CR and write it back, so a start issued while a
  COUNTRST is pending writes COUNTRST again, against 48.7.11's caution. A
  program that resets a counter waits for `count_reset_pending()` to fall
  before it starts it again.
