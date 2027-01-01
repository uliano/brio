# ST's comparator, versions 1 and 2

This document is for a programmer who needs to know when a voltage crosses a
threshold without sampling it. The comparator's output raises an EXTI line,
triggers or stops a timer, reaches a pad, or is read as one bit, and it works
with no clock, in Stop as well. This is the document of the driver
`brio/st/comp_v1.hpp`, one source for two versions of the block:

| | version 1 | version 2 |
|---|---|---|
| carried by | STM32G0 | STM32G4 |
| plus input | three pads, or open | two pads |
| minus input | VREFINT and its parts, two DAC channels, three pads | VREFINT and its parts, two DAC channels, two pads |
| hysteresis | none and three steps | none and seven steps |
| speed | two | one |
| window: two comparators on one plus input | yes | no |
| blanking | five signals, any together | one of seven, by comparator |

A program never names a version. It includes its family's `comp.hpp` and writes
`Comp<n>` and `CompConfig`. What a family decides around the block, how many
comparators, their pads, DAC channels, EXTI lines and blanking signals, is on
the family's page: [STM32G0](../stm32g0/comp.md), [STM32G4](../stm32g4/comp.md).

The smallest use: a pad against half of the internal reference, some 0.6 V.

```cpp
using Limit = brio::Comp<1>;
constexpr brio::CompConfig limit{
    .positive = brio::CompPositive::input0,          // which pad: Limit::positive_pin()
    .negative = brio::CompNegative::vrefint_half,
};

bool limit_setup() {
    Limit::init();
    return Limit::claim_inputs(limit) && Limit::configure(limit) && Limit::enable(true);
}

bool above() { return Limit::value(); }
```

What decides correctness even there:

- **The output means nothing until the comparator has started**: `start_us`
  after `enable()`, and `scaler_start_us` when the threshold is VREFINT or a
  part of it. No verb waits for either.
- **`init()` opens SYSCFG's clock**, behind which the register sits. Without it
  the register is not even readable.
- **An analog pad has no pull.** The signal must come from something that
  drives it: a pad left alone drifts to a level of its own.
- **`configure()` can answer false.** It refuses, nothing written, what the part
  has not: a pad its package does not bring out, a DAC channel it lacks, a
  blanking signal that is not this comparator's.

## Documents of record

| Manual | What was read |
|---|---|
| RM0444 Rev 6, chapter 18 (STM32G0) | version 1 |
| RM0440 Rev 9, chapter 24 (STM32G4) | version 2 |

The figures come from DS13560 Rev 5 table 68 (STM32G0B1) and DS12288 Rev 6
table 79 (STM32G474). ES0548 Rev 3 (STM32G0B1) has no item about the
comparators.

Code: the registers `brio/st/regs/comp_v1.hpp` and `comp_v2.hpp`, held against
ST's headers and SVD files by `test/st_registers`; the driver
`brio/st/comp_v1.hpp`.

## What the silicon does

**Inside the chip only thresholds are found.** The minus input takes VREFINT
(1.212 V), three parts of it, two DAC channels or a pad. The plus input takes
pads and nothing else (18.3.2; RM0440 24.3.2). So a threshold needs no pin and
a signal always does.

**One register a comparator, among SYSCFG's**, behind SYSCFG's clock gate
(18.3.3; RM0440 24.3.3). The comparator itself needs no clock.

**The output is VALUE after two stages**: the polarity, and the blanking, which
holds the output low while a timer's signal is up, for the instant when a
switching transistor makes the input lie. That output goes to the EXTI line,
the timers and the pad.

**VALUE itself differs.** On version 1 the bit is read after both stages
(18.6.1). RM0440 24.6.1 puts it before them on version 2: there an inverted or
blanked comparator still reads as its inputs compare. No chip has been asked
yet.

**Hysteresis acts on the falling edge alone.** The output rises when the signal
passes the threshold and falls when it is below it by the chosen amount.

**LOCK is one way** (18.3.4; RM0440 24.3.4). It makes the register read-only,
itself included, until the chip is reset.

**There is no interrupt of its own.** Each output is an EXTI line, whose edge
is chosen there, and the vector is shared.

**The window of version 1** joins two comparators: one borrows the other's plus
input (WINMODE), so one pad is compared with two thresholds. Each half also has
a bit that puts "between the two" on its own output (WINOUT).

**The reference's divider is a circuit to be powered.** Version 1 powers it
when a comparator that is on selects it. Version 2 has two bits for it, which
`configure()` sets from the threshold chosen. Its start is the long one, 200 us
at most.

## Types and verbs

`CompConfig` is the setting, each field with a default:

| Field | Meaning |
|---|---|
| `positive`, `negative` | the inputs: `CompPositive`, `CompNegative` |
| `hysteresis` | `CompHysteresis`, `none` by default |
| `inverted` | the output upside down |
| `blanking` | `CompBlank`, the family's signals |
| `power` | version 1: `CompPower`, high speed by default |
| `window_input`, `window_output` | version 1: WINMODE and WINOUT |

`comp_config_valid(n, c)` is the refusals as arithmetic, for a `static_assert`.

**Setup**, from `main()` or from a handler of the active object that owns the
comparator (an active object is a brio task, which the kernel serves one event
at a time):

| Verb | What it does |
|---|---|
| `init()` | opens the clock gate; the comparator is as it was |
| `claim_inputs(c)` | the pads the setting names, in analog mode |
| `configure(c)` | writes the setting and leaves the comparator off |
| `enable(on)` | on or off |
| `lock()` | the register read-only until a reset of the chip |
| `release()` | off, the register at its reset value; the clock gate stays open, for the EXTI's multiplexer is behind it too |

All but `init()` and `lock()` answer false while the lock stands.

**Reads**, one load each, from any context: `value()`, `enabled()`, `locked()`,
and the setting back, field by field.

**Facts for the program that binds the interrupt**: `exti_line`, `irq()`,
`positive_pin()`, `negative_pin()`, `start_us`, `scaler_start_us`,
`window_partner`.

## How to use it

### An interrupt on a crossing

The manuals' order is the EXTI line first and the comparator last, so that what
the output does while it starts meets a line already set (18.5; RM0440 24.5):

```cpp
bool limit_interrupt() {
    Limit::init();
    if (!Limit::claim_inputs(limit) || !Limit::configure(limit)) {
        return false;
    }
    brio::Exti::sense(Limit::exti_line, brio::ExtiSense::both);
    brio::Exti::interrupt(Limit::exti_line, true);
    brio::Nvic::enable(Limit::irq());
    return Limit::enable(true);
}
```

The start of the output can raise the line once by itself. A program that
cannot bear it clears the line's pending bit `scaler_start_us` after
`enable()`, then opens the vector.

### A threshold of any level

A DAC channel in a mode that leaves its pad alone, and `dac_channel1` or
`dac_channel2` at the minus input (on the STM32G4 `fast_dac` or `slow_dac`):
[dac_v2.md](dac_v2.md).

### A window with one pad

On version 1. The second comparator borrows the first one's pad:

```cpp
constexpr brio::CompConfig upper{.positive = brio::CompPositive::input2,
                                 .negative = brio::CompNegative::vrefint_three_quarters};
constexpr brio::CompConfig lower{.negative = brio::CompNegative::vrefint_quarter, .window_input = true};

bool window_setup() {
    brio::Comp<1>::init();
    return brio::Comp<1>::claim_inputs(upper) && brio::Comp<1>::configure(upper) &&
           brio::Comp<2>::configure(lower) && brio::Comp<1>::enable(true) && brio::Comp<2>::enable(true);
}

bool inside() { return brio::Comp<2>::value() && !brio::Comp<1>::value(); }
```

## What it costs

`value()` is one load. Every verb of the setup is one load and one store,
`configure()` two loads: nothing waits. The comparator costs the core nothing
until its line interrupts.

The time from input to output is the data sheet's: 30 ns typical on version 1 in
high speed and 0.3 us in medium, 16.7 ns on version 2.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/comp_v1_suite.hpp`. A letter is one group of verdicts, and on a board
one command key of the console. **No board has run it: it has run on the
block's model only.**

| Letter | What it judges |
|---|---|
| `a` | the clock gate; every comparator's register at its reset value, each its own; `release()` |
| `b` | every input the part has and no other; hysteresis, polarity, speed and blanking read back; codes refused with nothing written; `enable()` moving one bit |
| `c` | a pad at either rail against the four parts of VREFINT; the polarity |
| `d` | the output's edges counted by its EXTI line: rising, falling, inverted, turned off |
| `e` | the output on a pad, straight and inverted |
| `f` | every blanking signal the desk can force: it holds the output low, and does nothing where it is not named |
| `g` | version 1: one pad for two comparators, both above and both below |
| `h` | each DAC channel as a threshold, either side of half the supply |
| `w` | with one wire: where the output crosses each part of VREFINT, in millivolts, the hysteresis of each step, the DAC's codes, a level inside a window |

The signal needs no wire in `a` to `h`: a letter drives the input's pad to a
rail and then hands it over, and the pad's own capacitance holds the rail for
the microseconds of a look. A pad that something else on the board holds is
found first, and its comparator skipped.

**Letter `w` wants one wire, PA4 to PA1**, the DAC's first output to the first
comparator's input. It looks for the wire and skips without it. The wire may
stay in for every other letter. On the STM32G0 the two pads are on one net of
the board's table of wires (`nss` in `test/st/nets_stm32g0.hpp`). On the
STM32G474CE they are on two, so the jumper, `plus input` in
`test/st/nets_stm32g4.hpp`, is put in for this suite and taken out after it.

Printed and not judged: WINOUT; VALUE of an inverted comparator on version 2,
whose inverted output letter `e` judges on the pad; and in `g` what VALUE says
of a comparator whose own input is left open, once without the window's bit.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_comp_v1)
build-cmake/host/test_st_comp_v1
```

On a PC every letter runs on the models of the two versions
(`brio/host/sim_comp_v1.hpp`), at two core speeds each, twice over and in the
reverse order, once more with a console that takes the time of a serial line,
and the model reports each rule of the manual the driver breaks:
one is a failure. Beside the letters the program judges what no board can: the
lock, which only a reset takes away.

The suite's own strength was measured by breaking the driver on purpose: of 57
changes, each in a place a person gets wrong, it tells all 57.

On a board the suite is the application `test_st_comp_v1` of the family's
project, `z` for all its letters.

## Bench findings

Measured on the chips named, by the STM32G0's own suite over the same
sequences. No figure is an STM32G4's.

- **A pad driven to a rail and released holds it**: above half of VREFINT for
  more than 100 ms (STM32G0B1RE, PA1). It is that pad's leakage and that
  board's.
- **Then it drifts to a level of its own and stays**: PA1 from 3.3 V to about
  1.22 V in 18 ms, the same to a count from one release to the next
  (STM32G0B1RE). The ADC that watches it is part of what holds it: ten
  milliseconds without a conversion move it by 500 codes of 4096.
- **An analog pad ignores its pulls**: with the pull-up asked for the ADC reads
  960 of 4096, with the pull-down 1056 (STM32G0B1RE).
- **All four parts of VREFINT lie between the rails, and the polarity turns
  VALUE over** (STM32G0B1RE, STM32G071RB).
- **Blanking is a gate**: TIM1's channel 4, TIM2's and TIM3's channel 3 and
  TIM15's channel 2, each forced active, hold VALUE low and give it back
  (STM32G0B1RE). The signal must RISE at a comparator that is already on: one
  that stands before `enable()` did nothing. TIM1's needs its output enables
  (CCER and MOE).
- **Both DAC channels are thresholds with no pad spent** (STM32G0B1RE): above
  at code 0, below at 4095, and all three states of a window by moving its
  limits round a still pad.
- **WINOUT did nothing that could be seen** (STM32G0B1RE, the bit read back
  set): the first comparator's VALUE followed the pad as before, with the
  partner's polarity straight and inverted, and its EXTI line went on counting.
  A level between the two thresholds is what would settle it: letter `w` makes
  one and prints the bit.
- **The output reaches several places at once** (STM32G0B1RE): six changes of
  the input gave 5 interrupts on the EXTI line and 5 captures at TIM1's input
  1; on a pad (PA6, alternate function 7) the pad's register follows it and its
  own EXTI line counts it.
- **The answer to a threshold that jumps by 242 mV**, the DAC's settling and the
  reading loop included: 468 to 1062 ns in high speed, 1046 to 1218 ns in medium
  (STM32G0B1RE); 781 and 1218 ns (STM32G071RB).
- **Neither hysteresis nor offset can be read on a floating pad**: with no
  hysteresis the band between the two crossings is 88 to 93 mV (STM32G0B1RE),
  the pad's own motion, where the widest step is 30.

## Not covered yet

Implemented, not bench-verified:

- **Everything, in this form.** The driver, the suite and the two tables have
  run on the models alone. On a chip the suite's own letters judge them.
- **Version 2 whole.** The first thing to ask an STM32G4 is where its VALUE is
  read: letter `c` prints it.
- **Hysteresis, offset and the threshold in millivolts**: letter `w`, with its
  wire.
- **Propagation time.** No letter judges it: the data sheets give it for an
  overdrive of 100 mV, and the look itself takes longer.
- **LOCK on a chip**: a suite that set it could not run twice.
- **The comparator in Stop**, waking the chip by its EXTI line.
- **TIM1's channel 5 as a blanking signal on the STM32G0**: no letter forces it.
