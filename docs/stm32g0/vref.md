# Voltage reference (STM32G0)

This document is for a programmer choosing what the converters measure
against. The ADC, the DAC and the comparators of this family share one
reference rail, VREF+, which a board either ties to the analog supply
or leaves free for the chip's own buffer at 2.048 or 2.5 V; so this
target's `brio::Ref` and `ref_mv()`, the vocabulary every converter
takes, live here, and `Vref` is the buffer.

The smallest use leaves the buffer off and measures the rail instead:
the reference is `brio::Ref::external`, and `Adc::vdda_mv()` gives its
value in millivolts from the internal bandgap ([adc.md](adc.md)). That
is what every bench board of this stratum runs.

The buffer is version 1 of ST's design, and its driver and its document are the
version's: [../st/vrefbuf_v1.md](../st/vrefbuf_v1.md) has the verbs, the four
modes and what the block does. This page holds what the STM32G0 decides around
it. The levels are 2.048 and 2.5 V (`VrefScale::v2_048`, `v2_5`); the block has no
clock gate of its own, but SYSCFG's.

What decides correctness, and it is a board fact and not a register
one: on a board that ties VREF+ to VDDA the buffer must never drive the
pin, and nothing inside the chip can tell such a board from one whose
pin is free. `Vref::enable()` therefore refuses unless the caller states
in its configuration, by name, that the board leaves the pin free, and
`Vref::init()` must open SYSCFG's clock first, because the block sits
behind that gate and answers a wrong value through it (a finding below).

## Documents of record

RM0444 Rev 6 ch. 17; DS13560 Rev 5 section 4
(the LQFP64 pinout, where VREF+ is pin 7 in its own right), section 3.16
and table 67 (the buffer's electrical characteristics); errata ES0548
Rev 3, which has **no item touching VREFBUF**. Header:
`stm32g0/vref.hpp`, which also carries this target's `brio::Ref` and
`ref_mv()`. Bench suite: `test_stm32_analog` letter a (a letter is one command key of the suite's console and the group of verdicts it runs).
Family coverage is in `test/family_stm32g0/adc.cpp`.

## Why `Ref` lives here

`util/analog.hpp` leaves the reference vocabulary to each target -
"every target's vref header defines its own `brio::Ref` under the same
name". On the SAM C21 there is no shared reference block, so each
converter carries its own `REFSEL` enum and `Ref` lives in `adc.hpp`
there (`samc21/adc.hpp`'s own comment says why). **On this family there
IS one shared rail**: the ADC (15.3.1), the DAC (16.4.6) and the
comparators' VREFINT scaler all work against VREF+, and chapter 17's
buffer is the one thing that can change what that pin is worth. So the enum sits in
the chapter that owns the rail, and `stm32g0/adc.hpp` and
`stm32g0/dac.hpp` include this file.

`Ref` has three values: `external` (VREF+ as the board supplies it -
`ref_mv()` then wants the number, and `Adc::vdda_mv()` is how it is
MEASURED rather than assumed), `buffer_2v048` and `buffer_2v5`. The x0
value line has NO VREFBUF: its header declares no `VREFBUF_BASE`, so
`Vref` does not exist there (the register-facing half of this file
compiles only where the block does), `ref_valid()` refuses the two
buffer codes, and `external` is all such a part can say about VREF+.

## Why the buffer is never enabled here

17.1: "When the VREF+ pin is double-bonded with VDDA pin in a package,
the voltage reference buffer is not available and must be kept
disabled." On the LQFP64 the bench chip wears, **VREF+ is a pin of its
own** (DS13560 table 12 gives it pin 7), so the package is not the
problem. The BOARD is: a Nucleo-64 may still tie that pin to VDDA, and
**no register inside the chip can tell the two apart** - a VREF+ at
VDDA reads the same either way, and this project has verified every
board fact it states at the bench rather than from a schematic it does
not have.

So `Vref::enable()` refuses unless the caller states, in the config and
by name, that the board leaves the pin free
(`VrefBufConfig::board_vref_pin_is_free`), and the suite never sets it.
What the suite does instead is read the block, which is a real
measurement of the safe default.

The mode that pulls VREF+ down to VSSA has no verb. Hold mode drives nothing,
but it keeps the buffer on (ENVR), which 17.1 forbids where VREF+ is bonded to
VDDA: `Vref::hold()` answers false and writes nothing unless `enable()` left
the buffer on ([the version's page](../st/vrefbuf_v1.md)). A program
that wants the other level calls `disable()` first: `enable()` is refused while
the buffer is on at another one.

## Bench findings

**THE BLOCK IS BEHIND SYSCFG'S CLOCK GATE, and chapter 17 never says
so.** It names no clock at all; the device header's address map is what
settles it, `VREFBUF_BASE` being `SYSCFG_BASE + 0x30` - the same block
COMP1..COMP3 live in. Measured: **read before RCC_APBENR2.SYSCFGEN is
set, VREFBUF_CSR answers 0x0**, and read after it, 0x2. Zero is not this
register's reset value: it is table 91's OTHER off mode, the one that
pulls VREF+ down to VSSA. So an application that read this register
through the closed gate would conclude the pin was being grounded when
it is not - which is 5.2.17's rule biting in the one place where its
answer is not merely absent but WRONG. `Vref::init()` opens the gate and
every verb assumes it has been called.

**The reset state is the safe one.** With the gate open, VREFBUF_CSR
reads **0x2** out of a cold boot: ENVR clear and HIZ set, table 91's
"external voltage reference mode", VREF+ an input pin. Nothing in this
stratum leaves it.

**The factory trim is loaded**, as 17.3.2 promises: VREFBUF_CCR.TRIM
reads **36** on this die, and the scale bit comes up at 2.048 V.

**`enable()` refuses** without the board acknowledgement, and after the
refusal ENVR is still clear - the refusal writes nothing at all.

**VREF+ is at VDDA on this board**, as far as anything inside the chip
can see: `Adc::vdda_mv()` puts it at 3310 mV, which is what a Nucleo's
3.3 V regulator produces. That is consistent with a bonded-and-bridged
pin and with a separately supplied one, and it is exactly the ambiguity
that keeps the buffer off.

## On the STM32G071RB

`test_stm32_analog` runs on the Nucleo-G071RB (DEV_ID 0x460, REV_ID
0x2000) and VREFBUF is present and behaves identically - the same three
scaled levels, the same SYSCFG clock gate in front of the register block,
the same VRR wait. Nothing here is per-part: `vrefbuf_present()` is true
on every x1 header of the pack, and this is a case where "nothing
differs" is the whole finding.

## On the STM32G031K8

VREFBUF IS PRESENT on the G031 (`vrefbuf_present()` is true), so the
shared VREF+ rail and `Ref`/`ref_mv()` are what they are on the other two
dies; what is absent beside it is the DAC and the comparators, which are
two of that rail's users ([dac.md](dac.md), [comp.md](comp.md)).

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/vrefbuf_v1.md).

Implemented but not bench-verified - the buffer itself, and on purpose
(above, "Why the buffer is never enabled here"):

- `enable()` at either scale, and therefore VRR, the start-up time and
  the 2.048 V / 2.5 V levels themselves. Closing this gap does not need
  code: it needs the MB1360 schematic (or a measured VREF+ pin) to say
  whether that pin is free, and then one run.
- Hold mode.
- The ADC, DAC and comparators against a reference that is not the
  supply. Every absolute millivolt this stratum reports today is
  ratiometric to VDDA, measured through VREFINT.
