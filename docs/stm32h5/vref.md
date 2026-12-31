# VREF+ and VREFBUF (STM32H5)

This document is for a programmer choosing what the STM32H5's
converters measure against. VREF+ is the reference of the ADCs and the
DAC; VREFBUF (RM0481 ch. 31) is an on-chip buffer that can drive it at
2.5, 2.048 or 1.8 V. `brio/stm32h5/vref.hpp` holds the reference
vocabulary every target's converters share under the same names - `Ref`
and `ref_mv()` ([design/analog.md](../design/analog.md)) - the board's
word on its VREF+ pad, `VrefPlus`, and `Vref`, the buffer. `Ref` and
`ref_mv()` only turn a choice of reference into the millivolts that
util/analog.hpp's `adc_mv()` and `dac_code()` take; no driver reads a
`Ref`.

On every bench board VREF+ is VDDA - the LQFP64 and the LQFP48 bond
them inside the package, and the 100-pin board feeds VREF+ from VDDA
through 47 Ohm - so
the buffer must never drive the pad, and the smallest use is the reset
state: the reference is `Ref::external`, the board's analog supply,
measured rather than assumed (a complete function; ADC1 initialized as
[../st/adc_v3.md](../st/adc_v3.md)'s smallest use shows, VREFINT selected):

```cpp
#include "stm32h5/adc.hpp"
#include "stm32h5/vref.hpp"
#include "util/analog.hpp"

uint16_t reference_mv() {
    // Ref::external: what VREF+ carries is the board's; VREFINT measures it
    const uint16_t vdda = brio::Adc<1>::vdda_mv(brio::Adc<1>::read());
    return brio::ref_mv(brio::Ref::external, vdda);   // 0 where it could not be measured
}
```

What decides correctness: whether anything on the board drives VREF+.
Two of the buffer's four modes drive the pad - the buffer on, and the
buffer off with the pad pulled down to VSSA - and on a board that ties
VREF+ to VDDA either fights the supply. The chip cannot tell: a VREF+
bonded to VDDA and a free VREF+ fed 3.3 V look the same to software. So
the two verbs that turn the buffer on, `enable()` and `hold()`, take the
board file's word as a template argument,
`Vref::enable<board::vref_plus>(scale)`, and do not compile where the
word is `VrefPlus::tied_to_vdda` - every bench board's - or where the
package bonds VREF+ to VDDA (the STM32H562's LQFP64 and the STM32H523's
LQFP48); the pull-down mode has no verb
at all. `select_scale()` takes no word: it changes the level and its
trim with the buffer off and drives nothing. And on a board that feeds
VREF+ through a resistor, what the converters draw from it moves it:
the DAC's two channels lowered it by 20 mV on the 100-pin bench board
([adc.md](adc.md), "Bench findings"), so VREF+ is measured in the state the
conversions see.

## Documents of record

RM0481 Rev 6 ch. 31 (table 314 the levels, table 315 the four modes,
31.4 the trimming, 31.5 the registers) and 11.8 (RCC_APB3ENR.VREFEN);
DS14258 Rev 6 3.10.1 ("When the VREF+ is double-bonded with VDDA in a
package, the internal voltage reference buffer is not available and
must be kept disabled"; 3.27 and the pinout table's note 2 say the same
in other words), figure 5 (the LQFP64's pin 13, VDDA/VREF+) and table
108 (the levels' tolerances, the supply each needs, the start-up);
ES0565 Rev 9 2.8.1 (the pull-down on VREFBUF's output missing, so the
VREF+ capacitor discharges slowly after the buffer is switched off - on
revision A only; the bench parts are revision X; ES0621, the
STM32H523's, has no such item). The board's VREF+ wiring is the
WeAct schematics' (the WeActStudio.STM32H5_64Pin_CoreBoard and
_100Pin_CoreBoard repositories), stated in each board file
(`boards/h562rg/board.hpp`, `boards/h562vg/board.hpp`, `vref_plus`).
Driver: `stm32h5/vref.hpp`. Bench suite: `test_stm32h5_analog`, letter
`l`. Family fixture `test/family_stm32h5/vref.cpp` and three negatives,
`neg/vref_enable_tied_to_vdda.cpp`, `neg/vref_hold_tied_to_vdda.cpp` and
`neg/vref_enable_on_lqfp64.cpp`.

## What the silicon does

**Four modes (table 315).** ENVR = 0, HIZ = 1 is the reset state:
"external voltage reference mode", the buffer off and VREF+ an input.
ENVR = 1, HIZ = 0 drives VREF+ from the buffer, VRR rising when the level
is reached. ENVR = 1, HIZ = 1 holds the reference with the pad released,
its level kept by the external capacitor. ENVR = 0, HIZ = 0 is "VREFBUF
buffer off mode: VREF+ pin pulled-down to VSSA".

**Three levels and their trims (31.4).** VRS selects 2.5, 2.048 or
1.8 V, writable only with the buffer off; at reset and at every change of
VRS the factory's trim for that level is loaded into VREFBUF_CCR.TRIM. A
write of TRIM by software cuts that link until the next reset.

**The gate.** The block sits on APB3 behind RCC_APB3ENR.VREFEN; with the
gate closed VREFBUF_CSR reads 0, which is the pull-down mode's code, not
the block's state - `init()` opens the gate before anything is read.

## The silicon's offer, and what this driver takes

| Offer | Taken? | Why |
|---|---|---|
| External reference mode (the reset state) | yes | the only mode the bench boards allow; `disable()` returns to it |
| The buffer driving VREF+ | yes, under the board's word | `enable<board_pad>()`: refused at compile time on `VrefPlus::tied_to_vdda` and on the LQFP64 and the LQFP48 |
| Hold mode | yes, under the same word | `hold<board_pad>()`: it drives nothing itself, but it only makes sense after the buffer charged the VREF+ capacitor, which `enable()` alone does, so it is refused where `enable()` is |
| The pull-down mode | no | on a board that ties VREF+ to VDDA it is a short through the board; it buys nothing the external mode does not |
| The scale selected with the buffer off | yes | `select_scale()`: drives nothing, loads the level's factory trim |
| A user trim | no | TRIM read only (`trim()`): a write cuts VRS's control until reset, and no program here needs a calibration of the buffer |

## Types and verbs

`Ref` (`external`, `buffer_2v5`, `buffer_2v048`, `buffer_1v8`) and
`ref_mv(ref, known_mv)` on every header; `VrefPlus` (`tied_to_vdda`,
`free`); and where the header declares the block (every class but the
H503), `VrefScale` and `Vref`: `init()`, the readbacks `enabled()`,
`high_impedance()`, `ready()`, `scale()`, `external()`, `reference()`,
`trim()`; `select_scale(scale)` (buffer off only); `enable<board_pad>(scale)`
(waits VRR, bounded); `hold<board_pad>()`; `disable()`. All setup verbs:
main context or one active object's handler (an active object is a brio
task the kernel serves one event at a time), nothing masked, one
read-modify-write each and, for `enable()`, a bounded poll. `enable()`
wants VDDA at least 2.8, 2.4 or 2.1 V for the 2.5, 2.048 or 1.8 V level
(table 108's normal mode): the program's duty, not checked.

## Bench findings

Run on both STM32H562 boards with the image as it stands, letter `l`
inside `z` ten times on each.

- **The reset state** read VREFBUF_CSR = 0x00000002 (ENVR 0, HIZ 1, VRR
  0) on both STM32H562 boards.
- **The factory trims differ by package.** On the STM32H562VGT6 (LQFP100)
  the three levels loaded TRIM 29, 28 and 27; on the STM32H562RGT6
  (LQFP64) all three read 63 - every bit set, the value of a trim never
  written, on the package where the buffer "is not available" (an
  inference from the data sheet's note; nothing documents the trims of
  the LQFP64). The 2.5 V trim came back on reselecting 2.5 V, and the
  block stayed in external mode throughout, on both.

## Not covered yet

Driver gaps, each with its reason:

- **A user trim of the buffer**: declined (the table above).

Implemented, not bench-verified - each with what would measure it:

- **The buffer driving VREF+, its VRR and its levels; hold mode**: a board
  whose VREF+ is free (VREF+ tied to VDDA on every bench board: the
  LQFP64's and the LQFP48's package bond, the 100-pin board's 47 Ohm from
  VDDA), then the levels read through VREFINT against table 108.
