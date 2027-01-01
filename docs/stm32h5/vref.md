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

The buffer is version 2a2 of ST's design, and its driver and its document are
the version's: [../st/vrefbuf_v1.md](../st/vrefbuf_v1.md) has the verbs, the four
modes and the rule that decides correctness - on a board that ties VREF+ to VDDA
the buffer must never drive the pin, so `enable()` and `hold()` take the board
file's word, `Vref::enable<board::vref_plus>(scale)`, and do not compile where it
is `VrefPlus::tied_to_vdda`, every bench board's. This page holds what the
STM32H5 decides around the block. On a board that feeds
VREF+ through a resistor, what the converters draw from it moves it:
the DAC's two channels lowered it by 20 mV on the 100-pin bench board
([adc.md](adc.md), "Bench findings"), so VREF+ is measured in the state the
conversions see.

## Documents of record

RM0481 Rev 5 ch. 31 (table 314 the levels, table 315 the four modes,
31.4 the trimming, 31.5 the registers) and 11.8.32 (RCC_APB3ENR.VREFEN);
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
Header: `brio/stm32h5/vref.hpp`. Family fixture `test/family_stm32h5/vref.cpp` and three negatives,
`neg/vref_enable_tied_to_vdda.cpp`, `neg/vref_hold_tied_to_vdda.cpp` and
`neg/vref_enable_on_lqfp64.cpp`.

## What this family decides

| | |
|---|---|
| on which parts | every class but the H503, which has no buffer; refused by name on the H5Ex/H5Fx, whose manual was not read. `Ref` and `ref_mv()` are every part's |
| the levels (`VrefScale`) | `v2_5`, `v2_048`, `v1_8` (VRS 0, 1, 2); `Ref` names them `buffer_2v5`, `buffer_2v048`, `buffer_1v8` |
| VDDA they want | 2.8, 2.4 and 2.1 V at least (DS14258 table 108, normal mode): the program's duty, not checked |
| the start-up | 300 to 650 us with 0.5 to 1.5 uF on the pin (table 108) |
| clock gate | RCC_APB3ENR.VREFEN, the block's own |
| packages without the pin | the LQFP64 and the LQFP48, which bond VREF+ to VDDA: `enable()` and `hold()` do not compile there |

## Bench findings

On an STM32H562VGT6 and an STM32H562RGT6, ten runs each; no figure comes from
the version's suite.

- **The reset state** read VREFBUF_CSR = 0x00000002 (ENVR 0, HIZ 1, VRR
  0) on both STM32H562 boards.
- **The factory trims differ by package.** On the STM32H562VGT6 (LQFP100)
  the three levels loaded TRIM 29, 28 and 27; on the STM32H562RGT6
  (LQFP64) all three read 63 - every bit set, the value of a trim never
  written, on the package where the buffer "is not available" (an
  inference from the data sheet's note; nothing documents the trims of
  the LQFP64). The 2.5 V trim came back on reselecting 2.5 V, and the
  block stayed in external mode throughout, on both.

The version's suite is the application `test_st_vrefbuf_v1` of `stm32h5/`, no
wire. On these boards it runs the letter that drives nothing, which passes on the
STM32H562RGT6.

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/vrefbuf_v1.md).

Implemented, not bench-verified, each with what would measure it:

- **The buffer driving VREF+, its VRR and its levels; hold mode**: a board
  whose VREF+ is free (VREF+ is tied to VDDA on every bench board), then the
  levels read through VREFINT against table 108.
