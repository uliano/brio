# VREF+ and VREFBUF (STM32G4)

This page is for a programmer choosing what the STM32G4's converters measure
against. VREF+ is the reference of the ADCs and the DACs, and VREFBUF an on-chip
buffer that can drive it at 2.048, 2.5 or 2.9 V. `brio/stm32g4/vref.hpp` holds
the reference vocabulary every target's converters share under the same names -
`Ref` and `ref_mv()` ([design/analog.md](../design/analog.md)) - and `Vref`, the
buffer. The buffer is version 2b of ST's design, and its driver is one for the
STM32G0, the STM32G4 and the STM32H5: how to use it, its four modes and the rule
that decides correctness - on a board that ties VREF+ to VDDA it must never drive
the pin - are in [../st/vrefbuf_v1.md](../st/vrefbuf_v1.md).

**Nothing of this page has run on silicon.** The driver is compiled over this
family's table on every device header (`brio check stm32g4`).

The bench board ties VREF+ to VDDA, so its reference is the board's rail:

```cpp
#include "stm32g4/vref.hpp"

constexpr uint16_t reference = brio::ref_mv(brio::Ref::external, 3300);   // the board's 3.3 V
```

## Documents of record

RM0440 Rev 9: chapter 23 (the buffer), 7.4.19 (its clock gate). DS12288 Rev 6:
3.20 (the buffer), table 78 (its levels, the supply each wants, the start-up).
ES0430, the STM32G474's errata sheet, was not read for it. Family fixture:
`test/family_stm32g4/vref.cpp`, with the negative
`neg/vref_enable_tied_to_vdda.cpp`.

## What this family decides

| | |
|---|---|
| on which parts | all but the G411, the G414 and the GBK1CB, which have no buffer; `Ref` and `ref_mv()` are every part's |
| the levels (`VrefScale`) | `v2_048`, `v2_5`, `v2_9` (VRS 0, 1, 2); `Ref` names them `buffer_2v048`, `buffer_2v5`, `buffer_2v9` |
| VDDA they want | 2.4, 2.8 and 3.135 V at least (table 78, normal mode): the program's duty, not checked |
| the start-up | 300 to 800 us with 0.5 to 1.5 uF on the pin (table 78) |
| clock gate | RCC_APB2ENR.SYSCFGEN, shared with SYSCFG, the comparators and the operational amplifiers; nothing here closes it |
| packages without the pin | not tabulated: "the VREF+ pin is double-bonded with VDDA on some packages" (3.20), and the board's word covers it |

## Not covered yet

Driver gaps of this family's own; the driver's are on
[the version's page](../st/vrefbuf_v1.md):

- **The packages that bond VREF+ to VDDA**: not told apart, so there a board
  file that says `VrefPlus::free` would be believed.

Implemented but not bench-verified:

- **everything.** The version's suite, the application `test_st_vrefbuf_v1` of
  `stm32g4/`, runs on the bench board the letter that drives nothing; the buffer
  itself wants a board whose VREF+ is free.
