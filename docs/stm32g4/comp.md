# Comparators (STM32G4)

This page is for a programmer who needs an STM32G4 to act when a voltage
crosses a threshold: to stop a PWM on an overcurrent, to end a pulse when a
current meets a ramp. The STM32G4's comparator is version 2 of ST's block, and
its driver and its document are the version's: **read
[../st/comp_v1.md](../st/comp_v1.md) first**, for the smallest use, what the
silicon does, the types and verbs and the examples. This page holds what the
STM32G4 decides around the block: how many comparators a part has, their pads
and DAC channels, EXTI lines, vectors and blanking signals.

**Nothing of this page has run on silicon.** The driver is compiled over this
family's table on every device header (`brio check stm32g4`).

COMP1 against DAC3's first channel, a level or a ramp ([dac.md](dac.md)), the
output held low while TIM1's channel 5 is active:

```cpp
using Trip = brio::Comp<1>;
constexpr brio::CompConfig trip{
    .positive = brio::CompPositive::input0,          // PA1
    .negative = brio::CompNegative::fast_dac,        // DAC3's first channel on COMP1
    .hysteresis = brio::CompHysteresis::mv20,
    .blanking = brio::CompBlank::tim1_oc5,
};

bool trip_setup() {
    Trip::init();
    return Trip::claim_inputs(trip) && Trip::configure(trip) && Trip::enable(true);
}
```

## Documents of record

RM0440 Rev 9: chapter 24 (tables 199 and 200 the inputs, table 201 the blanking
signals, 24.6 the registers), table 101 (the EXTI lines), 14.3 (the vectors).
DS12288 Rev 6 (STM32G474): table 12 (the pads of each package), table 13 (the
alternate functions), table 79 (offset, hysteresis, starts). The device headers
of `third_party/cmsis-device-g4/`: which part has which comparator.

Code: `stm32g4/comp.hpp`, the family's table of facts and the names, over
`stm32g4/device_tables.hpp`. Family fixture: `test/family_stm32g4/comp.cpp` and
the units that must not compile, under `brio check stm32g4`. Test suite: the
version's, `test_st_comp_v1`.

## The comparators

| | plus input 0, 1 | minus `input6`, `input7` | `fast_dac` | `slow_dac` | EXTI line | vector |
|---|---|---|---|---|---|---|
| COMP1 | PA1, PB1 | PA4, PA0 | DAC3 ch 1 | DAC1 ch 1 | 21 | 64 |
| COMP2 | PA7, PA3 | PA5, PA2 | DAC3 ch 2 | DAC1 ch 2 | 22 | 64 |
| COMP3 | PA0, PC1 | PF1, PC0 | DAC3 ch 1 | DAC1 ch 1 | 29 | 64 |
| COMP4 | PB0, PE7 | PE8, PB2 | DAC3 ch 2 | DAC1 ch 1 | 30 | 65 |
| COMP5 | PB13, PD12 | PB10, PD13 | DAC4 ch 1 | DAC1 ch 2 | 31 | 65 |
| COMP6 | PB11, PD11 | PD10, PB15 | DAC4 ch 2 | DAC2 ch 1 | 32 | 65 |
| COMP7 | PB14, PD14 | PD15, PB12 | DAC4 ch 1 | DAC2 ch 1 | 33 | 66 |

- **How many**: seven on the STM32G473, G474, G483 and G484, four on the G431,
  G441, G471, G491 and G4A1. One the part has not does not compile
  (`neg/comp5_absent.cpp`). RM0440 does not cover the STM32G411, the G414 and the
  GBK1: `Comp<n>` is refused there (`neg/comp_manual_unread.cpp`).
- **A pad the package does not bring out is refused** by `claim_inputs()` and
  `configure()`: on 48 pins every pad of port D and port E in the table.
- **The DAC channels** count from 1 in the table, as the manual's do, and from 0
  in `Dac<n>`: `comp_dac_input(n, CompNegative::fast_dac)` gives the converter
  and the channel as the driver counts it.
- **PF1**, a minus input of COMP3, is OSC_OUT too: a board with a crystal has it
  there.

**The blanking signals** (table 201). Each comparator takes one of seven:

| | the signals |
|---|---|
| every one | `tim1_oc5`, `tim8_oc5`, `tim20_oc5`, `tim15_oc1`, `tim4_oc3` |
| COMP1, COMP2 | and `tim2_oc3`, `tim3_oc3` |
| COMP3 | and `tim3_oc3`, `tim2_oc4` |
| COMP4 | and `tim3_oc4` (its list has `tim15_oc1` twice) |
| COMP5 | and `tim2_oc3`, `tim3_oc3` |
| COMP6 | and `tim2_oc4`, `tim15_oc2` |
| COMP7 | and `tim3_oc3`, `tim15_oc2` |

`configure()` refuses one that is not the comparator's.

**The starts** (table 79): 5 us, and 200 us for the reference's divider.
**Hysteresis**: seven steps, nominally 10 to 70 mV; what a chip gives is wide,
4 to 16 mV on the first and 26 to 110 mV on the last.

## The bench board

On the WeAct STM32G474CEU6 paired with an STM32F411CE on a breadboard, PA4 to
PA7 and other pads reach the other chip: those wires come off first. The suite's
program drives the seven comparators' pads from rail to rail; each is bare in
the board's table of wires (`test/st/nets_stm32g4.hpp`), or on a net whose other
pads are released. Letter `w` wants PA4 wired to PA1, `plus input` in the table,
put in for it alone.

## Not covered yet

- **Everything, on silicon.**
- **The output's edges** (letter `d`): this family has no EXTI driver, so
  nothing counts them and the letter skips. The place where it goes is marked in
  the program's desk, `stm32g4/src/apps/test_st_comp_v1.cpp`, "THE EDGES
  COUNTED". Until then a program that wants the interrupt writes the EXTI's
  registers itself.
