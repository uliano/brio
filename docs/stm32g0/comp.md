# Comparators (STM32G0)

The STM32G0's comparator is version 1 of ST's block, and its driver and its
document are the version's: **read [../st/comp_v1.md](../st/comp_v1.md)
first**, for the smallest use, what the silicon does, the types and verbs, the
examples, the costs and the bench findings. This page holds what the STM32G0
decides around the block: how many comparators a part has, their pads, EXTI
lines and blanking signals, and which one borrows which in a window.

A program includes `stm32g0/comp.hpp` and writes `Comp<n>` and `CompConfig`.

## Documents of record

RM0444 Rev 6: chapter 18 (18.1 which parts, tables 93 to 98 the inputs, 18.3.5
the window, 18.6 the registers), 13.5.1 (the EXTI lines), table 61 (the
vectors). DS13560 Rev 5 (STM32G0B1): table 12 (the pads), table 13 (the
alternate functions), table 68 (offset, hysteresis, delays). Errata: ES0548 Rev
3 has no item about the comparators.

Code: `stm32g0/comp.hpp`, the family's table of facts and the names, over
`stm32g0/device_tables.hpp`. Family fixture: `test/family_stm32g0/comp.cpp` and
the units that must not compile, under `brio check stm32g0`. Test suite: the
version's, `test_st_comp_v1`, which no STM32G0 has run
([../st/comp_v1.md](../st/comp_v1.md), "The suite").

## The comparators

| | COMP1 | COMP2 | COMP3 |
|---|---|---|---|
| on which parts | STM32G0B1, G0C1, G071, G081, G051, G061 | the same | STM32G0B1, G0C1 |
| plus input 0, 1, 2 | PC5, PB2, PA1 | PB4, PB6, PA3 | PB0, PC1, PE7 |
| EXTI line | 17 | 18 | 20 |
| borrows, in a window, the plus input of | COMP2 | COMP1 | COMP2 |

The STM32G031, the STM32G041 and the value line (STM32G0x0) have none. `Comp<n>`
does not compile for a comparator the part has not
(`neg/comp3_off_the_g071.cpp`, `neg/comp_off_the_g031.cpp`).

- **The pads follow no pattern**, so `Comp<n>::positive_pin()` and
  `negative_pin()` give them as data. One the build's package does not bring
  out is refused: PC1 on 48 pins, PE7 below 100.
- **The window's partner follows none either** (18.6.1 to 18.6.3). COMP2 borrows
  COMP1's input, not COMP3's: `Comp<n>::window_partner`.
- **The vector is the ADC's**, `ADC1_COMP_IRQn`, for all three. A program binds
  `BRIO_STM32G0_ADC1_HANDLER` (`stm32g0/device_tables.hpp`), the name the part
  has, and asks each line there.
- **The blanking signals** are bits, to be put together with `|`:
  `CompBlank::tim1_oc4`, `tim1_oc5`, `tim2_oc3`, `tim3_oc3`, `tim15_oc2`.
  TIM1's channel 5 has no driver here ([tim.md](tim.md)).
- **The starts** (table 68): 5 us in high speed, 15 in medium, 200 for the
  reference's divider. `start_us` is the longer.

**COMPx_OUT** is an alternate function of a few pads, COMP1's on PA0 and
PA6 (AF7). Inside the chip the outputs reach the timers' inputs and break, and
the low-power timers ([tim.md](tim.md), [lptim.md](lptim.md)).

## Not covered yet

- **Nothing of the driver in its version's form has run on an STM32G0.** The
  figures of the version's page were measured by the family's own suite over
  the same sequences, on the STM32G0B1RE and the STM32G071RB.
- **COMP3's plus input PE7** wants a 100-pin part.
