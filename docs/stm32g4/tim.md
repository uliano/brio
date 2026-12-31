# Timers (STM32G4)

The STM32G4's timers are version 2 of ST's block, and their driver and their
document are the version's: **read [../st/timer_v1.md](../st/timer_v1.md)
first**, for what the silicon does, the functions, the tasks and the examples.
This page holds what the STM32G4 decides around the block: which timers a part
has and what each is, the clock they count, the vectors they share, what is
behind the internal triggers and the input codes, the DMA requests, and the
errata. The high-resolution timer (HRTIM, RM0440 chapter 28) is another block
and has no driver here.

**Nothing of this page has run on silicon.** The driver is compiled over this
family's table on every device header; no STM32G4 has counted under it.

A program includes `stm32g4/tim.hpp` and writes `Tim<n>`, `TimPad<sel>` and
the tasks. Three facts of this page decide whether it works. TIM1 shares three
of its vectors with TIM15, TIM16 and TIM17, so a handler of one of them calls
the bodies of both. The counter counts the core's rate, for
stm32g4/clock.hpp's `Clock` keeps both bus prescalers at 1 (7.2.13):
`clock_hz(clock)` is that number and `Tim<n>::clock_ok()` reads the silicon to
confirm. And the pads are named with the alternate function numbers of the
data sheet, which nothing in the code can check. The timers take a static
clock.

## Documents of record

- RM0440 Rev 9: chapters 29 (TIM1, TIM8, TIM20), 30 (TIM2 to TIM5), 31 (TIM15
  to TIM17) and 32 (TIM6 and TIM7); 7.2.13 (the timers' clock); 7.4.17 and
  7.4.19 (the clock gates), 7.4.11 and 7.4.13 (the resets); the interconnect
  tables 263 to 270, 287 to 292 and 305 to 308; table 93 (the DMAMUX
  requests); table 100 (the vectors).
- DS12288 Rev 6 (the STM32G474), table 13: the alternate functions.
- ES0430 Rev 10, items 2.12.1 to 2.12.5, by their subjects as
  [clock.md](clock.md) lists them.
- The device headers of `third_party/cmsis-device-g4/`: which part has which
  timer, and the lines.

Code: `stm32g4/tim.hpp`, the family's table of facts and the names, over
`stm32g4/device_tables.hpp`. Family fixture: `test/family_stm32g4/tim.cpp` and
the units that must not compile, under `brio check stm32g4`. Test suite: the
version's, `test_st_timer_v1`, which no STM32G4 has run.

## The instances

| Kind | Instances | Counter | Channels | Complementary | Slave / master | Break | Encoder, index, ETR | DMA |
|---|---|---|---|---|---|---|---|---|
| advanced (ch. 29) | TIM1, TIM8, TIM20 | 16 | 6 (5 and 6 have no pad and no capture) | CH1N to CH4N | both, TRGO2 | two inputs, RCR 16 bits | yes | burst |
| general (ch. 30) | TIM2, TIM5 / TIM3, TIM4 | 32 / 16 | 4 | - | both | - | yes | burst |
| general (ch. 31) | TIM15 / TIM16, TIM17 | 16 | 2 / 1 | CH1N | both / OC1 on ITR | one input, RCR 8 bits | - | burst |
| basic (ch. 32) | TIM6, TIM7 | 16 | 0 | - | master | - | - | update only |

**Which of them a part has is its header's**: TIM5 is on the G473, G474,
G483 and G484, TIM20 on those and on the G471, the G491, the G4A1 and the
larger of the two G411 headers (`stm32g411xc.h`); the others are on every
part. An instance a header does not declare does not compile
(`neg/tim_absent_instance.cpp`).

TIM15's second channel raises no DMA request (31.7.4), and TIM6 and TIM7 the
update's alone.

**The vectors.** TIM1, TIM8 and TIM20 have four each - break, update, trigger
and commutation, capture and compare - and TIM1's first three are shared:

| Line | Who raises it |
|---|---|
| `TIM1_BRK_TIM15_IRQn` | TIM1's break, all of TIM15 |
| `TIM1_UP_TIM16_IRQn` | TIM1's update, all of TIM16 |
| `TIM1_TRG_COM_TIM17_IRQn` | TIM1's trigger and commutation, all of TIM17 |
| `TIM6_DAC_IRQn`, `TIM7_DAC_IRQn` | TIM6, TIM7, and the DACs' underrun where the part has the DAC of that line |

`Tim<n>::irq(TimVector::...)` names each, and `vector_flags(irq)` the flags a
timer's body takes there. A handler that serves TIM1's update and TIM16:

```cpp
extern "C" void TIM1_UP_TIM16_IRQHandler() {
    const uint32_t mine = brio::Tim<1>::isr(brio::Tim<1>::vector_flags(TIM1_UP_TIM16_IRQn));
    const uint32_t other = brio::Tim<16>::isr();
    if ((mine & brio::Tim<1>::update_flag) != 0u) { /* TIM1's period */ }
    if ((other & brio::Tim<16>::update_flag) != 0u) { /* TIM16's */ }
}
```

## What is behind the inputs

- **The internal triggers** are tables 267, 291 and 307, one list for every
  slave: ITR0 to ITR9 are TIM1, 2, 3, 4, 5, 8, 15, 16, 17 and 20, a slave's own
  entry reserved. `tim_internal_trigger(slave, k)` says which timer is behind
  ITRk and `tim_trigger_index_for(slave, master)` the trigger code of a link,
  0xFF for none. TIM16 and TIM17 have no trigger output: what a slave sees of
  them is their channel 1. ITR10 is the high-resolution timer's second
  synchronisation output, where the part has one, and ITR11, on TIM2 alone,
  the USB device's start of frame (`tim_hrtim_source`, `tim_usb_sof_source`).
  `slave()` refuses an entry with nothing behind it.
- **The input multiplexer** (`input_select()`) takes the raw code of the
  timer's table (263 to 266, 287 to 290, 305 and 306). `TimInput` names the
  oscillators a timer can measure: the LSI, the LSE and the RTC's wake-up on
  TIM5, the LSE on TIM15, and on TIM16 and TIM17 the MCO, the HSE divided by
  32, the RTC's clock, the LSE and the LSI. The division by 32 has a switch of
  its own, `Tim<16>::hse_div32(true)` (31.8.19).
- **ETR's sources** (`external_trigger_select()`) are the codes of tables 268
  and 292; `TimEtrSource` names TIM2's LSE.
- **The breaks' comparators** (`break_inputs()`) are tables 269, 270 and 308:
  seven where the part has COMP5, four or three elsewhere, by the header. This
  stratum has no comparator driver: a program enables the comparator itself.

**The clock task borrows two of them.** `LseRuler` counts with TIM16 and
`LseCounter` with TIM15 ([clock.md](clock.md)): a program that uses one of the
two does not use that timer for anything else meanwhile.

## The DMA requests

`dma_update_request()`, `dma_compare_request(ch)`, `dma_trigger_request()` and
`dma_commutation_request()` give the DMAMUX input numbers of table 93, 0 for a
request the timer has not got. No device header declares them, and the G411, the
G414 and the GBK1CB are not in RM0440, so there they are unchecked. This
stratum has no DMA driver: they are for a program that programs a channel
itself.

## The errata

ES0430 has five items on the timers: 2.12.1 on one-pulse triggers, 2.12.2 and
2.12.3 on compare events, 2.12.4 on the output cleared by OCREF_CLR, 2.12.5 on
the bidirectional break. The driver takes no measure of its own against any of
them. A program that uses the master-slave mode with a one-pulse timer,
consecutive compare events, `clear_on_ocref_clr` or a bidirectional break reads
the item first. The other parts' sheets were not read.

## Not covered yet

The driver's own gaps are on the version's page
([../st/timer_v1.md](../st/timer_v1.md), "Not covered yet"). This family's:

Driver gaps:

- **An engine over the requests**: this stratum has no DMA driver.
- **The high-resolution timer**, another block.

Implemented, not bench-verified:

- **Everything**: compiled on the thirteen device headers
  (`test/family_stm32g4/tim.cpp`), run on no board. Three jumpers on an
  STM32G474CE would run the version's suite (the application's opening
  comment).
