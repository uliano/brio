# Low-power timers (STM32G0)

The STM32G0's LPTIM is version 1b of ST's block, and its driver and its
document are the version's: **read [../st/lptim_v1b.md](../st/lptim_v1b.md)
first**, for what the silicon does, the types and verbs, the examples and
the bench findings. This page holds what the STM32G0 decides around the
block: which instances a part has and what each lacks, their clocks,
triggers, input sources, interrupt and wake lines, the pads, what a Stop
leaves running, and what each bench board carries.

A program includes `stm32g0/lptim.hpp` and writes `Lptim<n>`,
`LptimPad<sel>` and the tasks. Three facts of this page decide whether it
works. The kernel clock it names must be running (the LSE belongs to the
RTC domain, [rtc.md](rtc.md)), and only the LSE and the LSI run through a
Stop. The wake from a Stop needs the timer's EXTI line, `wake_line(true)`.
And the vector's name differs between parts: a program for more than one
board binds `BRIO_STM32G0_LPTIM1_HANDLER` and `BRIO_STM32G0_LPTIM2_HANDLER`
([README.md](README.md), "Vector names across the boards").

Over the same timer two other headers build the kernel's tickless timebase
(`LptimTicker`, [platform.md](platform.md)) and a sleep site
([pwr.md](pwr.md)).

## Documents of record

RM0444 Rev 6: the implementation table (26.3, table 135), the triggers and
the inputs (26.4.3, tables 138 to 142), the low-power modes (26.5, table 145,
and 5.3), the kernel clock multiplexer (5.4.21), the bus enable and reset
(5.4.15, 5.4.11), the EXTI lines (table 65), the interrupt table (12.3, table
61), the DMAMUX's generator inputs (table 56). Data sheets: DS13560 Rev 5
(STM32G0B1), DS12232 Rev 5 (STM32G071), DS12992 Rev 4 (STM32G031), for the
alternate functions. Errata: ES0548 Rev 3 2.8.1 and 2.8.2 (STM32G0B1), ES0418
Rev 5 2.9.1 and 2.9.2 (STM32G071), ES0487 Rev 6 2.7.1 and 2.7.2 (STM32G031),
the same two items; the driver's answer to both is on the version's page.

Code: `stm32g0/lptim.hpp`, the family's table of facts and the names, over
`stm32g0/device_tables.hpp`. Family fixtures: `test/family_stm32g0/lptim.cpp`
and `lptim_ticker.cpp` and the units that must not compile, under `brio check
stm32g0`. Test suite: the version's, `test_st_lptim_v1b`, which no STM32G0
has run ([../st/lptim_v1b.md](../st/lptim_v1b.md), "The suite");
`test_stm32_tickless` for the timebase; `test_stm32_sleep` for what a Stop
does to LPTIM1 (letter i) and for the sleep site over it (letter j).

## The instances

| | LPTIM1 | LPTIM2 |
|---|---|---|
| on which parts | every STM32G0x1 | every STM32G0x1 |
| encoder mode (table 135) | yes | no |
| Input2 (figure 271's note) | yes | no |
| interrupt, with TIM6 and TIM7 on the part | `TIM6_DAC_LPTIM1_IRQn` | `TIM7_LPTIM2_IRQn` |
| interrupt, without them (STM32G031, G041) | `LPTIM1_IRQn` | `LPTIM2_IRQn` |
| wake line | EXTI 29 | EXTI 30 |
| the output in the DMAMUX's generator | input 20 | input 21 |
| Input1's sources | the pad, COMP1 | the pad, COMP1, COMP2, the two together |
| Input2's sources | the pad, COMP2 | - |
| trigger row 5 | COMP3 | TAMP_TRG3 |

The x0 value line has no LPTIM: the vocabulary of `stm32g0/lptim.hpp`
compiles there and `Lptim<n>` does not. The device header declares the
encoder's and Input2's bits once, for both instances, so what LPTIM2 lacks
is the table's to say: the driver refuses it at run time and at compile
time.

The other trigger rows are the same on both: the ETR pad, the RTC's alarms A
and B, TAMP1, TAMP2, COMP1, COMP2. A row or a source that names a comparator
the part has not got is refused: the STM32G071 has no COMP3, the STM32G031 no
comparator at all.

**Where a vector has two owners** each body clears and returns the flags its
own enable asked for, so the program calls both:

```cpp
extern "C" void BRIO_STM32G0_LPTIM2_HANDLER() {
    (void)brio::Lptim<2>::isr();   // and TIM7's body where TIM7 is used too
}
```

## The kernel clock, and a Stop

`kernel_clock(LptimClock)` writes RCC_CCIPR.LPTIMnSEL: `pclk`, `lsi`,
`hsi16`, `lse`, the same four for both instances. Across a Stop 1, counted
on the STM32G0B1RE:

| Kernel clock | Counts across the Stop |
|---|---|
| LSE | 7431 in 226 ms: all of them |
| LSI | 7734 in 240 ms: all of them |
| PCLK / 128 | 10 in 239 ms: it stops |
| HSI16 / 128 | 5 in 239 ms: it stops too |

5.3 lists the LPTIMs among the peripherals that can request the HSI16 in
Stop, but a counter that merely counts makes no such request; and ES0548
2.2.4 breaks clock requests on a divided HSI. `lptim_clock_runs_in_stop()`
says which two do.

A compare match wakes the core from Stop 0 and from Stop 1 through line 29,
measured with 512 counts on the LSE over 32: 503.6 and 503.5 ms of wall for
500.0 predicted, one interrupt each time. The compare is placed before the
counter starts: it is zero out of reset, and a counter started first
matches at once and spends the interrupt before the sleep.

The four clocks as counted over 100 ms of the RTC's crystal: the LSE as the
RTC reads it; the LSI 32660 Hz, inside table 46 of DS13560; the HSI16 and
PCLK within the HSI16's band (table 44).

## The pads

The alternate function numbers are the data sheet's, by package:

| Signal | Pad | Where |
|---|---|---|
| LPTIM1 OUT, IN1, ETR, IN2 | PB0, PB5, PB6, PB7, AF5 | every bench board |
| LPTIM2 OUT, IN1, ETR | PD6, PC0, PC3, AF2 | the LQFP64s (DS13560 tables 17 and 18) |
| LPTIM2 OUT, IN1, ETR | PA4, PB1, PA5, AF5 | the LQFP48 and the LQFP32, which bond none of the above (DS12992 tables 12 to 17) |

On a board in a pair PB5 is also the SPI's MOSI wire to the far board, free
only while that board leaves its end released.

## Bench findings

The block's own are on the version's page, most of them measured on the
STM32G0B1RE's LPTIM1. Around it:

- **LPTIM2 is the same timer with its own selector, pads and lines**: its
  four kernel clocks, its waveform on PD6, its lost edges and its trigger
  filter on PC0 and PC3 measured as LPTIM1's; its output is the generator's
  input 21, 16385 edges a second with ARR = 1 on the crystal.
- **The comparators reach the timer with no pad on its side**: twelve
  changes of COMP1 counted as twelve on Input1, on LPTIM2 through the row
  that joins COMP1 and COMP2 as well; COMP1, COMP2 and COMP3 each started
  the counter through the trigger, and so did the RTC's alarm A.
- **LPTIM2 and TIM7 on one vector**, both live in 20 ms: 19 entries for the
  one and 20 for the other, each body returning its own flags alone.
- **On the STM32G071RB** every finding of the STM32G0B1RE's was the same,
  but for COMP3's row, refused there.
- **On the STM32G031K8** the crystal's figures were the same, and the LSI
  read 31430 Hz. Each timer has a vector of its own: an image that binds the
  STM32G0B1's handler names is dead there.

## Not covered yet

- The version's suite on an STM32G0: its program `test_st_lptim_v1b` is
  built for the STM32G0B1 and the STM32G071 and has not run. On LPTIM2 it
  asks the rate, the refusals and the output's DMA request alone, the timer
  being the same design.
- The count through a Stop and the compare as the wake are letter i of
  `test_stm32_sleep`, which has not run over the present driver.
- The RTC's alarm as a trigger, the routes from COMP2 and COMP3, and LPTIM2
  and TIM7 on one vector were measured by a test that is no longer in the
  tree: nothing asks them today.
- The triggers TAMP1, TAMP2 and TAMP_TRG3: arming a tamper input erases the
  backup registers.
- The output at PCLK's own rate (32 MHz with ARR = 1): no counter of the
  chip resolves it and the DMA cannot serve requests that fast.
- `debug_freeze()`: the DBG block's gate is opened and the bit written, but
  nothing halts a core to watch the counter stop.
