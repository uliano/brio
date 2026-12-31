# ADC (STM32F4)

This page is for a programmer who needs to measure a voltage on an
STM32F4: a pad, the supply rail, the die's temperature. The converters are
version 1 of ST's block and their driver is `brio/st/adc_v1.hpp`: how to use
it, what it promises and what the block does are in
[../st/adc_v1.md](../st/adc_v1.md), whose smallest use is this family's. This
page states what the STM32F4 decides around the block - how many converters a
part has, their clock, interrupt line, triggers and DMA requests, which pad is
which channel, the internal sources, the factory's words - and what was
measured on its boards. `brio/stm32f4/adc.hpp` gives the driver's types the
names a program uses: `Adc<n>` the converter, `AdcCommon` what the converters
share, `AnalogIn<Pin, channel>` a pad.

**The driver in its present form has not run on silicon.** It is compiled over
this family's table on every device header (`brio check stm32f4`) and proven
on a model of the block. The measurements below are the chips' own facts,
taken with the family's previous driver.

Three facts of the family decide whether a program is right: every converter
raises one interrupt line, so `ADC_IRQHandler` runs the `isr()` of each one in
use; a pad is not analog out of reset, so `claim()` comes before the first
conversion; and the converter's clock is a division of the APB2 bus's, so the
clock task decides how fast it may be.

## Documents of record

- RM0090 Rev 22 ch. 13, RM0390 Rev 6 ch. 13, RM0386 ch. 14 and RM0383 Rev 4
  ch. 11: the block, and in each the triggers' tables and the internal
  sources' channels; RM0090 table 44, RM0390 table 29 and RM0383 table 28, the
  DMA requests.
- DS10693 Rev 11 (the STM32F446): table 10 (the pads), 74 (the converter's
  clock, sampling and stabilization), 75 to 79 (its accuracy), 80 and 81 (the
  sensor and its two words), 82 (VBAT), 83 and 84 (VREFINT and its word). The
  STM32F429's sheet, DocID024030 Rev 10, and the STM32F411's, DS10314 Rev 8,
  give the same clocks, times and addresses.
- Errata: ES0206 Rev 24 (STM32F42x/F43x), ES0298 Rev 8 (F446), ES0287 Rev 6
  (F411), ES0321 Rev 14 (F469/F479), the same two items in each: "ADC
  sequencer modification during conversion", which the driver answers
  ([../st/adc_v1.md](../st/adc_v1.md)), and 2.2.8, "Internal noise impacting the
  ADC accuracy", which the application does (below).

## The converters

| | ADC1 | ADC2 | ADC3 |
|---|---|---|---|
| On which parts | all | F405/F407 class, F42x/F43x, F446, F469/F479 | the same |
| Base address | 0x4001 2000 | 0x4001 2100 | 0x4001 2200 |
| Clock gate | APB2, ADC1EN | APB2, ADC2EN | APB2, ADC3EN |
| DMA request | DMA2 stream 0 or 4, channel 0 | stream 2 or 3, channel 1 | stream 0 or 1, channel 2 |
| Internal sources | all three | none | none |
| In a dual or triple mode | master | slave | slave, triple modes alone |

- The common registers are at 0x4001 2300, one reset line (APB2, ADCRST)
  serves every converter, and one vector, `ADC_IRQHandler`.
- A converter the device header does not declare does not compile.
- An engine whose stream and channel do not carry the converter's request does
  not compile in `claim_stream()`; a program that arms its engine itself
  asserts `Adc<n>::engine_placed<Engine>()`.

## The clock

The converter runs at PCLK2 divided by 2, 4, 6 or 8, at 0.6 to 36 MHz from a
supply of 2.4 V and at most 18 MHz below it (DS10693 table 74). `init()` takes
the ceiling as its third argument: `adc_max_hz` by default, and
`adc_max_hz_low_supply` for a program whose supply may fall below 2.4 V, which
the driver does not know.

| HCLK | PCLK2 | Divider | Converter | 15 cycles, the shortest conversion |
|---|---|---|---|---|
| 180 MHz | 90 MHz | 4 | 22.5 MHz | 0.67 us |
| 168 MHz | 84 MHz | 4 | 21 MHz | 0.71 us |
| 100 MHz | 100 MHz | 4 | 25 MHz | 0.6 us |

At 180 MHz the bus divides badly: 45 MHz is past the ceiling and the next step
is 22.5. A PCLK2 of 72 MHz gives the full 36.

The converter stabilizes in 3 us at most; `init()` waits 4.

## The pads

ADC1 and ADC2 have the same sixteen pads, on every part:

| Channels | 0 to 7 | 8, 9 | 10 to 15 |
|---|---|---|---|
| Pads | PA0 to PA7 | PB0, PB1 | PC0 to PC5 |

ADC3 shares PA0 to PA3 (channels 0 to 3) and PC0 to PC3 (10 to 13), and has the
rest on port F, which the larger packages alone bond:

| Channel | 4 | 5 | 6 | 7 | 8 | 9 | 14 | 15 |
|---|---|---|---|---|---|---|---|---|
| Pad | PF6 | PF7 | PF8 | PF9 | PF10 | PF3 | PF4 | PF5 |

`AnalogIn<Pin<'A', 4>>` takes its channel from the first table. A pad of ADC3's
alone states it, `AnalogIn<Pin<'F', 6>, 4>`. A channel that is not the pad's on
the converter that is asked for it does not compile: PA4 on ADC3 for one. The
device headers carry no such table, so the numbers are the data sheets'.

## The internal sources

| Source | F405/F407 class | F42x/F43x, F446, F469/F479, F411 | Minimum sampling (DS10693) |
|---|---|---|---|
| `temperature` | channel 16 | channel 18 | 10 us, table 80 |
| `vrefint` | 17 | 17 | 10 us, table 83 |
| `vbat` | 18, a half of VBAT | 18, a quarter of VBAT | 5 us, table 82 |

ADC1 alone sees them. The sensor and VREFINT start in 10 us at most after
`AdcCommon::internal_sources(true)`. At 22.5 MHz the sampling time that meets
all three is `cycles480`, 21 us; `cycles144` is 6.4 us.

- **Where the sensor and the battery share channel 18**, 13.11 says that with
  both switches on the battery alone is converted. The STM32F446 and the F429
  do so; the STM32F411 does not (below). Convert the sensor with the battery's
  switch off.
- **The parts whose manual was not read** (F401, F410, F412, F413/F423) refuse
  all three: a wrong channel would convert a pad in silence.

The factory's words are 12-bit conversions at VDDA = VREF+ = 3.3 V:
VREFINT_CAL at 0x1FFF 7A2A, TS_CAL1 at 30 C and TS_CAL2 at 110 C at 0x1FFF
7A2C and 0x1FFF 7A2E. `vdda_mv()` and `temperature_centi_c()` use them, and
`AdcFactory::plausible()` says whether they are there.

## The triggers

`AdcTrigger` and `AdcInjectedTrigger` name the sixteen sources of each group
(RM0090 tables 68 and 69), outputs of TIM1 to TIM5 and TIM8 and one EXTI line,
11 for the regular group and 15 for the injected one
(`adc_regular_exti_line`, `adc_injected_exti_line`). A configuration that names
a timer the part lacks is refused: TIM8's codes on an STM32F411. The timer's
output needs no pad.

## Noise from the flash

2.2.8 of every sheet: noise on VDD reaches the converter from inside,
whatever the power mode, and the workaround is the flash prefetch off, both
caches on, and an average. `stm32f4/flash.hpp` owns those bits and the
application decides. Measured on an STM32F446 at 180 MHz, 256 conversions of
VREFINT spread over 3 to 4 counts with the prefetch on and 2 with it off, at
the same mean.

## Measured on the boards

With the converter at 22.5 MHz, 25 on the STM32F411.

- **The supply.** VREFINT read 1481 to 1485 against a word of 1494 on an
  STM32F446, which is 3320 to 3329 mV; 1499 against 1507, 3318 mV, on an
  STM32F411; 1689 against 1498, 2927 mV, on the STM32F429I-DISC1, whose rail
  is no 3.3 V.
- **The temperature.** The sensor's 942 to 943 counts gave 32.5 to 33.1 C by
  the factory's two points and 26.6 to 27.0 by the data sheet's typical slope:
  prefer the first.
- **The battery.** A quarter of VBAT read 1024 to 1025, 3324 to 3332 mV beside
  a VDDA of 3322 to 3327.
- **Both switches on, one channel.** The STM32F446 and the F429 read the
  battery's number, as the manual says. The STM32F411 read 978, between the
  battery's 1015 and the sensor's 957.
- **The DAC through the pad it shares with the converter** (PA4, PA5) came back
  within 40 to 45 counts of its code between codes 256 and 3840. After a step
  from 0 to 4000 a conversion of 15 cycles of sampling started at once read
  432 to 475, 1 us later about 2200, 2 us 3440, 5 us 4031, and 4040 from 10 us
  on. The DAC's side is [dac.md](dac.md)'s.
- **Every timer trigger**, the fifteen codes of each table, converted 99 or
  100 times in the 10 ms of a 10 kHz source on an STM32F446.
- **A sampler**, `util/analog_sampler.hpp`: 60 samples over three inputs at a 2 ms
  pace, twenty each, none lost or mislabelled.

The block's own behaviour as measured there, the erratum, the overrun, the
common data and the rest, is under
[../st/adc_v1.md](../st/adc_v1.md)'s "Bench findings".

## Not covered yet

Driver gaps:

- **The internal sources of the F401, F410, F412 and F413/F423**: one row each
  in `stm32f4/device_tables.hpp`, from RM0368, RM0401, RM0402 and RM0430. Their
  DMA requests want the same manuals: until then `claim_stream()` refuses every
  engine there.
- **The data sheet's 18 MHz below 2.4 V**: a program's argument, checked by
  nothing.

Implemented but not bench-verified:

- **The driver in its present form**, on every part: the version's suite,
  `test_st_adc_v1`, judges it on the four bench boards.
- **ADC3 and its pads on port F**: compiled, never converted.
- **The trigger codes on the STM32F411, F429 and F469**: the codes are the
  same table's.
