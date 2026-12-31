# ADC (STM32G0)

This page is for a programmer who needs to measure a voltage on an STM32G0:
a pad, the supply itself (VDDA, with no meter on the desk), the die's
temperature. The converter is version 2 of ST's block and its driver is
`brio/st/adc_v2.hpp`: how to use it, what it promises and what the block does
are in [../st/adc_v2.md](../st/adc_v2.md). This page states what the STM32G0
decides around the block - its clock, its interrupt line, its triggers, which
pad is which channel, the internal sources - and `brio/stm32g0/adc.hpp` gives
the driver's types the names a program uses: `Adc` is the one converter every
STM32G0 has, `AnalogIn<Pin, channel>` a pad on a channel.

**Nothing in this form has run on silicon.** The driver is compiled over this
family's table on every device header (`brio check stm32g0`), and judged on a
model of the block. The measurements below were taken with the driver it
replaces.

A pad in millivolts, against a supply the converter has measured itself, is
the version's page's first listing, written for this family. In it PA4 is
channel 4 (DS13560 table 12), and the clock is the default, PCLK / 2.

## Documents of record

- RM0444 Rev 6: chapter 15 (the ADC), with 5.4.21 (RCC_CCIPR.ADCSEL, the
  asynchronous clock), table 55 (the DMAMUX requests) and table 61 (the
  vectors).
- DS13560 Rev 5 (the STM32G0B1 and G0C1): tables 5 and 6 (the factory's
  words), 12 (the pads), 27 (VREFINT), 62 (the converter's clock, regulator
  and latencies), 63 (the source's resistance against the sampling time), 64
  (the accuracy), 69 (the temperature sensor), 70 (VBAT).
- ES0548 Rev 3 (the STM32G0B1's errata) 2.6.1 to 2.6.5, ES0418 Rev 5 (the
  STM32G071's) 2.6.1 to 2.6.7, ES0487 (the STM32G031's) 2.5.1 to 2.5.6: what
  the driver answers is on [the version's page](../st/adc_v2.md).

VREF+, the rail the converter measures against, is [vref.md](vref.md)'s.

## The converter

| | |
|---|---|
| On which parts | all, one each |
| Clock gate and reset | APB, `RCC_APBENR2.ADCEN` |
| Vector | shared with the comparators where the part has them, its own elsewhere: a program binds `BRIO_STM32G0_ADC1_HANDLER`, whatever its part calls it |
| DMAMUX request | 5 (`Adc::dma_request`) |
| Channels | 0 to 18: 12, 13 and 14 internal, the others pads |

**The vector is shared.** Where the part has comparators, the handler answers
their EXTI lines too ([comp.md](comp.md)): `Adc::isr()` returns 0 when the
interrupt was not the converter's.

## The clock

The converter runs at 0.14 to 35 MHz in the core's voltage range 1 and at most
16 MHz in range 2 (table 62). At 64 MHz the default, PCLK / 2, gives 32 MHz:
14 cycles a conversion at the shortest sampling, 2.3 Msps. `init()` checks the
rate. Range 2's ceiling holds without a check: the clock task gives range 2 no
bus faster than 16 MHz.

The asynchronous road takes SYSCLK, HSI16 or the PLL's P output, through the
prescaler. The P output is refused, for this stratum's clock leaves it off
([clock.md](clock.md)). A program that has turned it on states its rate as
`init()`'s `async_hz`.

**Under a `DynamicClock`** with `Adc` among its users, the division of PCLK
follows the bus so that the converter stays under its ceiling, and a rate
walked down and back up lands on the division it started with. On the
asynchronous road nothing moves. The calibration is not redone, and the
measurements show it holds: VDDA read 3310 to 3316 mV at 16 MHz, at 64, at
2 in low-power run and at 16 again.

The regulator starts in 20 us at most, which `init()` waits.

## The pads

No device header of the family lists which pad is which channel, so the
program writes the number and nothing checks it. The data sheets' maps, on the
packages that bond the pad:

| Channel | STM32G0B1 (DS13560 table 12) | STM32G031 (DS12992 table 12) |
|---|---|---|
| 0 to 7 | PA0 to PA7 | PA0 to PA7 |
| 8, 9, 10 | PB0, PB1, PB2 | PB0, PB1, PB2 |
| 11 | PB10 | PB10, PB7 |
| 15 | PB11 | PB11, PA11 |
| 16 | PB12 | PB12, PA12 |
| 17 | PC4 | PA13, the debug port's |
| 18 | PC5 | PA14, the debug port's |

- **The map was measured**, on twelve pads of an STM32G0B1RE (channels 0, 1, 6
  to 11, 15 to 18): each channel follows its own pad between the rails, by 449
  to 1785 counts, and another channel by 15; and on the twelve pads the
  STM32G031K8's package bonds but the debug port's, PB7, PA11 and PA12 among
  them.
- **PA4 and PA5 are the DAC's outputs too**: on a part with a DAC they bring
  its voltage to channels 4 and 5 through the pad and no wire. No internal
  channel does ([dac.md](dac.md)).

## The internal sources

| Source | Channel | Start-up | Minimum sampling | Where from |
|---|---|---|---|---|
| `temperature` | 12 | 120 us | 5 us | table 69 |
| `vrefint` | 13 | 12 us | 4 us | table 27 |
| `vbat`, a third of VBAT | 14 | - | 12 us | table 70 |

The battery's divider loads the battery while it is on: enable it, convert,
disable it. Its 12 us of sampling are more than 160.5 cycles at 32 MHz, which
are 5: read it at 13 MHz or less, on HSI16 through the prescaler for
instance.

The factory's words are raw conversions at VDDA = VREF+ = **3.0 V**:
VREFINT_CAL at 0x1FFF 75AA, TS_CAL1 at 30 C and TS_CAL2 at 130 C at
0x1FFF 75A8 and 0x1FFF 75CA. `vdda_mv()` and `temperature_centi_c()` know it.
The data sheets of the STM32G030, G050, G070 and G0B0 give no TS_CAL2: there
`temperature_centi_c()` may answer INT32_MIN, no factory word.

## The triggers

`AdcTrigger` names the eight: TIM1's TRGO2 and channel 4, the TRGO of TIM2,
TIM3, TIM4, TIM6 and TIM15, and EXTI line 11. A configuration that names a
timer the part lacks is refused - TIM4 is the STM32G0B1's and G0C1's alone,
TIM6 and TIM15 are not on the STM32G031 class.

- **TIM1's TRGO2** is the update event at the reset value of its selector:
  nothing to write.
- **TIM1's channel 4** is a compare the running counter reaches. A software
  capture/compare event into a stopped timer starts nothing.
- **EXTI line 11** takes its port in the EXTI, and a pad of that port.

## Bench findings

Measured with the family's previous driver, on boards at 3.3 V. That driver
left the calibration's factor as the hardware gives it, less one. What was
measured of the block itself - the conversion's time to the cycle, the errata
staged, the oversampler, wait mode, auto-off - is on
[the version's page](../st/adc_v2.md).

| | STM32G0B1RE, revision Z | STM32G071RB, revision B | STM32G031K8 |
|---|---|---|---|
| ADC_CALFACT after the calibration | 55 | 46 | 63 |
| VREFINT_CAL | 1667 | | 1667 |
| TS_CAL1, TS_CAL2 | 1045, 1394 | | |
| VDDA through VREFINT | 3310 mV | 3317 mV | 3308 mV |
| The die, on a desk | 32.6 C | 25.9 C | 32.7 C |
| VBAT, tied to the supply | 3318 mV | 3345 mV | 3330 mV |
| Spread of 64 conversions of VREFINT | 3 to 5 counts | | 2 counts |

- **Every trigger started one conversion on one event, and none before it**,
  on an STM32G0B1RE, but TIM6's, which the chain below ran.
- **One trigger, both converters, no CPU.** TIM6's TRGO is a trigger of the
  DAC and of the ADC, so one timer paced both from the same edge while one DMA
  channel played a table into the DAC and another drained the ADC: over six
  blocks of 24 samples at 5 kHz no sample off the table. **The sampling time
  is the delay between the two**: the ADC's sampling closes at its end, so 5
  us of it hold the value the DAC has just reached, and 1.2 us caught nine
  transitional samples in six blocks.
- **The sampler of `util/analog_sampler.hpp`** walked VREFINT, the sensor and
  a pad inside a kernel: 60 samples, 20 an input, none under the wrong name.

## Not covered yet

Driver gaps:

- **The pad map**: stated by the program, checked by nothing.
- **The I/O switch's booster** (SYSCFG_CFGR1.BOOSTEN), which table 62 asks for
  under 2.4 V of VDDA: the program's to set.

Implemented but not bench-verified:

- **Everything, in its present form.** The version's suite, `test_st_adc_v2`,
  judges it on an STM32G0B1CB with no wire: the DAC on PA4 and PA5, TIM3
  behind the hardware triggers, two channels of DMA1.
- **The asynchronous clock from the PLL's P output**, which the clock task
  leaves off.
- **A known voltage on a pad but PA4 and PA5**: it needs a source.
- **VREF+ at anything but the board's supply** ([vref.md](vref.md)).
