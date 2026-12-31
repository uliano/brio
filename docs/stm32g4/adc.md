# ADC (STM32G4)

This page is for a programmer who needs to measure a voltage on an
STM32G4. The converters are version 3 of ST's block, the one the STM32H5
carries too, and their driver is one for both families,
`brio/st/adc_v3.hpp`: how to use it, what it promises and what the block
does are in [../st/adc_v3.md](../st/adc_v3.md). This page states what the
STM32G4 decides around the block - which converters a part has, their
clocks, interrupt lines, triggers and DMA requests, which pad is which
channel, the internal sources - and `brio/stm32g4/adc.hpp` gives the
driver's types the names a program uses: `Adc<n>` the converter,
`AdcCommon<n>` what the converters of one block share, `AnalogIn<Pin,
channel>` a pad, `AnalogDiff<Pos, Neg, channel>` a differential pair.

**Nothing of this page has run on silicon.** The driver is compiled over
this family's table on every device header (`brio check stm32g4`); no
voltage has been converted by an STM32G4 under brio.

A pad in millivolts, on the bench board:

```cpp
#include "board.hpp"
#include "stm32g4/adc.hpp"
#include "util/analog.hpp"

constexpr board::Clock clock;
using Sense = brio::AnalogIn<brio::Pin<'A', 0>>;       // channel 1 of ADC1 (DS12288 table 12)

bool measure(uint16_t& mv) {
    using Adc = brio::Adc<1>;
    (void)brio::AdcCommon<1>::internal(brio::AdcInput::vrefint, true);
    // 640.5 cycles of sampling: 15 us at 42.5 MHz, past the 4 us VREFINT wants
    if (!Adc::init(clock, {.sample = brio::AdcSampleTime::c640_5})) {
        return false;                                  // a refused configuration, or a step that failed
    }
    Sense::claim();
    Adc::select(brio::AdcInput::vrefint);
    const uint16_t vdda = Adc::vdda_mv(Adc::read());   // VREF+ in millivolts
    Adc::select(Sense{});
    mv = brio::adc_mv(Adc::read(), Adc::result_steps(), vdda);
    return vdda != 0u;
}
```

`clock` is initialized and SysTick is counting (`Ticker::init(clock)`)
before the call. Two facts of the family decide whether such a program is
right: ADC1 and ADC2 share one interrupt vector, and one regular result
waits to be read, not three, so a sequence read by hand has to be read in
time or run with `.auto_delay = true`.

## Documents of record

- RM0440 Rev 9: chapter 21 (the ADC; figures 84 to 88 the inputs of each
  converter, table 161 the pairs, tables 166 to 169 the triggers, 21.7 and
  21.8 the registers); 7.4.9 and 7.4.15 (the reset and the clock gate),
  7.4.26 (RCC_CCIPR, the kernel clock); table 93 (the DMAMUX requests); 14.3
  (the vectors). Chapter 21 is RM0481's chapter 28 section for section, so
  the driver's comments, which cite 28.n, are read here as 21.n: 28.4.n is
  21.4.n, 28.6.n is 21.7.n, 28.7.n is 21.8.n.
- DS12288 Rev 6 (the STM32G474): tables 5 and 6 (the factory's words),
  table 12 (the pads), table 20 (VREFINT), table 66 (the converter's clock
  and regulator), table 67 (the source's resistance against the sampling
  time), table 81 (the temperature sensor), table 82 (VBAT).
- The device headers of `third_party/cmsis-device-g4/`: which part has
  which converter, and the lines.

The figures are the STM32G474's. DS12589 Rev 6 (the STM32G431) and DS13122
Rev 4 (the STM32G491) print the same clocks, start-up time and factory
addresses. The G411 and the G414 are not in RM0440: every type here refuses
them by name (`neg/adc_manual_unread.cpp`).

## The converters

| | ADC1 | ADC2 | ADC3 | ADC4 | ADC5 |
|---|---|---|---|---|---|
| On which parts | all | all | G471, G473, G474, G483, G484, G491, G4A1 | G473, G474, G483, G484 | the same as ADC4 |
| Base address | 0x5000 0000 | 0x5000 0100 | 0x5000 0400 | 0x5000 0500 | 0x5000 0600 |
| Common block | 0x5000 0300 | the same | 0x5000 0700 | the same | the same |
| Clock gate and reset | AHB2, ADC12 | the same bit | AHB2, ADC345 | the same bit | the same bit |
| Vector | `ADC1_2_IRQHandler`, line 18 | the same | `ADC3_IRQHandler`, 47 | `ADC4_IRQHandler`, 61 | `ADC5_IRQHandler`, 62 |
| DMAMUX request | 5 | 36 | 37 | 38 | 39 |
| In a dual mode | master | ADC1's slave | master, where ADC4 is | ADC3's slave | no |

- A converter the device header does not declare does not compile
  (`neg/adc4_absent.cpp`).
- **ADC1 and ADC2 share a vector**: the program's handler runs both bodies,
  `Adc<1>::isr()` and `Adc<2>::isr()`.
- **The converters of a common block share a clock.** `AdcCommon<3>::clock()`
  moves ADC4's and ADC5's too, and is refused while one of the three is
  enabled.
- A stream's engine is a receive engine of `stm32g4/dma.hpp`, on any channel
  of either controller ([dma.md](dma.md)): `claim_stream()` routes the
  converter's request to it.

## The clock

The converter runs at 0.14 to 60 MHz in the core's range 1 and at most 26
MHz in range 2 (table 66). `init()` checks both. At 170 MHz the default,
the synchronous HCLK / 4, gives 42.5 MHz: 15 cycles a conversion, 2.83
Msps.

**60 MHz is for one converter working.** With all of them the table gives 52
MHz single-ended from 2.7 V, 42 MHz below it, and 56 MHz differential. The
driver knows neither the supply nor who else converts: a program that raises
the clock above the default judges that itself.

The kernel road takes SYSCLK, through the prescaler. RCC_CCIPR's other
source, the PLL's P output, is not offered: this stratum's clock leaves it
off ([clock.md](clock.md)).

The regulator starts in 20 us at most, which `init()` waits.

## The pads

A pad can be one channel on one converter and another on the next: PB0 is
channel 15 of ADC1 and channel 12 of ADC3. `AnalogIn<Pin>` therefore takes
each converter's own number, from the data sheet's map, which was read for
the STM32G474; elsewhere the program states it. The pads the STM32G474CEU6's
package, the UFQFPN48, bonds:

| Pad | ADC1 | ADC2 | ADC3 | ADC4 | ADC5 |
|---|---|---|---|---|---|
| PA0 | 1 | 1 | - | - | - |
| PA1 | 2 | 2 | - | - | - |
| PA2 | 3 | - | - | - | - |
| PA3 | 4 | - | - | - | - |
| PA4 | - | 17 | - | - | - |
| PA5 | - | 13 | - | - | - |
| PA6 | - | 3 | - | - | - |
| PA7 | - | 4 | - | - | - |
| PA8 | - | - | - | - | 1 |
| PA9 | - | - | - | - | 2 |
| PB0 | 15 | - | 12 | - | - |
| PB1 | 12 | - | 1 | - | - |
| PB2 | - | 12 | - | - | - |
| PB11 | 14 | 14 | - | - | - |
| PB12 | 11 | - | - | 3 | - |
| PB13 | - | - | 5 | - | - |
| PB14 | 5 | - | - | 4 | - |
| PB15 | - | 15 | - | 5 | - |
| PC4 | - | 5 | - | - | - |
| PF0 | 10 | - | - | - | - |
| PF1 | - | 10 | - | - | - |

- The larger packages add the pads of ports C, D and E: the whole map is
  `adc_pads` in `stm32g4/device_tables.hpp`.
- **The negative input of channel i is the pad of channel i + 1**, where
  figures 84 to 88 give channel i one: on ADC1 the channels 1 to 11 and 14,
  on ADC2 1 to 14, on ADC3 1 to 11, on ADC4 1 to 15, on ADC5 1 and 6 to 15.
  PA0 against PA1 is channel 1 of ADC1 or of ADC2. Two pads that are no such
  pair do not compile (`neg/adc_diff_unpaired.cpp`).
- **The caution on a negative input's pad (21.4.7) is judged inside a common
  block.** PB1 is the negative input of ADC1's channel 11 and ADC3's
  channel 1: that ADC3 does not convert it is the program's to see to.
- No pad is on channel 0. A channel that is not the pad's, or a pad the
  converter does not reach, does not compile
  (`neg/adc_pad_wrong_channel.cpp`, `neg/adc_pad_other_converter.cpp`).
- On the WeAct board PF0 and PF1 are the crystal's
  ([../boards/weact-g474ce.md](../boards/weact-g474ce.md)).

## The internal sources

| Source | Channel | Start-up | Minimum sampling | Where from |
|---|---|---|---|---|
| `temperature` | 16 on ADC1, 4 on ADC5 | 120 us | 5 us | table 81 |
| `vrefint` | 18 on ADC1, ADC3, ADC4, ADC5 | 12 us | 4 us | table 20 |
| `vbat`, a third of VBAT | 17 on ADC1, ADC5, and ADC3 where there are five converters or it is a G471 | - | 12 us | table 82 |

ADC2 sees none of them. The battery's divider loads the battery while it is
on: enable it, convert, disable it. VBAT's 12 us of sampling is 510 cycles
at 42.5 MHz: `c640_5`.

The factory's words are raw conversions at VDDA = VREF+ = **3.0 V**, where
the STM32H5's are at 3.3: VREFINT_CAL at 0x1FFF 75AA, TS_CAL1 at 30 C and
TS_CAL2 at 130 C at 0x1FFF 75A8 and 0x1FFF 75CA. `vdda_mv()` and
`temperature_centi_c()` know it.

## The triggers

`AdcTrigger` and `AdcInjectedTrigger` name the sources of tables 166 to 169.
ADC1 and ADC2 number them otherwise than ADC3 to ADC5, and the two sets do
not reach the same ones: a value holds both codes, and a configuration that
names a trigger the converter does not reach is refused. A timer the part
lacks never triggers, and nothing says so.

## Errata

ES0430, the STM32G474's sheet, was not read for this block. The driver
applies the answers it gives the STM32H5's
([../st/adc_v3.md](../st/adc_v3.md), "The errata, and how they are
answered").

## Not covered yet

Driver gaps:

- **The amplifiers' internal outputs** (OPAMP), inputs of the converters
  here: no driver of theirs, so no `AdcInput` names them. **The PLL's P
  output** and **the gain compensation** (ADC_GCOMP): no verb.
- **The pad map of the other parts**: stated by the program.
- **The data sheet's ceiling with more than one converter working**: stated
  above, checked by nothing.

Implemented but not bench-verified:

- **Everything**: every verb is compiled on the device headers RM0440
  covers (`test/family_stm32g4/adc.cpp`), and none has run. The version's
  suite, `test_st_adc_v3`, would judge it on the bench board with no wire,
  on the internal reference and the temperature sensor, with TIM2 behind the
  hardware triggers and two channels of DMA1. What wants a known voltage
  skips until this family has a DAC driver: the differential input, the pads
  and the data of a pair. Two jumpers then bring the DAC's outputs, which
  ADC2 alone reaches, to pads both converters have: PA4 to PA0 and PA5 to
  PA1.
