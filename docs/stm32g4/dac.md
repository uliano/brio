# DAC (STM32G4)

This page is for a programmer who needs an analog output on an STM32G4: a
voltage on a pad, a waveform, a ramp for a comparator. The STM32G4's
converters are version 7 of ST's block, and their driver and their document are
the version's: **read [../st/dac_v2.md](../st/dac_v2.md) first**, for the
smallest use, what the silicon does, the types and verbs, the examples and the
costs. This page holds what the STM32G4 decides around the block: which
converters a part has, which of them reach a pad, their triggers, clocks,
interrupt lines and DMA requests.

**Nothing of this page has run on silicon.** The driver is compiled over this
family's table on every device header (`brio check stm32g4`).

A program includes `stm32g4/dac.hpp` and names the converter: `Dac<1>`, and
`DacChannelConfig<1>`, whose defaults are that converter's.

## Documents of record

RM0440 Rev 9: chapter 22 (22.3 with table 183 which parts and what each
converter has, 22.4.2 with tables 186 to 189 the triggers, 22.4.11 the
sawtooth, 22.7 the registers), table 201 (the comparators' inputs), 13.3.2 and
table 93 (the DMAMUX requests), 14.3 (the vectors). DS12288 Rev 6 (STM32G474):
table 12 (the pads), tables 74 and 75 (the converter's figures). The device
headers of `third_party/cmsis-device-g4/`: which part has which converter, the
lines.

Code: `stm32g4/dac.hpp`, the family's table of facts and the names, over
`stm32g4/device_tables.hpp`. Family fixture: `test/family_stm32g4/dac.cpp` and
the units that must not compile, under `brio check stm32g4`. Test suite: the
version's, `test_st_dac_v2`.

## The converters

| | DAC1 | DAC2 | DAC3 | DAC4 |
|---|---|---|---|---|
| on which parts | all | STM32G473, G474, G483, G484 | all | STM32G473, G474, G483, G484 |
| channels | 2 | 1 | 2 | 2 |
| pads | PA4, PA5 | PA6 | none | none |
| output buffer | yes | yes | no | no |
| rate, at most (table 183) | 1 Msps | 1 Msps | 15 Msps | 15 Msps |
| interrupt | line 54, TIM6's | line 55, TIM7's | line 54 | line 55 |
| DMAMUX requests | 6, 7 | 41 | 102, 103 | 104, 105 |

The STM32G414 has DAC2 and DAC4 by its device header, but RM0440 does not
cover it, nor the STM32G411 and the STM32GBK1: `Dac<n>` is refused there
(`neg/dac_manual_unread.cpp`). A converter the part has not does not compile
either (`neg/dac2_absent.cpp`).

**DAC3 and DAC4 reach no pad.** They feed the comparators
([comp.md](comp.md)) and the operational amplifiers. `claim_pad()` and `Out1`
do not compile on them, their default mode is `internal_unbuffered`, and
`configure()` answers false for a mode that wants a pad or the buffer. They
have nothing to trim, so `calibrate()` answers nothing.

**The triggers** (tables 186 to 189). `tim7_trgo`, `tim15_trgo`, `tim2_trgo`,
`tim4_trgo`, `exti9`, `tim6_trgo`, `tim3_trgo` and `software` are every
converter's. Code 1 is `tim8_trgo` on DAC1, DAC2 and DAC4 and `tim1_trgo` on
DAC3. With the high-resolution timer (STM32G474 and STM32G484) come
`hrtim_reset1` to `hrtim_reset6` and one signal that depends on the converter:
`hrtim_trg1` on DAC1 and DAC4, `hrtim_trg2` on DAC2, `hrtim_trg3` on DAC3.
`configure()` refuses a trigger the converter has not.

**The sawtooth's second trigger** has a list of its own, `DacStepTrigger`: the
same timers, EXTI line 10 in place of 9, and `hrtim_step1` to `hrtim_step6`.

**The clocks.** The converters run on HCLK, and `init(clock)` sets their
interface for it: at 170 MHz an output register may change once in 7 cycles.
The slow clock of sample-and-hold is taken to be the LSI, which the program
starts (`Rcc::lsi_enable()`): chapter 22 says the RCC selects the LSI or the
LSE, and the RCC's chapter has no such selector.

## A ramp for a comparator

DAC3 falls from code 3000 by two and a half codes at every update of TIM7, and
starts again at every update of TIM15, the slope compensation of a switching
regulator (the two timers' setup not shown):

```cpp
using Ramp = brio::Dac<3>;

bool ramp_setup() {
    if (!Ramp::init(clock)) {
        return false;
    }
    brio::DacChannelConfig<3> cfg{};                      // inside the chip: no pad
    cfg.triggered = true;
    cfg.wave = brio::DacWave::sawtooth;
    return Ramp::configure(0, cfg) &&
           Ramp::sawtooth(0, {.start = 3000, .slope = 40, .rising = false,
                              .restart = brio::DacTrigger::tim15_trgo,
                              .step = brio::DacStepTrigger::tim7_trgo}) &&
           Ramp::enable(0, true);
}
```

## The bench board

On the WeAct STM32G474CEU6 paired with an STM32F411CE on a breadboard, PA4,
PA5 and PA6 are wired to the other chip's SPI pads. Before a converter drives
one of them that wire is out, or the other board has the pad in its reset
state.

## Not covered yet

- **Everything, on silicon.** The suite's program for this board is
  `test_st_dac_v2`: DAC1 with the lower-case letters, DAC3 with the upper-case
  ones.
- **The voltage on the pads**: letter `v` reads PA4 and PA5 with ADC2, their
  channels 17 and 13, and no wire.
- **DAC2 and DAC4**: compiled, and driven by no letter.
- **EXTI and high-resolution timer triggers**: the codes are written and no
  letter fires them, for want of the two drivers.
