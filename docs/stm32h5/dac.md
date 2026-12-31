# DAC (STM32H5)

The STM32H5's DAC is version 6 of ST's block, and its driver and its document
are the version's: **read [../st/dac_v2.md](../st/dac_v2.md) first**, for the
smallest use, what the silicon does, the types and verbs, the examples, the
costs and the bench findings. This page holds what the STM32H5 decides around
the block: which parts, where its output goes, its two clocks, its triggers and
DMA requests, and what the converter costs the reference.

A program includes `stm32h5/dac.hpp` and writes `Dac` and `DacChannelConfig`.
One fact of this page decides whether it works: the converter may run on HCLK
or SYSCLK only, and the field that chooses is the ADCs' too.

## Documents of record

RM0481 Rev 5: chapter 30 (table 303 the features and the pads, table 306 the
triggers, table 308 the interface's rate, 30.7 the registers), 11.8.44
(RCC_CCIPR5: ADCDACSEL and DACSEL), table 282 (the inputs of the ADCs), table
142 (the DMA requests). DS14258 Rev 6 table 98 (swing, impedance, wake-up,
trimming, the draw on VREF+) and table 99 (accuracy). Errata: ES0565 Rev 9
2.2.31 (STM32H562), ES0621 Rev 3 2.2.16 (STM32H523).

Code: `stm32h5/dac.hpp`, the family's table of facts and the names, over
`stm32h5/device_tables.hpp`. Family fixture: `test/family_stm32h5/dac.cpp` and
the units that must not compile, under `brio check stm32h5`. Test suite: the
version's, `test_st_dac_v2`, which no STM32H5 has run
([../st/dac_v2.md](../st/dac_v2.md), "The suite"). `test_stm32h5_analog` plays
a table through the converter for the ADC to read, alone and beside fourteen
copy engines (letters `i` and `j`).

## The converter

| | |
|---|---|
| on which parts | every part of RM0481; refused on the STM32H503, STM32H5E4, H5E5, H5F4 and H5F5, whose manuals were not read (`neg/dac_manual_unread.cpp`) |
| channel 0, channel 1 | DAC1_OUT1 on PA4, DAC1_OUT2 on PA5 |
| interrupt | `DAC1_IRQn`, its own |
| GPDMA requests | 2 and 3 (`Dac::dma_request(ch)`) |
| kernel clock | HCLK or SYSCLK, by ADCDACSEL |
| slow clock of sample-and-hold | the LSE or the LSI, by DACSEL (`hold_clock()`) |

**The pad is the only way out on the STM32H562 and STM32H563.** The mode codes
that lead the output inside on other STM32s are reserved in RM0481 (30.7.16),
and `DacMode` has the four that drive the pad: `pad_buffered`,
`pad_unbuffered`, `sample_hold_buffered`, `sample_hold_unbuffered`. DS14258
says otherwise (3.26 lists a connection to on-chip peripherals); the driver
follows the reference manual. The ADCs read the converter through the pads,
their channels 18 and 19. On the STM32H543 and STM32H553 ADC3 has the outputs
on its own channels 18 and 19.

**The kernel clock.** ES0565 2.2.31: the output voltage "might be incorrect"
with a kernel clock other than HCLK or SYSCLK. The selector is the ADCs' field
([adc.md](adc.md)), so the rule is kept on both sides: `Dac::init()` answers
false while the field names another source, and the ADC's clock verb refuses
another source while a channel is on.

**The triggers** (table 306): `tim1_trgo`, `tim2_trgo`, `tim4_trgo`,
`tim5_trgo`, `tim6_trgo`, `tim7_trgo`, `tim8_trgo`, `tim15_trgo`,
`lptim1_ch1`, `lptim2_ch1`, `exti9`, `software`, and the programmable logic's
`play_out11` and `play_out12` where the device header declares that block, the
STM32H543 and STM32H553. RM0481's notes disagree on which parts have it.

**The interface's rate.** `init(clock)` writes HFSEL from HCLK; at 250 MHz the
output register may change once in 7 cycles.

**The draw on VREF+.** Each enabled channel takes about 170 uA from VREF+
buffered and 160 uA unbuffered (table 98, typical). A board that feeds VREF+
through a resistor sees its reference move: two channels lowered it by 20 mV
on the STM32H562VGT6 board, whose VREF+ comes through 47 Ohm, and by nothing
measurable on the STM32H562RGT6 board, whose package bonds VREF+ to VDDA. The
ADC measures against the same reference ([adc.md](adc.md)).

## A table played for ever

TIM2's update paces channel 0 at 500 ksps, a table of 26 levels played by
GPDMA1's channel 0 (an excerpt: `clock` the board's clock object, the table
filled before):

```cpp
using Player = brio::DmaLoopEngine<1, 0, uint32_t>;  // GPDMA1 channel 0, a word a sample
alignas(4) uint32_t ramp[26];                         // one code a word

bool play() {
    using T2 = brio::Tim<2>;
    T2::init();
    if (!T2::configure({.prescaler = 0, .period = 499}) || !T2::master(brio::TimMasterMode::update)) {
        return false;
    }
    if (!brio::Dac::init(clock)) {
        return false;
    }
    brio::Dac::claim_pad(0);
    if (!brio::Dac::configure(0, {.trigger_enable = true, .trigger = brio::DacTrigger::tim2_trgo, .dma = true}) ||
        !brio::Dac::claim_stream<0, Player>(ramp) || !brio::Dac::enable(0, true) || !Player::start(ramp)) {
        return false;
    }
    T2::enable(true);                                 // each update: a sample out, then the next one asked
    return true;
}

// The channel's vector: claim_stream() enabled its interrupt line, so it
// must be bound.
extern "C" void GPDMA1_Channel0_IRQHandler() {
    const uint8_t f = Player::service();
    if ((f & Player::flag_error) != 0u) {
        (void)Player::abandon();                      // a transfer error: counted, the channel reset
    } else if ((f & Player::flag_complete) != 0u) {
        (void)Player::complete();                     // a lap counted
    }
}
```

The table is lent to the engine for as long as it plays. To stop:
`Dac::stop_dma(0)`, which turns the requests off, then `Player::stop()`.

Measured on the STM32H562RGT6 and STM32H562VGT6 with this listing's stream:
every one of 16384 samples read back by the ADC in order, one word a sample
and one word two samples, one interrupt a lap, no underrun. The player's
vector took 24.1 cycles a lap, 0.9 a sample. Beside fourteen copy engines on
the other channels it lost nothing in 40 runs at its default level,
`low_weight_high`, with the copies at `low_weight_low`, and its vector took
35.5 to 43.1 cycles, by where the image's code lay. With the player at
`low_weight_low` and the copies at `high` it completed no lap.

## Not covered yet

- **Nothing of the driver in its version's form has run on an STM32H5.** The
  figures of this page and those of the version's page that name one were
  measured over the same sequences.
- **The STM32H503 and the STM32H5Ex and H5Fx**: their manuals were not read.
- **The player's vector under contention moving with the image's layout** is
  not explained; the instruction cache's miss counter, image against image,
  would tell whether its lines are evicted between laps.
