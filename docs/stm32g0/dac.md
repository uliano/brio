# DAC (STM32G0)

The STM32G0's DAC is version 4 of ST's block, and its driver and its document
are the version's: **read [../st/dac_v2.md](../st/dac_v2.md) first**, for the
smallest use, what the silicon does, the types and verbs, the examples, the
costs and the bench findings. This page holds what the STM32G0 decides around
the block: which parts have it, where its output goes, its triggers, slow
clock, interrupt line and DMA requests, and the erratum of the STM32G071.

A program includes `stm32g0/dac.hpp` and writes `Dac` and `DacChannelConfig`.

## Documents of record

RM0444 Rev 6: chapter 16 (16.3 which parts, 16.4.2 with table 85 the triggers
and the slow clock, 16.7 the registers), table 55 (the DMAMUX requests), table
61 (the vectors). DS13560 Rev 5 (STM32G0B1): table 12 (the pads), tables 64 to
66 (the converter's figures). Errata: ES0418 2.7.1 and 2.7.2 (STM32G071); ES0548
Rev 3 (STM32G0B1) has no item about the DAC.

Code: `stm32g0/dac.hpp`, the family's table of facts and the names, over
`stm32g0/device_tables.hpp`. Family fixture: `test/family_stm32g0/dac.cpp` and
the units that must not compile, under `brio check stm32g0`. Test suite: the
version's, `test_st_dac_v2`, which no STM32G0 has run
([../st/dac_v2.md](../st/dac_v2.md), "The suite").

## The converter

| | |
|---|---|
| on which parts | all but the STM32G031, STM32G041 and the value line (STM32G0x0), where `Dac` does not compile |
| channel 0, channel 1 | DAC1_OUT1 on PA4, DAC1_OUT2 on PA5 |
| interrupt | `TIM6_DAC_LPTIM1_IRQn`, TIM6's and LPTIM1's too |
| DMAMUX requests | 8 and 9 (`Dac::dma_request(ch)`) |
| slow clock of sample-and-hold | the LSI |

**Inside the chip the output reaches the comparators and nothing else.** A mode
that leads it inside (`internal_unbuffered`, which leaves the pad alone) makes
a threshold for [comp.md](comp.md). The ADC is not on that path: it reads the
converter through the pad, PA4 being ADC_IN4 and PA5 ADC_IN5
([adc.md](adc.md)).

**The triggers** (table 85): `tim1_trgo`, `tim2_trgo`, `tim3_trgo`, `tim6_trgo`,
`tim7_trgo`, `tim15_trgo`, `lptim1_out`, `lptim2_out`, `exti9` and `software`.
The other codes carry nothing and are refused (`dac_trigger_valid()`). An
LPTIM's output is a waveform, so its rising edge is the trigger.

**The LSI is the program's to start** (`Rcc::lsi_enable()`,
[clock.md](clock.md)). Without it a sample-and-hold mode gives the plain
buffered level and no flag says so.

**On the STM32G071 and STM32G081, write a code first.** ES0418 2.7.1: a mode
other than `pin_buffered` set before the first data write leaves the output
invalid. The default mode is such a one, so there the order is
`write(ch, code)`, `configure()`, `enable()`; the write works with the channel
off. The driver cannot see the order. On an STM32G071RB the opposite order was
tried through the pad and gave correct levels every time, which does not
disprove the item. ES0418 2.7.2: where software and hardware triggers are used
together, a trigger in the very cycle of the DMA's acknowledge loses its
underrun flag.

## A table played for ever

TIM6 paces channel 0 at 100 kHz, a table of 16 levels carried by DMA1's
channel 1 (an excerpt: `clock` is the board's clock object, at 64 MHz, the
table is filled before):

```cpp
using Player = brio::DmaLoopEngine<1, 1, uint32_t>;   // DMA1 channel 1, a word a sample
alignas(4) uint32_t wave[16];

bool play() {
    using T6 = brio::Tim<6>;
    T6::init();
    if (!T6::configure({.prescaler = 0, .period = 639}) || !T6::master(brio::TimMasterMode::update)) {
        return false;
    }
    if (!brio::Dac::init(clock)) {
        return false;
    }
    brio::Dac::claim_pad(0);
    (void)brio::Dac::write(0, 0);                     // a code before the mode: ES0418 2.7.1
    if (!brio::Dac::configure(0, {.triggered = true, .trigger = brio::DacTrigger::tim6_trgo, .dma = true}) ||
        !brio::Dac::claim_stream<0, Player>(wave) || !brio::Dac::enable(0, true) || !Player::start(wave, 16)) {
        return false;
    }
    T6::enable(true);                                 // each update: a sample out, then the next one asked
    return true;
}
```

The program binds the DMA channel's vector as [dma.md](dma.md) shows. To stop:
`Dac::stop_dma(0)`, then `Player::stop()`.

## The bench boards

- **NUCLEO-G0B1RE and NUCLEO-G071RB**: PA5 carries the LED LD4, whose circuit
  does not load the output: 5 mV at most between the two channels at every
  code of the specified range (STM32G0B1RE).
- **The STM32G0B1CB board**: PA4 and PA5 reach the headers.

## Not covered yet

- **Nothing of the driver in its version's form has run on an STM32G0.** The
  figures of the version's page that name one were measured by the family's
  own suite over the same sequences, on the STM32G0B1RE; the STM32G071RB passed
  the same letters.
