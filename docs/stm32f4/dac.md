# DAC (STM32F4)

The STM32F4's DAC is version 2 of ST's block, and its driver and its document
are the version's: **read [../st/dac_v2.md](../st/dac_v2.md) first**, for the
smallest use, what the silicon does, the types and verbs, the examples, the
costs and the bench findings. This page holds what the STM32F4 decides around
the block: which parts have it and with how many channels, its pads, triggers,
interrupt line and DMA places, and the errata.

A program includes `stm32f4/dac.hpp` and writes `Dac` and `DacChannelConfig`.
Two facts of this page decide whether it works: `claim_pad()` comes before
`enable()`, for the output reaches its pad as soon as the channel is on and a
pad's reset state here is not analog; and a table is played once, for the
family's DMA engines play a block and end.

## Documents of record

RM0090 Rev 22 (STM32F405 to STM32F439), RM0390 Rev 6 (STM32F446) chapter 14 and
RM0386 Rev 6 (STM32F469) chapter 15, the same converter; the DMA request maps,
RM0090 table 43 and RM0390 table 28. RM0383 (STM32F411) has no such chapter.
Data sheets: DS10693 Rev 11 (STM32F446), DocID024030 Rev 10 (STM32F429). Errata: ES0206 Rev 24 2.6.1 and 2.6.2,
ES0298 Rev 8 2.7.1 and 2.7.2, ES0321 2.7.1 and 2.7.2, the same two items.

Code: `stm32f4/dac.hpp`, the family's table of facts and the names, over
`stm32f4/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32f4/dac.cpp` and the units that must
not compile, under `brio check stm32f4`. Test suite: the version's,
`test_st_dac_v2`, which no STM32F4 has run
([../st/dac_v2.md](../st/dac_v2.md), "The suite").

## The converter

| | |
|---|---|
| on which parts | all but the STM32F401, STM32F411 and STM32F412, where `Dac` does not compile |
| channels | two; one on the STM32F410, STM32F413 and STM32F423 |
| channel 0, channel 1 | DAC_OUT1 on PA4, DAC_OUT2 on PA5 |
| bus | APB1 |
| interrupt | `TIM6_DAC_IRQn`, TIM6's too |
| DMA | channel 0 on DMA1 stream 5 channel 7, channel 1 on DMA1 stream 6 channel 7 |

**The channel count is the manual's**, not the header's: ST's headers declare
both channels' bits on every part. The manuals of the STM32F410, STM32F413 and
STM32F423 are not on the desk, so those parts get one channel, the second is
refused and their DMA places are not known.

**The pad is the only way out.** The output reaches no other block, so the ADC
reads the converter through the pad they share: PA4 is ADC12_IN4 and PA5
ADC12_IN5 ([adc.md](adc.md)).

**The triggers** (RM0090 table 94): `tim6_trgo`, `tim8_trgo`, `tim7_trgo`,
`tim5_trgo`, `tim2_trgo`, `tim4_trgo`, `exti9` and `software`. A trigger whose
timer the part lacks is refused (`dac_trigger_valid()`). `exti9` is the EVENT of
EXTI line 9, on whichever port the line listens to.

**The reference is the VREF+ pad**, the ADC's ([adc.md](adc.md)).

## A table played once by the DMA

`Dac::engine_placed<Engine>(ch)` checks when the program compiles that an
engine sits where the channel's request is wired. The engine carries words,
and the first sample is the program's to write:

```cpp
using DacStream = brio::DmaTxEngine<1, 5, 7, uint32_t>;   // channel 0's place
static_assert(brio::Dac::engine_placed<DacStream>(0));
static_assert(brio::dma_claim<brio::DmaSlotId<1, 5>,
                              brio::DmaOwner<brio::DmaPeriph::dac, 1, brio::DmaSignal::tx>>);
alignas(4) uint32_t table[8];                             // one code a word, filled before

bool play_once() {
    brio::DacChannelConfig cfg{};
    cfg.triggered = true;
    cfg.trigger = brio::DacTrigger::exti9;                // or a timer's TRGO
    cfg.dma = true;
    if (!brio::Dac::configure(0, cfg)) {
        return false;
    }
    (void)brio::Dac::write(0, static_cast<uint16_t>(table[0]));
    brio::Dma<1>::init();
    DacStream::arm(brio::Dac::data_address_12r(0));
    return DacStream::start(std::span<const uint32_t>(table).subspan(1)) && brio::Dac::enable(0, true);
}
```

The second trigger after the last sample raises the underrun flag, and the
output keeps that sample.

## The errata

- **A request already raised outlives DMAEN** (ES0206 2.6.1, ES0298 2.7.1,
  ES0321 2.7.1): clearing it does not take the request back, and the DMA
  serves it when the channel is enabled again. The way back is the errata's:
  `stop_dma(ch)`, the stream stopped, `release()`, which closes the
  converter's clock gate, `init()`, then the converter, the DMA and the
  trigger set up as the first time
  ([../st/dac_v2.md](../st/dac_v2.md), "After an underrun").
- **An underrun without its flag** (ES0206 2.6.2, ES0298 2.7.2, ES0321 2.7.2):
  where software and hardware triggers are used together, a trigger in the
  very cycle of the DMA's acknowledge loses the flag. There is no way around
  it.

## The bench boards

- **NUCLEO-F446RE**: PA4 is free; PA5 carries the LED LD2, a load the level is
  not judged under.
- **STM32F429I-DISC1**: PA5 is free; PA4 is the display's VSYNC, pulled up by
  the board. Buffered it still holds the level within 45 codes of the free
  pad's; unbuffered, code 0 reads 2906.
- **32F469IDISCOVERY**: both pads reach a header and nothing else.

## Not covered yet

- **Nothing of the driver in its version's form has run on an STM32F4.** The
  figures of the version's page that name one were measured by the family's
  own suite over the same sequences.
- **A table that repeats** wants a circular stream, which
  [dma.md](dma.md)'s engines do not offer.
- **A request that outlives DMAEN** has not been produced on this bench: a
  stream stopped with one trigger unanswered, then the channel enabled again
  with and without `release()` and `init()`, the stream's count read before
  any trigger.
