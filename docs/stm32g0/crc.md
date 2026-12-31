# CRC calculation unit (STM32G0)

This page is for a programmer who wants a checksum computed by the
STM32G0's hardware: of a buffer, of a packet, of the program's own flash,
and with a DMA channel feeding the unit, no CPU in the loop. The block is
version 3 of ST's CRC unit, and its driver and its document are the
version's: **read [../st/crc_v3.md](../st/crc_v3.md) first**, for the
smallest use, the types and verbs, what the unit does and the bench findings.
This page holds what the STM32G0 decides around the block, and what a DMA
channel's feed costs here. `brio/stm32g0/crc.hpp` gives the driver the name a
program uses, `Crc`.

## Documents of record

RM0444 Rev 6: chapter 14 (the unit), 5.4.14 and 5.4.10 (RCC_AHBENR.CRCEN and
RCC_AHBRSTR.CRCRST), 5.2.17 (a peripheral with its clock gate closed does
not answer), table 55 (the DMAMUX's requests, which have no CRC). ES0548
Rev 3: no item touches the unit. Chapter 14 is RM0481's chapter 19 without
the swaps, so the driver's comments, which cite 19.4.3 and 19.5.n, are read
here as 14.3.3 and 14.4.n. Family fixture: `test/family_stm32g0/crc.cpp` and
two units that must not compile, under `brio check stm32g0`.

## What this family decides

| | |
|---|---|
| on which parts | all, one unit each |
| clock gate and reset | RCC_AHBENR, RCC_AHBRSTR, bit 12 |
| clock | HCLK |
| half-word and byte swaps | none: a `CrcConfig` that names one is refused |
| DMA | no request line: memory to memory only (below) |

One thing this chip does and the driver does not let a program do: the unit
takes a byte reflected under REV_IN by half-word or word too, so it could
finish a run of words with bytes under one configuration. The STM32H562's
feeds zeros there, and the driver has one rule for every chip: `feed8()`, `feed16()` and the byte span answer false and write
nothing below `narrowest_access()`. The way that works everywhere is in
[../st/crc_v3.md](../st/crc_v3.md), "How to use it".

## Fed by a DMA channel

A region of flash checksummed with no CPU in the loop. The mode is
memory-to-memory, with the source incrementing and the unit's data register
its fixed destination:

```cpp
brio::Crc::configure(brio::crc32_ieee_config);
using Ch = brio::DmaChannel<1, 1>;
struct CrcFeed {};                                 // no request paces it: a tag owns the channel
static_assert(brio::dma_claim<brio::DmaSlotId<1, 1>, CrcFeed>);
Ch::prepare(brio::DmaTransfer{
    .peripheral = const_cast<uint32_t*>(region),   // the SOURCE, incrementing
    .memory = brio::Crc::data_address(),           // the FIXED destination
    .count = words,
    .config = {.direction = brio::DmaDirection::peripheral_to_memory,
               .memory_to_memory = true,
               .peripheral_increment = true,
               .memory_increment = false,
               .peripheral_width = brio::DmaWidth::word,
               .memory_width = brio::DmaWidth::word}});
Ch::enable(true);
while (!Ch::flag(brio::DmaFlag::complete)) {
}
const uint32_t sig = brio::crc32_ieee_finish(brio::Crc::value());
```

An excerpt: `region` and `words` are the program's, and the flag is polled
where a program would take the channel's interrupt.

Measured on the STM32G0B1 at 64 MHz:

- **The region's sum is the same whoever feeds it**: 16 KB of the program's
  own flash fed by the CPU, by the channel and through a bitwise software
  CRC. The narrow beats agree too: bytes under REV_IN by byte, half-words
  under REV_IN by half-word.
- **A beat costs about seven cycles whatever its width**, 7.00 a byte and 7.01
  a half-word, so a narrow channel moves the region at a quarter or a half of
  the word channel's rate.
- **The rate follows what else reads the flash.** A tight polling loop beside
  the channel reloads the controller's address from the flash on every turn,
  and the word channel then takes 8.02 cycles a beat (32843 to 32853 for the
  region); with a pause of 20 us between polls, 7.06. The CPU's own feed of
  the region took 37185 to 37250 cycles in one image and 53885 in another
  that differed elsewhere in the function; why is not measured. In both the
  channel was the faster.

On the STM32G031K8 the channel reads the region at 36491 kB/s.

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/crc_v3.md).

Implemented but not bench-verified:

- **the version's suite**: the application `test_st_crc_v3` of `stm32g0/`, no
  wire. Its letter `g` feeds the unit from DMA1's channel 1.
