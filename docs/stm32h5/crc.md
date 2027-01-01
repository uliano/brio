# CRC calculation unit (STM32H5)

This page is for a programmer who wants a checksum computed by the
STM32H5's hardware. The block is version 3 of ST's CRC unit, and its driver
and its document are the version's: **read
[../st/crc_v3.md](../st/crc_v3.md) first**, for the smallest use, the types
and verbs, the examples, what the unit does, the costs - which are measured
on this family's STM32H562 - and the bench findings. This page holds what
the STM32H5 decides around the block. `brio/stm32h5/crc.hpp` gives the driver
the name a program uses, `Crc`.

## Documents of record

RM0481 Rev 5: chapter 19 (the unit; 19.3, which parts have the swaps),
11.8.26 and 11.8.19 (RCC_AHB1ENR.CRCEN and RCC_AHB1RSTR.CRCRST). ES0565
Rev 9 (the errata of the STM32H562, H563 and H573, revision X): no item
touches the unit. Family fixture: `test/family_stm32h5/crc.cpp` and two units
that must not compile, under `brio check stm32h5`.

## What this family decides

| | |
|---|---|
| on which parts | all, one unit each |
| clock gate and reset | RCC_AHB1ENR, RCC_AHB1RSTR, bit 12 |
| clock | HCLK |
| half-word and byte swaps (RTYPE_IN, RTYPE_OUT) | the STM32H543, H553, H5E4, H5E5, H5F4 and H5F5, as their device headers say (`crc_has_reverse_type` in `stm32h5/device_tables.hpp`); on the others a `CrcConfig` that names a swap is refused, and `Crc::configure<cfg>()` does not compile |
| DMA | no request line. A GPDMA channel feeds the unit memory to memory; the copy engine of [dma.md](dma.md) writes memory and not a register, so the program configures the channel (`DmaChannel`), its destination fixed at `Crc::data_address()` |

A byte span may start at any address with the core's unaligned-access trap on
(`Faults::unaligned_trap(true)`, [reset.md](reset.md)).

The version's suite is the application `test_st_crc_v3` of `stm32h5/`, with no
wire; its letter `g` feeds the unit from GPDMA1's channel 0. It passes on the
STM32H562RGT6.

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/crc_v3.md).

Implemented but not bench-verified:

- **the swaps**: compiled for the parts that have them, none of which is a
  bench board.
