# CRC calculation unit (STM32F4)

This page is for a programmer who needs a 32-bit checksum over a block of
memory computed by the STM32F4's hardware. The block is version 1 of ST's CRC
unit, and its driver and its document are the version's: **read
[../st/crc_v1.md](../st/crc_v1.md) first**, for the smallest use, the verbs,
what the unit does and the bench findings, which are this family's. This page
holds what the STM32F4 decides around the block. `brio/stm32f4/crc.hpp` gives
the driver the name a program uses, `Crc`.

## Documents of record

RM0390 Rev 6, RM0090 Rev 22, RM0383 Rev 4 and RM0386 Rev 6, chapter 4 of
each. Family fixture: `test/family_stm32f4/crc.cpp`, which also pins
`util/crc.hpp`'s software CRC-32 to the published check value.

## What this family decides

| | |
|---|---|
| on which parts | all, one unit each |
| clock gate and reset | RCC_AHB1ENR.CRCEN, RCC_AHB1RSTR.CRCRST, bit 12 |
| clock | HCLK |
| interrupt, DMA request | none |

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/crc_v1.md).

Implemented but not bench-verified:

- **the version's suite**: the application `test_st_crc_v1` of `stm32f4/`, no
  wire.
