# CRC calculation unit (STM32G4)

This page is for a programmer who wants a checksum computed by the
STM32G4's hardware. The block is version 3 of ST's CRC unit, the one the
STM32G0 and the STM32H5 carry too, and its driver is one for the three
families: how to use it, what it promises and what the block does are in
[../st/crc_v3.md](../st/crc_v3.md). This page states what the STM32G4
decides around the block. `brio/stm32g4/crc.hpp` gives the driver the name a
program uses, `Crc`.

**Nothing of this page has run on silicon.** The driver is compiled over
this family's table on every device header (`brio check stm32g4`).

```cpp
#include "stm32g4/crc.hpp"

brio::Crc::init();
(void)brio::Crc::configure(brio::crc32_ieee_config);    // a valid preset
(void)brio::Crc::feed(std::span<const uint8_t>(frame)); // the program's bytes
const uint32_t fcs = brio::crc32_ieee_finish(brio::Crc::value());
```

## Documents of record

RM0440 Rev 9: chapter 16 (the unit), 7.4.14 and 7.4.8 (RCC_AHB1ENR.CRCEN and
RCC_AHB1RSTR.CRCRST), table 93 (the DMAMUX's requests, which have no CRC).
Chapter 16 is RM0481's chapter 19 without the swaps, so the driver's
comments, which cite 19.n, are read here as 16.n. Family fixture:
`test/family_stm32g4/crc.cpp`.

## What this family decides

| | |
|---|---|
| on which parts | all, one unit each |
| clock gate and reset | RCC_AHB1ENR, RCC_AHB1RSTR, bit 12 |
| clock | HCLK |
| half-word and byte swaps | none: a `CrcConfig` that names one is refused |
| DMA | no request line: memory to memory only, from a channel of [dma.md](dma.md) |

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/crc_v3.md).

Implemented but not bench-verified:

- **everything.** The version's suite, the application `test_st_crc_v3` of
  `stm32g4/`, wants no wire: one run on an STM32G474 would judge it.
