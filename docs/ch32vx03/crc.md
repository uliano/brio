# CRC (CH32V203 and CH32V303)

This page is for a programmer who needs a 32-bit checksum over a block of
memory computed by the hardware of a CH32V203 or a CH32V303. The block is
version 1 of ST's CRC unit, and its driver and its document are the version's:
**read [../st/crc_v1.md](../st/crc_v1.md) first**, for the smallest use, the
verbs, what the unit does and the bench findings, these parts' among them. This
page holds what the family decides around the block. `brio/ch32vx03/crc.hpp`
gives the driver the name a program uses, `Crc`.

## Documents of record

CH32FV2x_V3xRM V2.3: chapter 5, which applies to the whole family and carries no
note on a device class; 3.4.6 for the clock gate, 3.4.11 for the reset line the
block has not got. Family fixture: `test/family_ch32vx03/crc.cpp`.

## What this family decides

| | |
|---|---|
| on which parts | all, one unit each |
| clock gate | RCC_AHBPCENR.CRCEN, clear at reset |
| reset | none of its own: bits [11:0] of RCC_AHBRSTR are reserved (3.4.11), so `Crc::reset_block()` does not exist here |
| clock | HCLK |
| interrupt, DMA request | none (11.2.3's tables have no row for it) |

**Behind the closed gate the unit is not there.** A store is dropped in silence,
and a read returns the last word the bus carried, byte lane and all, never the
register. A checksum taken without `init()` is a wrong number and no error.
Opening the gate finds the running value and the scratch byte as they were left.

**Only a system reset clears the scratch byte**, CRC_IDATAR in the manual and
`idr()` in the driver: `reset()` leaves it (5.3.3), and there is no line to do
more.

**One DMA arrangement fits**: a memory-to-memory channel whose destination,
`data_address()`, does not increment ([dma.md](dma.md)).

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/crc_v1.md).

Implemented but not bench-verified:

- **the version's suite**: the application `test_st_crc_v1` of `ch32vx03/`, no
  wire. It was measured with other suites on the CH32V203C8T6 and the
  CH32V303VCT6; the scratch byte is now written as a 32-bit word, where they
  stored a byte.
- **the parts other than those two**, which the family's check compiles for.
