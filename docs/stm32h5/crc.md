# CRC - checksums computed by the hardware (STM32H5)

This page is for a programmer who wants a checksum - of a buffer, a
packet, a stored record, the program's own flash - computed by the
STM32H5's CRC unit instead of in software. The driver is
`brio/stm32h5/crc.hpp`: `Crc`, one monostate resource (a class of static
members standing for the one unit every part has), the configuration
vocabulary (`CrcConfig`, `CrcWidth`, `CrcReverse`, `CrcSwap`,
`crc_config_valid()`) and the catalogue's standards as named
configurations.

The smallest use, the CRC-16/CCITT-FALSE of a buffer (a complete
function, for a program that has run its clock task):

```cpp
#include <stdint.h>
#include <span>
#include "stm32h5/crc.hpp"

uint16_t checksum(std::span<const uint8_t> payload) {
    brio::Crc::init();                                         // once, in practice
    (void)brio::Crc::configure(brio::crc_ccitt_false_config);  // a valid preset
    (void)brio::Crc::feed(payload);                            // true under this preset
    return static_cast<uint16_t>(brio::Crc::value_masked());
}
```

The prerequisite that decides correctness: a checksum is a sequence -
`configure()` or `restart()`, the feeds, the read - over one unit, so a
sequence belongs to one context from its start to its read; two contexts
feeding between each other's feeds corrupt both sums and nothing in the
driver guards against it. The second is the reversal: under REV_IN
half-word or word the unit takes no byte accesses (bench findings), so
`feed(span of bytes)`, `feed8()` and `feed16()` refuse where their
accesses would be lost, and the program feeds words. (Two contexts
here means two places code runs from that can interrupt each other:
`main()` or an active object's handler on one side, an interrupt
handler on the other.)

## Documents of record

| Document | Revision | Sections used |
|----------|----------|---------------|
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 6 | ch. 19 CRC: 19.2 (features), 19.3 (RTYPE on the H543/H553 only), 19.4.3 (operation, the reversal examples, the polynomial rules), 19.5 (registers, table 163) |
| PM0264, Cortex-M33 programming manual | Rev 8 | 3.3.5 (unaligned accesses: why the byte stream aligns its word loads) |
| ES0565, STM32H562/563/573 errata | Rev 9, revision X | no CRC item |
| The vendor's library, stm32h5xx_hal_crc.c and _crc_ex.c | STM32CubeH5 HAL | read as the oracle of the feed's shape (word writes, then a byte or half-word tail) |

## What the silicon does

One 32-bit data register: a write feeds the computation, a read gives
the running result (19.4.3). A word takes 4 HCLK cycles to compute, a
half-word 2, a byte 1, and an input buffer lets the next write land
without a wait state. The polynomial is programmable at 7, 8, 16 or 32
bits (odd polynomials only), the initial value is programmable and
loaded into the data register by a write of CRC_INIT or by CR.RESET, and
the input can be bit-reversed by byte, half-word or word before the
computation (REV_IN), the output bit-reversed (REV_OUT). The H543/H553
add RTYPE_IN/RTYPE_OUT, which turn the reversals into half-word or byte
swaps within a word and make non-word accesses to the data register
"ignored" (19.3, 19.4.3); the device header says which part has them
(`crc_has_reverse_type` in the reserve, the family's table of what each
part has: `stm32h5/device_tables.hpp`). CRC_IDR is 32 bits of storage
the CR.RESET does not touch (19.5.2; the feature list's "8-bit" is not
what the register page or the header says). No interrupt, no DMA
request.

The device header declares the same `CRC_TypeDef` and bit definitions
as the STM32G0's, but the chapter is not the STM32G0's: on the
H543/H553 RM0481 makes REV_OUT two bits wide and adds the RTYPE bits,
and the bench found
a byte access behaving differently under the wider reversals (bench
findings). So the engine is this family's own and no IP stratum is
factored.

## Types and verbs

- `CrcWidth` (`w32`, `w16`, `w8`, `w7`), `crc_width_bits()`,
  `crc_width_mask()`.
- `CrcReverse` (`none`, `byte`, `halfword`, `word`) and `CrcSwap`
  (`none`, `halfwords`, `bytes`; the H543/H553 only).
- `CrcConfig {polynomial, size, init, reverse_in, reverse_out, swap_in,
  swap_out}` - the defaults are the reset values (the CRC-32/MPEG-2).
- `crc_config_valid()` - odd polynomial, fitting its width, a swap only
  where the part has RTYPE and never with a bit reversal on the same
  side; `crc_cr_bits()`, `crc_narrowest_access()` (1, 2 or 4 bytes).
- The presets: `crc_ccitt_false_config`, `crc32_mpeg2_config`,
  `crc32_ieee_config` with `crc32_ieee_finish()` (the final XOR the unit
  does not do), `crc8_smbus_config`, `crc7_mmc_config`.
- `Crc` - `init()`, `release()`, `bus_clock()`, `reset()`,
  `configure(cfg)` and `configure<cfg>()` (refused at compile time),
  `restart()`, the readbacks, `feed(word)`, `feed16()`, `feed8()`,
  `feed(span of bytes)`, `feed(span of words)`, `value()`,
  `value_masked()`, `value_masked_now()`, `narrowest_access()`,
  `data_address()`, `scratch()`.

Every verb is a few loads and stores: nothing waits, spins or masks
interrupts. `feed(span)` reads the caller's span during the call alone.
`feed(span of bytes)` stores the bytes before the first word-aligned
address one at a time and loads every word aligned, so it runs with the
core's unaligned-access trap on (`Faults::unaligned_trap(true)`,
[reset.md](reset.md)) and from any memory; a span that does not start
on a word costs at most three byte stores more (What it costs).

## How to use it

**A reflected CRC-32 (zip, Ethernet's FCS)** - the preset and the final
XOR (an excerpt; `frame` is the program's array of bytes, `Crc::init()`
has run):

```cpp
(void)brio::Crc::configure(brio::crc32_ieee_config);   // a valid preset
(void)brio::Crc::feed(std::span<const uint8_t>(frame)); // true: REV_IN byte admits bytes
const uint32_t fcs = brio::crc32_ieee_finish(brio::Crc::value());
```

This is not util's `crc32_ethernet_bytes()`: that function is named for
the Ethernet polynomial and computes the unreflected CRC-32/MPEG-2 with
no final XOR (`crc32_mpeg2_config` here, check value 0x0376E6E7), where
Ethernet's frame check sequence is the reflected CRC-32/ISO-HDLC with
its final XOR (check value 0xCBF43926).

**A little-endian word stream, reflected**: under REV_IN word with
REV_OUT, words read from little-endian memory give the reflected CRC-32
of the byte stream (measured), at the word feed's cost - the use the
wider reversals exist for (an excerpt; `words` is the program's array of
`uint32_t`):

```cpp
(void)brio::Crc::configure(brio::CrcConfig{.reverse_in = brio::CrcReverse::word,
                                           .reverse_out = true});   // valid: odd polynomial, no swap
brio::Crc::feed(std::span<const uint32_t>(words));      // a whole number of words; no answer
const uint32_t c = brio::crc32_ieee_finish(brio::Crc::value());
```

**A checksum continued across calls**: `configure()` once, `feed()` each
piece, read at the end; `restart()` between independent checksums under
one configuration.

## The silicon's offer, and what this driver takes

| Feature | Taken? | Why |
|---------|--------|-----|
| Programmable polynomial and size | yes | `CrcConfig`, refused when even or too wide |
| Programmable initial value | yes | `CrcConfig::init` |
| REV_IN by byte, half-word, word; REV_OUT | yes | the narrow feeds refused where the unit drops them |
| RTYPE swaps (H543/H553) | yes | `CrcSwap`, refused at compile time on the other classes |
| Word, half-word and byte accesses | yes | the byte stream fed as words, its tail as bytes |
| The input buffer | yes, structurally | the word loop stores back to back, four to a turn |
| CRC_IDR | yes | `scratch()` |
| A DMA channel feeding CRC_DR | no | born with its first user: the GPDMA's copy engine ([dma.md](dma.md)) writes memory, not a register |

## What it costs

At 250 MHz from flash with the instruction cache, 4096 bytes (letter d,
10 runs on each board, the same figures on both and in each run but
the first run's software loop, 20 cycles slower):

| Path | Cycles | Per byte |
|------|--------|----------|
| 1024 back-to-back word stores (the store rate) | 5254 | 1.28 (5.13 a word) |
| `feed(span of words)` | 5919 | 1.44 |
| `feed(span of bytes)` from a word-aligned address, the word path | 6195 | 1.51 |
| `feed(span of bytes)` of 4092 bytes from offset 1 (three head bytes, a byte of tail) | 6220..6221 | 1.52 |
| half-words through `feed16()`, assembled from two bytes | 28684 | 7.00 |
| bytes through `feed8()` | 49161 | 12.00 |
| `util/crc.hpp`'s bitwise CRC-32 | 430086..430106 | 105 |

The floor is the store rate: a word store every 5.13 cycles, against
the 4 HCLK of 19.4.3's computation, a 28 % gap, and the split points at
the unit, not the path: the same 1024 stores to another AHB peripheral's register (GPDMA2 channel
7's CSAR) take 1799 cycles, 1.75 a store, so the path to the bus takes a
store far faster than the CRC takes one, and with the instruction cache off
the stores to the CRC take 5906 cycles, 5.76 a store - every one of
twenty runs on the two boards. The two word loops are four stores a turn
(the release disassembly: four aligned loads, four REVs for the byte
stream, four stores, an add, a compare and a branch), within 13 % and
18 % of that floor: four words share one turn's branch. A byte stream
that starts off a word pays for its head loop: from offset 1, 4092 bytes
cost 25 cycles more than 4096 from a word. The narrow paths pay a
refusal test and a store per access and are for tails.

## Bench findings

Measured on both boards - the STM32H562VGT6 and the STM32H562RGT6,
revision X - by the suite `test_stm32h5_crc` (a menu of single-letter
tests over the console, `z` running every letter): 10 runs on each,
every run `ALL: 22 pass, 0 fail`.

- **The reset values are table 163's** once the gate is open: DR and
  INIT all ones, POL 0x04C11DB7, CR and IDR zero. **CRC_IDR survives a
  RESET and a reconfiguration.**
- **19.4.3's three REV_IN examples are what the unit does**: the sum of
  0x1A2B3C4D fed with each reversal equals the sum of the pre-reversed
  word fed with none (0xD35E9975, 0xADC6814B, 0x271D6588).
- **The catalogue's check values over "123456789"**: CRC-16/CCITT-FALSE
  0x29B1 (= util's `crc16()`), CRC-32/MPEG-2 0x0376E6E7 (= util's
  `crc32_ethernet_bytes()`), CRC-32/ISO-HDLC 0xCBF43926, CRC-8/SMBUS
  0xF4, CRC-7/MMC 0x75.
- **Every width, input reversal and output reversal** (four widths, four
  REV_IN, two REV_OUT, 1027 pseudo-random bytes and 256 words) equals a
  bitwise software CRC written from the catalogue's definition, the
  reversal modelled at the access width; 4096 bytes under the CCITT
  preset equal util's `crc16()`.
- **A BYTE under REV_IN half-word or word feeds eight zero bits**, not
  the byte: at every width, seven bytes stored that way give the sum of
  seven zero bytes, and a single 0xA7 gives the sum of 0x00. **A
  half-word under REV_IN word feeds sixteen zero bits** the same way
  (0xA7C3 gives the sum of 0x0000).
  The chapter does not say so; the STM32G0's unit reflects the byte
  under all three reversals instead ([../stm32g0/crc.md](../stm32g0/crc.md)).
  Hence `crc_narrowest_access()` and the refusals.
- **Little-endian words under REV_IN word with REV_OUT give the
  reflected CRC-32 of the byte stream**, 1024 bytes against the software
  definition.
- **The byte stream under the unaligned-access trap**: spans of 2, 5 and
  1026..1024 bytes starting at offsets 1, 2 and 3, fed with
  `Faults::unaligned_trap(true)`, raise no fault and equal the software
  CRC.
- **The refusals**: an even polynomial and one wider than its size
  write nothing; a swap is refused on the H562.

## Not covered yet

Driver gaps, each with its reason:

- **The DMA feed** (a memory-to-memory GPDMA channel into
  `data_address()`): born with its first user; the GPDMA driver
  ([dma.md](dma.md)) has the channels, and its copy engine writes
  memory, not a fixed register.
- **A util-level hook** (util's CRC served by this unit): a design
  question about util/, not this stratum's.

Implemented, not bench-verified, each with what would measure it:

- **The RTYPE swaps**: compiled on the H543/H553 and the H5Ex/H5Fx
  headers; a part of those classes on the bench.
