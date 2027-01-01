# CRC, version 3 of ST's block

This page is for a programmer who wants a checksum - of a buffer, a
packet, a stored record, the program's own flash - computed by the
hardware and not by a software loop. The block is version 3 of ST's CRC
calculation unit: a programmable polynomial of 7, 8, 16 or 32 bits, a
programmable initial value, bit reversal of what goes in and of what
comes out. The STM32G0, the STM32G4 and the STM32H5 carry it, and one
driver, `brio/st/crc_v3.hpp`, serves the three ([README.md](README.md)
says what a version is and how its description is proven). Section numbers
on this page are RM0481's, the STM32H5's manual: its 19.4.3 is 14.3.3 in
the STM32G0's and 16.3.3 in the STM32G4's, and 19.5.n is 14.4.n and
16.4.n.

What a chip decides around the block is on the family's page: [the
STM32G0's](../stm32g0/crc.md), [the STM32G4's](../stm32g4/crc.md), [the
STM32H5's](../stm32h5/crc.md). The STM32F4's unit is another design, with
one fixed polynomial: [crc_v1.md](crc_v1.md).

A program includes its family's `crc.hpp` and writes `Crc`, a monostate (a
class with static members and no objects, standing for the one unit every
part has). The CRC-16/CCITT-FALSE of a buffer, a complete function for a
program that has run its clock task (the include is the STM32H5's):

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

Two things decide correctness even there. A checksum is a sequence -
`configure()` or `restart()`, the feeds, the read - over one unit, so a
sequence belongs to one context from its start to its read: `main()` or an
active object's handler on one side and an interrupt handler on the other,
feeding between each other's feeds, corrupt both sums, and nothing guards
against it. And the narrowest access depends on the reversal: under
`CrcReverse::halfword` or `word` the unit does not take bytes for what they
are, so `feed(span of bytes)`, `feed8()` and `feed16()` answer false and
write nothing where their accesses would be lost, and the program feeds
words.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0481 Rev 5, chapter 19 (STM32H5) | the block; the section numbers of this page |
| RM0444 Rev 6, chapter 14 (STM32G0) | the same chapter, without the swaps |
| RM0440 Rev 9, chapter 16 (STM32G4) | the same chapter, without the swaps |
| PM0264 Rev 8, 3.3.5 (Cortex-M33) | unaligned accesses: why the byte stream aligns its word loads |

Neither ES0548 (STM32G0B1/C1) nor ES0565 (STM32H562/563/573) files an item
against the block.
Driver: `brio/st/crc_v3.hpp`, over the register description
`brio/st/regs/crc_v3.hpp`. Test suite: `test/st/crc_v3_suite.hpp` ("The
suite" below).

## What the silicon does

**One data register does everything.** A write of CRC_DR combines the new
datum with what is there; a read returns the running result and does not
consume it (19.4.3). It is the only register with narrow accesses: words,
right-aligned half-words and right-aligned bytes. A word takes 4 HCLK
cycles to compute, a half-word 2, a byte 1, and an input buffer lets the
next write land without a wait state. There is no ready flag, no interrupt
and no DMA request line.

**The polynomial is programmable, and the rules around it are software's.**
CRC_POL takes the coefficients and CR.POLYSIZE the width. "Even polynomials
are not supported" (19.4.3) and a narrow one must sit in the least
significant bits (19.5.5); no register refuses either mistake. The
polynomial may not change in the middle of a calculation.

**The reversals are where byte order lives.** REV_IN reverses the bits of
the input by byte, half-word or word; REV_OUT those of the result. A word is
processed most significant byte first, so a byte stream fed as words is the
same computation as the stream fed byte by byte only when the words are
assembled that way: `feed(span of bytes)` does it.

**CRC_INIT is the seed.** Writing it loads CRC_DR too, and so does
CR.RESET. CRC_IDR is 32 bits of storage that CR.RESET does not touch
(19.5.2).

**There is no final XOR.** A standard reflected CRC-32 ends with
`^ 0xFFFFFFFF`, which is `crc32_ieee_finish()`.

**Some parts swap.** The STM32H543 and H553, and by their device headers the
H5E4, H5E5, H5F4 and H5F5, add RTYPE_IN and RTYPE_OUT, which turn the
reversals into half-word or byte swaps within a word (19.3, 19.4.3); REV_OUT
is two bits wide there, and accesses narrower than a word are ignored under
a swapped input. The family's table says which part has them.

## Types and verbs

- `CrcWidth` (`w32`, `w16`, `w8`, `w7`), `crc_width_bits()`,
  `crc_width_mask()`.
- `CrcReverse` (`none`, `byte`, `halfword`, `word`) and `CrcSwap` (`none`,
  `halfwords`, `bytes`; only where the part has them).
- `CrcConfig {polynomial, size, init, reverse_in, reverse_out, swap_in,
  swap_out}`. The defaults are the reset values, the CRC-32/MPEG-2.
- `crc_config_valid(c)`: an odd polynomial that fits its width, a swap only
  where the part has it and never beside a bit reversal on the same side.
- The presets: `crc_ccitt_false_config`, `crc32_mpeg2_config`,
  `crc32_ieee_config` with `crc32_ieee_finish()`, `crc8_smbus_config`,
  `crc7_mmc_config`.

`Crc`, the resource:

| Purpose | Verbs |
|---|---|
| bring-up and end | `init()` (the clock gate, then a reset), `release()`, `reset()`, `bus_clock(bool)`, `bus_clock()` |
| starting a checksum | `configure(cfg)`, which answers false and writes nothing for a configuration `crc_config_valid()` refuses; `configure<cfg>()`, which does not compile for one; `restart()`, a new calculation under the same configuration |
| feeding | `feed(word)`, `feed16()`, `feed8()`, `feed(span of bytes)`, `feed(span of words)`; `narrowest_access()`, the bytes of the narrowest access the configuration admits |
| reading | `value()`, `value_masked()` (the bits of the polynomial's width), `value_masked_now()` (the width read from the register) |
| the configuration back | `width()`, `reverse_in()` and `reverse_out()` (none under a swap), `polynomial()`, `initial()`, `control()`, the whole of CRC_CR |
| the rest | `data_address()`, what a DMA channel writes; `scratch(v)`, `scratch()`, the 32 bits of CRC_IDR |

Every verb is a few loads and stores: none waits, spins or masks
interrupts. `feed(span)` reads the caller's memory during the call alone.
It stores the bytes before the first word boundary one at a time and loads
every word aligned, so it runs on a Cortex-M0+, which faults on an unaligned
load, and on a Cortex-M33 with its unaligned-access trap on.

## How to use it

**A reflected CRC-32** (zip, Ethernet's frame check sequence): the preset and
the final XOR. An excerpt: `frame` is the program's array of bytes and
`Crc::init()` has run.

```cpp
(void)brio::Crc::configure(brio::crc32_ieee_config);    // a valid preset
(void)brio::Crc::feed(std::span<const uint8_t>(frame)); // true: REV_IN by byte admits bytes
const uint32_t fcs = brio::crc32_ieee_finish(brio::Crc::value());
```

`util/crc.hpp`'s `crc32_ethernet_bytes()` is another function: it has the
Ethernet polynomial, no reflection and no final XOR (`crc32_mpeg2_config`
here, check value 0x0376E6E7), where Ethernet's own sequence is the
reflected CRC-32/ISO-HDLC (check value 0xCBF43926).

**A little-endian run of words, reflected**: under REV_IN by word with
REV_OUT, words read from little-endian memory give the reflected CRC-32 of
the byte stream. An excerpt; `words` is the program's array of `uint32_t`.

```cpp
(void)brio::Crc::configure(brio::CrcConfig{.reverse_in = brio::CrcReverse::word,
                                           .reverse_out = true});   // valid: odd polynomial, no swap
brio::Crc::feed(std::span<const uint32_t>(words));
const uint32_t c = brio::crc32_ieee_finish(brio::Crc::value());
```

**The same run, its length no multiple of four.** The last one to three
bytes cannot follow under REV_IN by word: `feed8()` and the byte span answer
false there. An STM32G0 takes such a byte reflected, so on that chip the
unit alone could finish the run; an STM32H562 feeds zeros in its place, and
the driver has one rule for all (fact 2 of the header). What works on every
chip is two steps: the whole words with REV_OUT off, so that `value()` is the
running value as it stands, then a second `configure()` with REV_IN by byte
and that value as `init`. An excerpt; `words` is the run's whole words and
`last_bytes` the span of what is left.

```cpp
(void)brio::Crc::configure({.reverse_in = brio::CrcReverse::word});
brio::Crc::feed(words);
brio::CrcConfig rest = brio::crc32_ieee_config;     // REV_IN by byte, REV_OUT on
rest.init = brio::Crc::value();
(void)brio::Crc::configure(rest);
(void)brio::Crc::feed(last_bytes);                  // true: bytes are admitted now
const uint32_t c = brio::crc32_ieee_finish(brio::Crc::value());
```

A running value that was read with REV_OUT on is bit-reversed back before it
is an `init`. The three feeds that can refuse are `[[nodiscard]]`: a program
that ignores their answer says so with a cast.

**A checksum continued across calls**: `configure()` once, `feed()` each
piece, read at the end. `restart()` between two checksums of one
configuration.

**With no core in the loop**: the unit has no request line, so a DMA
channel feeds it memory to memory, the source incrementing and
`data_address()` its fixed destination. Such a channel's beats have the
width of the configuration's narrowest access or more, and they are what
the word, half-word or byte store would be: a run of bytes in memory fed by
word beats is a run of little-endian words. The STM32G0's page has the whole
excerpt over that family's channels
([../stm32g0/crc.md](../stm32g0/crc.md)).

## The silicon's offer, and what this driver takes

| Feature | Taken? | Why |
|---|---|---|
| programmable polynomial, size and initial value | yes | `CrcConfig`; even or too wide is refused |
| REV_IN by byte, half-word, word; REV_OUT | yes | the narrow feeds are refused where the unit loses them |
| the swaps | yes | `CrcSwap`, refused on a part without them |
| word, half-word and byte accesses | yes | the byte stream goes in as words, its ends as bytes |
| the input buffer | yes | the word loop stores back to back, four to a turn |
| CRC_IDR | yes | `scratch()` |
| a DMA channel feeding CRC_DR | by the program | `data_address()`; the channel is the program's |

## What it costs

On an STM32H562 at 250 MHz, from flash with the instruction cache, 4096
bytes:

| Path | Cycles | Per byte |
|---|---|---|
| 1024 back-to-back word stores (the store rate) | 5254 | 1.28 (5.13 a word) |
| `feed(span of words)` | 5919 | 1.44 |
| `feed(span of bytes)` from a word boundary | 6195 | 1.51 |
| `feed(span of bytes)`, 4092 bytes from one past a boundary | 6220 to 6221 | 1.52 |
| half-words through `feed16()`, each assembled from two bytes | 28684 | 7.00 |
| bytes through `feed8()` | 49161 | 12.00 |
| `util/crc.hpp`'s bitwise CRC-32 | 430086 to 430106 | 105 |

The floor is the store rate: a word every 5.13 cycles, against the 4 HCLK
of the computation. The difference is at the unit and not on the way to it:
the same 1024 stores to another AHB peripheral's register take 1799 cycles,
1.75 each. The two word loops are within 13 % and 18 % of that floor, four
words sharing one turn's branch. The narrow paths pay a refusal test and a
store for each access and are for tails.

On an STM32G0B1 at 64 MHz, 1000 bytes: 2056 cycles as words, 4549 as
half-words, 8055 as bytes, and 109216 through `util/crc.hpp`'s bitwise
CRC-16. What a DMA channel's beat costs there is on
[the STM32G0's page](../stm32g0/crc.md).

On an STM32H562 at 250 MHz, 1024 bytes: 1504 cycles as a span of words, 1586 as
a span of bytes that begins on a word and 1628 as one that begins on an odd
address, 12299 through `feed8()` in a loop. The block itself takes 1024 cycles
for them, one a byte (19.4.3).

## The suite

One suite judges the driver on every chip that carries the block:
`test/st/crc_v3_suite.hpp`. **It passes on the block's model and on an
STM32H562**, all letters but `h`, whose swaps that chip has not. Its judges are the published check values, which come from
outside this repository, and a bitwise remainder written from the
catalogue's definition. It needs no wire. A letter is one group of verdicts,
and on a board one command key of the console:

| Letter | What it judges |
|---|---|
| `a` | the reset values, the storage, `configure()` in the registers, the clock gate, `init()` and `release()` |
| `b` | the catalogue's check values over "123456789", the manual's three reversal examples, `util/crc.hpp`'s two functions |
| `c` | every size, input reversal, output reversal and width of access against the definition |
| `d` | byte streams at every alignment and short length, whole and in pieces, the running value read between |
| `e` | what is refused, by `configure()` and by the narrow feeds, and that a refusal writes nothing |
| `f` | a calculation abandoned by `configure()`, `restart()` and `reset()`, and the next one clean |
| `g` | a DMA channel feeding CRC_DR in words, half-words and bytes, where the desk has one |
| `h` | the swaps, where the part has them |
| `i` | what a byte costs the core: printed, never judged |

On a PC the model (`brio/host/sim_crc_v3.hpp`) computes the remainder one
bit at a time from the polynomial's definition and reports whatever the
manual forbids: a polynomial moved in the middle of a calculation, an
access narrower than the configuration admits, a register reached with the
clock gate closed.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_crc_v3)
build-cmake/host/test_st_crc_v3
```

On a board it is the application `test_st_crc_v3` of the family's project.

## Bench findings

Measured on the STM32G0B1, the STM32G071 and the STM32G031 at 64 MHz and on
two STM32H562 at 250 MHz, unless a line names one. No figure is an
STM32G4's, and none comes from the suite above.

- **The reset values are the manual's** once the gate is open: DR and INIT
  all ones, POL 0x04C11DB7, CR and IDR zero. CRC_IDR survives CR.RESET and a
  new configuration.
- **The catalogue's check values over "123456789"** are the unit's:
  CRC-16/CCITT-FALSE 0x29B1, CRC-32/ISO-HDLC 0xCBF43926, CRC-8/SMBUS 0xF4,
  CRC-7/MMC 0x75; on the STM32H562 CRC-32/MPEG-2 0x0376E6E7 too.
- **19.4.3's three REV_IN examples are what the unit does**: 0x1A2B3C4D fed
  with each reversal gives the sum of the word reversed by hand and fed with
  none (0xD35E9975, 0xADC6814B, 0x271D6588).
- **Every width, input reversal and output reversal** on the STM32H562, over
  1027 bytes and 256 words, equals a bitwise software CRC.
- **A byte under REV_IN by half-word or word is another thing on each
  chip.** The STM32H562 feeds eight zero bits in its place, at every width;
  the STM32G0B1 feeds the byte reflected, as under REV_IN by byte. A
  half-word under REV_IN by word feeds sixteen zero bits on the STM32H562.
  The manuals say nothing of either. Hence `narrowest_access()`, one rule on
  every chip: a program that wants the byte reflected asks for REV_IN by
  byte, and one that ends a run of words with bytes does it in two steps ("How
  to use it").
- **Little-endian words under REV_IN by word with REV_OUT** give the
  reflected CRC-32 of the byte stream (STM32H562, 1024 bytes).
- **Above a narrow result the register reads zero** on the STM32G0B1 (DR =
  0x75 after a 7-bit sum). The manual does not promise it, so
  `value_masked()` masks.
- **A polynomial changed mid-calculation gives neither polynomial's sum**
  (STM32G0B1), and the same wrong one each time. `configure()`'s reset makes
  the next calculation clean.
- **A closed clock gate keeps a running calculation** (STM32G0B1): a word
  stored through it is lost, DR reads zero through it, and the calculation
  goes on from where it was when the gate opens.
- **The byte stream under the Cortex-M33's unaligned-access trap** raises no
  fault from any offset (STM32H562).

## util/crc.hpp is not replaced and not hooked

`util/crc.hpp`'s bitwise functions are portable, constexpr and what the
nonvolatile stores use on every target. The unit computes the same sums tens
of times faster, but nothing in `util/` is pointed at it: a hardware hook
for a util service is a design question of that level.

## Not covered yet

Driver gaps: none. The chapter is implemented whole.

Implemented but not bench-verified:

- **the STM32G4**: no unit of that family has computed anything under this
  driver.
- **the swaps**: compiled for the parts that have them; none has been on a
  bench. What the bits above a narrow result hold when the output is swapped
  is said by no manual, and there `value_masked()` keeps the low bits of the
  swapped word.
