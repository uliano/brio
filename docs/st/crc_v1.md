# CRC, version 1 of ST's block

This page is for a programmer who needs a 32-bit checksum over a block of
memory - a firmware image, a record before it is stored, a frame before it
is sent - computed by the hardware instead of a software loop. The block is
version 1 of ST's CRC calculation unit, which computes one function only,
the CRC-32 with the Ethernet polynomial in the form catalogued as
CRC-32/MPEG-2, a 32-bit word at a time. The STM32F4 carries it, and so do
WCH's CH32V203 and CH32V303; its driver is `brio/st/crc_v1.hpp` ([README.md](README.md) says what a version
is). The unit with a programmable polynomial is
[crc_v3.md](crc_v3.md)'s. What the chip decides around the block is on [the
STM32F4's page](../stm32f4/crc.md) and on [the CH32V203's and
CH32V303's](../ch32vx03/crc.md). Section numbers are RM0390's; chapter 4
is the same in RM0090, RM0383 and RM0386.

A program includes its family's `crc.hpp` (`stm32f4/crc.hpp`,
`ch32vx03/crc.hpp`) and writes `Crc`, a monostate (a class
with only static members and no objects, standing for the one unit the chip
has):

```cpp
brio::Crc::init();                                  // the gate, then a reset
const uint32_t sum = brio::Crc::compute(words, count);
```

`init()` opens the unit's clock gate and puts the calculator at its initial
value, once before the first checksum; `compute()` resets the calculator,
feeds it `count` words from `words` in order and returns the result. The
words are read during the call only.

What decides correctness even there. The unit takes words, not bytes: a
byte stream is packed four bytes to a word by the caller, most significant
first (`word_be`, `feed_bytes`), for the result to be the stream's
CRC-32/MPEG-2, and a length that is not a multiple of four is the caller's
to pad. On an STM32F4 the unit's reset lands late, so a word fed straight after
it would be lost; `reset()`, which `compute()` and `init()` call, waits for it. And
one unit holds one running result, with no guard: a program that checksums
from an interrupt handler and from the loop at once corrupts both answers,
with no flag to show it.

## Documents of record

RM0390 Rev 6, RM0090 Rev 22, RM0383 Rev 4 and RM0386 Rev 6, chapter 4 of
each: the same three registers in the same words. No item of the errata
sheets ES0206, ES0298 and ES0287 is filed against the block. For the CH32V203
and the CH32V303, CH32FV2x_V3xRM V2.3 chapter 5: the same three registers, there
named CRC_DATAR, CRC_IDATAR and CRC_CTLR, whose places WCH's device headers
declare alike (`test/wch_registers/compare.py`). Driver:
`brio/st/crc_v1.hpp`, over the register description
`brio/st/regs/crc_v1.hpp`. The same function in software is
`util/crc.hpp`'s. Test suite: `test/st/crc_v1_suite.hpp`.

## What the silicon does

**One function, wired in.** The generator polynomial is 0x04C11DB7; there is
no register to change it, no initial value to choose, no reversal and no
final XOR. That is CRC-32/MPEG-2: initial value 0xFFFFFFFF, most significant
bit first, no reflection, no final inversion.

**The data register is the operation.** A write of CRC_DR feeds a word; a
read returns the running result and does not consume it. There is no start
bit and no ready flag, because "the write operation is stalled until the end
of the CRC computation" (4.3), four AHB cycles: back-to-back writes, and a
read straight after a write, are correct by construction.

**A word is the grain, and the byte order is the program's.** "CRC
computation is done on the whole 32-bit data word, and not byte per byte"
(4.3), and the registers "have to be accessed by words" (4.4). Packing four
bytes most significant first makes the unit's result the CRC-32/MPEG-2 of
those bytes in that order.

**The reset is not instant, and the chapter does not say so.** CRC_CR has
one bit, RESET, which clears itself and puts CRC_DR back to 0xFFFFFFFF
(4.4.3). On an STM32F4 a read of CRC_DR in the instruction after the store still
returns the old value, and a word fed there is swallowed; on a CH32V203 the
reset has landed by then ("Bench findings").
`reset()` waits for the initial value to appear, for at most `reset_spins`
extra reads, and returns how many it took.

**CRC_IDR is not part of the checksum.** Eight bits of storage that
CR.RESET does not touch (4.4.2) and that the peripheral's reset line in the
RCC does clear: the difference between `reset()` and `reset_block()`. The CH32
chips have no such line, so there `reset_block()` is not a member and only a
system reset clears the byte.

**No interrupt, no DMA request.** A bulk checksum is a loop of stores. A DMA
stream can write CRC_DR memory to memory, at `data_address()`, its
destination not incrementing.

## Types and verbs

| Purpose | Verbs of `Crc` |
|---|---|
| the clock gate | `clock(bool)`, `clock()` |
| bring-up | `init()` |
| starting a checksum | `reset()`, which returns the extra reads it waited |
| the whole block back, on the STM32F4 | `reset_block()` |
| feeding | `feed(word)`, `feed(words, count)`, `feed_bytes(b0, b1, b2, b3)` |
| reading | `value()` |
| all three at once | `compute(words, count)`, `compute_bytes(array)` |
| for a DMA stream | `data_address()` |
| the scratch byte | `idr(uint8_t)`, `idr()` |

`compute_bytes()` takes an array of bytes whose length is a multiple of four;
any other does not compile. `word_be(b0, b1, b2, b3)` is four bytes as the word
that makes the unit's answer the stream's. In software, constexpr, in `util/crc.hpp`:
`crc32_ethernet` over words, `crc32_ethernet_bytes` over bytes of any
length, `crc32_ethernet_word` and `crc32_ethernet_byte` over a running
value.

Nothing masks interrupts, and nothing waits but `reset()` and the two verbs
that call it.

## How to use it

A checksum built in pieces, with other work in between (excerpts;
`Crc::init()` has run):

```cpp
(void)brio::Crc::reset();
brio::Crc::feed(header, 4);
// ... other work, and even a read of the running value ...
brio::Crc::feed(body, body_words);
const uint32_t sum = brio::Crc::value();
```

A byte stream whose length is a multiple of four:

```cpp
(void)brio::Crc::reset();
for (size_t i = 0; i < n; i += 4) {
    brio::Crc::feed_bytes(b[i], b[i + 1], b[i + 2], b[i + 3]);
}
```

The same checksum with no hardware, for a constant known at compile time or
a length the unit cannot take:

```cpp
static_assert(brio::crc32_ethernet_bytes(message, 9) == 0x0376E6E7u);   // message is "123456789"
```

## The suite

`test/st/crc_v1_suite.hpp`, no wire. **No board has run it: it has run on
the block's model only.** Letter `a` judges the registers, the clock gate
and the two resets, letter `b` the sums against the published check value
and `util/crc.hpp`, at every length from 0 to 17 words and at 256, whole and
in pieces, letter `c` prints what a word costs. The model
(`brio/host/sim_crc_v1.hpp`) lands a reset late, as measured, and reports a
word fed before it.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_crc_v1)
build-cmake/host/test_st_crc_v1
```

On a board it is the application `test_st_crc_v1` of `stm32f4/` and of
`ch32vx03/`.

## Bench findings

No figure comes from the suite above. On an STM32F446 at 180 MHz; the same
results on an STM32F429 and an STM32F469:

- **The silicon is CRC-32/MPEG-2, to the bit.** One word 0x12345678 gives
  0xDF8A8A2B, and sixteen assorted words the software's 0x7674B41F.
- **A read of the running value disturbs nothing**, and an empty message is
  0xFFFFFFFF.
- **The reset lands one read late.** The read that follows the store of
  CR.RESET returns the old value, the second one 0xFFFFFFFF. A word written
  in the instruction after the store is lost.
- **CRC_IDR survives CR.RESET** and is cleared with CRC_DR by the RCC's reset
  line. It takes a byte store too; the driver writes the word 4.4 asks for.
- **A word costs 9.0 core cycles** in the load-and-store loop (1024 words in
  9250 cycles), of which four are the unit's.

On a CH32V203C8T6 at 96 MHz; the same results on a CH32V303VCT6:

- **The silicon is CRC-32/MPEG-2.** Lengths of 1, 2, 3, 4, 8, 16, 63 and 64 words
  agree with `util/crc.hpp`, and so do twelve bytes packed most significant first
  (0x29191B51 for "brio CH32V20").
- **A read of the running value disturbs nothing**, and an empty message is
  0xFFFFFFFF.
- **The reset has landed before the next instruction**: `reset()` waited zero
  extra reads in 64 of 64, and a word written in the instruction after the store
  counted.
- **CRC_IDR** takes a byte store, keeps every one of the 256 values, survives
  CR.RESET and every word fed, and reads zero after a software reset of the chip.
- **A word costs 12 core cycles** in the load-and-store loop (1024 words in 12578
  cycles), against 79 for the bit-by-bit function in software.
- **Behind the closed gate** a store is dropped, a read returns the last word the
  bus carried, and the calculation is found as it was left when the gate opens.

## Not covered yet

Driver gaps:

- **a byte stream that packs and pads by itself.** The packing and the padded
  tail are part of what a checksum means, so they belong to the format above
  this driver; `word_be` and `crc32_ethernet_bytes` are what a format is
  built of.

Implemented but not bench-verified:

- **the suite, on any board**, and with it CRC_IDR written by the word: WCH's
  manual and headers make that register a byte, and the figures above come from
  byte stores.
- **a DMA stream feeding CRC_DR**: `data_address()` is there and no program
  has used it.
