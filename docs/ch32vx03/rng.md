# Random number generator (CH32V303)

This page is for a programmer who wants words from the random number generator of
the CH32V303RC or the CH32V303VC. The block is version 1 of ST's generator, and
its driver and its document are the version's: **read
[../st/rng_v1.md](../st/rng_v1.md) first**, for the smallest use, the verbs, what
the block does and the bench findings, this part's among them. This page holds
what the CH32V303 decides around the block. `brio/ch32vx03/rng.hpp` gives the
driver the name a program uses, `Rng`.

**The words are not random bits.** On the one CH32V303VCT6 measured they come
from a small set and fail the tests a random source passes, with no error
reported. The driver hands them out as the block makes them. They do for a
jitter; they do not for a key or a nonce.

## Documents of record

CH32FV2x_V3xRM V2.3: chapter 29; figure 3-3, the clock tree of this class;
3.3.5.8 and 3.4.12 for a clock selector that belongs to another class; 3.4.6 for
the gate and 3.4.11 for the reset line the block has not got. The CH32V303 data
sheet V3.5: table 2-1-1, which parts carry the block, and figure 2-4, its clock
tree. Family fixture: `test/family_ch32vx03/rng.cpp`, with a negative that
refuses the name on a part without the block.

## What this family decides

| | |
|---|---|
| on which parts | the CH32V303RC and VC; on every other one naming `Rng` is a compile error |
| the design | the older one: a word at a time |
| its clock | SYSCLK, at any rate |
| clock gate | RCC_HBPCENR.RNGEN, bit 9, clear at reset |
| reset | none of its own (3.4.11), so `Rng::reset_block()` does not exist here |
| words thrown away after an enable | two |
| interrupt line | line 63, `rng_handler`, `Irq::rng` |

**SYSCLK runs it, whatever chapter 29 says.** The chapter names a dedicated clock,
PLL48CLK, which on this family could only be the 48 MHz the PLL makes through
USBPRE. The class's own clock tree (figure 3-3) and the data sheet's (figure 2-4)
draw SYSCLK to the generator, and the register that would choose, RCC_CFGR2's
RNG_SRC (3.3.5.8), is another class's (3.4.12). The silicon follows the figures.
On a CH32V303VCT6 the time from a read to the next word was

| SYSCLK | cycles of the core, least / average / most |
|---|---|
| 144, 96 and 48 MHz from the PLL | 9 to 11 / 19 to 25 / 52 to 55, alike at the three |
| 144 MHz, USBPRE at /2 and at /1 | 19 to 21 on average |
| 8 MHz, the HSI with no PLL | 882 to 885 words in 5 ms |

where a 48 MHz clock would have made the first row run three to two to one. So
`init(clock)` accepts every clock, a `DynamicClock` included, and the clock monitor
stayed silent across every switch of the clock task and every move of USBPRE.

**Why two words are thrown away.** The first word after an enable that follows a
disable is zero, and the second is the price of a rare fault: a restart that threw
away one handed a zero out once in some thirteen thousand, and the cause was not
caught again.

**Pace and clock do not mend the words.** 256 words taken ten milliseconds apart
held 207 to 235 distinct values at 144 MHz from the HSI, and at 48 and 8 MHz from
the crystal; 4096 held 900 to 3350, fewest at 144 and 96 MHz and most at 8. The
USB controller's gate open and the converter powered beside it changed nothing. In
one run a single value came 25 times among 4096. The 32 bits of a word are not
balanced either: over 20000 words the worst had 7.2 to 9.7 standard deviations of
ones too many or too few.

## Not covered yet

Driver gaps:

- **Conditioning the words into random bits.** How many of them make one a program
  can use, and by what function, depends on what the bits are for: it comes with
  the first program that needs it.

Implemented but not bench-verified:

- **the version's suite**: the application `test_st_rng_v1` of `ch32vx03/`, no
  wire, for a CH32V303VC. The poker and the runs tests are printed there and not
  judged.
- **which clock runs it, with this driver**: letter `c` of `test_vx03_rng`, which
  measures the table above again.
- **another die**: every figure is one CH32V303VCT6's.
- **the CH32V303RC**, the same table in another package.
