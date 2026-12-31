# RNG, version 1 of ST's block

This page is for a programmer who needs random numbers from the hardware -
a nonce, a key, a seed for a software generator, a jitter - rather than a
sequence a program could reproduce. The block is version 1 of ST's random
number generator: analog noise turned into 32-bit words, with two monitors
that say when its output is not to be trusted, behind three registers. The
STM32F4, the STM32G4 and the STM32G0 parts with cryptography carry it, and so do
WCH's CH32V303RC and CH32V303VC, whose words are far from random ("What the
silicon does"); its driver is `brio/st/rng_v1.hpp` ([README.md](README.md) says what a
version is). The generator whose conditioning software configures is
[rng_v3.md](rng_v3.md)'s. What the chip decides around the block is on [the
STM32F4's page](../stm32f4/rng.md), [the STM32G4's](../stm32g4/rng.md),
[the STM32G0's](../stm32g0/rng.md) and [the CH32V303's](../ch32vx03/rng.md). Section numbers starting with 24 are
RM0090's, those starting with 26 RM0440's; RM0444's chapter 19 is numbered
like RM0440's chapter 26.

A program includes its family's `rng.hpp` and writes `Rng`, a monostate (a
class with only static members and no objects, standing for the one generator
the chip has):

```cpp
if (!brio::Rng::init(clock)) {
    // the generator has no clock to run on
}
if (const auto v = brio::Rng::read()) {
    use(*v);
} else if (brio::Rng::last_error() == brio::RngError::seed_error) {
    recovered = brio::Rng::recover();   // false: call it again before the next read()
}
```

Line by line: `init()` takes the clock task's tag object (`clock`), starts
and selects the generator's clock, opens its gate, resets and enables it and
throws its first word away (the first two on a CH32V303, which has no reset line
for the block either), waiting a bounded number of status reads for that
word; it answers false when the word never came. `read()` answers a word, or
nothing (an empty `std::optional`) when the generator has no new word yet,
reports an error, or produced the same word twice; `last_error()` says which
of those it was, and a seed error is the one that needs `recover()`, the
manual's sequence. When `recover()` answers false the generator is not clean -
its noise is still faulty, or its clock has stopped - and the program calls it
again, later, before it takes another word. `read()` does not wait: a caller that wants to is given
`read_blocking()`, a bounded loop over it.

What decides correctness even there. The clock task must have run before
`init()`, which refuses at compile time a clock type that cannot serve the
generator. And a word handed out is never one the manual says not to use, but
only while every word is taken through `read()`: `value()` reads the register
raw, for a handler that has done its own checking. The words are taken from
one context, for `read()` remembers the last one.

## Documents of record

RM0090 Rev 22 chapter 24 (the STM32F4), RM0386 Rev 6 chapter 19 (the
STM32F469's own words for it: the older design, 42 RNG clocks a word), RM0440 Rev 9 chapter 26 (the STM32G4),
RM0444 Rev 6 chapter 19 (the STM32G041, G061, G081 and G0C1), CH32FV2x_V3xRM V2.3
chapter 29 (the CH32V303RC and VC). Driver:
`brio/st/rng_v1.hpp`, over the register description
`brio/st/regs/rng_v1.hpp`. Test suite: `test/st/rng_v1_suite.hpp`.

## What the silicon does

**Two designs stand behind the same three registers.** The chip's table
states which with one fact, `conditions`:

| | the STM32F4's (24.2, 24.3) | the STM32G4's and STM32G0's (26.3) |
|---|---|---|
| what makes a word | ring oscillators seed a linear feedback shift register | a noise source, health tests, and a conditioning stage of 128 bits |
| words come | one at a time, 40 RNG clocks apart | four at a time; a second set may wait behind the first |
| DRDY falls | with the read | with the read of a set's fourth word |
| the clock is too slow below | HCLK / 16 | HCLK / 32 |
| after a seed error | clear SEIS, clear and set RNGEN | clear SEIS, read twelve words and discard them, see that SEIS is still clear (26.3.7) |
| a read with DRDY clear | - | returns zero and takes no word (26.3.5): the twelve are words DRDY announced |

A status read before each data read, which is what `read()` does, is right in
both.

**A word of zero is not a random number.** "The zero value means that a seed
error occurred between RNG_SR polling and RNG_DR output reading" (26.7.3;
RM0386 19.3.5 says it of the STM32F469's generator, and RM0090 nothing).
`read()` answers `seed_error` for it on every chip: a true zero comes once in
2^32 words, and costs a `recover()` that was not needed.

**It has a clock of its own**, and the only constraint a program can break is
a ratio: the monitor raises CECS when that clock is too slow against HCLK.
Which clock it is, is the chip's.

**The first value is not a random number.** FIPS PUB 140-2 asks that "the
first random number generated after setting the RNGEN bit should not be used,
but saved for comparison with the next", and that each subsequent number be
compared with the one before (24.3.1). `init()` performs the discard and
`read()` the comparison: a repeated word is refused and reported.

**The two errors are not the same kind.** A clock error (CECS) means that the
generator has stopped, but it "has no impact on the previously generated
random numbers": it ends by itself when the clock is right again. `read()`
refuses for as long as CECS stands and no longer. After a seed error (SECS)
the noise itself was faulty, and a word that stands in the data register
"must not be used" (24.3.2, 26.3.7), even when the noise is good again:
`read()` refuses from the latched flag SEIS until `recover()` has run the
sequence.

**The two latched flags are cleared by writing 0**, and writing 1 changes
nothing (24.4.2, 26.7.2). A clearing store writes 1 to the flag it leaves
alone.

**One interrupt for three events.** RNG_CR.IE raises the line on DRDY, SEIS
or CEIS alike, so the ISR body reports all three.

**WCH's is the older design, with differences of its own.** The registers are
the STM32F4's, bit for bit; the switch of the clock monitor, CED, is reserved
(CH32FV2x_V3xRM 29.3.1), and WCH's device header has none
(`test/wch_registers/compare.py`). Measured on a CH32V303VCT6:

- The first word after an enable is zero, and `init()` and `recover()` throw away
  the word after it too (the table's `first_words`).
- A word left standing in the data register outlives a disable, so `init()` and
  `recover()` read it out between the disable and the enable.
- There is no reset line, so `reset_block()` is not a member, and a seed error
  latched at power-up stays until `init()` clears it.
- **The words fail the tests a random source passes** ("Bench findings"): they
  come from a small set, and one word in seven to seventeen repeats the one
  before when they are taken as fast as they come. The driver hands them out as
  they are: do not make a key from them.

## Types and verbs

| Name | Meaning |
|---|---|
| `rng_clock_ratio_ok(rng, hclk)` | the family's: does this pair of rates clear the monitor's bar? |
| `RngError` | why a read gave nothing: `not_ready`, `seed_error`, `clock_error`, `repeated` |
| `Rng::RngEvent` | what one interrupt found: `ready`, `seed_error`, `clock_error` |

| Purpose | Verbs of `Rng` |
|---|---|
| the clock gate and the reset | `clock(bool)`, `clock()`, and where the chip has the line `reset_block()` |
| the interrupt line | `irq()` |
| bring-up | `init(clock)`, `discard_first(spins)` |
| the generator | `enable(bool)`, `enabled()` |
| the interrupt | `interrupt(bool)`, `interrupt()` |
| the statuses | `ready()`, `seed_error()`, `clock_error()` |
| the latched flags | `seed_error_flag()`, `clock_error_flag()`, `clear_seed_error()`, `clear_clock_error()` |
| taking a word | `read()`, `read_blocking(spins)`, `value()` (raw), `last_error()` |
| after a seed error | `recover()`, which answers false while the noise is still faulty, or when its words did not come: it is then to be called again before the next `read()` |
| the ISR body | `isr()` |
| teardown | `release()` |

`init()`, `discard_first()` and `read_blocking()` wait, each at most
`default_spins` status reads unless told another count. `recover()` waits up to
that many for its first word and, in the later design, as many again for the
twelve words before it. Nothing else waits, and nothing masks interrupts.

## How to use it

A bounded wait instead of a poll of your own:

```cpp
const auto v = brio::Rng::read_blocking();     // nothing, on an error or a time-out
```

Under the interrupt (an excerpt; `Rng::init()` has run, `Nvic` is the
family's, and the handler has the name the device header gives `irq()`):

```cpp
brio::Rng::interrupt(true);
brio::Nvic::enable(brio::Rng::irq());
// in the program's handler:
const auto e = brio::Rng::isr();               // clears the errors it reports
if (e.seed_error) {
    brio::Rng::interrupt(false);               // recover() waits: the loop's to call
    failed = true;                             // a volatile flag of the program's
} else if (e.ready) {
    if (const auto v = brio::Rng::read()) { keep(*v); }
}
```

## The suite

`test/st/rng_v1_suite.hpp`, no wire. **No board has run it: it has run on the
block's model only**, in both designs. Letter `a` judges the registers and
the gate, `b` 625 words by FIPS 140-2's four tests, `c` a stopped generator,
`d` the interrupt, `e` the recovery on a generator that is well, `f` the clock
error and `g` the seed error. The last two skip themselves on a desk that
cannot stage them, which is every board so far: the model
(`brio/host/sim_rng_v1.hpp`) is their only judge.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_rng_v1)
build-cmake/host/test_st_rng_v1
```

On a board it is the application `test_st_rng_v1` of `stm32f4/`, of `stm32g4/`
and of `ch32vx03/`, where letter `b` prints the poker and the runs tests and
judges the other two.

## Bench findings

No figure comes from the suite above. On an STM32F429 at 180 MHz with the
generator's clock at 45 MHz, and the same on an STM32F469:

- **Ten thousand words in 10 ms**, 1000 words a millisecond, where 40 RNG
  clocks a word would allow 1125; the ones 499 per mille of 320000 bits, no
  two consecutive words equal.
- **DRDY is back within the next read** after a word is taken.
- **A word already made survives the disable**: with RNGEN cleared the first
  read still answers, and no new word comes after it.
- **The recovery sequence does a healthy generator no harm.**

On a CH32V303VCT6 at 144 MHz, the only one measured:

- **The words are not random.** 4096 words hold 900 to 3350 distinct values,
  taken as fast as they come or slowly alike. FIPS PUB 140-2 over 20000 bits:
  the monobit test passes (9899 to 10149 ones) and so does the long run (17 or
  18); poker gives 99.75 to 117.03 against 46.17 and fails, and the runs lie
  outside their intervals. Chi-square over 65536 bytes: 48491.8 to 49200.2 on
  255 degrees of freedom.
- **DRDY rises over an unchanged word** in 6 to 15 of a hundred taken raw as fast
  as they come, and in 1 to 16 of a thousand through `read()`, which refuses them.
- **A word every 20 core cycles on average**, 9 to 55 from the read to the next
  DRDY; 2.5 to 2.6 million a second through `read()`.
- **The first word after an enable that follows a disable is zero**, 62 to 70
  cycles after it, 256 times of 256. After a power cycle it was not, at three
  boots of three, and SEIS was up before anything was enabled.
- **A one written to SEIS or CEIS sets neither, a zero clears it.**
- **The recovery sequence**, 256 times, and `init()` over a standing word, 64
  times, on a healthy generator: the first word handed out was never zero.
- **The interrupt**: a thousand entries with a word taken at each in 1 ms.

## Not covered yet

Driver gaps:

- **RNG_CR.CED**, which switches the clock monitor off for a generator run
  slowly on purpose (26.7.1): described, with no verb. A program that wants
  the slow clock is what would bring it.

Implemented but not bench-verified:

- **the suite, on any board**, and with it the interrupt path, `init()`'s
  reset of the block, and the later design whole.
- **the seed error and its recovery under a real fault**: the analog part
  raises SECS, and no software can provoke it.
- **the clock error**: it takes an RNG clock under the bar, which `init()`
  refuses to start on.
