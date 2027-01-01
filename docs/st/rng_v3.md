# RNG, version 3 of ST's block

This page is for a programmer who needs random numbers that no one can
reproduce - keys, nonces, seeds for a software generator - from the hardware.
The block is version 3 of ST's random number generator, whose conditioning
software configures under a reset of its own. The STM32H5 parts of RM0481
chapter 36 carry it, and its driver is `brio/st/rng_v3.hpp`
([README.md](README.md) says what a version is). The generator with three
registers and no configuration is [rng_v1.md](rng_v1.md)'s. What the chip
decides around the block is on [the STM32H5's page](../stm32h5/rng.md).
Section numbers are RM0481's.

A program includes its family's `rng.hpp` and writes `Rng`, a monostate (a
class with only static members and no objects, standing for the one generator
the chip has). The smallest use, a complete function; `board::Clock` is the
board's clock type, whose `init()` the program has run, and `clock` an object
of it:

```cpp
#include <optional>
#include "board.hpp"
#include "stm32h5/rng.hpp"

constexpr board::Clock clock;

std::optional<uint32_t> random_word() {
    if (!brio::Rng::init(clock)) {
        return std::nullopt;          // the sampling clock did not start, or no word came
    }
    uint32_t w[1];
    if (brio::Rng::fill_blocking(w) == 1u) {
        return w[0];
    }
    if (brio::Rng::last_error() == brio::RngError::seed_error && brio::Rng::recover() &&
        brio::Rng::fill_blocking(w) == 1u) {
        return w[0];                  // 36.3.7's recovery, then one more try
    }
    return std::nullopt;
}
```

What decides correctness even there. A short count is an answer, not a
nuisance: the words past it were never written, and the reason is in
`last_error()`; words read while the generator flags an error are not handed
out. And the words are taken from one context, for `fill()` counts where it
stands in a set of four.

## Documents of record

RM0481 Rev 5 chapter 36. AN4230, to which table 360 sends the reader for
configuration A, was not read: its values are the chip's table's, from the
device header. The vendor's library (stm32h5xx_hal_rng.c) was read as the
oracle of the initialization and of the seed error's recovery. Driver:
`brio/st/rng_v3.hpp`, over the register description
`brio/st/regs/rng_v3.hpp`. Test suite: `test/st/rng_v3_suite.hpp`.

## What the silicon does

**The words come in fours.** Six analog noise sources are XORed and sampled on
the generator's own clock, health-tested, and conditioned 128 bits at a time
into a four-word output buffer, with a second set waiting in the conditioning
register (36.3.3). DRDY stands until the fourth word of a set is read, so
`fill()` reads the status once a set.

**The configuration is taken only under CONDRST.** CONFIG1 to CONFIG3, NISTC,
CLKDIV, ARDIS and CED, and the registers NSCR and HTCR, are ignored in a write
that does not find or set CONDRST; the conditioning restarts when CONDRST is
written back to 0 (36.7.1, 36.7.4, 36.7.5). That bit falls by the generator's
own clock: while the clock does not run it stands, and `configure()` and
`recover()` answer false after their wait (STM32H562RG). `init()` starts the
clock's source; a program that calls `configure()` without `init()` starts it
first. CONFIGLOCK freezes the configuration until a reset of the block by the
RCC.

**The configurations are the vendor's.** Table 360 names A, the one that can
be certified by NIST SP800-90B, B, faster and not compliant, and C, tested by
AIS-31. The driver offers these and the reset values, and no free fields.

**Two errors.** A clock error (CECS, CEIS) comes when the generator's clock is
not above HCLK / 32 with the check on, and CECS falls by itself when it is
again; CEIS stays, and is the program's to clear. A seed error (SECS, SEIS)
comes when a health test fails, and stops the generator until CONDRST or, with
the auto-reset on, until SEIS is cleared (36.3.7). `fill()` refuses while any
of the four stands. A hardware fault is a tamper event and needs the RCC's
reset: `release()`, then `init()`.

**CEIS may rise once more after a clock error that is over.** On the
STM32H562RG, with the clock put right and CECS down, CEIS cleared, CEIS rose
again by itself while the first words were read, CECS at 0, in three runs of
five. `fill()` then refuses with `clock_error` until it is cleared again. So a
program that has put its clock right calls `recover()`, which clears the flag
and restarts the conditioning and after which it did not come back; or, to
keep what is conditioned, `clear_clock_error()` once CECS has fallen, and once
more if `fill()` says `clock_error` again ("How to use it").

**The two latched flags are cleared by writing 0**, and writing 1 changes
nothing (36.7.2). A clearing store writes 1 to the flag it leaves alone.

## Types and verbs

| Name | Meaning |
|---|---|
| `RngConfig` | `nist` (A), `fast` (B), `ais31` (C), `reset` |
| `RngRegisters`, `rng_registers(cfg)` | the three register images of a configuration on this chip |
| `rng_clock_ratio_ok(rng, hclk)` | does this pair of rates clear the clock check? |
| `rng_cycles_per_four(cfg, hclk, rng)` | 36.5's arithmetic, for constants |
| `RngError` | why a run came back short: `none`, `not_ready`, `seed_error`, `clock_error` |
| `RngEvent` | what one interrupt found: `data_ready`, `seed_error`, `clock_error` |
| `RngClock` | the family's: the sampling clocks the chip can select |

| Purpose | Verbs of `Rng` |
|---|---|
| the clock gate and the reset | `bus_clock(bool)`, `bus_clock()`, `reset_block()` |
| the sampling clock | `kernel_clock(source)`, `kernel_clock()` |
| the interrupt line | `irq()` |
| bring-up | `init(clock, cfg)`, `init<source>(clock, cfg)` |
| the configuration | `configure(cfg, interrupt, clock_check, clkdiv)`, `configuration()`, `lock()`, `locked()` |
| the generator and its interrupt | `enable(bool)`, `enabled()`, `interrupt(bool)` |
| the statuses | `status()`, `ready()`, `seed_error()`, `clock_error()` |
| the latched flags | `seed_error_flag()`, `clock_error_flag()`, `clear_seed_error()`, `clear_clock_error()` |
| taking words | `fill(span)`, `read()`, `fill_blocking(span)`, `wait_ready()`, `last_error()` |
| after a seed error, or a clock error put right | `recover()` |
| the ISR body | `isr()` |
| teardown | `release()` |

`init()`, `configure()`, `recover()`, `wait_ready()` and `fill_blocking()`
wait, at most `default_spins` register reads for each thing awaited unless
told another count; `fill()`, `read()` and `release()` never do. Nothing masks
interrupts.

## How to use it

**Words by interrupt, four an entry** (an excerpt; `pool` is the program's
array of `pool_words` words and `taken` its count, `Nvic` the family's, and
the handler has the name the device header gives `irq()`):

```cpp
extern "C" void RNG_IRQHandler() {
    const brio::RngEvent e = brio::Rng::isr();     // clears the errors it reports
    if (e.data_ready && taken + 4u <= pool_words) {
        taken += brio::Rng::fill(std::span<uint32_t>(pool + taken, 4));
    }
    if (taken + 4u > pool_words) {
        brio::Rng::interrupt(false);               // or a set left standing enters again
    }
}
// setup, after init():
if (brio::Rng::configure(brio::RngConfig::nist, true)) {   // IE on
    brio::Nvic::enable(brio::Rng::irq());
}
```

**The way back from a clock error**, once the program has put the clock right
(an excerpt):

```cpp
if (brio::Rng::last_error() == brio::RngError::clock_error) {
    // ... the generator's clock started again, or HCLK brought down ...
    if (!brio::Rng::recover()) {
        // no words: the clock is not right yet
    }
}
```

**The fastest words** (not NIST-compliant): `configure(RngConfig::fast)`.

## The block's offer, and what this driver takes

| Feature | Taken? | Why |
|---|---|---|
| The four-word buffer and the waiting set | yes | `fill()` reads a set per status read |
| Table 360's configurations and the reset one | yes | `RngConfig`; no free-form fields (36.7.1, 36.7.5) |
| CLKDIV | yes | an argument of `configure()` |
| Clock error detection (CED) | yes | on by default, off by argument |
| The auto-reset (ARDIS = 0) | yes | every configuration keeps it; `recover()` works either way |
| CONFIGLOCK | yes | `lock()`, one-way until `release()` |
| The interrupt | yes | `isr()`, one enable for the three sources |
| The low-power bit (CONFIG2 bit 13) | no | born with a program that drops RNGEN between sets |
| A DMA channel | no | the block has no DMA request |

**What ST validated.** 36.6.2 gives the conditions: the sampling clock at
48 MHz, the clock check on, table 360's configurations. Table 360's note 3
puts a ceiling of 48 MHz on the sampling, which is the kernel clock after
CLKDIV. A slower clock passes the checks and makes words, outside ST's
validation.

## The suite

`test/st/rng_v3_suite.hpp`, no wire. **It passes on the block's model
and on an STM32H562.** Letter `a` judges the registers, the gate and
`configure()`'s arguments, `b` each configuration and its period, `c` 625
words by FIPS 140-2's four tests, `d` runs of odd lengths and a stopped
generator, `e` the interrupt, `f` the clock error and the way back, with one
more clear of CEIS allowed and no second, `g` the seed error staged
by switching every noise oscillator off, `h` CONFIGLOCK. The model
(`brio/host/sim_rng_v3.hpp`) reports a configuration written where the write is
ignored and a data read no status read allows.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_rng_v3)
build-cmake/host/test_st_rng_v3
```

On a board it is the application `test_st_rng_v3` of `stm32h5/`.

## Bench findings

On an STM32H562VGT6 and an STM32H562RGT6, revision X, HCLK at 250 MHz and the
HSI48 sampling.

- **The period is the manual's.** Configurations A, C and the reset one:
  1332..1334 cycles per four words, 750 000 words a second, where 36.5 says
  1333 (256 clocks of 48 MHz: the noise source is the limit). Configuration
  B: 206.1 on average, 4.85 million words a second, where 36.5 says 203.
- **The first words** come 9865..9916 cycles after the conditioning reset,
  39.5 us, where table 359 says 9928 for these clocks: max(1227 RNG clocks,
  13 x 203 of HCLK), then max(640 RNG clocks + 203, 128 RNG clocks + 6 x 203).
- **`fill()` of four standing words costs 115 cycles**, where its five loads
  cost about 20. The rest is more than the release disassembly's dozen
  instructions a word explain.
- **The interrupt**: one entry per four words, 159 cycles an entry with the
  words taken.
- **Table 360's HTCR of 0x0000 for configuration B is a seed error**: SECS and
  SEIS at once. With 0xAAC7 B delivers words, and the driver's B takes that.
- **CONDRST waits for the generator's clock** (RG): with the HSI48 off,
  `configure()` answered false and CONDRST stood.
- **After a clock error** (RG), the sampling clock moved from the LSI back to the
  HSI48: CECS fell within some 15 000 cycles of the 250 MHz. In three runs of
  five CEIS then rose once more while the first words were read (RNG_SR 0x21,
  DRDY and CEIS). `recover()` brought the words back every time.
- **The clock check runs only while a set is made.** With the sampling clock
  moved to the LSI and both sets standing CECS stays clear; the standing words
  taken, CECS and CEIS rise within 289 cycles.
- **A seed error can be provoked**: every noise oscillator disabled (NSCR = 0)
  raises SECS and SEIS within 1185..1193 cycles and DR reads 0; `recover()`
  fails while the noise stays off and brings the words back once the
  configuration is loaded again.
- **FIPS 140-2's four tests on 20000 bits** pass (ones 9881..10151), and 1024
  words hold no duplicate and no zero: a smoke, not a proof.
- **CONFIGLOCK** refuses `configure()` and keeps CR; `release()` and `init()`
  clear it.

## Not covered yet

Driver gaps:

- **A sampling clock above 48 MHz**: `init()` computes no CLKDIV. Note 3 of
  table 360 would allow it with the divider that brings the sampling to 48 MHz
  or less.
- **The low-power use** (RNGEN dropped between sets, CONFIG2 bit 13): born with
  the first program that needs it.
- **`fill()` between two status reads**: the rest of a set already begun is
  handed out without another look at the status, which 36.3.5 allows; after an
  error reported by `isr()` a program calls `recover()` before it fills again.

Implemented but not bench-verified:

- **the tamper path**: a hardware fault cannot be provoked from software.
