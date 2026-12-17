# RNG - random words from the hardware (STM32H5)

This page is for a programmer who needs random numbers that no one can
reproduce - keys, nonces, seeds for a software generator - from the
STM32H5's true random number generator. The driver is
`brio/stm32h5/rng.hpp`: `Rng`, one monostate resource (a class of static
members standing for the one generator), with the vendor's
configurations (`RngConfig`), its kernel clock (`RngClock`) and the
reason a read came back short (`RngError`).

The smallest use (a complete function; `board::Clock` is the board's
clock type, whose `init()` the program has run - the clock task of
[clock.md](clock.md) - and `clock` an object of it):

```cpp
#include <optional>
#include "board.hpp"
#include "stm32h5/rng.hpp"

constexpr board::Clock clock;

std::optional<uint32_t> random_word() {
    if (!brio::Rng::init(clock)) {
        return std::nullopt;          // the HSI48 did not start, or no word came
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

The prerequisite that decides correctness: a short count is an answer,
not a nuisance - the words past it were never written, and the reason is
in `last_error()`; words read while the generator flags an error are not
handed out. The generator is chapter 36's, which RM0481 gives to the
H523/533, H562/563 and H573; on the H543/553 (chapter 37, another
register description, not written), the H503 and the H5Ex/H5Fx
(manuals not read) a use of `Rng` does not compile.

## Documents of record

| Document | Revision | Sections used |
|----------|----------|---------------|
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 6 | ch. 36 RNG: 36.3.3 (generation, the four-word buffer), 36.3.4 (initialization, CONDRST), 36.3.5 (operation), 36.3.6 (clocking), 36.3.7 (errors), 36.3.8 (low power), 36.4, 36.5 (processing time, table 359), 36.6 (table 360, the configurations), 36.7 (registers); 11.8.44 (RCC_CCIPR5.RNGSEL) |
| DS14258, STM32H562xx data sheet | Rev 6 | table 44 (the HSI48: 47.5..48.5 MHz at 30 C, -4.5/+4 % over temperature) |
| stm32h562xx.h (cmsis-device-h5) | v1.7.0 | RNG_CR_NIST_VALUE, RNG_HTCR_NIST_VALUE, RNG_NSCR_NIST_VALUE: configuration A, the values table 360 sends the reader to AN4230 for |
| ES0565, STM32H562/563/573 errata | Rev 9, revision X | no RNG item |
| The vendor's library, stm32h5xx_hal_rng.c | STM32CubeH5 HAL | read as the oracle of the initialization (configuration with CONDRST, NSCR, HTCR, CONDRST down, its fall awaited, RNGEN) and the seed-error recovery |

## What the silicon does

Six analog noise sources XORed and sampled on the RNG's own clock
(`rng_clk`, RNGSEL: the HSI48 at reset, PLL1Q, the LSE or the LSI),
health-tested (repetition count, adaptive proportion, a transition
count, a too-slow-clock detector), conditioned 128 bits at a time into a
four-word output buffer with a second set waiting in the conditioning
register (36.3.3). DRDY stands until the fourth word of a set is read.
The configuration (CONFIG1..3, NISTC, CLKDIV, ARDIS, CED, and the NSCR
and HTCR registers) is taken only in a write that also sets CONDRST,
and the conditioning restarts when CONDRST is written back to 0
(36.7.1). CONFIGLOCK freezes the configuration until an RCC reset of the
block. Errors: a clock error (CECS/CEIS) when the RNG clock is slower
than HCLK / 32 with the check on, clearing itself when the clock is
right again; a seed error (SECS/SEIS) when a health test fails, which
stops the generator until CONDRST or, with the auto-reset on, until
SEIS is cleared (36.3.7); a hardware fault is a tamper event and needs
an RCC reset.

## Types and verbs

- `RngClock` (`hsi48`, `pll1_q`, `lse`, `lsi`), `RngConfig` (`nist`,
  `fast`, `ais31`, `reset`), `RngRegisters` and `rng_registers(cfg)`
  (the three register images), `rng_clock_ratio_ok()`,
  `rng_cycles_per_four(cfg, hclk, rng_clk)` (36.5's arithmetic, for
  constants), `RngError`, `RngEvent`.
- `Rng` - `init(clock, cfg)` and `init<RngClock::pll1_q>(clock, cfg)` (the
  sampling clock PLL1's Q output), `configure(cfg, interrupt, clock_check,
  clkdiv)`, `lock()`, `locked()`, `kernel_clock()`, `bus_clock()`,
  `reset_block()`, `enable()`, `interrupt()`, the status reads,
  `clear_seed_error()`, `clear_clock_error()`, `wait_ready()`,
  `fill(span)`, `read()`, `fill_blocking(span)`, `last_error()`,
  `recover()`, `isr()`, `release()`.

Contexts: `init()`, `configure()`, `recover()`, `release()` and
`fill_blocking()` are called from setup in `main()` or from an active
object's handler (an active object is a brio task the kernel serves one
event at a time); `init()` and `recover()` wait for the first words and
`fill_blocking()` for each set, at most `default_spins` status reads,
`configure()` for CONDRST to fall, and `release()` waits for nothing.
`fill()` and `read()` never wait; `isr()` is the body the program's
RNG_IRQHandler calls; the words are taken from one context. Nothing
masks interrupts.

## How to use it

**Words by interrupt, four an entry** (an excerpt; `pool` is the
program's array of `pool_words` words and `taken` its count):

```cpp
extern "C" void RNG_IRQHandler() {
    const brio::RngEvent e = brio::Rng::isr();     // clears SEIS, CEIS
    if (e.data_ready && taken + 4u <= pool_words) {
        taken += brio::Rng::fill(std::span<uint32_t>(pool + taken, 4));
    }
}
// setup, after init():
if (brio::Rng::configure(brio::RngConfig::nist, true)) {   // IE on
    brio::Nvic::enable(brio::Rng::irq());
}
```

**The fastest words** (not NIST-compliant): `configure(RngConfig::fast)`,
about 4.9 million words a second at 250 MHz.

## The silicon's offer, and what this driver takes

| Feature | Taken? | Why |
|---------|--------|-----|
| The four-word buffer and the waiting set | yes | `fill()` reads a set per status read |
| Table 360's configurations A, B, C and the reset one | yes | `RngConfig`; no free-form fields (36.7.5) |
| CLKDIV | yes | an argument of `configure()` |
| Clock error detection (CED) | yes | on by default, off by argument |
| The auto-reset (ARDIS = 0) | yes | every configuration keeps it; `recover()` works either way |
| CONFIGLOCK | yes | `lock()`, one-way until `release()` |
| The interrupt | yes | `isr()`, one enable for the three sources |
| RNGSEL: HSI48, LSE, LSI | yes | the HSI48 by `init()`; the LSE and the LSI are offered to provoke the clock error (at 250 MHz HCLK / 32 is above either, so with the check on they always trip it) |
| RNGSEL: PLL1Q | yes, `init<RngClock::pll1_q>(clock)` | where the program's `Clock` type runs PLL1's Q output ([clock.md](clock.md)), at 48 MHz or less and above HCLK / 32, both checked at compile time; "The kernel clock and what ST validated", below, says what each rate is worth |
| The low-power bit (CONFIG2 bit 13) | no | born with a program that drops RNGEN between sets |
| A DMA channel draining RNG_DR | no | the RNG has no DMA request on this family |

## The kernel clock and what ST validated

36.6.2 gives the conditions ST tested the generator in: rng_clk at 48 MHz,
the clock error detection on, table 360's configurations. 48 MHz is the
HSI48's rate, and the only one at which the claim of entropy is ST's. Table
360's note 3 puts a ceiling of 48 MHz on the sampling of the noise source,
which is the kernel clock after CLKDIV; the driver loads the vendor's
configurations with CLKDIV 0, so the ceiling is the kernel clock's. A PLL1 Q output below 48 MHz passes every check of
`init<RngClock::pll1_q>()` and makes words, outside ST's validation: the
bench's own example is one, 25 MHz, 2560 cycles of the 250 MHz core per
four words, the chapter's figure to the cycle (`test_stm32h5_pll` letter f).
A program that wants ST's condition from the crystal asks 48 MHz of PLL1's
Q, which a system clock of 240 MHz can share a VCO with
([clock.md](clock.md)).

**Under a dynamic clock** the generator is no user of the clock: its
kernel, the HSI48, does not move with the rate, and the one figure that
does - HCLK against fact 4's ratio - is checked at compile time at every
rate of the pack. PLL1's Q is not on offer there: no rate of a pack runs
it, since every switch stops PLL1 ([clock.md](clock.md)), so the pack's
`pll1_q_hz` is 0 and `init<RngClock::pll1_q>()` stops at the assert that
refuses a type not running PLL1's Q
(`neg/rng_pll1q_on_a_dynamic_clock.cpp`).

**After a Stop.** A Stop turns the HSI48 off and nothing puts it back
(11.4.9). The RNG then hands out the eight words it may still hold (four in
the output buffer, a set in the conditioning register) and flags a clock
error. `Rng::init(clock)` is the way back, with every step the generator
needs. Cheaper, and enough when the configuration is to stay: the HSI48
started again (`Rcc::hsi48_enable(true)`, `Rcc::hsi48_wait_ready()`) and
the latched flag cleared (`Rng::clear_clock_error()`), without which
`fill()` goes on refusing. On PLL1's Q the generator goes on by itself once
the sleep site's `resume_clock()` has locked the PLL. Measured on both
boards (`test_stm32h5_pll` letter g).

## What it costs

At 250 MHz with the HSI48 (letter b): configurations A, C and the
reset one, 1332..1334 cycles per four words, 750 000 words a second -
36.5's 128 x N RNG cycles with N = 2 (1333), the noise source the limit
since HCLK is above 1.6 x 48 MHz; configuration B, 206.1 cycles per four
on average (the 1023 periods of 4096 words timed whole, the first set
standing at the start), 4.85 million words a second,
against 36.5's 203 AHB cycles. The conditioning reset to the first
words: 9865..9916 cycles (39.5 us), against table 359's 9928 for these
clocks (39.7 us, the chapter's own "around 40 us"): with N = 2 and
CLKDIV's ratio 1, step 1 is max(1227 RNG cycles, 13 x 203 AHB) = 6391
AHB cycles and step 2 max(640 RNG + 203 AHB, 128 RNG + 6 x 203 AHB) =
3537. `fill()` of four standing words: 115 cycles, where its loads
- one status load and four data loads - cost about 20 (four status
loads measured 15 cycles, four data loads 15); the rest, the loop's
instructions and the call, is more than the release disassembly's dozen
instructions a word explain, and is listed below. The interrupt: one
entry per four words (256 for 1024), 159 cycles an entry with the
four words taken.

## Bench findings

Measured on both boards - the STM32H562VGT6 and the STM32H562RGT6,
revision X - by the suite `test_stm32h5_rng` (a menu of single-letter
tests over the console, `z` running every letter): 10 runs on each,
every run `ALL: 29 pass, 0 fail`; the cycle figures are the spread over
both.

- **`init()` leaves the device header's NIST configuration**: CR =
  0x00F00E04 (RNG_CR_NIST_VALUE with RNGEN), NSCR 0x0003AF66, HTCR
  0x00006A91, RNGSEL on the HSI48.
- **Table 360's HTCR of 0x0000 for configuration B is a seed error**
  (letter h): B loaded with HTCR = 0 raises SECS and SEIS at once, with
  0xAAC7 it delivers words. The driver's B takes 0xAAC7, which table
  360's note 4 calls product-independent.
- **The clock check runs only while a set is made.** With the noise
  source moved to the LSI and both sets standing, CECS stays clear; once
  the standing words are taken, CECS and CEIS rise within 289 cycles,
  `fill()` refuses with `clock_error`, and back on the HSI48 CECS falls
  by itself.
- **A seed error can be provoked**: the configuration loaded with every
  noise oscillator disabled (RNG_NSCR = 0) raises SECS and SEIS within
  1185..1193 cycles, DR reads 0, `fill()` refuses with `seed_error`, and
  `recover()` alone fails while the noise stays off; the NIST
  configuration reloaded, `recover()` brings the words back.
- **FIPS 140-2's four tests on 20000 bits** (monobit, poker, runs, long
  run) pass on every run (ones 9881..10151 of 20000), and 1024 words hold no
  duplicate and no zero - a smoke, not a proof.
- **CONFIGLOCK** refuses `configure()` and keeps CR; `release()` and
  `init()` clear it.

## Not covered yet

Driver gaps, each with its reason:

- **Chapter 37's generator** (the H543/553): another register
  description, not written; refused by name.
- **A PLL1 Q output above 48 MHz**: refused, because `init()` computes no
  CLKDIV; note 3 of table 360 would allow it with the divider that brings
  the sampling to 48 MHz or less. Born with a program whose PLL1 serves a
  faster kernel too.
- **The low-power use** (RNGEN dropped between sets, CONFIG2 bit 13):
  born with the first program that needs it.
- **`fill()`'s unexplained cycles**: 115 cycles for four words
  where its five loads cost about 20; the suite guards the figure, the
  cause is not established.

Implemented, not bench-verified, each with what would measure it:

- **The tamper path** (a hardware fault stopping the generator): not
  provokable from software.
- **The H523/533 and H563/573**: compiled from their headers; the
  H563/573 carry the H562's NIST values, and the H523/533's equal
  configuration C (CR 0x00F00D00, HTCR 0xAAC7, no NSCR).
