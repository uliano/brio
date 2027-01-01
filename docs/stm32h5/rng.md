# RNG - random words from the hardware (STM32H5)

This page is for a programmer who needs random numbers that no one can
reproduce from the STM32H5's true random number generator. The block is
version 3 of ST's generator, and its driver and its document are the
version's: **read [../st/rng_v3.md](../st/rng_v3.md) first**, for the smallest
use, the verbs, what the block does and the bench findings, which are this
family's. This page holds what the STM32H5 decides around the block.
`brio/stm32h5/rng.hpp` gives the driver the name a program uses, `Rng`, and
names the sampling clocks, `RngClock`.

## Documents of record

| Document | Revision | Sections used |
|----------|----------|---------------|
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 5 | ch. 36 (the generator); 11.4.9 (what a Stop turns off); 11.8.20, 11.8.27, 11.8.44 (its reset, its gate, RCC_CCIPR5.RNGSEL) |
| DS14258, STM32H562xx data sheet | Rev 6 | table 44 (the HSI48: 47.5..48.5 MHz at 30 C, -4.5/+4 % over temperature) |
| stm32h562xx.h (cmsis-device-h5) | v1.7.0 | RNG_CR_NIST_VALUE, RNG_HTCR_NIST_VALUE, RNG_NSCR_NIST_VALUE: configuration A |
| ES0565, STM32H562/563/573 errata | Rev 9, revision X | no RNG item |

Family fixture: `test/family_stm32h5/rng.cpp`, with the negatives that refuse
a part whose generator is not this one and the three wrong uses of PLL1's Q
output.

## What this family decides

| | |
|---|---|
| on which parts | the H523/533, the H562/563 and the H573. The H543/553 carry chapter 37's generator, another register description; the H503's and the H5Ex/H5Fx's manuals were not read. On all of those a use of `Rng` does not compile |
| sampling clock (`RngClock`) | RCC_CCIPR5.RNGSEL: the HSI48, which `init()` starts and selects, PLL1's Q output, the LSE, the LSI |
| clock gate and reset | RCC_AHB2ENR.RNGEN, RCC_AHB2RSTR.RNGRST |
| interrupt line | RNG_IRQn, its own |
| configuration A | the device header's values: on the H562/563 and H573 CR 0x00F00E00, NSCR 0x0003AF66, HTCR 0x6A91; on the H523/533 they equal configuration C |

**PLL1's Q output.** `init<RngClock::pll1_q>(clock)` runs the generator on it,
where the program's `Clock` type runs it ([clock.md](clock.md)) at 48 MHz or
less and above HCLK / 32, both checked at compile time. A rate below 48 MHz is
outside what ST validated: at 25 MHz the generator makes four words every 2560
cycles of the 250 MHz core, the chapter's figure to the cycle
(`test_stm32h5_pll` letter f). A program that wants ST's condition from the
crystal asks 48 MHz of PLL1's Q, which a system clock of 240 MHz can share a
VCO with.

**The LSE and the LSI** are under the clock check's bar at any HCLK above
1 MHz. `kernel_clock()` selects them, for the error path; `init()` refuses
them.

**Under a dynamic clock** the generator is no user of the clock: its
kernel, the HSI48, does not move with the rate, and the one figure that
does - HCLK against the clock check's ratio - is checked at compile time at every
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
started again (`Rcc::hsi48_enable(true)`, `Rcc::hsi48_wait_ready()`) and the
latched flag cleared (`Rng::clear_clock_error()`), without which `fill()` goes
on refusing; the flag may rise once more and want a second clear ([the
version's page](../st/rng_v3.md)). On PLL1's Q the generator goes on by itself
once the sleep site's `resume_clock()` has locked the PLL. Measured on both
boards (`test_stm32h5_pll` letter g).

The version's suite is the application `test_st_rng_v3` of `stm32h5/`, no wire. It
passes on the STM32H562RGT6.

## Not covered yet

Driver gaps of this family's own; the driver's are on
[the version's page](../st/rng_v3.md):

- **Chapter 37's generator** (the H543/553): another register description, not
  written; refused by name.

Implemented, not bench-verified, each with what would measure it:

- **The H523/533 and H563/573**: compiled from their headers.
