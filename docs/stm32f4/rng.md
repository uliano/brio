# Random number generator (STM32F4)

This page is for a programmer who needs random numbers from the STM32F4's
hardware. The block is version 1 of ST's generator, and its driver and its
document are the version's: **read [../st/rng_v1.md](../st/rng_v1.md) first**,
for the smallest use, the verbs, what the block does and the bench findings,
which are this family's. This page holds what the STM32F4 decides around the
block. `brio/stm32f4/rng.hpp` gives the driver the name a program uses,
`Rng`.

## Documents of record

RM0090 Rev 22: chapter 24, whose first line says that it "applies to the
whole STM32F4xx family" - as far as the family has the block. RM0386 Rev 6
chapter 19 describes the F469's, which is the same block. No item of ES0206 Rev 24 is
filed against it. Family fixture: `test/family_stm32f4/rng.cpp`, with the
negatives that refuse the name on a part with no generator, a clock with no
PLL and a dynamic clock.

## What this family decides

| | |
|---|---|
| on which parts | all but the F401, the F411 and the F446, whose device headers declare no RNG_BASE: there the name `Rng` does not exist |
| the design | the older one: a word at a time, 40 RNG clocks apart |
| its clock | the main PLL's Q output, the 48 MHz domain the USB OTG FS and the SDIO share (`Clock::usb_hz`) |
| clock gate and reset | bit 6 of RCC_AHB2ENR and RCC_AHB2RSTR; on the F410, which has no AHB2, bit 31 of RCC_AHB1ENR and RCC_AHB1RSTR |
| interrupt line | HASH_RNG_IRQn on the F405 class, the F42x/F43x and the F469/F479, whose slot is the hash processor's too; RNG_IRQn on the F410, the F412 and the F413/F423 |

**The clock.** The manual's constraint is a ratio and not a rate: f(RNG) not
below f(HCLK)/16 (24.4.2). 48 MHz is what the clock tree is designed to put on
the domain (`rng_nominal_clock_hz`, stated and not enforced); a SYSCLK of
180 MHz gives 45 MHz there, four times the bar. `init()` refuses at compile
time a rate with no PLL, a Q output under the bar, and a `DynamicClock`
whatever its rates: every clock round stops the main PLL
([clock.md](clock.md)), and a rate without it does not start it again.

A word every 40 RNG clocks (`rng_clocks_per_word`) is 833 ns at 48 MHz.

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/rng_v1.md).

Implemented but not bench-verified:

- **the version's suite**: the application `test_st_rng_v1` of `stm32f4/`, no
  wire, for the STM32F429 and the STM32F469.
- **the F410, the F412 and the F413/F423**, with the other gate and the other
  name of the vector: compiled against their headers.
