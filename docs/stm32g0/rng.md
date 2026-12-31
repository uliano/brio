# Random number generator (STM32G0)

This page is for a programmer who needs random numbers from the hardware of
an STM32G0 with cryptography. The block is version 1 of ST's generator, in
its later design, and its driver is one for the STM32F4, the STM32G0 and the
STM32G4: how to use it, what it promises and what the block does are in
[../st/rng_v1.md](../st/rng_v1.md). This page states what the STM32G0 decides
around the block. `brio/stm32g0/rng.hpp` gives the driver the name a program
uses, `Rng`.

**Nothing of this page has run on silicon**, and no bench board carries a
part that has the block: the driver is compiled over this family's table
against the device headers (`brio check stm32g0`).

## Documents of record

RM0444 Rev 6: chapter 19 (the generator), 5.4.10, 5.4.14 and 5.4.21 (its
reset, its gate, its clock's selection). Family fixture:
`test/family_stm32g0/rng.cpp`, with the negative that refuses the name on a
part with no generator.

## What this family decides

| | |
|---|---|
| on which parts | the G041, the G061, the G081 and the G0C1; elsewhere the name `Rng` does not exist |
| the design | the later one: a conditioning stage, sets of four words |
| its clock | SYSCLK over 2, which `init()` selects (RCC_CCIPR.RNGSEL = 10, RNGDIV = 01) |
| clock gate and reset | RCC_AHBENR.RNGEN, RCC_AHBRSTR.RNGRST |
| interrupt line | AES_RNG_IRQn, shared with the AES unit |

**The clock.** RNGSEL offers three sources (5.4.21). The HSI16 comes divided
by 8, and 2 MHz is not above HCLK / 32 at 64 MHz, which the monitor asks for
(19.3.6). The PLL's Q output is off under this family's clock. SYSCLK is left:
over 2 it is 32 MHz at the top rate, under the 48 MHz ST tested the generator
at (19.6.2), and since HCLK is SYSCLK here the ratio holds at every rate,
under a `DynamicClock` too.

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/rng_v1.md).

Implemented but not bench-verified:

- **everything.** It takes a board with an STM32G041, G061, G081 or G0C1, and
  an application like the STM32G4's `test_st_rng_v1`.
