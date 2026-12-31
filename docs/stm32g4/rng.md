# Random number generator (STM32G4)

This page is for a programmer who needs random numbers from the STM32G4's
hardware. The block is version 1 of ST's generator, in its later design, and
its driver is one for the STM32F4, the STM32G0 and the STM32G4: how to use
it, what it promises and what the block does are in
[../st/rng_v1.md](../st/rng_v1.md). This page states what the STM32G4 decides
around the block. `brio/stm32g4/rng.hpp` gives the driver the name a program
uses, `Rng`.

**Nothing of this page has run on silicon.** The driver is compiled over this
family's table on every device header (`brio check stm32g4`).

```cpp
#include "stm32g4/rng.hpp"

if (brio::Rng::init(clock)) {                      // the board's clock, after its init()
    if (const auto v = brio::Rng::read_blocking()) { use(*v); }
}
```

## Documents of record

RM0440 Rev 9: chapter 26 (the generator), 7.2.3 (the HSI48), 7.4.9, 7.4.15,
7.4.26 and 7.4.29 (its reset, its gate, its clock's selection, the HSI48's
register). DS12288 Rev 6 table 44 (the HSI48's start). Family fixture:
`test/family_stm32g4/rng.cpp`.

## What this family decides

| | |
|---|---|
| on which parts | all, one each |
| the design | the later one: a conditioning stage, sets of four words |
| its clock | the HSI48, which `init()` starts and selects (RCC_CCIPR.CLK48SEL = 00) |
| clock gate and reset | RCC_AHB2ENR.RNGEN, RCC_AHB2RSTR.RNGRST |
| interrupt line | RNG_IRQn, its own |

**The clock.** RCC_CCIPR.CLK48SEL puts the HSI48 or the main PLL's Q output on
the 48 MHz domain, which the generator shares with the USB; this family's
clock leaves the Q output off, so the HSI48 is what there is. It does not
move with the core's rate, so a `DynamicClock` is served like a static clock,
and HCLK at 170 MHz puts the monitor's bar at 5.3 MHz, far below it. The
oscillator stays on after `release()`: another user may run on it.

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/rng_v1.md).

Implemented but not bench-verified:

- **everything.** The version's suite, the application `test_st_rng_v1` of
  `stm32g4/`, wants no wire: one run on an STM32G474 would judge it, but for
  the two errors, which no software stages here.
