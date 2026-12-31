# CRS - the HSI48 trimmed to a reference (STM32G4)

This page is for a programmer who needs the STM32G4's internal 48 MHz oscillator
nearer to 48 MHz than the factory left it. The clock recovery system trims that
oscillator against a reference, in hardware. The block is version 1 of ST's
design, and its driver is one for the STM32G0, the STM32G4 and the STM32H5: how
to use it, what it promises and what the block does are in
[../st/crs_v1.md](../st/crs_v1.md). This page states what the STM32G4 decides around
the block. `brio/stm32g4/crs.hpp` gives the driver the name a program uses, `Crs`.

**Nothing of this page has run on silicon.** The driver is compiled over this
family's table on every device header that has the block (`brio check stm32g4`).

```cpp
#include "stm32g4/crs.hpp"

// The LSE, already running, over 32: 1024 Hz.
constexpr uint16_t reload = brio::crs_reload_for(1024u);   // 46874: 46875 ticks of the HSI48
brio::Rcc::hsi48_enable(true);
const bool trimmed = brio::Rcc::hsi48_wait_ready() &&
                     brio::Crs::start({.sync = brio::CrsSync::lse, .divider_log2 = 5, .reload = reload});
```

## Documents of record

RM0440 Rev 9: chapter 8 (the CRS), 7.2.3 (the HSI48), 7.4.11, 7.4.17 and
7.4.29 (its reset, its gate, the HSI48's register). DS12288 Rev 6 table 44 (the
STM32G474's HSI48; the other parts' data sheets were not read for it).
Family fixture: `test/family_stm32g4/crs.cpp`.

## What this family decides

| | |
|---|---|
| on which parts | all, one each |
| TRIM | seven bits, 0 to 127, 64 out of reset |
| the oscillator | +-3 % from -15 to 85 C, +-4.5 % over the whole range |
| a step of TRIM | 0.11 % typical, 0.18 % at most; 32 steps cover 3 % at least |
| `crs_usb_felim` | 74 ticks: half the largest step, 44, and 30 for the swing |
| clock gate and reset | RCC_APB1ENR1.CRSEN, RCC_APB1RSTR1.CRSRST |

**The oscillator** is started by the program (`Rcc::hsi48_enable()`); the RNG
runs on the same one ([rng.md](rng.md)).

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/crs_v1.md).

Implemented but not bench-verified:

- **everything.** The version's suite, the application `test_st_crs_v1` of
  `stm32g4/`, wants no wire: one run on an STM32G474 would judge it.
