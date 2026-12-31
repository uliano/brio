# CRS - the HSI48 trimmed to a reference (STM32G0)

This page is for a programmer who needs the STM32G0's internal 48 MHz oscillator
nearer to 48 MHz than the factory left it. The clock recovery system trims that
oscillator against a reference, in hardware. The block is version 1 of ST's
design, and its driver is one for the STM32G0, the STM32G4 and the STM32H5: how
to use it, what it promises and what the block does are in
[../st/crs_v1.md](../st/crs_v1.md). This page states what the STM32G0 decides around
the block. `brio/stm32g0/crs.hpp` gives the driver the name a program uses, `Crs`.

**Nothing of this page has run on silicon.** The driver is compiled over this
family's table on every device header that has the block (`brio check stm32g0`).

```cpp
#include "stm32g0/crs.hpp"

// The LSE, already running, over 32: 1024 Hz.
constexpr uint16_t reload = brio::crs_reload_for(1024u);   // 46874: 46875 ticks of the HSI48
brio::Rcc::hsi48_enable(true);
const bool trimmed = brio::Rcc::hsi48_wait_ready() &&
                     brio::Crs::start({.sync = brio::CrsSync::lse, .divider_log2 = 5, .reload = reload});
```

## Documents of record

RM0444 Rev 6: chapter 6 (the CRS), 5.2.3 (the HSI48), 5.4.1 (its enable and
ready bits), 5.4.11 and 5.4.15 (the block's reset and gate). DS13560 Rev 5
table 45 (the STM32G0B1's HSI48).
Family fixture: `test/family_stm32g0/crs.cpp`, with the negative `neg/crs_absent_block.cpp`.

## What this family decides

| | |
|---|---|
| on which parts | the G0B1 and the G0C1, the only ones with an HSI48; elsewhere `Crs` does not exist |
| TRIM | seven bits, 0 to 127, 64 out of reset |
| the oscillator | +-3 % from -15 to 85 C, +-4.5 % over the whole range |
| a step of TRIM | 0.11 % typical, 0.18 % at most; 64 steps cover 6 % at least |
| `crs_usb_felim` | 74 ticks: half the largest step, 44, and 30 for the swing |
| clock gate and reset | RCC_APBENR1.CRSEN, RCC_APBRSTR1.CRSRST |

**The oscillator** is started by the program: `Rcc::hsi48_enable()` and
`Rcc::hsi48_wait_ready()`, which on a part without it write nothing and never
answer ready. A Stop turns it off (5.2.3).

## Not covered yet

Driver gaps: none of this family's own; the driver's are on
[the version's page](../st/crs_v1.md).

Implemented but not bench-verified:

- **everything.** The version's suite, the application `test_st_crs_v1` of
  `stm32g0/`, wants no wire: one run on an STM32G0B1 would judge it.
