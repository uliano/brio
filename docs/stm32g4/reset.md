# The two watchdogs, and what this stratum has of the reset (STM32G4)

This page is for a programmer who wants a watchdog on an STM32G4.
`brio/stm32g4/reset.hpp` gives the two of them their names: `Iwdg`, the
independent watchdog on an oscillator of its own, which resets a program that
stops making progress; `Wwdg`, the window watchdog on the bus clock, which
also resets one that refreshes too early. Both are the blocks the STM32G0
carries, version 2 of each, and the drivers are written once for all the
families: how to use them, what they promise and what the blocks do are in
[../st/iwdg_v1.md](../st/iwdg_v1.md) and [../st/wwdg_v1.md](../st/wwdg_v1.md).
This page states what the STM32G4 decides around them.

**Nothing of this page has run on silicon.** The drivers are compiled over
this family's tables on every device header (`brio check stm32g4`); no
watchdog of an STM32G4 has been started under brio.

A watchdog with about a second of rope:

```cpp
#include "stm32g4/reset.hpp"

if (!brio::Iwdg::arm(brio::IwdgConfig{.prescaler = brio::IwdgPrescaler::div8,
                                      .reload = 0x0EEE})) {
    // refused, or an update did not cross
}
for (;;) {
    brio::Iwdg::refresh();     // within (0xEEE + 1) x 8 periods of the LSI
    // ... the work ...
}
```

Once started, a watchdog is stopped by a reset alone.

## Documents of record

- RM0440 Rev 9: chapter 35 (IWDG) and chapter 36 (WWDG); 7.4.17 (the WWDG's
  clock gate); 47.16.4 (the debugger's freeze bits). The two chapters are
  RM0444's 28 and 29 section for section, so the drivers' comments, which cite
  28.n and 29.n, are read here as 35.n and 36.n.
- DS12288 Rev 6 (the STM32G474): table 45 (the LSI).
- The device headers of `third_party/cmsis-device-g4/`.

## What the STM32G4 decides

| | `Iwdg` | `Wwdg` |
|---|---|---|
| Clock | the LSI, 29.5 to 34 kHz over the full range | PCLK1, the core's rate under this stratum's clock; a `DynamicClock` moves it, and the time-out and the window with it |
| Clock gate | none | RCC_APB1ENR1.WWDGEN, closed at reset and opened by `Wwdg::configure()` and `Wwdg::start()`. Only a system reset closes it again (7.4.17), and `Wwdg::bus_clock(false)` does nothing |
| Interrupt | none | `WWDG_IRQHandler`, position 0 |
| Freeze while a debugger halts the core | DBGMCU_APB1FZR1.DBG_IWDG_STOP | DBGMCU_APB1FZR1.DBG_WWDG_STOP |
| Started by an option bit | IWDG_SW | WWDG_SW |

- At 170 MHz a step of the window watchdog is from 24 us at `div1` to 3.1 ms
  at `div128`, and the longest time-out 197 ms.
- Nothing says whether the independent watchdog runs: `Iwdg::running()` does
  not exist here.

## Not covered yet

Driver gaps:

- **The rest of the reset.** This stratum has no driver of the reset flags
  (RCC_CSR), so a program cannot ask brio which watchdog ended the last run;
  and none of the fault switches, of a fault handler that records and resets,
  or of a panic reporter that resets. The other three families' `reset.hpp`
  have them.
- **The option bytes** IWDG_SW, IWDG_STOP, IWDG_STDBY and WWDG_SW: whether a
  watchdog starts by itself, and whether the independent one runs in Stop and
  Standby.
- **A clock source waited for under a running watchdog.** This family's waits
  for an oscillator refresh nothing: a crystal that never starts, waited for
  with a watchdog running, can end in the watchdog's reset.

Implemented but not bench-verified:

- **Everything**: `test_st_iwdg_v1` and `test_st_wwdg_v1` on the STM32G474CE,
  with no wire, would judge both ([../st/iwdg_v1.md](../st/iwdg_v1.md) and
  [../st/wwdg_v1.md](../st/wwdg_v1.md), "The suite").
