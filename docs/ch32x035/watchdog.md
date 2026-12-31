# The two watchdogs (CH32X035)

This page is for a programmer who wants a CH32X035 or a CH32X033 reset when the
program stops making progress, and wants to know at the next boot that this is
what happened. Both watchdogs are blocks ST puts in its own chips, so their
drivers and their documents are the versions': **read
[../st/iwdg_v1.md](../st/iwdg_v1.md) and [../st/wwdg_v1.md](../st/wwdg_v1.md)
first**, version 1 of each, for the smallest use, the verbs and what the blocks
do. This page holds what the family decides around them.

`brio/ch32x035/watchdog.hpp` gives the drivers the names a program uses: `Iwdg`,
the independent watchdog, `Wwdg`, the window watchdog on the bus clock, their
`Config` and `Prescaler` types, and `iwdg_clock_hz`, the rate the first counts.
Which reset ended the last run is read through the clock's verbs
([clock.md](clock.md)):

```cpp
const uint32_t flags = brio::Rcc::reset_flags();     // once, at boot
brio::Rcc::clear_reset_flags();
if ((flags & (brio::rcc_iwdgrstf | brio::rcc_wwdgrstf)) != 0u) { /* a recovery boot */ }

(void)brio::Iwdg::arm({.prescaler = brio::IwdgPrescaler::div32, .reload = 1464});
for (;;) {
    kernel.step();             // the program's work between two refreshes
    brio::Iwdg::refresh();     // within 978 ms: below
}
```

**Nothing on this page has been measured**: the drivers compile for all seven parts
and have run on the blocks' models.

## Documents of record

CH32X035RM V1.8: chapter 5 (the independent watchdog), chapter 6 (the window one),
3.3.3.3 for the oscillator the first forces on, 3.4.8 for the reset flags, 23.2.1
for the debugger's freeze bits. The CH32X035 data sheet's table 3-9 for the HSI.
Family fixture: `test/family_ch32x035/watchdog.cpp`.

## What this family decides

| | independent (`Iwdg`) | window (`Wwdg`) |
|---|---|---|
| on which parts | all seven | all seven |
| clock | the HSI / 1024, 46.875 kHz | HCLK / 4096: 5.5 to 43.7 ms from a refresh to the reset at 48 MHz |
| clock gate | none | WWDGEN, clear at reset, opened by `configure()` and `start()`; `bus_clock(false)` closes it |
| reset of its own | none | WWDGRST, `reset_block()` |
| interrupt | none | `wwdg_handler`, entry 16 of the table |
| whether it runs | nothing says so: no `Iwdg::running()` | `enabled()`, the block's own bit |
| debugger's freeze bit | IWDG_STOP, bit 8 of DBGMCU_CR, read only | WWDG_STOP, bit 9, read only |

**The independent watchdog is not independent of the clock.** This family has no
low-speed oscillator: the watchdog counts the HSI, the one root of the whole tree,
divided by 1024 (5.2.1), and its start forces the HSI on (3.3.3.3). What it gains is
precision. The HSI is within -2.6 and +2.2 % over the whole range of temperature
(table 3-9), so a time-out is known to that: /32 with a reload of 1464 is 1000 ms, 978
at the fast end. What it loses is the guard against a clock that stops: the watchdog
stops with it.

**The window watchdog's counter is taken to stand still until the start.** 6.2.1 says
that it runs "regardless of whether the watchdog function is on or not"; the same
sentence is false on the CH32V006, the CH32V003, the CH32V203 and the CH32V303. A
program that starts the watchdog before it times it is right either way.

**An update of the independent watchdog's registers is expected to cross before the
start**, its clock being the HSI, which runs out of every reset. 5.3.4 gives it "up
to 5 HSI cycles", which is a tenth of a microsecond if the HSI is meant and 0.1 ms
if the watchdog's own clock is. `arm()`, which starts first and waits, is right
either way.

**The freeze bits are read and not written.** DBGMCU_CR is a CSR of the core, and on
the CH32V203 a write to it from the running program resets the part
([../ch32vx03/sleep.md](../ch32vx03/sleep.md)); here it has not been tried.

## Not covered yet

Driver gaps, each with its reason:

- **The option byte that starts the independent watchdog at every boot** (IWDG_SW):
  the option bytes are the flash chapter's.
- **A clock source's wait under a running watchdog**: the family's one root is the
  HSI, which no wait of the clock task needs long for.

Implemented but not bench-verified, each with what would measure it:

- **Both watchdogs whole**: the applications `test_st_iwdg_v1` and `test_st_wwdg_v1`
  of `ch32x035/`, no wire. The first's letter `c` tells whether an update crosses
  before the start, the second's letter `d` whether the counter stands until it.
- **Both through a Stop and a Standby**, which bring no sleep site here yet.
