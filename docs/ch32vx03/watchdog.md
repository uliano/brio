# The two watchdogs (CH32V203 and CH32V303)

This page is for a programmer who wants a CH32V203 or a CH32V303 reset when the
program stops making progress, and wants to know at the next boot that this is
what happened. Every part carries both watchdogs, and both are blocks ST puts in
its own chips, so their drivers and their documents are the versions': **read
[../st/iwdg_v1.md](../st/iwdg_v1.md) and [../st/wwdg_v1.md](../st/wwdg_v1.md)
first**, version 1 of each, for the smallest use, the verbs, what the blocks do and
the bench findings, these parts' among them. This page holds what the family
decides around them, and what a clock source's wait does while one runs.

`brio/ch32vx03/watchdog.hpp` gives the drivers the names a program uses: `Iwdg`,
the independent watchdog on its own oscillator, `Wwdg`, the window watchdog on the
bus clock, and their `Config` and `Prescaler` types. Which reset ended the last run
is read through [reset.hpp](../../brio/ch32vx03/reset.hpp)'s flags:

```cpp
const uint32_t flags = brio::Reset::take_flags();   // once, at boot
if ((flags & brio::ResetFlag::independent_watchdog) != 0u) { /* a recovery boot */ }

(void)brio::Iwdg::arm({.prescaler = brio::IwdgPrescaler::div32, .reload = 249});
for (;;) {
    kernel.step();             // the program's work between two refreshes
    brio::Iwdg::refresh();     // at least every 133 ms: below
}
```

## Documents of record

CH32FV2x_V3xRM V2.3: chapter 7 (the independent watchdog) and chapter 8 (the window
one), which apply to every device class alike; 3.3.5.4 for the oscillator the first
forces on, 3.4.10 for the reset flags, 34.2.1 for the debugger's freeze bits. The
CH32V203 data sheet V2.8, table 4-14, and the CH32V303's V3.5, table 4-15, for the
LSI. Family fixture: `test/family_ch32vx03/watchdog.cpp`.

## What this family decides

| | independent (`Iwdg`) | window (`Wwdg`) |
|---|---|---|
| clock | the LSI, 25 to 60 kHz, 39 typical; on the CH32V203RB 25 to 45, 32 typical | PCLK1 / 4096, 72 MHz at the most: 3.6 to 29 ms from a refresh to the reset |
| clock gate | none | RCC_PB1PCENR.WWDGEN, opened by `configure()` and `start()`; `bus_clock(false)` closes it |
| reset of its own | none | RCC_PB1PRSTR.WWDGRST, `reset_block()` |
| interrupt | none | `wwdg_handler`, entry 16 of the table on every class |
| `running()` | the LSI ready though the program never asked for it | `enabled()`, the block's own bit |
| debugger's freeze bit | IWDG_STOP, bit 8 of DBGMCU_CR, read only | WWDG_STOP, bit 9, read only |

**Refresh for the fast end of the oscillator.** The LSI is an uncalibrated RC, and
the fast end is what resets a program early. The rates are in each part's table:

```cpp
static_assert(brio::iwdg_nominal_ms(brio::IwdgPrescaler::div32, 249, brio::device::lsi_max_hz) >= 100);
```

/32 with a reload of 249 is 133 to 320 ms over that range. The dice measured gave
38.5 to 39.1 kHz (CH32V203C8T6) and 36.8 to 40.2 kHz (CH32V303VCT6), the latter
eight per cent apart between two sessions.

**The LSI's start is long where the LSE does not run**: 230 us typical with it, 5 ms
without, no maximum given (the same tables). `arm()` starts the watchdog, which
forces the LSI on (3.3.5.4), and waits for it.

**The setting can be written before the start** if the program runs the LSI itself:
`Rcc::lsi_start()`, `Iwdg::configure()`, and later `Iwdg::start()`. With the LSI
stopped `configure()` answers false after its bound. A program that runs the LSI
cannot ask `running()`: the witness is that nobody asked for it, and it answers
false.

**Two ways to stop a started window watchdog**, and neither is WDGA, which software
only sets (8.3.1): closing the clock gate suspends the count (8.2.1) until
`bus_clock(true)`, `configure()` or `start()` opens it, the reset line
takes the block back to its reset state.

**The independent watchdog is no way out of a Stop, and it is one out of a
Standby** ([sleep.md](sleep.md)). Its counter stands still through a Stop, against
7.2.1's "can still work normally in stop and standby mode". /32 with a reload of
249, refreshed just before a Stop of two seconds, reset the board 215 ms after the
wake on the CH32V203C8T6 and 208 and 209 ms on the CH32V303VCT6. Through a Standby
it counts, and its reset is the exit 2.3.4 lists: 228 to 230 ms after the alarm two
seconds away was placed (CH32V203C8T6, six runs) and 225 ms (CH32V303VCT6, two), with
IWDGRSTF and PORRSTF up, SBF set, WUF clear, and no watchdog running in the new
boot. The freeze bits read clear in all of these.

**The freeze bits are the debugger's to write.** DBGMCU_CR is a CSR of the core, and
a `csrw` to it from the running program resets the part ([sleep.md](sleep.md)), so
`debug_freeze()` reads a bit and nothing sets it: a core halted by a probe without
them is reset by a watchdog that runs.

### A clock source's wait under a running watchdog

The HSE's wait in `Clock::init()` (`Rcc::hse_start()`) and the LSE's
(`RtcDomain::lse_wait_ready()`, over a second at its default bound) serve a watchdog
that runs meanwhile, so a crystal that never starts ends in the caller's fallback
and not in a reset (`ch32vx03/watchdog_wait.hpp`). The independent watchdog has no
window, so a refresh is never early: the waits write the refresh key at every poll,
which serves the one the IWDG_SW user option starts at every boot as well as one a
program armed, and leaves a stopped one alone. The window watchdog is refreshed only
where its window is open (W = 0x7F); with a window the wait refreshes nothing and
ends once the counter has fallen half the way from where it found it to 0x40,
leaving the program the other half to serve its window. A wait ended that way
answers false, as a crystal that did not start does.

## Not covered yet

Driver gaps, each with its reason:

- **The option byte that starts the independent watchdog at every boot** (IWDG_SW):
  the option bytes are read and not written ([nvm.md](nvm.md)).
- **The window watchdog through a low-power mode**: its counter's clock is the bus's,
  which a Stop takes away, and what it does across one is not measured.

Implemented but not bench-verified:

- **The versions' suites**: the applications `test_st_iwdg_v1` and `test_st_wwdg_v1`
  of `ch32vx03/`, no wire.
- **A clock source's wait under a running watchdog** (above): letter `k` of
  `test_vx03_watchdog`, by name, two resets. It puts the LSE in bypass with no clock
  on its pin and waits for it under the independent watchdog - the wait must return,
  the reset come after it - and then under a window watchdog with a window. The HSE's
  wait, which the boards' crystals answer, is staged by nothing.
