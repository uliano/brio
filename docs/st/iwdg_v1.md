# The independent watchdog, versions 1, 2 and 3 of ST's block

This page is for a programmer who wants the chip reset when the program
stops making progress, whatever stopped it. The independent watchdog (IWDG)
is a counter on a low-speed oscillator of its own, the LSI, about 32 kHz on
ST's chips: it goes on when the system clock fails, and once started nothing
but a reset stops it. WCH's CH32 chips carry version 1 too, on low-speed
clocks of their own. One driver, `brio/st/iwdg_v1.hpp`, serves the three versions of
the block ([README.md](README.md) says what a version is and how its
description is proven):

| Version | Carried by | What it has | Manual |
|---|---|---|---|
| 1 | STM32F4; CH32V003, CH32V006, CH32V203, CH32V303, CH32X035 | a prescaler and a reload value | RM0090 chapter 21; WCH's, below |
| 2 | STM32G0, STM32G4 | and a window: a refresh made too early is a reset as well | RM0444 chapter 28, RM0440 chapter 35 |
| 3 | STM32H5 | and an early interrupt, a flag that says the watchdog runs, prescalers to /1024 | RM0481 chapter 49 |

Section numbers without a document on this page are RM0444's; RM0440's
35.n is the same text.

What a chip decides around the block - the oscillator's range, the
debugger's freeze bit, what its option bytes do - is on the family's page:
[the STM32F4's](../stm32f4/reset.md), [the STM32G0's](../stm32g0/reset.md),
[the STM32G4's](../stm32g4/reset.md), [the STM32H5's](../stm32h5/reset.md),
[the CH32V00x's](../ch32v00x/platform.md), [the CH32V203's and
CH32V303's](../ch32vx03/watchdog.md), [the
CH32X035's](../ch32x035/watchdog.md).

A program includes its family's `reset.hpp` - `watchdog.hpp` on the CH32V203,
the CH32V303 and the CH32X035 - and writes the names that header gives: `Iwdg` the watchdog, `IwdgConfig` a setting, `IwdgPrescaler` its
divider. They are this driver's `IwdgV1` over the family's table of facts and
the version's own words, and a program names neither the class nor the table.
What a version lacks is not a member there: a window asked of an STM32F4 or
of a CH32 does not compile.

The smallest use, a watchdog with about a second of rope:

```cpp
#include "stm32g0/reset.hpp"   // or the family's own

if (!brio::Iwdg::arm(brio::IwdgConfig{.prescaler = brio::IwdgPrescaler::div8,
                                      .reload = 0x0EEE})) {
    // refused, or an update did not cross: below
}
for (;;) {
    brio::Iwdg::refresh();     // within (0xEEE + 1) x 8 periods of the LSI: 955 ms at 32 kHz
    // ... the work ...
}
```

What decides correctness even there:

- **`arm()` starts the watchdog first and gives it its timing after**, the
  only order that works on every chip: the setting does not reach a watchdog
  whose clock does not run, and the start is what runs it. `configure()` alone re-times one that runs.
- **From `arm()` on, every path of the program must refresh in time.** Only a
  reset stops the watchdog. The reset it causes does stop it: the next boot
  does not inherit one it must feed.
- **`arm()` answers false in two cases that leave the chip in two states.** A
  setting that is not legal is refused with nothing started. An update that
  did not cross leaves the watchdog running with a timing the driver cannot
  vouch for: refresh it all the same, or reset.
- **The LSI is not a clock to measure by.** It is an uncalibrated oscillator,
  from 17 to 47 kHz on the STM32F4, 29.4 to 34 kHz on ST's others, 25 to 60
  on the CH32V203 and CH32V303, 90 to 172 on the CH32V006, 100 to 150 on the
  CH32V003; the CH32X035 has none and counts its main oscillator over 1024. The
  loop must refresh within the time-out at the fastest rate the data sheet
  allows.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0444 Rev 6, chapter 28 (STM32G0) | version 2; the section numbers of this page |
| RM0440 Rev 9, chapter 35 (STM32G4) | the same chapter |
| RM0090 Rev 22, chapter 21 (STM32F4) | version 1 |
| RM0481 Rev 5, chapter 49 (STM32H5) | version 3 |
| ES0206 Rev 24, 2.8.1 to 2.8.4 (STM32F42x/43x) | the update flags never fall if the device enters Stop while one stands, or if the APB clock is below twice the LSI; the other STM32F4 parts' sheets have the same items |
| ES0548 Rev 3 (STM32G0B1/C1) | no item |
| ES0565 Rev 9, 2.12.1 (STM32H562/563/573) | the early interrupt does not end a Stop |
| CH32V003RM V1.9 and CH32V00XRM V1.5, chapter 4; CH32FV2x_V3xRM V2.3, chapter 7; CH32X035RM V1.8, chapter 5 | version 1 as WCH's chips carry it |

**WCH's chapters describe version 1 register for register**, under other names:
IWDG_CTLR for IWDG_KR, PSCR for PR, RLDR for RLR, STATR for SR. The fields, the
keys, the reset values and the two codes for /256 are the same. WCH's device
headers declare the same places (`test/wch_registers/compare.py`) and give the
registers 32 bits, which is how the driver reaches them.

Driver: `brio/st/iwdg_v1.hpp`, over the register descriptions
`brio/st/regs/iwdg_v1.hpp`, `iwdg_v2.hpp` and `iwdg_v3.hpp`; the names in each
family's `reset.hpp`. Test suite: `test/st/iwdg_v1_suite.hpp` ("The suite"
below).

## What the silicon does

**Two clocks.** The registers are on the bus and the counter on the LSI, so a
value written crosses from one to the other, and its bit in IWDG_SR stands
meanwhile: PVU for the prescaler, RVU for the reload, WVU for the window, EWU
for the early interrupt. While it stands the register must not be written
again, and it reads back an old value (28.4.2, 28.4.3, 28.4.5). The bit rises
at the store itself; its fall waits for the watchdog's clock.

**On version 3 the window's and the early interrupt's updates end with a step
of the counter.** RM0481 table 546 gives all four updates 6 periods of the LSI
at most. On the STM32H562RG PVU and RVU keep to it, and WVU and EWU stand on
until the counter's next step: at /1024 up to 1030 periods in all, 32 ms. The
prescaler is one running count, so after a change to a slower one the first
step may come at any time. The driver waits for the longest there can be before
it answers false ("What it costs").

**The updates are clocked by the watchdog's own start**, and no chapter says
so. On an ST chip an update of a watchdog that was never started does not
complete, whether the oscillator runs or not: on versions 1 and 2 none does,
on version 3 the prescaler's and the reload's do and the window's and the
early interrupt's do not. On the CH32V203 and the CH32V303 the oscillator
alone decides: with the LSI running for another reason the update completes on
a stopped watchdog, and without it never. Where it does not complete, the bit
stands and the register goes on reading its old value. Every sequence ST's
chapters print begins with the start key, and this is why. The waits of the
driver are bounded, so `configure()` on a stopped watchdog answers false
instead of hanging, and true where the update could cross.

**A key opens the registers.** PR, RLR, WINR and EWCR take a write only after
0x5555 in IWDG_KR, and any other key closes them again, the refresh 0xAAAA
included (28.3.4). The driver's verbs open them for themselves and leave them
closed. The one write that needs no key is the early interrupt's
acknowledgement (below).

**The time-out** is reload + 1 steps of the LSI over the prescaler, from the
instant the refresh reaches the counter: a few periods of the LSI after the
store on versions 1 and 3, about four steps of the counter on version 2.

**The window** (versions 2 and 3): a refresh made while the counter, which
counts down, is above WIN is a reset (28.3.2). A window at or above the
reload is no window. Writing WINR reloads the counter, when the write changes
it, so after `arm()` with a window the counter stands at its top, above the
window: a refresh there would be the reset, and `arm()` makes none. The first
legal refresh is reload - window steps later. A window no refresh is legal in
- 0 on version 2, below 2 on version 3, whose refresh must also land before
the counter reaches 1 (RM0481 49.7.5) - is refused.

**The early interrupt** (version 3): the flag EWIF rises when the counter
reaches EWIT - 1, on the watchdog's own line. It says that the end is near;
it does not put it off.

**Nothing says that it runs**, except on version 3, whose ONF does (RM0481
49.7.4). On an STM32F4, a CH32V203 and a CH32V303 the family's table offers a
witness, the oscillator found running though the program never switched it on.
The CH32V00x and the CH32X035 have no `Iwdg::running()`. The STM32G0 and the
STM32G4 have no `Iwdg::running()`: on the STM32G0 an RTC that runs on the LSI
shows the same signs.

## Types and verbs

- `IwdgPrescaler` - `div4` to `div256`, on version 3 to `div1024`. The codes
  that repeat the slowest divider are never written and read back as it.
  `iwdg_divider(p)` is the number.
- `IwdgConfig` - `prescaler`, `reload` (12 bits), on versions 2 and 3
  `window`, on version 3 `early_wakeup`, 0 for none. The defaults are what the
  registers hold after a reset: /4 and 0xFFF, half a second at 32 kHz, no
  window. `iwdg_config_valid(cfg)` is the rule `configure()` applies; on
  version 3 it also refuses a reload below 2, and an early interrupt of 1 or
  above the reload. A reload of 0 is legal on the other two.
- `iwdg_nominal_ms(p, reload, lsi_hz = 32000)` - the time-out at a stated
  rate, in milliseconds rounded down.
- `Iwdg`:
  - `refresh()` - one store.
  - `arm(cfg)` - start, configure, and a closing refresh where there is no
    window. `configure(cfg)` - the timing alone; its twin `configure<cfg>()`
    refuses a bad setting at compile time. Both answer false as told above.
  - `force_reset()` - a reset asked for, of a watchdog stopped or running. It
    returns, and the reset comes a little later: a caller that means to end
    there spins.
  - `prescaler()`, `reload()`, `window()`, `early_wakeup()` - the setting in
    force. Each is good only while no update of its register is on its way.
  - `running()` - version 3, and through a witness the STM32F4, the CH32V203
    and the CH32V303.
  - `start()`, `unlock()`, `lock()`, `status()`, `busy(mask)`, `sync(mask)` -
    the steps the verbs above are made of.
  - `flag()`, `acknowledge()`, `isr()`, `irq()` - version 3's early
    interrupt.
  - `debug_freeze()`, `debug_frozen()` - whether the counter stops while a
    debugger halts the core; `debug_freeze(bool)` writes the bit, where the
    family does not leave it to the debugger.

Contexts: `refresh()`, `acknowledge()` and `isr()` may be called from
anywhere, an interrupt included; with a window the caller times the refresh.
`arm()`, `configure()` and `force_reset()` are setup's, in `main()`: they are
keyed sequences a second caller would tear, and they wait, with interrupts
enabled. A refresh from an interrupt in the middle of one closes the
registers under it. Nothing masks interrupts.

## How to use it

**A window**, where a loop that runs too often is as wrong as one that
stopped. The refresh must come after the window opens and before the end, at
both ends of the oscillator's range (STM32G0, 29.5 to 34 kHz):

```cpp
// /32, 1000 steps: the end 941 to 1085 ms after a refresh, the window open
// after 500 of them, 471 to 542 ms.
if (!brio::Iwdg::arm(brio::IwdgConfig{.prescaler = brio::IwdgPrescaler::div32,
                                      .reload = 999, .window = 499})) {
    // as above
}
// a refresh every 700 ms is legal on every part; the first one too, 700 ms after arm()
```

**An early warning that logs and lets the reset come** (version 3; the lines
are an excerpt, `log_event` is the program's):

```cpp
extern "C" void IWDG_IRQHandler() {
    if (brio::Iwdg::isr()) {   // acknowledged, NOT refreshed
        log_event();           // the reset follows on time
    }
}
// setup, in main(): 8.2 s of rope at 32 kHz, the warning about half a second before the end
if (!brio::Iwdg::arm(brio::IwdgConfig{.prescaler = brio::IwdgPrescaler::div64,
                                      .reload = 0x0FFF, .early_wakeup = 0x0100})) {
    // as above
}
brio::Nvic::enable(brio::Iwdg::irq());
```

A handler that calls `Iwdg::refresh()` recovers instead, and the warning
comes again if the loop does not.

**Sleep.** Whether the counter runs in Stop and Standby is an option byte's
decision on ST's chips, which brio reads and does not write. On the CH32V203
and the CH32V303 nothing decides it: the counter stands still through a Stop
and runs through a Standby ([their page](../ch32vx03/watchdog.md)). Leave no update on its way
when entering a Stop: on the STM32F4 its bit then never falls (ES0206 2.8.1).

## The sequences, and why each wait is there

The three versions differ in what a program must wait for, and most of it was
found by measuring.

**`configure()` on version 1** waits for the prescaler to cross before it
writes the reload. RM0090 21.3 lists the two writes one after the other.
Right after the start the oscillator is still starting, and the start, the
prescaler and the reload all wait for its same first edges: with the two
written back to back, a reload of 0 was in force before the start's own count
began, and the reset came before the call could return.

**`configure()` on version 2** writes the two back to back, waits for both and
then writes the window, whose reload takes the new value. That reload lands
about three steps after the store, and the bit WVU falls two later, so a
reload value of 0, 1 or 2 resets the chip before `arm()` returns.

Neither version works a wait out from a prescaler: each waits for the update
bits alone, so re-timing a watchdog that runs is right from any prescaler to
any other. A refresh made after it lands with the next step of the counter,
and the step under way may still be one of the old prescaler.

**`configure()` on version 3** waits for the prescaler, the reload and the
early interrupt to cross, the last of them with a step of the counter, then
waits out the refresh that the write of EWCR starts by itself (RM0481 49.6),
and only then writes the window. Written at once, as RM0481 49.4.4 lists them,
the window's own reload did not leave the counter at the reload value. That
refresh lands when a step of the counter ends, and the step under way when the
prescaler crosses is finished at the old division ratio (RM0481 49.4.4, the
note on the new prescaler value). So the wait is for the slower of the old and
the new prescaler: from /1024 to /4 it is /1024's, 35 ms.

**A short reload is not safe there.** The wait for the old prescaler's step runs
with the new one already in force and the old reload in the counter. Going from
/1024 to /4 with a reload under about 300 (37 ms at /4) the watchdog can reset
the chip inside `configure()`: seen on the model, where 250 resets and 300 does
not. Take the new prescaler with a long reload, then call again with the short
one.

**`arm()` on version 3** waits before its closing refresh too, for the same
reason: a refresh sent while another is on its way is ignored (RM0481
49.4.4). The wait is `settle_refresh()`, 2 periods of the LSI and one step of
the counter at the slowest LSI the data sheet allows (RM0481 table 546).

**`force_reset()`** ends in a refresh that cannot be legal. Versions 2 and 3
close the window, WIN = 0; version 1 has none, and sets the shortest time-out
instead, /4 with a reload of 0. Version 2 waits for nothing between its
stores. Version 3 waits for the window to cross and for the reload its change
performs.

**`acknowledge()`** writes EWIC without the key, on purpose: the flag falls,
nothing else of the register takes the write, and the counter is not
refreshed, where RM0481 49.6 says that a write of EWCR refreshes it.

## What it costs

`refresh()` is one store. `isr()` is a load and a test, and `acknowledge()` a
load and a store more: 13 instructions in all on a Cortex-M33, as the
compiler leaves them.

The setup verbs take the watchdog's time and not the core's: `arm()` returned
1.66 ms after the call at /4 on the STM32G0B1RE, the oscillator's start
included. On version 3 it waits four times: for the early interrupt's update
and for the window's, each up to 6 periods and a step of the counter, and after
each a `settle_refresh()`, 205 us at /4, 341 us at /8, 35 ms at /1024. At the
slowest LSI that is up to 1.1 ms in all at /4 and up to 140 ms at /1024.
`configure()` makes the first three waits, and the step and the
`settle_refresh()` before it writes the window may be the old prescaler's: from
/1024 to /4 those two are up to 70 ms.

On a stopped watchdog `configure()` gives up after a bound. On versions 1 and 2
the family's table sets it: 355 ms on an STM32F446 at 180 MHz, 626 ms on an
STM32G0B1 at 64 MHz, both measured. The CH32 tables' bounds have not been
timed. On version 3 it is the longest crossing there can be, `Iwdg::sync_us`:
1030 periods of the slowest LSI, 35 ms. The STM32H5 counts that time in turns
of a loop at 250 MHz, so a slower core waits as many times longer.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/iwdg_v1_suite.hpp`, over `test/st/reboot.hpp`, which carries a letter
across the resets it causes. A letter is one group of verdicts, and on a board
one command key of the console. It is written against the block's description
and asks nothing of the core that runs it. **It passes on
the block's model and, for version 3, on an STM32H562.**

| Letter | What it judges |
|---|---|
| `a` | the registers as a reset leaves them, read by the driver as the default setting |
| `b` | the settings refused, with no register written and nothing started |
| `c` | the key: a write without it, after a refresh and after `lock()` lost; the update bit up in the next read; `configure()` on a stopped watchdog false, and what crossed all the same. On the CH32X035, whose watchdog has its clock before the start, the update bit is printed and not judged, and a store the key kept out is judged by the register, once an update would have crossed |
| `d` | the arithmetic: the dividers, the times, the legal extremes |
| `g` | the debugger's freeze bit, written where the family writes it |
| `t` | resets twice. The time-out of the reset setting; `arm()`, its setting in force, three refreshes that hold the reset off, the time-out after the last; the next boot outliving it |
| `f` | resets three times. `force_reset()` of a stopped watchdog and of one running at its slowest prescaler, after `arm()`'s own refresh has landed |
| `w` | resets twice, versions 2 and 3. Refreshes just inside the window's edge and near the end, the running watchdog re-timed to its slowest prescaler, each call answering true although version 3's updates then take tens of milliseconds, from there to /4 and then to /16, with a refresh inside the window at each of the last two, then a refresh just above the edge |
| `e` | resets three times, version 3. The early interrupt polled and acknowledged with the reset on time after it; then taken as an interrupt, once recovered from and once not |

`z`, the command that runs the letters, runs `a` to `g` and never starts the
watchdog. The others are run by name, each on its own; the board resets, and
the letter goes on by itself at the boot. Their first leg starts the watchdog
and touches nothing else: the time to that reset, 4096 steps of 4 periods, is
the chip's own LSI, which must lie in the data sheet's range, and the legs
after it are judged in periods of it. So the LSI is weighed by the watchdog
itself and no other instrument is needed. That leg needs the registers as a
reset leaves them, and letter `c` writes them: a letter that resets, asked for
after `z` with no reset in between, skips and says so. The reset it ends in
leaves them fresh for the next one, so on a board the letters that reset go
first and `z` last.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_iwdg_v1)
build-cmake/host/test_st_iwdg_v1
```

On a PC every letter runs, on the models of the three versions
(`brio/host/sim_iwdg_v1.hpp`), at several core speeds and at both ends of the
LSI's range, and the model reports each rule of the manual the driver breaks:
one is a failure. Beside the letters the program stages what no board can: an
oscillator that never comes, a refresh swept across the window's edge a
quarter of a step at a time, a running watchdog re-timed from every prescaler
to every other.

The suite's own strength was measured by breaking the driver on purpose: of 101
changes, each in a place a person gets wrong, it tells 100. The last one makes
no difference: a closing refresh in `arm()` when the window equals the reload,
just after the window's write has reloaded the counter.

On a board the suite is the application `test_st_iwdg_v1` of the family's
project. It wants no wire. After the flash `t`, `f`, `w` and `e` are asked for
one at a time, then `brio run <board> z` runs the letters that do not reset:

```bash
brio flash h562r test_st_iwdg_v1
brio run h562r t --app test_st_iwdg_v1 --expect="fail" --timeout 60
brio run h562r f --app test_st_iwdg_v1 --expect="fail" --timeout 60
brio run h562r w --app test_st_iwdg_v1 --expect="fail" --timeout 60
brio run h562r e --app test_st_iwdg_v1 --expect="fail" --timeout 60
brio run h562r z --app test_st_iwdg_v1
```

## Bench findings

Measured on the chips named, by each family's own suite over the same
sequences, and on the STM32H562RG by the suite above too. One sequence differs
from what was measured: `arm()` and `force_reset()` on the CH32V203 and the
CH32V303, where the ones measured waited for no crossing.

On ST's chips:

- **The reset stops the watchdog that caused it.** STM32F446RE, STM32F429ZI
  and STM32F469NI: the boot after it sat for three time-outs with nothing
  refreshing. STM32G0B1RE: 1500 ms, the time-out 940. STM32H562 (RG and VG):
  ONF 1 after `arm()`, 0 at the next boot, every run.
- **The update bit rises at the store.** The read right after a keyed write
  already sees it (STM32G0B1RE, STM32F446RE).
- **Version 3's updates, the watchdog running** (STM32H562RG, LSI 32341 Hz):
  PVU and RVU stood 181 to 185 us after a store, 6 periods, with /4 in force
  and with /1024. EWU stood 216 us at /4, and 7.2 ms with /1024 just set; WVU,
  its store 80 ms after that, 14.9 ms. So the two fell 95 ms apart, three steps
  of 1024 periods.
- **On a stopped watchdog it never falls**: RVU standing after 626 ms
  (STM32G0B1RE) and 355 ms (STM32F446RE), IWDG_RLR still 0x0FFF after a write
  of 0x0ABC. On the STM32H562 the prescaler and the reload cross with the LSI
  running, and WVU and EWU stand (IWDG_SR 0xC after 7.2 ms).
- **A refresh closes the registers**: a store into IWDG_PR after 0xAAAA raises
  no update bit (STM32G0B1RE, STM32F446RE).
- **A reload written right behind the prescaler can be in force before the
  start's own count** (STM32F446RE): with a reload of 0 the reset came 297 us
  after the start key, PVU and RVU still standing, in eight boots of eight
  that followed an earlier reset of the run; two boots straight after a flash
  did not show it. With the reload held until PVU had fallen, in 24 runs of 24
  the call returned before the reset. The LSI's own start took 116 to 122 us.
- **Not so on the STM32G0B1RE.** /4 with a reload of 7, the LSI off at the
  call: `arm()` answered true after 1664 to 1665 us (the prescaler and the
  reload across at about 930, the window at 1665) and the reset came at 3133
  to 3134 us, eight counts after the closing refresh landed, 12 runs of 12.
  With the reload written behind the prescaler or after PVU had fallen, with
  the LSI running or not, the reset followed the window's write.
- **When a reload lands on the STM32G0B1RE**, at /4, 123 us a count: WINR
  written at 930 us, WVU clear at 1665, and with a reload of R the reset at
  1417 + 123 R us for R from 0 to 6, the window's own reload; from 7 on, at
  3135 + 123 (R - 7) us, eight counts after the refresh's. So the window's
  reload lands three steps after its store and two before WVU falls, a refresh
  four after its key, and a reload of 0, 1 or 2 resets the chip inside
  `arm()`.
- **`force_reset()`.** STM32F446RE: 679 us after the call, the same in 22 runs.
  STM32G0B1RE: 683 to 684 us on a stopped watchdog, 31394 to 31411 us on one
  running at /256, four steps, 12 runs each; without the start key first, a
  stopped watchdog did nothing in two seconds. STM32H562RG: 882 us on a
  stopped watchdog, 67.7 ms on one running at /1024, 3 runs each.
- **The window, on the STM32G0B1RE.** /32, reload 999, window 499: three
  refreshes 700 ms apart taken; the running watchdog re-timed to /16 and a
  refresh 350 ms later taken, which the old timing would have made a reset;
  one 20 ms after that, far above the window, reset the chip 1473 to 1919 us
  after the key, 12 runs. The spread is one step of /16.
- **A window written right after EWCR does not leave the counter at the
  reload** (STM32H562RG): /4, reload 0x7FF, window 0x400, and a refresh 0x600
  steps after `arm()`, legal had the counter started from 0x7FF, reset the
  board 10 runs of 10. With the waits the driver makes, the same refresh was
  taken and one above the window reset the board 143 to 175 us later, ten runs
  of ten on the RG and on the VG.
- **A refresh sent too soon after a configuration is lost** (STM32H562, both):
  /8, reload 1200, early interrupt at 600, the refresh sent as soon as the
  window had crossed; the flag came 864.5 ms after `arm()` instead of 150, the
  counter having run from 0xFFF. With `settle_refresh()` before it, 148.7 ms
  (RG) and 150.5 (VG), every run.
- **The early interrupt and the time-out are the counter's** (STM32H562, /4,
  reload 0x7FF, early interrupt 0x400): the flag 128211 to 128225 us after
  `arm()` on the VG, whose LSI was 31982 Hz, and 126734 to 126743 on the RG,
  at 32355 Hz: the 0x400 steps and one more, the closing refresh on its way.
- **The acknowledgement needs no key and does not refresh** (STM32H562): the
  flag fell, no second one came, and the reset followed 128056 to 128068 us
  (VG) and 126582 to 126586 us (RG) after it, the 0x400 steps that were left.
- **Through a Stop** (STM32H562, the option byte IWDG_STOP at 1): the counter
  ran, the early interrupt did not end the Stop (ES0565 2.12.1) and the reset
  did ([../stm32h5/pwr.md](../stm32h5/pwr.md)).

On WCH's, the CH32V00x at 48 MHz and the CH32V203 and CH32V303 at 144:

- **The time-out is the oscillator's and the prescaler's.** /32 with a reload of
  999, the LSI measured just before by the auto-wakeup unit: 299 to 300 ms where
  299 were due at 106.8 kHz (CH32V006F8U6), 252 to 253 where 252 were due at
  126.5 kHz (CH32V003F4P6), 12 runs each. /32 with a reload of 249: 206 and
  207 ms (CH32V203C8T6), 199 ms in one session and 217 in another
  (CH32V303VCT6).
- **Every prescaler divides by 4 << code.** Each of the seven set for about 400
  ms: the LSI they imply was 38.5 to 38.7 kHz at /4 to /128 and 39.0 to 39.1 at
  /256 on the CH32V203C8T6, 36.79 to 36.83 at /4 to /64 and 37.00 at /128 and
  /256 on the CH32V303VCT6, the same in ten runs on each. The slowest reads
  fast because its first step, 6.6 ms long, may be short.
- **An update needs the oscillator and not the start** (CH32V203C8T6,
  CH32V303VCT6). With the LSI stopped, a keyed write of 0x123 left the reload at
  0xFFF and both update bits standing after 20000 polls. With the LSI started by
  the program and the watchdog stopped, the same write was read back and the bits
  were down.
- **An update crosses within five periods of the LSI**: PVU down 519 to 2391
  core cycles after the store on the CH32V006F8U6 and 412 to 2064 on the
  CH32V003F4P6, ten runs each, where five periods of the slowest LSI are 2721
  and 2453.
- **The registers stay open until another key** (CH32V203C8T6, CH32V303VCT6): a
  second store with no key of its own landed, and after a refresh the same store
  changed nothing.
- **The reset stops the watchdog**: the next boot found it off (CH32V006F8U6,
  CH32V003F4P6), and so did the boot after one that ended a Standby
  (CH32V203C8T6).
- **`force_reset()`** without the waits for the crossings: back in 0 ms on the
  CH32V203C8T6 and 3 ms on the CH32V303VCT6, every run, which is the LSI's own
  start; the reset setting would have taken 273 ms at the least.

## Not covered yet

Driver gaps, each with its reason:

- **The option bytes**: the hardware watchdog that starts at power-on, and
  whether the counter runs in Stop and Standby. brio reads them and does not
  write them: a wrong one can lock a board out.
- **A re-timing safe against an interrupt.** A refresh from an interrupt
  between `configure()`'s stores closes the registers, and the rest of the
  setting is lost; the call may still answer true. A program that refreshes
  from an interrupt re-times with that interrupt off.

Implemented, not bench-verified:

- **Versions 1 and 2, in this form.** Their chips' figures above are of the same
  sequences; the driver and the suite have run for them on the model alone.
- **32-bit accesses on a CH32.** The figures of WCH's chips were taken through
  16-bit ones. WCH's device headers declare the registers as 32 bits wide, and
  no manual forbids the access.
- **The CH32X035 whole**: no figure on this page is its own. Its counter's clock
  runs from the main oscillator and not from the watchdog's start, so an update
  should cross on a stopped watchdog; letter `c` tells.
- **The STM32G4 whole**: no figure on this page is its own. Letters `t`, `f`
  and `w` on the STM32G474CE would tell whether its block is the STM32G0's in
  time as it is in registers.
- **Whether a keyed write of EWCR refreshes** (RM0481 49.6), which the driver
  assumes and waits for: an acknowledgement made after the unlock key, timed
  to the reset, would show it.
