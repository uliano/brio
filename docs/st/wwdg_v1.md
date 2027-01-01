# The window watchdog, versions 1 and 2 of ST's block

This page is for a programmer who wants the chip reset when a loop comes
round too late or too early. The system window watchdog (WWDG) is a seven-bit
counter that the bus clock counts down: the program must refresh it before it
runs out, and not before it has fallen to a value the program sets, the
window. One counter step before the end it can raise an interrupt, for a last
word or a recovery. It stops when the bus clock stops; the watchdog that does
not is the independent one ([iwdg_v1.md](iwdg_v1.md)).

One driver, `brio/st/wwdg_v1.hpp`, serves the two versions of the block
([README.md](README.md) says what a version is and how its description is
proven):

| Version | Carried by | Prescaler | Manual |
|---|---|---|---|
| 1 | STM32F4; CH32V003, CH32V006, CH32V203, CH32V303, CH32X035 | two bits, /1 to /8 | RM0090 chapter 22; WCH's, below |
| 2 | STM32G0, STM32G4, STM32H5 | three bits, /1 to /128, at another place of the register | RM0444 chapter 29, RM0440 chapter 36, RM0481 chapter 50 |

All else is the same, register for register and rule for rule, but for one
habit of WCH's silicon: its counter stands still until the watchdog is started
("What the silicon does"). Section numbers
without a document on this page are RM0444's.

What a chip decides around the block - the bus clock and its gate, the
debugger's freeze bit, what its option bytes do - is on the family's page:
[the STM32F4's](../stm32f4/reset.md), [the STM32G0's](../stm32g0/reset.md),
[the STM32G4's](../stm32g4/reset.md), [the STM32H5's](../stm32h5/reset.md),
[the CH32V00x's](../ch32v00x/platform.md), [the CH32V203's and
CH32V303's](../ch32vx03/watchdog.md), [the
CH32X035's](../ch32x035/watchdog.md).

A program includes its family's `reset.hpp` - `watchdog.hpp` on the CH32V203,
the CH32V303 and the CH32X035 - and writes the names that header gives: `Wwdg` the watchdog, `WwdgConfig` a setting, `WwdgPrescaler` its
divider. They are this driver's `WwdgV1` over the family's table of facts, and
a program names neither the class nor the table.

The smallest use, a window and its refresh (an excerpt from `main()`, after
the family's clock task has run):

```cpp
#include "stm32h5/reset.hpp"   // or the family's own

// Checked at compile time, so it cannot be refused at run time.
(void)brio::Wwdg::configure<brio::WwdgConfig{
    .prescaler = brio::WwdgPrescaler::div128, .window = 0x5F}>();
brio::Wwdg::start(0x7F);
for (;;) {
    // ... the work: one turn of this loop shorter than 67 ms (below) ...
    if (brio::Wwdg::in_window()) {
        brio::Wwdg::refresh();   // legal now
    }
}
```

The timing: a counter step at /128 is 4096 x 128 bus cycles, 2.1 ms at the
STM32H5's 250 MHz. The window opens 32 steps after a refresh, when the counter
has come down from 0x7F to 0x5F, and the reset comes 32 steps later, at the
step from 0x40 to 0x3F: a refresh is legal from 67 to 134 ms after the last
one. The loop refreshes only inside the window, so never early; it must come
round once inside it, so a turn longer than the window's 67 ms lets the reset
through. At the 64 MHz of an STM32G0 every time is 3.9 times as long. (The
version 1 chips have no /128: `div8` is their slowest.)

What decides correctness even there:

- **`configure()` and `start()` open the block's clock gate** where they find it
  closed, as every reset leaves it. The other verbs do not: through a closed
  gate the registers do not read as what they hold and a store is lost, with
  nothing to tell it. So `bus_clock(true)` is for a program that reads the
  registers, or asks for `force_reset()`, before either.
- **`bus_clock(false)` suspends a started watchdog** on the STM32F4 and the CH32
  chips: the counter stands until the gate is open again, by `bus_clock(true)`,
  `configure()` or `start()`. On the STM32G0, the STM32G4 and the STM32H5 only a
  system reset closes the gate and the call changes nothing: once configured,
  the block is clocked until then. RM0444 5.4.15 and RM0440 7.4.17 say so;
  RM0481 11.8.29 says "set and reset by software" of the STM32H5's bit, and the
  STM32H562RG keeps it at 1.
- **The times are the bus clock's.** `wwdg_timeout_us(pclk_hz, prescaler,
  counter)` gives them at a stated rate, the APB's that carries the watchdog
  and not the core's. A program that changes the rate changes the time-out and
  the window with it, and the driver does not follow.
- **`start()` is one-way.** Only a reset stops the watchdog, and the reset
  does stop it. On a CH32 a reset of the block alone does too, and there
  `reset_block()` makes one.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0444 Rev 6, chapter 29 (STM32G0) | version 2; the section numbers of this page |
| RM0440 Rev 9, chapter 36 (STM32G4), RM0481 Rev 5, chapter 50 (STM32H5) | the same rules |
| RM0090 Rev 22, chapter 22 (STM32F4) | version 1 |
| ES0206 Rev 24, ES0548 Rev 3, ES0565 Rev 9 | no item on the watchdog itself; ES0565 2.2.16 is about clearing the option bit WWDG_SW, which no brio program does |
| CH32V003RM V1.9 and CH32V00XRM V1.5, chapter 5; CH32FV2x_V3xRM V2.3, chapter 8; CH32X035RM V1.8, chapter 6 | version 1 as WCH's chips carry it |

RM0090 22.4's worked example disagrees with its own formula: it prints 21.85
ms where 4096 x 8 x 64 cycles of 24 MHz are 87.38. Its table 109, the formula
and the measurements agree against it, and the driver follows them.

**WCH's chapters describe version 1 register for register**, under other names:
WWDG_CTLR for WWDG_CR, CFGR for CFR, STATR for SR. Fields, positions and reset
values are the same, and WCH's device headers declare the same places
(`test/wch_registers/compare.py`), 32 bits wide as the driver reaches them.

Driver: `brio/st/wwdg_v1.hpp`, over the register descriptions
`brio/st/regs/wwdg_v1.hpp` and `wwdg_v2.hpp`; the names in each family's
`reset.hpp`. Test suite: `test/st/wwdg_v1_suite.hpp` ("The suite" below).

## What the silicon does

**Seven bits, whose top one is the life line.** The counter steps every 4096 x
2^WDGTB cycles of the bus clock, and the reset comes when its top bit T6
falls, at the step from 0x40 to 0x3F (29.3.4). A store that writes T6 clear
into a started watchdog is a reset at once, so `refresh()` and `start()` set
it whatever value they are given, and `force_reset()` is that store made on
purpose.

**A refresh is legal while the counter is at or below the window and above
0x3F** (29.3.3). A window of 0x7F, what the register holds after a reset, is
no window; one below 0x40 leaves no legal instant and is refused.

**The activation bit and the interrupt's enable are set by software and
cleared by a reset alone** (29.5.1, 29.5.2). A setting without the early
interrupt does not switch one off.

**The counter runs with the watchdog not started** (29.3.3), and the early
flag EWIF rises at 0x40 with the interrupt not enabled (29.5.3). So a program
can try its timing on a watchdog that cannot bite. The interrupt cannot be
tried: the flag rises and no request is made until the watchdog is started.

**Not on a CH32.** WCH's chapters say the same in their own words, and the
silicon does not do it: until the watchdog is started the counter holds what
was last written to it and the flag never rises. Measured on the CH32V003, the
CH32V006, the CH32V203 and the CH32V303, and taken to be so on the CH32X035.
`Wwdg::counts_unstarted` says which chip a program is on.

**The first step after a write is short.** Neither divider starts afresh when
the counter is written ("the unknown status of the prescaler when writing to
the WWDG_CR register", 29.3.3), so a time of n steps from a refresh is
anything from n - 1 to n.

**The flag is cleared by writing 0 to it**; a 1 changes nothing (29.5.3).

## Types and verbs

- `WwdgPrescaler` - `div1` to `div8` on version 1, to `div128` on version 2.
  `wwdg_step_cycles(p)` is the length of a step in bus cycles.
- `wwdg_timeout_us(pclk_hz, p, t)` - from a counter value to the reset; the
  early interrupt is one step sooner. 0 for a counter with no step left, and
  for a rate that is not a whole number of megahertz.
- `WwdgConfig` - `prescaler`, `window`, `early_wakeup`. The defaults are what
  the register holds after a reset. `wwdg_config_valid(cfg)` is the rule
  `configure()` applies.
- `Wwdg`:
  - `bus_clock(on)`, `bus_clock()` - the gate. Closing it does nothing on the
    STM32G0, the STM32G4 and the STM32H5.
  - `configure(cfg)` - the gate opened where it is closed, and one store; false,
    and nothing touched, for a setting that cannot be served. `configure<cfg>()`
    refuses it at compile time.
  - `start(t = 0x7F)` - the gate opened where it is closed, and one store.
  - `refresh(t = 0x7F)`, `force_reset()` - one store each, and no gate opened.
  - `in_window()` - whether a refresh made now is legal.
  - `reset_block()` - the block's own reset line, on the CH32 chips: the
    registers at their reset values, and a started watchdog stopped.
  - `counts_unstarted` - whether the counter runs before the start.
  - `enabled()`, `counter()`, `prescaler()`, `window()`,
    `early_wakeup_enabled()`, `cr()`, `cfr()` - what the registers say.
  - `flag()`, `clear_flag()`, `isr()`, `irq()` - the early interrupt.
    `isr()` is the body the program binds to `WWDG_IRQHandler`, or to the
    vector `wwdg_handler` on a CH32: it reports the
    flag and clears it, and does not refresh.
  - `debug_freeze()`, `debug_frozen()` - whether the counter stops while a
    debugger halts the core; `debug_freeze(bool)` writes the bit, where the
    family does not leave it to the debugger.

Contexts: `bus_clock()`, `configure()` and `start()` are setup's, in `main()`:
the gate is a bit of a register other drivers share. The rest may be called from anywhere, an interrupt included, and the caller times the
refresh. Nothing here waits or masks interrupts.

## How to use it

**The early interrupt as a recovery** (29.4), where a late loop is worth one
more turn:

```cpp
extern "C" void WWDG_IRQHandler() {
    if (brio::Wwdg::isr()) {
        // the counter is at 0x40: one step to save what matters, or to go on
        brio::Wwdg::refresh();
    }
}
// setup, in main()
(void)brio::Wwdg::configure<brio::WwdgConfig{
    .prescaler = brio::WwdgPrescaler::div8, .early_wakeup = true}>();
brio::Wwdg::clear_flag();                 // the counter ran before the start, and may have raised it
brio::Nvic::enable(brio::Wwdg::irq());
brio::Wwdg::start();
```

A handler that refreshes every time hides a loop that has stopped: count the
recoveries, and let the reset come after a few. Without the refresh the
handler has one step for its last word, 4096 x 8 bus cycles here.

**A window needs the right prescaler.** A refresh is legal for (window - 0x3F)
steps, and the loop's slowest turn must fit in them:
`wwdg_timeout_us(pclk_hz, p, window)` is that width.

## What it costs

`refresh()` and `force_reset()` are one store each, `start()` the same after a
load and a test of the clock gate, and `isr()` a
load, a test and a store: 7 instructions in all on a Cortex-M33 and a
Cortex-M4, 10 on a Cortex-M0+, as the compiler leaves them. A counter value
known when the program is compiled costs nothing; one computed at run time
costs an AND and an OR, for the bits that must not reach the activation bit
and the one that must be set.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/wwdg_v1_suite.hpp`, over `test/st/reboot.hpp`, which carries a letter
across the resets it causes. A letter is one group of verdicts, and on a board
one command key of the console. **It passes on the block's
model and, for version 2, on an STM32H562.**

| Letter | What it judges |
|---|---|
| `a` | the clock gate, opened, and then closed where the chip's table says that software can and seen to stay open where it says not; the registers as a reset leaves them |
| `b` | every prescaler with three windows, written and read back; the closed gate opened by `configure()` and left closed by a refused setting, where software can close it; what is refused, with nothing written |
| `c` | the arithmetic, against the manuals' own examples and tables |
| `d` | the counter, not started: loaded by a refresh, its top bit set, 32 steps timed at /1, at /8 and at the version's slowest prescaler. Where the counter stands until the start, that it stands, and then the same times on a watchdog started through its closed gate |
| `e` | the early flag at 0x40; `in_window()` asked all the way down; the flag cleared by a 0 and not by a 1; `isr()` |
| `g` | the early interrupt enabled on a watchdog not started: no request, and no way to switch it off |
| `h` | the debugger's freeze bit, written where the family writes it |
| `t` | resets twice. Three early interrupts recovered from and the fourth left alone, each timed; a start six steps from the end, its gate closed before it where software can |
| `w` | resets once. Refreshes at the window's edge and near the end, then one a step above the edge |
| `f` | resets once. `force_reset()` |

On a chip whose counter stands until the start (`counts_unstarted` false),
letters `d` and `e` start the watchdog, refresh it in time and stop it through
the block's reset line, and print what they gathered after that. Letter `g`
asks that the flag stay down there.

`z` runs `a` to `h` and never leaves the watchdog started. `t`, `w` and `f` are run by
name, each on its own: the board resets, and the letter goes on by itself at
the boot. The times are judged in steps of the bus clock.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_wwdg_v1)
build-cmake/host/test_st_wwdg_v1
```

On a PC every letter runs, on the models of the two versions
(`brio/host/sim_wwdg_v1.hpp`), at several core speeds, with the dividers found
at several phases, and the bus at the core's clock and at a quarter of it. The
model reports an access through the closed gate and each rule of the manual
the driver breaks: one is a failure. The suite's own strength was measured by
breaking the driver on purpose: of 66 changes, each in a place a person gets
wrong, it tells 65. The last one, what a table that says nothing about the
counter before the start means, is held by the STM32G0's unit
(`test/family_stm32g0/reset.cpp`).

On a board the suite is the application `test_st_wwdg_v1` of the family's
project. It wants no wire:

```bash
brio flash h562r test_st_wwdg_v1
brio run h562r z --app test_st_wwdg_v1
brio run h562r t --app test_st_wwdg_v1 --expect="fail" --timeout 60
```

## Bench findings

Measured on the chips named, by each family's own suite over the same stores.
The bus clock was 250 MHz on the STM32H562, 64 on the STM32G0B1RE, 45 on
the STM32F446RE, 48 on the CH32V00x and 72 on the CH32V203 and CH32V303.

On ST's chips:

- **The counter runs with the watchdog not started, one step every 4096 x
  2^WDGTB bus cycles.** STM32H562: 32 steps at /1 in 131065 to 131071 cycles,
  131072 due. STM32F446RE: 37 steps at /8 in 26851 us, 26943 due. STM32G0B1RE:
  0x7F to 0x77 in 4 ms at /8.
- **The early flag rises at 0x40, 62 to 63 steps after a refresh to 0x7F.**
  STM32G0B1RE: 32128 us at /8 and 258048 us at /64, steps of 512 and 4096 us.
  STM32F446RE: 5825 us at /1 and 45875 us at /8, against 5734 and 45875 for 63
  steps.
- **On the STM32H562 the refresh after a change from /1 to /8 does start the
  division afresh**: the flag 2064390 to 2064402 cycles after it, 63 steps
  being 2064384, every run. After a change from /8 to /1 it does not: the first
  step came one step later (4109 cycles) in 3 runs of 30 and 122 to 128 steps
  later in the other 27, as if the second divider went on to its last wrap.
  RM0481 gives no bound for it. A program that shortens the prescaler refreshes
  once the counter has stepped.
- **The time-out, armed** (STM32H562, /128): the early interrupt 132120 us
  after `start()` with the counter at 0x40, the reset at 134217 us: 63 and 64
  steps to the microsecond, every run.
- **The interrupt needs the watchdog started.** Enabled in the block and in the
  interrupt controller, with the watchdog not started, it did not come in 250
  ms with the flag up (STM32G0B1RE, STM32F446RE).
- **The early interrupt recovers** (STM32G0B1RE, /8): a handler that refreshed
  kept the board running through five warnings, the counter at 0x40 in each,
  and the sixth, left alone, ended in the reset, 12 runs of 12.
- **A refresh above the window resets the chip**, and **`force_reset()` does so
  at once**: the loop after its store never wrote a time (STM32G0B1RE, 12 runs
  of 12; STM32F446RE; STM32H562).
- **The flag**: a 1 written to it leaves it, a 0 clears it (STM32G0B1RE,
  STM32F446RE).
- **The reset stops the watchdog**: WDGA is clear at the next boot (STM32G0B1RE,
  STM32F446RE), and the clock gate closed (STM32F446RE).
- **The gate once open stays open on the STM32H562RG**: RCC_APB1LENR.WWDGEN reads
  back 1 after a store of 0, and 0 after a reset.
- **Through the closed gate** WWDG_CR reads 0x7F, its reset value, on the
  STM32H562 and 0 on the STM32G0B1RE.

On WCH's:

- **The counter stands still until the start.** 0x7F for 100 ms at /8, and the
  flag never up (CH32V006F8U6, CH32V003F4P6); 0x7F for 20 ms at /1, 357 steps of
  its clock (CH32V203C8T6, CH32V303CBT6, CH32V303VCT6). Started, it left 0x7F and
  was at 0x77 half a millisecond later.
- **A step is 4096 x 2^WDGTB bus cycles.** CH32V203C8T6 and CH32V303CBT6, 0x7F to
  0x50: 2627 to 2628 us at /1 (2673 for 47 whole steps, 2617 for 46), 5346 and
  5347 at /2 (5347), 10694 at /4 (10695), 21389 at /8 (21390).
- **The early interrupt comes 63 steps after a refresh to 0x7F**: 2064546 cycles
  at /8 where 2064384 are due (CH32V00x), 28671 us where 28672
  are (CH32V203C8T6, CH32V303CBT6).
- **The time-out** at /8: 44 ms where 43.7 are due (CH32V00x), 29 ms where 29.1
  are (CH32V203C8T6, CH32V303CBT6), the same with the early interrupt taken and
  not answered, its handler having run once.
- **The early interrupt recovers**: six warnings in 300 ms at /8, each refreshed
  by the handler, and no reset (CH32V00x).
- **A refresh above the window**, and **`force_reset()`**, reset the chip within
  the first millisecond, WWDGRSTF alone (CH32V00x for the first, CH32V203C8T6 and
  CH32V303 for both).
- **The flag cannot be set by software** (CH32V006F8U6, CH32V003F4P6).
- **The block's reset line stops a started watchdog**: the registers at their
  reset values, WDGA and EWI clear, and the board running on (CH32V00x,
  CH32V203C8T6, CH32V303).
- **Through the closed gate** CTLR and CFGR read 0x7F and a store is lost
  (CH32V203C8T6, CH32V303CBT6).

## Not covered yet

Driver gaps, each with its reason:

- **The hardware watchdog** that an option bit (WWDG_SW) starts at every
  reset, on the families that have it: brio reads the option bytes and does
  not write them, and ES0565 2.2.16 advises against it on the STM32H5.
- **A bus clock that changes.** The driver keeps no rate, so it neither
  follows a `DynamicClock` nor refuses its switches: the program sets the
  watchdog again for the new rate.

Implemented, not bench-verified:

- **Version 1, and version 2 on the STM32G0, in this form**: the driver and the
  suite have run for them on the model alone.
- **32-bit accesses on a CH32.** The figures of WCH's chips were taken through
  16-bit ones. WCH's device headers declare the registers as 32 bits wide, and
  no manual forbids the access.
- **The CH32X035 whole**: no figure on this page is its own, and that its counter
  stands until the start is taken from its relatives. Letter `d` tells.
- **The STM32G4 whole**: no figure on this page is its own. The suite on the
  STM32G474CE would give them.
