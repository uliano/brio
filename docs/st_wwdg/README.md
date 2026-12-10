# IP stratum: ST's system window watchdog (`st_wwdg/`)

This page is for a programmer who uses the window watchdog on the
STM32G0 or the STM32H5 and wants to know what the driver under it does,
for whoever changes that driver, and for whoever brings up another ST
chip that carries the same block. It is both the stratum's operational
page and the document of its one header, `brio/st_wwdg/wwdg.hpp`. A
stratum is a directory of `brio/` that is one architectural layer; this
one is an IP stratum, named for a peripheral design that a vendor puts
in several of its chips (an "IP block") rather than for a chip, and
written once for every family that carries it.

The window watchdog resets the chip when the program stops refreshing a
seven-bit down-counter on time - too late, as any watchdog does, or too
early, which is what the window adds - and can raise an interrupt one
counter step before the end. An application never names this stratum.
It writes `brio::Wwdg`, kept in the family's own `reset.hpp`, and the
family supplies the chip's facts through a traits type - a struct of
types and static functions the template reads, so that it knows the
chip without including any of its headers:

| Who | Traits type | Where | The public name |
|-----|-------------|-------|-----------------|
| the STM32G0 | `Stm32g0Wwdg` | `brio/stm32g0/reset.hpp` | `Wwdg`, an alias of `StWwdg<Stm32g0Wwdg>` |
| the STM32H5 | `Stm32h5Wwdg` | `brio/stm32h5/reset.hpp` | `Wwdg`, an alias of `StWwdg<Stm32h5Wwdg>` |
| the host suite | `SimStWwdg` | `brio/host/sim_st_wwdg.hpp` | none: the suite names the template itself |

The smallest use, a watchdog with a window and its refresh (an excerpt
from `main()`: it assumes the family's clock task has run, so the bus
clock is the STM32H5's 250 MHz or the STM32G0's 64 MHz):

```cpp
#include "stm32h5/reset.hpp"   // or "stm32g0/reset.hpp"

brio::Wwdg::bus_clock(true);
// Checked at compile time, so it cannot be refused at run time.
(void)brio::Wwdg::configure<brio::WwdgConfig{
    .prescaler = brio::WwdgPrescaler::div128, .window = 0x5F}>();
brio::Wwdg::start(0x7F);
for (;;) {
    // ... the work: one turn of this loop shorter than 67 ms (below) ...
    if (brio::Wwdg::counter() <= 0x5F) {
        brio::Wwdg::refresh();   // inside the window: legal
    }
}
```

The timing, from the formula below: one counter step at /128 is 4096 x
128 bus cycles, 2.1 ms at 250 MHz (8.2 ms at 64 MHz). The window opens
32 steps after a refresh, when the counter has come down from 0x7F to
0x5F, and the reset comes 32 steps later, at the step from 0x40 to 0x3F:
a refresh is legal from 67 ms to 134 ms after the last one on the
STM32H5 (262 ms to 524 ms on the STM32G0). The loop tests the counter
and refreshes only inside the window, so it never refreshes early; it
must come round at least once inside the window, so a turn longer than
the window's width - 67 ms on the STM32H5, 262 ms on the STM32G0 -
lets the reset through.

What decides correctness: the counter counts the bus clock (PCLK)
through a fixed /4096 and the programmable /2^WDGTB, so the time-out
and the window are functions of the clock task's rate -
`wwdg_timeout_us(pclk_hz, prescaler, counter)` gives them - and a
refresh is legal only while the counter is at or below the window and
above 0x3F. `start()` is one-way until the next reset.

## What the stratum is

A directory under `brio/` named for a peripheral design: ST's WWDG, three
registers (CR, CFR, SR) that ST puts, bit for bit, in the STM32G0 and
the STM32H5 (not in the STM32F4, below). It sits where a core stratum
sits in the order of the strata - above `util/`, which it may include,
and below the families, which include it
([../design/overview.md](../design/overview.md), "A core stratum sits
between util/ and the families that share a core") - although it
includes nothing of brio at all (below), and holds the whole
of the block's chapter: the vocabulary (`WwdgPrescaler`, `WwdgConfig`,
`wwdg_config_valid()`, `wwdg_step_cycles()`, `wwdg_timeout_us()`), the
register bits (`WwdgBits`) and the resource `StWwdg<Chip>`. It was
factored at the second family whose register description is identical,
every STM32G0 image byte-identical before and after.

## Documents of record

| Document | Revision | Chapters used |
|----------|----------|---------------|
| RM0444, STM32G0x1 reference manual | Rev 6 | ch. 29 WWDG (29.2 features, 29.3 functional description, 29.4 interrupts, 29.5 registers) |
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 6 | ch. 50 WWDG (50.2, 50.3 table 551, 50.4, 50.5, 50.6) |
| ES0548, STM32G0B1 errata | Rev 3 | no WWDG item |
| ES0565, STM32H562/563/573 errata | Rev 9, revision X | no WWDG item; 2.2.16 concerns clearing the WWDG_SW option bit, which no brio program does |

Where the header cites two sections, the first is RM0444's and the
second RM0481's.

### The comparison the factoring rests on

The two chapters and the two device headers (`stm32g0b1xx.h` and
`stm32h562xx.h`) were compared:

- **The register map: identical.** `WWDG_TypeDef` is CR, CFR, SR at
  0x0, 0x4, 0x8 in both headers, and the twelve bit definitions (WDGA,
  T[6:0], W[6:0], WDGTB[2:0] at bits 13:11, EWI at bit 9, EWIF) are the
  same macros with the same values; the two headers list them in a
  different order.
- **The rules: identical in the two chapters.** The counter free-runs
  whether or not WDGA is set (29.3.3 / 50.4.4), EWIF rises at 0x40
  whether or not EWI is set (29.5.3 / 50.6.3), WDGA and EWI are set by
  software and cleared only by a reset (29.5.1-2 / 50.6.1-2), the
  refresh is legal at or below W and above 0x3F, writing WDGA with T6
  clear resets at once (the note in 29.3.3 / 50.4.4, which
  `force_reset()` uses), and the time-out formula and its worked example
  are the same.
- **What differs is the family's**: the bus clock gate
  (RCC_APBENR1.WWDGEN on the G0, RCC_APB1LENR.WWDGEN on the H5), the
  interrupt line (WWDG_IRQn, position 0 of both vector tables), the
  debug freeze bit (DBG_APB_FZ1.DBG_WWDG_STOP behind RCC_APBENR1.DBGEN
  on the G0, DBGMCU_APB1LFZR.DBG_WWDG_STOP on the H5), and the rate of
  the bus clock it counts.
- **Two behaviours measured differently on the bench chips**, neither
  of which the driver depends on: read through the closed gate, WWDG_CR
  answers 0x7F (its reset value) on the STM32H562 and 0 on the
  STM32G0B1RE; and a write to WWDG_CR restarts the prescaler on the
  STM32H562 after a change of timebase from /1 to /8 - the early flag 63
  steps after a refresh, exactly, every run - but not after one from /8
  to /1, where the first step came up to 128 steps of /1 after the
  refresh, while on the STM32G0B1RE the flag lands 62 to 63 steps after,
  the prescaler's phase at the write unknown as RM0444 29.3.3 says
  ([../stm32h5/reset.md](../stm32h5/reset.md),
  [../stm32g0/reset.md](../stm32g0/reset.md)).

## What a family owes: the `StWwdgChip` concept

| Member | What it is |
|--------|------------|
| `Regs` | the register block type of the family's device header (`WWDG_TypeDef`) |
| `Irq` | what the family's interrupt controller calls a line |
| `regs()` | the block, at the family's base address |
| `irq()` | the early interrupt's line |
| `bus_clock(bool)`, `bus_clock()` | the gate, opened or closed, read back |
| `debug_freeze(bool)`, `debug_freeze()` | the family's debug unit's freeze bit for this block |

## The include contract

`st_wwdg/wwdg.hpp` includes `<stdint.h>` and `<concepts>` and nothing of
brio, a vendor or a family; a family's `reset.hpp` includes it after its
device header (the order is free: the file includes nothing the device
header defines) and supplies the traits.

## What the silicon does

Five facts shape the header (its opening comment states each with its
sections): the counter counts PCLK through /4096 and /2^WDGTB and the
reset comes when T6 falls, at the step from 0x40 to 0x3F; the block has
a bus clock gate, clear at reset on both families; WDGA and EWI are
one-way until a reset;
the counter free-runs and EWIF rises with WDGA clear, so the whole
timing path is measurable on a disarmed block, and only the interrupt
needs the watchdog armed; a window below 0x40 can never be served and
is refused (`force_reset()` is the deliberate spelling, WDGA with T6
clear).

## Types and verbs

- `WwdgPrescaler` (`div1`..`div128`), `wwdg_step_cycles(p)`,
  `wwdg_timeout_us(pclk_hz, p, t)` - the formula in 32-bit arithmetic,
  zero for a counter at or below 0x3F and for a rate below 1 MHz or not
  a whole number of megahertz (refused rather than answered wrongly).
- `WwdgConfig {prescaler, window, early_wakeup}` and
  `wwdg_config_valid()`.
- `StWwdg<Chip>`: `bus_clock()`, `irq()`, `cr()`, `cfr()`, `enabled()`,
  `counter()`, `prescaler()`, `window()`, `early_wakeup_enabled()`,
  `configure(cfg)` and its compile-time twin `configure<cfg>()`,
  `refresh(counter)` (T6 always forced), `start(counter)`,
  `force_reset()`, `flag()`, `clear_flag()` (the flag is rc_w0 - read,
  and cleared by writing 0, a written 1 changing nothing),
  `isr()` (the body the program binds to WWDG_IRQHandler: it reports and
  clears the flag and does not refresh), `debug_freeze()`.

Contexts: `bus_clock()` and `configure()` are called from setup in
`main()` (each touches a register another writer could reorder);
`refresh()`, `start()` and `force_reset()` are single stores, legal
from any context - `main()`, an active object's handler (an active
object being a brio task the kernel serves one event at a time) or an
interrupt handler; nothing waits, spins or masks interrupts.

## The proof that it knows no chip

`brio/host/sim_st_wwdg.hpp` is a third realization with no silicon under
it: the three registers in RAM at the IP's offsets, the gate and the
freeze bit as booleans. The host suite `test_st_wwdg` judges the words
each verb stores: CFR's encoding and the refusal that writes nothing,
T6 forced on every refresh and never WDGA, WDGA on `start()`, WDGA with
T6 clear on `force_reset()`, the flag cleared by a zero and reported by
`isr()`, and the formula against both manuals' worked example. It does
not model time: the counter is a word the test writes.

## What it costs

`refresh()`, `start()` and `force_reset()` are one store each; `isr()`
is a load, a test and a store; `configure()` one store after the
predicate. The figures of the time-out and the early interrupt are each
family's, measured against its own clock:
[../stm32g0/reset.md](../stm32g0/reset.md) and
[../stm32h5/reset.md](../stm32h5/reset.md).

## Bench findings

Each family's page has its own: the STM32G0's (`test_stm32_platform`)
and the STM32H5's (`test_stm32h5_reset`: letter `c` times the block
with WDGA clear, letter `i` makes the real resets). Both families
measured the counter stepping every 4096 x 2^WDGTB bus cycles with WDGA
clear, EWIF at 0x40 with WDGA clear, a refresh above the window and a
time-out each ending in a window watchdog reset, and `force_reset()`
resetting at once. The STM32G0 also measured that with WDGA clear the
interrupt is not raised (its letter enables it); the STM32H5's letter
`c` never enables the interrupt and does not judge that.

## Not covered yet

Driver gaps, each with its reason:

- **The hardware watchdog option** (WWDG_SW cleared: the watchdog runs
  from reset): an option byte, read-only by the families' rule; ES0565
  2.2.16 advises against it on the STM32H5.
- **A third family**: the STM32F4's WWDG has a two-bit WDGTB at another
  position and stays in its own stratum (`brio/stm32f4/reset.hpp`).
