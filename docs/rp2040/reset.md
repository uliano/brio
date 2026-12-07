# Reset (RP2040)

This document is for a programmer who wants to know why an RP2040
program started, to restart it on purpose, or to have a failure leave
a trace the next boot can read. `Reset` reads the causes and causes a
reset; `ResetReporter` is the panic reporter that reboots the chip
instead of halting, so the kernel's panic record (the breadcrumb a
`panic()` writes into memory that every reset short of a power cycle
leaves as it was,
[design/kernel.md, "Failures: overflow and panic"](../design/kernel.md#10-failures-overflow-and-panic-kernelpanichpp))
is read at the next boot; and `fault_reset<P>()` is the body a
program gives its HardFault handler, so a fault leaves the same trace.

The smallest use, from "How to use it" below:

```cpp
const uint32_t causes = brio::Reset::causes();
const auto record = brio::take_panic_record<P>();     // once, at boot

extern "C" void isr_hardfault() { brio::fault_reset<P>(); }
brio::panic<P, brio::ResetReporter>(brio::PanicCode::assert_failed, 7);
```

Line by line: `causes()` reads the reset flags of two blocks as one
word of `ResetCause` bits; `take_panic_record<P>()` hands back the
record the previous life left for platform `P`, if there is one, and
consumes it; `isr_hardfault` is the HardFault handler under the
pico-sdk's name, bound to the body that records a `kernel_fault` -
unless a record already stands - and reboots; `panic()` records its
code and context, then executes a breakpoint, and `ResetReporter`, the
reporter it names, reboots the chip once that breakpoint returns. With
no debugger attached the breakpoint does not return: it raises a
HardFault, and the `fault_reset()` bound above keeps the panic's record
and reboots (`test_rp2040_platform` binds the two exactly so).

What decides correctness even there. The causes word is a history, not
the cause of this boot: the chip-level flags stand for the life of the
supply and the watchdog's reason stands until a chip-level reset, so a
program that wants to know what started this boot compares the word
with the one the previous life saw ("What the silicon does"). The chip
has no chip-wide software reset of its own: `Reset::software()`, the
program's reboot and what `ResetReporter` and `fault_reset()` call, is
the watchdog's trigger, and `Reset::core()` resets the calling core
alone - on a program with a kernel on each core the other core runs on
untouched ([multicore.md](multicore.md)). And the HardFault handler is
`fault_reset()`, never `panic()`: a panic ends in a breakpoint, which
with no debugger escalates to HardFault, and a breakpoint taken inside
HardFault locks the core up.

## Documents of record

The RP2040 datasheet (build 3184e62), 2.12
(chip-level reset), 2.13 (the power-on state machine), 2.4.2 (what
SYSRESETREQ resets), 4.7 (the watchdog's REASON and trigger), 2.8 (the
bootrom); the Cortex-M0+ AIRCR. The driver: `brio/rp2040/reset.hpp`
over `kernel/panic.hpp` and `rp2040/watchdog.hpp`. The reference
suites: `test_rp2040_platform`, letters a, g and i;
`test_rp2040_multicore` for the two-core facts (a suite's letter is one
command key of its console and the group of verdicts it runs).

## What the silicon does

Three kinds of reset, three signatures. A chip-level reset (power-on
or brown-out, the RUN pin, the rescue debug port) takes the power-on
state machine down and back up and sets its flag in
VREG_AND_CHIP_RESET.CHIP_RESET - HAD_POR, HAD_RUN, HAD_PSM_RESTART -
which then stands for the life of the supply. A watchdog reset (the
countdown or CTRL.TRIGGER) resets what the PSM's WDSEL selects and
names itself in WATCHDOG.REASON, the last event replacing the
previous. A CORE reset, SCB.AIRCR.SYSRESETREQ, "only resets the
Cortex-M0+ processor core" (2.4.2): the core that asked restarts
through the bootrom and the second stage, the other core keeps
running, the debug logic keeps what a probe left in it, and no mark
is left - no flag set, none cleared. So this chip has no chip-wide
software reset of its own, and a program's "reboot" is the
watchdog's trigger under the power-on state machine's selection:
both cores, every peripheral but the oscillators, REASON.FORCE as its
mark. The SRAM keeps its content through all of them (a fact the
datasheet does not promise; measured), the watchdog's scratch
registers through all but the chip-level one.

So the causes word is a history, not a cause, and "what caused THIS
boot" is a comparison with the word the previous life saw - which is
how the bench suite reads it, through a scratch register.

`Reset::boot_cause()` answers the one question a program usually has,
in [util/reset_cause.hpp](../../brio/util/reset_cause.hpp)'s vocabulary:
was this boot cold - did the supply go away - or warm? The rule is that
only a record proving a loss of supply, and proving that this boot
followed it, reads cold; anything else reads warm, because a wrong warm
reading costs a USB device's first attach a 100 ms wait, and a wrong
cold one skips the disconnect the host must see. The reading, in order:

| what stands at boot | answer | why (datasheet) |
|---|---|---|
| WATCHDOG.REASON.TIMER | `watchdog` (warm) | REASON is cleared only by a chip-level reset (2.13.1, the watchdog on rst_n_run; 4.7, "both bits are zero for the case of a hardware reset"), so a watchdog reboot came after the last one |
| WATCHDOG.REASON.FORCE | `software` (warm) | the same |
| CHIP_RESET.HAD_RUN | `pin` (warm) | the RUN pin (2.12.5) keeps the supply |
| CHIP_RESET.HAD_PSM_RESTART | `debugger` (warm) | the rescue debug port (2.12.6) keeps the supply |
| HAD_POR, the .noinit mark lost | `power_on` (cold) | a power-on or a brown-out (2.12.7), and nothing kept the SRAM since |
| HAD_POR, the mark whole | `other` (warm) | HAD_POR stands for the life of the supply: a reset that sets no flag (SYSRESETREQ, 2.4.2) came after it |
| no flag | `other` (warm) | nothing proves a loss of supply |

The record is read, and the mark written, at the image's start:
`Reset::read_boot_record()` sits in `.preinit_array`, which the crt
walks after `.data` and `.bss` and before the constructors and `main()`,
in every image that includes `rp2040/reset.hpp`, so the mark stands from
the first instant a reset could follow and `boot_cause()` gives the same
answer at any moment of the run. The decode is `rp2040_boot_cause()` in
`rp2040/boot_record.hpp`, which includes nothing of the chip and which
the host test `test/test_boot_cause` walks row by row and over every
record. The mark is two words in .noinit. A power-on that leaves them
holding the mark by chance reads warm (one boot in 2^64). What still
reads cold wrongly: a SYSRESETREQ after an image that left no mark (one
that does not include `rp2040/reset.hpp`, or one whose .noinit lies
elsewhere), the last chip-level reset having been a power-on. The USB
device closes that case for itself by reading the block: a controller
found out of reset at boot reads warm whatever the record says
([usb.md](usb.md), "The pull-up's drop instant").

## Types and verbs

- `ResetCause`: `power_on`, `run_pin`, `rescue`, `watchdog_timer`,
  `watchdog_force`, `all`.
- `Reset::causes()` (the history as one word, read-only, unchanged by
  reading), `Reset::boot_cause()` (this boot cold or warm, and why, as
  the image's start read it, kept for the run: the table above),
  `Reset::read_boot_record()` (the image's start calls it; a later call
  returns at once), `Rp2040BootRecord` and `rp2040_boot_cause()` (the
  record as plain values and its decode), `Reset::software()` (the chip's reboot: the watchdog's
  trigger, never returns), `Reset::core()` (SYSRESETREQ: this core
  alone, never returns - the verb for a program that means exactly
  that).
- `ResetReporter`: the panic Reporter that reboots the chip instead of
  spinning, so the breadcrumb is read at the next boot - from either
  core.
- `fault_reset<P>(context)`: the HardFault body an app binds to
  `isr_hardfault` - writes a kernel_fault breadcrumb unless one stands,
  then resets; not through panic(), whose BKPT would lock the core up
  inside HardFault.

## How to use it

```cpp
const uint32_t causes = brio::Reset::causes();
const auto record = brio::take_panic_record<P>();     // once, at boot

extern "C" void isr_hardfault() { brio::fault_reset<P>(); }
brio::panic<P, brio::ResetReporter>(brio::PanicCode::assert_failed, 7);
```

## Bench findings

All from `test_rp2040_platform` letter i, five legs on one board,
green on both:

- `Reset::core()` restarts the core through the bootrom with the
  causes word exactly as it was; the .noinit word survives.
- `Reset::software()` (the trigger) and a 100 ms time-out each set
  their own REASON bit and clear the other's; HAD_POR stands
  throughout; the .noinit word survives both.
- A panic through `ResetReporter` is read at the next boot with its
  code and context, and its reset reads REASON.FORCE; a HardFault
  (UDF) through `fault_reset()` leaves a kernel_fault breadcrumb with
  the context the app gave, the same mark.
- SYSRESETREQ IS ONE CORE'S (`test_rp2040_multicore`): a two-kernel
  program reset through it on core 0 came back to a core 1 still
  running its old life and deaf to a new launch - which is why the
  chip's reboot is the watchdog's, why `Core1::launch` resets core 1
  first, and why a probe's `reset run` on core 0 alone is not a
  reboot ([multicore.md](multicore.md)).
- A board reports HAD_POR alone from its power-on until its first
  watchdog event, through every reflash over the debug port: the
  probe's reset is not a chip-level one, and the flags stand.

## Not covered yet

Driver gaps, each with its reason:

- The RUN pin and the rescue debug port as causes: the pin needs a
  wire to ground (a letter with a hand on the desk), the rescue DP
  the git OpenOCD's RESCUE mode; both are one-line verdicts to add
  with the first suite that runs them.
- Brown-out detection (VREG_AND_CHIP_RESET.BOD): a supply to lower;
  the chapter of the regulator, when written.

Implemented but not bench-verified, each with what would measure it:

- `Reset::boot_cause()`'s reading of each row of its table: a letter
  that prints it across a power cycle of the board (cold), a
  `software()` reboot and a watchdog time-out (warm), and a `core()`
  reset after a first boot that asked (`other`).
