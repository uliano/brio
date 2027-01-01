# Reset and the two watchdogs - why the program is running, and how to end it (STM32H5)

This page is for a programmer who needs to know why the chip last
reset, wants a watchdog to reset it when the program stops making
progress, or wants a crash to leave a note the next boot can read. The
driver is `brio/stm32h5/reset.hpp`: the RCC's reset flags (`Reset`,
`ResetFlag`), the names of the two watchdogs (`Iwdg`, on the low-speed
internal oscillator, and `Wwdg`, on the bus clock), the core's configurable
fault switches (`Faults`), and the two ways out that carry a panic or a
fault across a reset (`ResetReporter`, `hard_fault_reset<P>()`).
`Reset::boot_cause()` answers in the vocabulary every family shares
(`util/reset_cause.hpp`) whether this boot followed a loss of the supply,
which is what the USB device asks to decide whether its first attach
waits ([usb.md](usb.md)).

The watchdogs are blocks ST puts in several families, and their drivers are
written once for all of them: how to use them, what they promise and what the
blocks do are in [../st/iwdg_v1.md](../st/iwdg_v1.md) (version 3 here, with a
window, an early interrupt and a running flag) and
[../st/wwdg_v1.md](../st/wwdg_v1.md) (version 2). This page states what the
STM32H5 decides around them.

The smallest use, at the top of `main()` (an excerpt; the vector names
are the startup code's):

```cpp
#include "stm32h5/platform.hpp"
#include "stm32h5/reset.hpp"

extern "C" void HardFault_Handler() { brio::hard_fault_reset<brio::Stm32h5Platform<>>(); }

int main() {
    const uint32_t why = brio::Reset::take_flags();   // read once, then cleared
    if ((why & brio::ResetFlag::watchdog) != 0u) {
        // the last run was ended by a watchdog
    }
    // ... clock, console ...
    // arm() starts the watchdog and then gives it its timing: configure()
    // alone does not work on a watchdog that was never started.
    if (!brio::Iwdg::arm(brio::IwdgConfig{.prescaler = brio::IwdgPrescaler::div16,
                                          .reload = 0x07CF})) {
        // refused (iwdg_config_valid() says no) or an update did not cross:
        // the watchdog runs on a mix of old and new values; start again
        brio::Reset::software();
    }
    for (;;) {
        brio::Iwdg::refresh();   // within (0x7CF + 1) x 16 / f(LSI): about 1 s
        // ... the work ...
    }
}
```

The prerequisite that decides correctness: the flags accumulate until
they are cleared, and the pin flag is raised by every reset, so the
reading is a history of everything since the last `take_flags()`, and a
lone `PINRSTF` is the only reading that names the NRST pin. Once
started, a watchdog can be stopped only by a reset.

## Documents of record

| Document | Revision | Sections used |
|----------|----------|---------------|
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 6 | 11.3 (resets, table 118), 11.8.46 (RCC_RSR), 10.11.4 (PWR_PMSR.SBF), 6.3.1 and 7.11.23 (SRAM1_3_RST), 50.3 (table 551: the WWDG in the low-power modes), 66.12.4 (DBGMCU_APB1LFZR) |
| PM0264, Cortex-M33 programming manual | Rev 8 | 3.3.5 (unaligned accesses), 4.3.9 (CCR), 4.3.11 to 4.3.15 (SHCSR, CFSR, HFSR, MMFAR, BFAR) |
| DS14258, STM32H562xx data sheet | Rev 6 | table 47 (the LSI: 31.4..32.6 kHz at 25 C, 29.76..33.6 kHz for a junction at -40..110 C, 29.4..33.6 kHz to 130 C) |
| ES0565, STM32H562/563/573 errata | Rev 9, revision X | 2.12.1 (the IWDG's early interrupt does not wake from Stop), 2.2.15, 2.2.16 (clearing IWDG_SW, WWDG_SW) |
| ES0621, STM32H523/533 errata | Rev 3, revision A | 2.11.1 and 2.2.7 are ES0565's 2.12.1 and 2.2.16; no IWDG_SW item |

## What the silicon does

**The flags are a history.** RCC_RSR's six flags - LPWRRSTF, WWDGRSTF,
IWDGRSTF, SFTRSTF, BORRSTF, PINRSTF - are set by hardware and cleared
only through RMVF, and the register is reset by a power-on alone
(11.8.46). Every internal reset drives the NRST pin low for its pulse
(11.3.2), so table 118 sets PINRSTF beside every source, and a power-on
raises BORRSTF beside it. `take_flags()` reads and clears;
`Reset::pin_only(f)` and `Reset::power_on(f)` read the two readings that
name one thing. The register holds nothing but the flags and RMVF (the
LSI lives in RCC_BDCR on this family), so no other owner's bits share
it.

**A cold boot needs more than the flags.** A power-on and a brown-out
read alike (table 118's rows 1 and 3), and RCC_RSR's reset value is
exactly BORRSTF and PINRSTF (11.8.46): a BOR resets the register, so any
other flag beside BORRSTF came after the supply event. A pin reset - a
debugger's NRST among them - adds only PINRSTF, which already stands, so
BORRSTF with PINRSTF alone is a power-on or a pin reset after one that no
run cleared. A Standby's exit resets the core domain and leaves RCC_RSR
alone (11.3.1); PWR_PMSR.SBF says it happened, and only a power-on or the
program's CSSF clears it (10.11.4). `Reset::boot_cause()` maps all of it
with a two-word mark it keeps in `.noinit`, at the bottom of SRAM1. What
each way out of a run leaves of the mark: a system reset of any source
keeps it, unless the option bit SRAM1_3_RST says erase (6.3.1, 7.11.23);
a Standby loses it with every SRAM but the backup SRAM (10.8, "Standby
mode"), and SBF tells that exit instead; a Stop is no reset and keeps it;
a loss of the supply leaves random contents.

The record is read, and the mark written, at the image's start, before
any program code: `Reset::read_boot_record()` sits in `.preinit_array`,
which the crt walks after `.data` and `.bss` and before the constructors
and `main()`, in every image that includes `stm32h5/reset.hpp`. Both
records a program may clear - RCC_RSR through `take_flags()`, SBF through
`Pwr::clear_mode_flags()` - are therefore read before any clear can
happen, and `boot_cause()` gives the same answer at any moment of the
run. The map (the decode is `stm32h5_boot_cause()` in
`stm32h5/boot_record.hpp`, which includes nothing of the chip and which
the host test `test/test_boot_cause` walks row by row and over every
record):

| the record | `boot_cause()` | cold? |
|---|---|---|
| IWDGRSTF or WWDGRSTF | `watchdog` | no |
| SFTRSTF (SYSRESETREQ, a debugger's reset through it too) | `software` | no |
| LPWRRSTF, or PWR_PMSR.SBF | `other` | no |
| BORRSTF (with PINRSTF), the mark absent, SRAM1 kept by a reset | `power_on` | yes |
| BORRSTF, the mark whole - or SRAM1 erased by the option, or a class whose option bytes were not read | `pin` | no |
| PINRSTF alone | `pin` | no |
| nothing (flags cleared by an earlier run, a start with no reset) | `other` | no |

Cold only where the record proves the supply went away and this boot
followed it: a wrong warm reading only delays the USB device's first
attach by its minimum, a wrong cold one skips a disconnect the host must
see. What still reads cold that was not, each time because the mark was
lost while the supply stayed and the pin added no flag the power-on had
not set:

- a pin reset after a power-on, or after a Standby whose SBF a program
  then cleared, with no image that includes `stm32h5/reset.hpp` started
  in between;
- a flash by a debugger whose loader runs in SRAM over `.noinit` and does
  not put back what it found there, followed by the pin reset that starts
  the new image: OpenOCD's STM32H5 flash driver takes a work area at
  0x20000000, the bottom of SRAM1 where the linker scripts place
  `.noinit`, unless the work area is backed up or `.noinit` lies outside
  it. A flasher that keeps `.noinit` leaves the mark whole, and the boot
  reads `pin`, warm.

What either misreading costs is the USB device's minimum detach, never a
disconnect the host misses: the reset puts every peripheral at its reset
value (11.3.2), so the block's pull-up is down through the reset - at
least the 20 us pulse of an internal source, the probe's own for the NRST
pin, the whole programming for a flash - and through the image's start
before the first raise, far longer than the 2.5 us of SE0 after which a
hub calls the disconnect (USB 2.0 7.1.7.3, TDDIS); what the cold reading
skips is the 100 ms margin above that floor
([design/usb.md](../design/usb.md)).

**The IWDG** counts the LSI, 29.4 to 33.6 kHz over the full range (DS14258
table 47; the STM32H523's DS14540 table 45 has the same two ends), and that
range is what a time-out's margin is worked out with. Its interrupt has a line
of its own, IWDG_IRQn. There is no bus clock gate. `Iwdg::running()` reads the
block's own flag, so a program can see at boot whether the option byte IWDG_SW
started it. A system reset of any source stops it (11.3.2; measured after a
software reset, below).

**The WWDG** counts PCLK1, which the clock task keeps at the core's rate. Its
gate is RCC_APB1LENR.WWDGEN, its early interrupt WWDG_IRQn, position 0 of the
vector table, and it does not run in Stop (table 551). Software opens the gate
and a reset alone closes it, whatever 11.8.29 says ("set and reset by
software"): on the STM32H562RG the bit written 0 reads back 1. So
`Wwdg::bus_clock(false)` does nothing. Under a `DynamicClock` PCLK1 moves at
every switch and the WWDG neither follows nor refuses it: its time-out and its
window scale with the rate, and a program that switches rate re-arms it for
the new one ([clock.md](clock.md)).

**The debugger's freeze** of either is a bit of DBGMCU_APB1LFZR (66.12.4),
which `debug_freeze(bool)` writes: the core's own stores land there.

**The faults.** The three configurable faults are disabled at reset
and escalate to HardFault with HFSR.FORCED; `Faults::enable()` gives
each its own vector. A BKPT with no debugger halted on it escalates
too. `panic()` ends in a BKPT (`P::break_here()`, executed BEFORE the
reporter it was given runs: brio/kernel/panic.hpp), so with no debugger
attached a `panic()` lands in the HardFault handler. That is also why
`hard_fault_reset()` does not go through `panic()`: a BKPT taken from
inside HardFault would be a lockup, and a locked-up core does not reach
the reset.

## Types and verbs

- `ResetFlag` - the six masks, `all`, `watchdog`.
- `Reset` - `flags()`, `clear_flags()`, `take_flags()`, `pin_only()`,
  `power_on()`, `boot_cause()` (the record as the image's start read it,
  the answer kept for the run), `read_boot_record()` (the image's start
  calls it through `.preinit_array`; a later call returns at once),
  `software()` (SYSRESETREQ; never returns).
- `Stm32h5BootRecord` and `stm32h5_boot_cause()` (`stm32h5/boot_record.hpp`):
  the record as plain values and its decode.
- `Iwdg`, `IwdgConfig`, `IwdgPrescaler` and `Wwdg`, `WwdgConfig`,
  `WwdgPrescaler` - the two watchdogs: [../st/iwdg_v1.md](../st/iwdg_v1.md)
  and [../st/wwdg_v1.md](../st/wwdg_v1.md) have every verb and the contexts
  it may be called from.
- `FaultRecord`, `Faults` - `enable(mem, bus, usage)`, the two traps,
  `read()`, `clear()`, `take()`.
- `ResetReporter` - a panic reporter that resets; with no debugger
  attached it is not reached (the BKPT before it faults), so the reset
  then comes from `hard_fault_reset()`.
- `hard_fault_reset<P>(context = 0)` - the fault handler body; it
  writes a `kernel_fault` record with `context` unless a valid record
  stands, and resets.

Contexts: `take_flags()` and `Faults`'s switches are called from setup in
`main()`; `boot_cause()` from any main context, the same answer for the whole
run. Nothing here masks interrupts.

## How to use it

**A crash that leaves a note**: bind `hard_fault_reset<P>()` to
`HardFault_Handler` (and, after `Faults::enable()`, to the three
configurable fault vectors), and read `take_panic_record<P>()` (the
kernel's call that returns the record a `panic()` or a fault left, once,
and clears it: brio/kernel/panic.hpp) and `Reset::take_flags()` at the
next boot. The HardFault binding is what resets: `panic()`'s BKPT
escalates into it with no debugger attached, and it keeps the record
`panic()` wrote. `ResetReporter`, given to `panic()`, resets only where
the BKPT returns - with a debugger that resumes past it.

### A clock source's wait under a running watchdog

The HSE's wait in `Clock::init()` (`Rcc::hse_wait_ready()`) and the LSE's
(`RtcDomain::lse_wait_ready()`) serve a watchdog that runs meanwhile, so a
crystal that never starts ends in the caller's fallback and not in a reset
(`stm32h5/watchdog_wait.hpp`). An IWDG without a window - the one the
IWDG_SW option byte starts at every boot with its reset values, or one a
program armed without a window - is refreshed at every poll: a refresh is
never early there (RM0481 49.4.4), and the key leaves a stopped IWDG
alone. An IWDG with a window (WIN below RL) has no readable counter, so no
refresh can be placed safely: the wait asks its source once and answers
false at once. A Standby does not take the window away: the IWDG lies
outside the core domain, whose registers alone a Standby exit resets
(RM0481 11.3.1), so a program woken from a Standby finds the window it
armed before, and its `Clock::init()` fails on the HSE at every such
wake. A program that sleeps in Standby and needs the HSE at the wake
runs its IWDG without a window, or brings the clock up on the HSI and
starts the HSE itself once it can place its own refreshes. The WWDG is refreshed only where its window is open (W =
0x7F, the reset value, the one the WWDG_SW option byte starts it with);
with a window the wait refreshes nothing and ends once the counter has
fallen half the way from where it found it to 0x40, leaving the program
the other half.

## The silicon's offer, and what this driver takes

| Feature | Taken? | Why |
|---------|--------|-----|
| RCC_RSR's six flags and RMVF | yes | the history, read and cleared once a boot |
| SYSRESETREQ | yes | `Reset::software()` |
| The IWDG: prescaler to /1024, window, early interrupt, ONF | yes | [../st/iwdg_v1.md](../st/iwdg_v1.md) |
| IWDG in Stop and Standby, hardware mode | no | option bytes, read-only by this stratum's rule |
| The WWDG: window, early interrupt | yes | [../st/wwdg_v1.md](../st/wwdg_v1.md) |
| The configurable faults and the two CCR traps | yes | `Faults` |
| SecureFault, stack limit registers | no | TrustZone is off; the stack limits are a platform question, not this chapter's |
| Low-power security resets (nRST_STOP, nRST_STDBY) | read | LPWRRSTF is reported; the option bits are not written |

## What it costs

Reading the flags is one load. The two watchdogs' costs are on their pages.

## Bench findings

Measured on both boards - the STM32H562VGT6 and the STM32H562RGT6,
revision X - at 250 MHz from the 8 MHz crystal, by the suite
`test_stm32h5_reset` (a menu of single-letter tests over the console; `z` runs
every letter that does not reset the board, and letter `i` resets it nine
times, resuming from a token in `.noinit`). What the runs found of the two
watchdogs themselves is on their pages
([../st/iwdg_v1.md](../st/iwdg_v1.md), [../st/wwdg_v1.md](../st/wwdg_v1.md)).

- **The flags are table 118's, each alone with PINRSTF**: a software
  reset `SFT PIN`, an IWDG time-out and `Iwdg::force_reset()` `IWDG
  PIN`, a WWDG window violation, time-out and `Wwdg::force_reset()`
  `WWDG PIN`, the panic and the HardFault legs `SFT PIN`. A board fresh
  from the probe reads `BOR PIN` until the first `take_flags()`
  (printed by letter `a`, not judged).
- **The LSI** weighed against the crystal through SysTick: 31957 to
  31968 Hz over 1024 periods on the STM32H562VGT6, inside table 47's
  31.4..32.6 kHz. Each chip's LSI is its own: the STM32H562RGT6's runs
  at 32328..32336 Hz ([lptim.md](lptim.md)), about 1.2 % faster, inside
  the same range.
- **The breadcrumb crosses** (the panic record, the code and context a
  `panic()` or a fault writes into memory the reset keeps):
  `panic(assert_failed, 0x5A)` left that
  code and context at the next boot. The reset on that leg is the
  HardFault handler's: with no debugger halted, `panic()`'s BKPT
  escalates before `ResetReporter` runs, the suite's `HardFault_Handler`
  calls `hard_fault_reset()`, and the record survives because
  `hard_fault_reset()` keeps a valid one. An undefined instruction with
  the UsageFault disabled reached `hard_fault_reset()` with CFSR 0x10000
  (UNDEFINSTR) and HFSR 0x40000000 (FORCED) and left `kernel_fault`.
- **Each enabled fault is taken at its own vector** (`Faults::enable()`,
  letter i, ten runs on each board): a branch into the
  peripheral region at MemManage (IACCVIOL), a load past the SRAM at
  BusFault (PRECISERR, BFAR the address), a divide by zero under
  DIV_0_TRP at UsageFault (DIVBYZERO), none escalated, and
  `hard_fault_reset()` at each vector left `kernel_fault` and reset by
  software.
- **A software reset stops a running IWDG**: armed for 2048 periods
  of LSI / 4, then `Reset::software()` - SFTRSTF and PINRSTF
  alone, and ONF 0 at the next boot and 400 ms later, as RM0481 11.3.2
  has it.
- **`boot_cause()` on the silicon**: at every leg's boot it read
  software or watchdog, warm, matching the flags; a Standby's exit reads
  other, warm ([pwr.md](pwr.md), "A wake-up pin's edge ends a
  Standby").
- **One token lost in 28 runs, not explained.** In the first run after a
  flash, the boot after a reset by the IWDG found the suite's `.noinit`
  token invalid and printed the menu instead of resuming. The boot line
  prints the token's words, and in the other 27 runs and the six on both
  STM32H562 boards the token held. A boot that loses `.noinit` would lose
  the panic record the same way; the cause (an SRAM erase, a second reset,
  the write's timing) is not established. A loss came back in one image of
  the suite at the boot after a WWDG's time-out, 4 runs of 4 on the
  STM32H562RGT6, and went away when the image's code moved; its cause is
  not established either. The token's first word, then SRAM1's first word,
  read 0x00020841 there - 133 185, in microseconds the elapsed count the
  suite was storing, about 1 ms before its reset - so the linker script
  keeps SRAM1's first eight bytes as a landing that holds no object
  (`stm32h5/ld/stm32h562rg.ld`). Letters `l` and `m` probe what writes
  there: a loop storing a counted pattern until a WWDG reset, its phase
  stepped one cycle at a time across the store loop's five cycles, `m`
  with the WWDG's early interrupt and SysTick live. In 32 runs of each letter
  on each board (all five phases on every one) the landing words were
  never written and no other word moved: neither a store in flight at the
  reset nor the early interrupt's path reproduces the loss. The landing
  stays as a precaution at the cost of eight bytes.

## Not covered yet

Driver gaps, each with its reason:

- **The option bytes behind both watchdogs and the low-power security
  resets** (IWDG_SW, IWDG_STOP, IWDG_STDBY, WWDG_SW, nRST_STOP,
  nRST_STDBY) and the BOR level: option bytes, read-only by this
  stratum's rule; ES0565 2.2.15/2.2.16 advise against the hardware
  modes.
- **SecureFault and the stack limit registers**: TrustZone is off; the
  stack limits belong to the platform.

Implemented, not bench-verified, each with what would measure it:

- **A clock source's wait under a running watchdog** (above): letter `k`
  of `test_stm32h5_reset`, by name, stages it on the LSE in digital bypass
  with nothing on OSC32_IN - under the IWDG without a window (the wait
  outlasting the watchdog's longest period, the reset after it), under a
  windowed WWDG (the wait ended at half the counter's way to 0x40, the
  program's own refresh after it) and under a windowed IWDG (the wait
  answering at once) - and judges each at the next boot. Written; its runs
  on either board would measure it. The HSE's wait is the same code and
  has no staging of its own (the clock init's crystal is on the board).

- **Whether the NRST pin stops a running IWDG**: a software reset does
  (Bench findings); a pin reset needs a hand on the board's
  button, read at the next boot by `Iwdg::running()`.
- **`boot_cause()`'s cold reading and its pin reading**: the decode is
  walked by the host test over every record, and the software, watchdog
  and Standby readings are read on the chip (Bench findings); a cold
  power cycle and a pin reset after it, `boot_cause()` printed at the
  next boot, would establish the other two.
- **The other classes' parts** (H503, H523/533, H543/553, H5Ex/H5Fx):
  compiled from their headers by `brio check stm32h5`, with RM0481's
  rules; the H503's and the H5Ex/H5Fx's manuals were not read.
