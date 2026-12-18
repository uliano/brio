# Reset and the two watchdogs - why the program is running, and how to end it (STM32H5)

This page is for a programmer who needs to know why the chip last
reset, wants a watchdog to reset it when the program stops making
progress, or wants a crash to leave a note the next boot can read. The
driver is `brio/stm32h5/reset.hpp`: the RCC's reset flags (`Reset`,
`ResetFlag`), the independent watchdog on the low-speed internal
oscillator (`Iwdg`), the window watchdog on the bus clock (`Wwdg`, the
`st_wwdg/` IP stratum - a driver for one peripheral design, written once
for every family that carries it - over this family's facts), the
core's configurable
fault switches (`Faults`), and the two ways out that carry a panic or a
fault across a reset (`ResetReporter`, `hard_fault_reset<P>()`).
`Reset::boot_cause()` answers in the vocabulary every family shares
(`util/reset_cause.hpp`) whether this boot followed a loss of the supply,
which is what the USB device asks to decide whether its first attach
waits ([usb.md](usb.md)).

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
    // alone does not work on a watchdog that was never started (below).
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
started, a watchdog can be stopped only by a reset. And the IWDG takes
its timing only once it runs: on a watchdog never started, the window
and early-interrupt values never cross into its clock domain, so
`Iwdg::configure()` answers false there (bench findings); `arm()`
starts first and then configures.

## Documents of record

| Document | Revision | Sections used |
|----------|----------|---------------|
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 6 | 11.3 (resets, table 118), 11.8.46 (RCC_RSR), 10.11.4 (PWR_PMSR.SBF), 6.3.1 and 7.11.23 (SRAM1_3_RST), ch. 49 IWDG (table 545, 49.4.3 to 49.4.6, table 546, 49.6, 49.7), ch. 50 WWDG (through `st_wwdg/`), 66.12.4 (DBGMCU_APB1LFZR) |
| PM0264, Cortex-M33 programming manual | Rev 8 | 3.3.5 (unaligned accesses), 4.3.9 (CCR), 4.3.11 to 4.3.15 (SHCSR, CFSR, HFSR, MMFAR, BFAR) |
| DS14258, STM32H562xx data sheet | Rev 6 | table 47 (the LSI: 31.4..32.6 kHz at 25 C, 29.76..33.6 kHz for a junction at -40..110 C, 29.4..33.6 kHz to 130 C) |
| ES0565, STM32H562/563/573 errata | Rev 9, revision X | 2.12.1 (the IWDG's early interrupt does not wake from Stop), 2.2.15, 2.2.16 (clearing IWDG_SW, WWDG_SW) |
| ES0621, STM32H523/533 errata | Rev 3, revision A | 2.11.1 and 2.2.7 are ES0565's 2.12.1 and 2.2.16; no IWDG_SW item |
| The vendor's library, stm32h5xx_hal_iwdg.c | STM32CubeH5 HAL | read as the oracle of the IWDG's sequence and its acknowledgement |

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

**The IWDG** is a 12-bit down-counter on the LSI through a /4../1024
prescaler, its register interface on the bus and its counter in the
VDD domain (figure 677). Four registers are keyed - PR, RLR, WINR, EWCR
writable after 0x5555 and locked by any other key (49.4.6) - and each
has an update bit in IWDG_SR that stands while the value crosses into
the counter's domain, up to 6 LSI periods (table 546). It has a
running flag, ONF (49.7.4), and an early interrupt: EWIF when the
counter reaches EWIT - 1, line IWDG_IRQn. A refresh is legal while the
counter is below WIN + 1 and above 1, and the refresh must land before
the counter reaches 1 (49.7.5, 49.4.3). Once started it stops only when
its reset input is asserted (49.4.3, iwdg_in_rst). Its own time-out
does that - the next boot finds ONF clear (bench findings) - but the
chapter does not list which other resets do, and whether a software
reset, a panic's reset or the NRST pin leaves it running into the next
boot is not established ("Not covered yet"); `Iwdg::running()` answers
it at boot. There is no bus clock gate.

**The WWDG** is ST's block, register for register the STM32G0's; its
facts and the comparison are [../st_wwdg/README.md](../st_wwdg/README.md).
On this family it counts PCLK1 (the clock task keeps every bus at the
core's rate), its gate is RCC_APB1LENR.WWDGEN, and it does not run in
Stop (table 551). Under a `DynamicClock` PCLK1 moves at every switch and
the WWDG neither follows nor refuses it: its time-out and its window
scale with the rate, and a program that switches rate re-arms it for the
new one ([clock.md](clock.md)).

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
- `IwdgPrescaler` (`div4`..`div1024`), `iwdg_divider()`,
  `iwdg_nominal_ms(p, reload, lsi_hz)` (32-bit arithmetic).
- `IwdgConfig {prescaler, reload, window, early_wakeup}` and
  `iwdg_config_valid()`: twelve-bit fields, RL and WIN at least 2,
  EWIT 0 (off) or 2..RL. The defaults are the registers' reset values:
  /4, RL 0xFFF, WIN 0xFFF (a window at or above RL is no window) and no
  early interrupt.
- `Iwdg` - `refresh()` (one store, any context), `unlock()`, `lock()`,
  `start()`, `running()` (ONF), `force_reset()`, `status()`, `busy()`,
  `sync()` (bounded: `sync_spin_limit` turns), the readbacks,
  `configure(cfg)` and `configure<cfg>()` (no start; WINR written last,
  after PR, RLR and EWCR have crossed and EWCR's own refresh has
  completed, so that a change of the window reloads the counter with the
  new RL; on a watchdog never started they answer false: the window and
  early-interrupt values do not cross until it runs), `arm(cfg)` (start, configure, and
  - only when the window is off - the closing refresh, after waiting out
  the refreshes the configuration's own writes started),
  `flag()`, `acknowledge()`, `isr()`, `debug_freeze()`.
- `Stm32h5Wwdg` and `Wwdg` - the IP's resource; `WwdgConfig`,
  `WwdgPrescaler`, `wwdg_timeout_us()` are the IP's.
- `FaultRecord`, `Faults` - `enable(mem, bus, usage)`, the two traps,
  `read()`, `clear()`, `take()`.
- `ResetReporter` - a panic reporter that resets; with no debugger
  attached it is not reached (the BKPT before it faults), so the reset
  then comes from `hard_fault_reset()`.
- `hard_fault_reset<P>(context = 0)` - the fault handler body; it
  writes a `kernel_fault` record with `context` unless a valid record
  stands, and resets.

Contexts: the configuring verbs and `take_flags()` are called from
setup in `main()`; `boot_cause()` from any main context, the same answer
for the whole run; the refreshes are single stores, legal from any
context (`main()`, an active object's handler - an active object being
a brio task the kernel serves one event at a time - or an interrupt
handler); `Iwdg::configure()` and `arm()` spin, bounded, for the
crossings; nothing masks interrupts.

## How to use it

**A watchdog with an early warning that logs and lets the reset come.**
The IWDG's early interrupt is acknowledged without a refresh (bench
findings), so a handler that only records leaves the time-out intact
(an excerpt; `log_event` is the program's):

```cpp
extern "C" void IWDG_IRQHandler() {
    if (brio::Iwdg::isr()) {   // acknowledged, NOT refreshed
        log_event();           // the reset follows on time
    }
}
// setup, in main(): about 8.2 s of rope at 32 kHz, the warning 0x100
// counter steps (about 0.5 s) before the end
if (!brio::Iwdg::arm(brio::IwdgConfig{.prescaler = brio::IwdgPrescaler::div64,
                                      .reload = 0x0FFF, .early_wakeup = 0x0100})) {
    brio::Reset::software();   // an update did not cross: start again
}
brio::Nvic::enable(brio::Iwdg::irq());
```

**The window watchdog** as the IP's page shows it, with
`brio::Wwdg::bus_clock(true)` first.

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
| IWDG prescaler to /1024 | yes | the longest time-out, 131 s at 32 kHz |
| IWDG window | yes | refused below 2, where no refresh is legal |
| IWDG early interrupt | yes | `early_wakeup`, `acknowledge()`, `isr()` |
| IWDG ONF | yes | `running()`: an inherited watchdog is visible |
| IWDG in Stop and Standby, hardware mode | no | option bytes, read-only by this stratum's rule |
| WWDG, early interrupt, window | yes | through `st_wwdg/` |
| The configurable faults and the two CCR traps | yes | `Faults` |
| SecureFault, stack limit registers | no | TrustZone is off; the stack limits are a platform question, not this chapter's |
| Low-power security resets (nRST_STOP, nRST_STDBY) | read | LPWRRSTF is reported; the option bits are not written |

## What it costs

`Iwdg::refresh()` and `Wwdg::refresh()` are one store each.
`Iwdg::acknowledge()` is a load and a store; `isr()` adds a load and a
test. `Iwdg::configure()` is six stores (the key, PR, RLR, EWCR, WINR
and the closing lock), three bounded waits for a crossing, which
takes up to 6 LSI periods (204 us at table 47's 29.4 kHz floor, the
floor for a junction up to 130 C), and between the second and the WINR
store a spin of 2 Tk + Tp at that floor for EWCR's own refresh (202 us at
/4);
`sync_spin_limit` (200000 turns, at least 1.6 ms at 250 MHz) is the
safety net, and on a stopped watchdog it is reached (below). `arm()`
adds the start and, with the window off, a spin of 2 Tk + Tp at that
floor before its refresh (336 us at /8).

## Bench findings

Measured on both boards - the STM32H562VGT6 and the STM32H562RGT6,
revision X - at 250 MHz from the 8 MHz crystal, by the suite
`test_stm32h5_reset` (a menu of single-letter tests over the console;
`z` runs every letter that does not reset the board, and letter `i`
resets it eight times, resuming from a token in `.noinit`): `z` 12 runs
on the STM32H562VGT6 (17 verdicts), letter `i` (28 verdicts) 28 runs,
27 of them with every verdict passing and one that lost its token (the
last finding); `z` and `i` 3 runs each on both STM32H562 boards with the
closing refresh as `arm()` makes it today (the finding on the lost
refresh below), every verdict passing.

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
- **The IWDG reset puts the watchdog away**: ONF 1 after `arm()`, 0 at
  the boot after its time-out, every run.
- **On a stopped watchdog PR and RLR cross, WINR and EWCR do not**:
  after `configure()` on a watchdog never started (the LSI running) the
  prescaler and the reload read back the new values and IWDG_SR reads
  0xC - WVU and EWU standing - so `configure()` answers false after its
  bound, 1.80 million cycles (7.2 ms). The order that works is `arm()`'s,
  start first; the STM32G0's IWDG crosses nothing before the start.
- **The early interrupt and the time-out are the counter's**: at /4,
  RL 0x7FF, EWIT 0x400, EWIF came 128211..128225 us (STM32H562VGT6, LSI
  31982 Hz) and 126734..126743 us (STM32H562RGT6, LSI 32355 Hz) after
  `arm()` returned, against 128064..128076 and 126591..126599 us for
  0x400 counter steps (4096 LSI periods at /4) of the LSI weighed a
  moment before - one counter step late (143 to 149 us), the closing
  refresh's crossing.
- **The acknowledgement needs no key, and it does not refresh.** EWIC
  written without 0x5555 lowers EWIF (as the vendor's library
  acknowledges); the reset then came 128056..128068 us (STM32H562VGT6)
  and 126582..126586 us (STM32H562RGT6) after it, the remaining 0x400
  counter steps, with no second EWIF. 49.6's "writing into the
  IWDG_EWCR register also triggers a refresh" did not happen for that
  store. `acknowledge()` is the keyless store, so a handler that logs
  leaves the time-out intact.
- **A window written right after EWCR does not leave the counter at
  RL.** With WINR stored at once after PR, RLR and EWCR (49.4.4's window
  sequence as printed), an `arm()` at /4, RL 0x7FF and WIN 0x400 followed
  by a refresh 0x600 periods later - the counter at 0x1FF, inside the
  window, had the window's reload taken RL - reset the board, 10 runs of
  10 on the STM32H562RGT6. So `configure()` writes WINR only after the
  other three have crossed and EWCR's own refresh has had its 2 Tk + Tp.
  Under that sequence the same refresh is inside the window and taken,
  and one sent above the window then resets the board 143 to 175 us
  later (the bound 14 LSI periods, 476 us at the floor) - letter i's leg
  9, ten runs of ten on each board.
- **A refresh sent too soon after the configuration is lost.** With the
  prescaler changed to /8 and an early interrupt asked for (RL 1200, EWIT
  600), a closing refresh sent at once after `configure()` came back left
  the counter running from the RESET reload, 0xFFF, under the new
  prescaler: the early flag 864.5 ms after the arm instead of 150 (the
  power suite's Standby letter, leg 5, on both STM32H562 boards). The EWCR
  and WINR writes start refreshes of their own, and a refresh sent while
  one is still crossing is ignored (49.4.4's note to figure 680; table
  546: TDRefresh up to 2 Tk + Tp). `arm()` waits out 2 Tk + Tp at the
  LSI's floor before its refresh (336 us at /8), and with that wait the
  early flag came 148.7 ms (STM32H562RGT6) and 150.5 ms (STM32H562VGT6)
  after the arm, every run, against 601 counter steps of each board's LSI.
  The reset suite's own legs keep the prescaler at its reset value, where
  the lost refresh does not show.
- **The IWDG through Stop**: with the bench option bytes' IWDG_STOP 1 the
  counter runs through a Stop (EWIF standing at the wake), the early
  interrupt does not end the Stop (ES0565 2.12.1), and the reset does
  ([pwr.md](pwr.md)).
- **The WWDG counts what 50.4.5 says, and the refresh restarts its
  prescaler**: 32 steps at /1 in 131065..131071 cycles (131072 nominal),
  EWIF 2064390..2064402 cycles after a refresh to 0x7F at /8 (63 steps,
  2064384), WDGA clear throughout; armed at /128 with the early
  interrupt, the handler ran with the counter (WWDG_CR.T, the seven-bit
  field the refresh writes) at 0x40 132120 us after `start()`, and the
  reset came 134217 us after `start()` - 63 and 64 steps of 2097.15 us
  to the microsecond, every run. The chapter's caution about the
  prescaler's unknown phase at a write did not show there: after a
  change of timebase from /1 to /8, the refresh restarts it. After a
  change from /8 to /1 it does not: the first step after the refresh
  came a whole number of /1 steps later, eight values only - one step
  (4109 cycles) in 3 runs of 30 on the two boards, 122 to 128 steps
  (499 725 to 524 301 cycles, up to the step of /128) in the other 27,
  as if the second divider counted on from its /8 phase to its wrap.
  RM0481 states no bound for it; the suite prints it and waits at most
  twice /128's step. The
  suite's other bounds keep the chapter's one-step allowance.
- **Read through the closed gate, WWDG_CR answers 0x7F**, the reset
  value, where the STM32G0 answers 0; not judged.
- **The debug freeze bits** (DBGMCU_APB1LFZR's DBG_IWDG_STOP and
  DBG_WWDG_STOP) take a store from the CPU and read back, Open product
  state.
- **`Iwdg::force_reset()` resets 514 us after the call** (every run; 16
  LSI periods at the floor is the bound, 545 us);
  **`Wwdg::force_reset()` resets at once**: the suite's next store,
  which would have recorded a time, never happened.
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
  letter i, legs 11 to 13, ten runs on each board): a branch into the
  peripheral region at MemManage (IACCVIOL), a load past the SRAM at
  BusFault (PRECISERR, BFAR the address), a divide by zero under
  DIV_0_TRP at UsageFault (DIVBYZERO), none escalated, and
  `hard_fault_reset()` at each vector left `kernel_fault` and reset by
  software.
- **A software reset stops a running IWDG** (leg 10): armed for 2048
  periods of LSI / 4, then `Reset::software()` - SFTRSTF and PINRSTF
  alone, and ONF 0 at the next boot and 400 ms later, as RM0481 11.3.2
  has it, not only 49.4.3's IWDG reset input.
- **`boot_cause()` on the silicon**: at every leg's boot it read
  software or watchdog, warm, matching the flags; a Standby's exit reads
  other, warm ([pwr.md](pwr.md), "A wake-up pin's edge ends a
  Standby").
- **One token lost in 28 runs, not explained.** In the first run after a
  flash, the boot after `Iwdg::force_reset()` found the suite's `.noinit`
  token invalid and printed the menu instead of resuming. The boot line
  prints the token's words, and in the other 27 runs and the six on both
  STM32H562 boards the token held. A boot that loses `.noinit` would lose
  the panic record the same way; the cause (an SRAM erase, a second reset,
  the write's timing) is not established. A loss came back in one image of
  the suite at leg 4's boot (the WWDG's time-out), 4 runs of 4 on the
  STM32H562RGT6, and went away when the image's code moved; its cause is
  not established either. The token's first word, then SRAM1's first word,
  read 0x00020841 there - 133 185, in microseconds the leg's own elapsed
  count, about 1 ms before its reset - so the linker script keeps SRAM1's
  first eight bytes as a landing that holds no object
  (`stm32h5/ld/stm32h562rg.ld`). Letters `l` and `m` probe what writes
  there: a loop storing a counted pattern until a WWDG reset, its phase
  stepped one cycle at a time across the store loop's five cycles, `m`
  with leg 4's early interrupt and SysTick live. In 32 runs of each letter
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

- **49.6's refresh on a keyed EWCR write**: `configure()` writes EWCR
  keyed and then WINR, whose own reload makes the question moot there;
  a leg acknowledging after the unlock key would measure it.
- **Whether the NRST pin stops a running IWDG**: a software reset does
  (Bench findings, leg 10); a pin reset needs a hand on the board's
  button, read at the next boot by `Iwdg::running()`.
- **`boot_cause()`'s cold reading and its pin reading**: the decode is
  walked by the host test over every record, and the software, watchdog
  and Standby readings are read on the chip (Bench findings); a cold
  power cycle and a pin reset after it, read at the next boot by letter
  `a` of `test_stm32h5_usb` (which prints the cause), would establish
  the other two.
- **The other classes' parts** (H503, H523/533, H543/553, H5Ex/H5Fx):
  compiled from their headers by `brio check stm32h5`, with RM0481's
  rules; the H503's and the H5Ex/H5Fx's manuals were not read.
