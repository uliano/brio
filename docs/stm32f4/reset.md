# Reset, the two watchdogs and the fault vectors - why the program is running, and how to end it (STM32F4)

This document is for a programmer who needs to know why the program is
running - a power-on, the reset pin, a software reset, a watchdog - or
wants to end it on purpose and find out at the next boot what ended it.
`stm32f4/reset.hpp` reads and clears the RCC's reset flags (`Reset`),
names the two watchdogs this family carries (`Iwdg`, the independent
one on its own low-speed RC oscillator, the LSI; `Wwdg`, the window
watchdog on the APB1 clock), switches the Cortex-M4's three configurable
fault vectors on and reads what they recorded (`Faults`), and gives a
program the body to bind to a fault vector so that a crash leaves a note
the next boot can read instead of a silent spin (`hard_fault_reset<P>()`).

The watchdogs are blocks ST puts in several families, and their drivers are
written once for all of them: how to use them, what they promise and what the
blocks do are in [../st/iwdg_v1.md](../st/iwdg_v1.md) (version 1 here, without
a window) and [../st/wwdg_v1.md](../st/wwdg_v1.md) (version 1, prescalers to
/8). This page states what the STM32F4 decides around them.

The smallest use, from the "How to use it" block below:

```cpp
extern "C" void HardFault_Handler() {
    brio::hard_fault_reset<brio::Stm32f4Platform<>>();
}

int main() {
    const uint32_t why = brio::Reset::take_flags();   // once, at boot
    if (why & brio::ResetFlag::watchdog) { /* a recovery boot */ }

    // A watchdog with about a second of rope.
    (void)brio::Iwdg::arm(brio::IwdgConfig{
        .prescaler = brio::IwdgPrescaler::div8,
        .reload = 0x0EEE,
    });
    for (;;) {
        brio::Iwdg::refresh();
        // ... the loop that must keep running
    }
}
```

Line by line: the `extern "C"` function is the HardFault interrupt
handler, as in C, under the name the crt gives the vector, and its body
writes the kernel's panic record (code `kernel_fault`) unless one already
stands, then resets the chip; `take_flags()` reads the flags and clears
them, so what it returns is everything that happened since the last
clear, as a mask (`ResetFlag::watchdog` is the two watchdogs' bits
together); `arm()` starts the independent watchdog and then gives it its
timing, here the LSI divided by 8 and a reload of 0x0EEE, 955 ms at the
32 kHz the tables assume; `refresh()` reloads the counter, and a program
that stops calling it is reset at the end of the time-out.

What decides correctness even there. `take_flags()` is the boot's one
read: the register accumulates every source until it is cleared, so a
second call reports only what came after the first, and no single bit is
"the cause" (PINRSTF in particular is raised by the internal sources
too). Once started, the independent watchdog cannot be stopped by
software: only a reset stops it, so every path of the program after
`arm()` must refresh inside the time-out, and a debugger halt freezes the
counter only because the debugger set the freeze bits. `arm()` answers
whether the setting is in force
([../st/iwdg_v1.md](../st/iwdg_v1.md)); the example discards that answer,
and a program that cares reads it. The LSI is an uncalibrated RC
oscillator (17..47 kHz by the datasheet; 33.5 and 31.4 kHz on two bench
boards, below), so a time-out is the nominal one only to that accuracy.
The fault body runs only where the program binds it: an unbound
HardFault vector is the crt's own spin, and the three configurable
faults reach their own vectors only after `Faults::enable()`, escalating
to HardFault until then. The record it leaves is read at the next boot
with the kernel's `take_panic_record<P>()` (`kernel/panic.hpp`).

The rest of this page, in order: the documents of record; what the
silicon does (the flags and their two owners, what this family decides
around the two watchdogs, the fault vectors, the debug freeze bits); the types and verbs; how to use it,
with a fault banked by the program; the bench
findings, every one taken across real resets; and what is not covered.

## Documents of record

RM0090 Rev 22 - 7.1 (the three kinds of reset),
7.3.21 (RCC_CSR), 7.2.9 (the watchdog clock), 38.16 (the debug freeze
bits) - with its twins RM0390 Rev 6 (6.3.21) and RM0383 Rev 4 (6.3.21),
PM0214 Rev 10 4.3 (SHCSR, CCR, CFSR, HFSR, MMFAR, BFAR and AIRCR's
SYSRESETREQ) for the core half, and the LSI's 17..47 kHz from each
part's datasheet (the F429's is DocID024030 Rev 10 table 42). The
errata carry one item of this chapter, and all four carry it on every
silicon revision: **ES0206 Rev 24 2.8.1..2.8.4** (ES0298 Rev 8
2.9.1..2.9.4, ES0287 Rev 6 2.7.1..2.7.4, ES0321 Rev 14 2.10.1..2.10.4) -
the IWDG's RVU and PVU flags are never cleared if the device enters Stop while one stands, or if the
APB clock is below twice the IWDG clock. Neither can bite here: the
driver's waits are bounded and report instead of hanging, and PCLK1 is
megahertz against the LSI's kilohertz. No sheet has an item for the
WWDG or for the reset flags.

Driver: `stm32f4/reset.hpp` (`ResetFlag`, `Reset`, `Iwdg`, `Wwdg`,
`FaultRecord`, `Faults`, `ResetReporter`, `hard_fault_reset`), with the
LSI verbs in `stm32f4/clock.hpp`'s `Rcc` (the oscillator is the clock
tree's, and RCC_CSR is a register with two owners). Family fixture
`test/family_stm32f4/reset.cpp` plus three negatives under `brio check
stm32f4`; the bench suite is `test_stm32f4_reset`.

## What the silicon does

**The flags accumulate, and there is no "the cause."** RCC_CSR's seven
reset flags are set by hardware and every one of them is "cleared by
writing to the RMVF bit" - nothing else takes them down, and 7.3.21 adds
that the register is "reset by system reset, except reset flags by power
reset only". This register is a history: the boot verb is read-and-clear
(`take_flags()`) and what a boot sees is the delta since the last clear.
**PINRSTF is raised by a software reset too** (measured): 7.3.21
describes it as the NRST pin's alone, but the pad is driven low by the
internal reset sources, so the bit names the pin only when it stands
alone - which is what `pin_only()` asks. Between the two facts the cause
is not a function of the register's value, which is why this driver
offers masks and no `cause()` enum. The family's own two supply bits,
PORRSTF and BORRSTF, are not exclusive either: 7.3.21 sets BORRSTF "when
a POR/PDR or BOR reset occurs", so they stand together.

**RCC_CSR has two owners.** Bits 31..24 are this chapter's (the flags
and RMVF); bits 1..0 are LSION/LSIRDY and belong to
[clock.md](clock.md)'s `Rcc`. Every write on either side is a
read-modify-write that preserves the other's bits, which is safe in both
directions because RMVF reads as zero and writing zero to it has no
effect.

**The IWDG has no window and no interrupt**, and its LSI is the loosest of
the families': 17 to 47 kHz by the data sheet, so a loop that must refresh in
time on every part counts on two thirds of the nominal time-out, 32 over 47. The
device header is asked (`iwdg_has_window()`) and answers that there is no
window on all twenty-three parts. The one witness of a running watchdog the
silicon offers is the LSI the start forces on: `Iwdg::running()` reads LSIRDY
standing with LSION clear, measured in both directions (true with the watchdog
live, false at every boot). It is a witness and not a proof - a program that
set LSION itself hides the evidence - but the other candidate requestor does
not spoil it: on this family a backup domain holding RTCEN with RTCSEL naming
the LSI leaves LSIRDY clear (measured).

**The WWDG counts PCLK1, not the core's clock.** At the top of this family's
ladder APB1 runs at a quarter of HCLK, so a step is 4096 x 2^WDGTB cycles of
45 MHz and not of 180: `wwdg_timeout_us()` takes the bus rate as an argument
for exactly that reason. Its gate is RCC_APB1ENR.WWDGEN, clear at reset, its
early interrupt WWDG_IRQn, position 0 of the vector table, shared with
nothing. No option byte starts it.

**A Cortex-M4 has four fault vectors and three of them are disabled at
reset.** MemManage, BusFault and UsageFault are configurable exceptions
(PM0214 4.3.10: SHCSR's MEMFAULTENA, BUSFAULTENA, USGFAULTENA, all clear
out of reset, measured), and while they are off every fault escalates to
HardFault with HFSR.FORCED set - which is what a program that never calls
`Faults::enable()` sees. Two conditions are not faults at all unless CCR asks for
them: a divide by zero (DIV_0_TRP) and an unaligned access
(UNALIGN_TRP). The second trap catches the runtime's own copy: `memcpy`
reads its source with word and halfword loads at the source's own
offset on this core ([design/runtime.md](../design/runtime.md), "The
copy across alignments"), so with UNALIGN_TRP on every copy of two
bytes or more whose source is off the boundary its loads want - a
transport's run of 12 bytes or more into a ring whose head is off a
word, three offsets in four - is a UsageFault. `Faults` is the switch and the status; the record it
reads is twelve bytes and the driver owns no storage for it, because
where a wreck goes across a reset is the application's business, exactly
as the kernel's PanicRecord is the platform's.

**The debug freeze bits are the debugger's.** DBGMCU_APB1_FZ's
DBG_IWDG_STOP and DBG_WWDG_STOP freeze the two counters while the core
is halted, and OpenOCD's `stm32f4x.cfg` sets both at every attach; the
register is reset by a power-on reset only (38.16), so they stand across
every warm boot (measured: APB1FZ reads 0x1800 on a board that has been
flashed). The driver exposes them read only - a program that fought them
would hide the behaviour a measurement is after - and they cost nothing
to read: DBGMCU sits at 0xE0042000, in the core's private peripheral
space, with no bus-clock gate in front of it (measured: its IDCODE
answers with no enable opened). Frozen under halt is not frozen while
running, which is why a suite that measures a time-out measures the real
one.

## Types and verbs

- `ResetFlag` - `low_power`, `window_watchdog`, `independent_watchdog`,
  `software`, `power_on`, `pin`, `brown_out`, plus `all`, `watchdog`
  (the two watchdogs together) and `supply` (the two the supply raises
  together).
- `Reset` - `flags()` (non-destructive), `take_flags()` (read then
  RMVF), `clear_flags()`, `pin_only(bits)` (the one reading PINRSTF can
  be trusted for), `software()` (SYSRESETREQ, `[[noreturn]]`), and
  `boot_cause()`, util/reset_cause.hpp's `BootCause` for this boot, as
  `read_boot_record()` read it at the image's start (below).
- `Iwdg`, `IwdgConfig`, `IwdgPrescaler` and `Wwdg`, `WwdgConfig`,
  `WwdgPrescaler` - the two watchdogs: [../st/iwdg_v1.md](../st/iwdg_v1.md)
  and [../st/wwdg_v1.md](../st/wwdg_v1.md) have every verb and the contexts
  it may be called from. `debug_freeze()` reads the freeze bit and does not
  write it here.
- `FaultRecord {cfsr, hfsr, address}` - twelve bytes with the
  predicates `empty()`, `mem_fault()`, `bus_fault()`, `usage_fault()`,
  `escalated()` (HFSR.FORCED) and `address_valid()`.
- `Faults` - `enable(mem, bus, usage)` and the three readbacks,
  `divide_by_zero_trap(on)` / `unaligned_trap(on)` and their readbacks,
  `read()` (non-destructive), `clear()` (both status registers are
  write-one-to-clear), `take()` (the pair a handler wants).
- `Rcc::lsi_enable(on)` / `lsi_enabled()` / `lsi_ready()` /
  `lsi_wait_ready()` in [clock.md](clock.md) - the oscillator the IWDG
  counts.
- `ResetReporter` - a panic Reporter that resets, so the breadcrumb is
  read at the next boot.
- `hard_fault_reset<P>(context)` - the fault BODY an app binds, and the
  same body serves the other three vectors where a program enables them.
  It does NOT go through `panic()`: a BKPT taken from inside a fault
  handler is a lockup. It never overwrites a record that already stands,
  which is what makes it compose with `panic()`.

### The boot cause

`Reset::boot_cause()` answers in the vocabulary every family shares
(`power_on`, `brown_out`, `watchdog`, `software`, `pin`, `other`), and
`cold()` of it is true only when the record proves that the supply went
away and that this boot is the one that followed - what the USB device's
first attach asks ([usb.md](usb.md), "The drop instant and the boot
cause"). The flags accumulate, so the record is read before any program
code can clear them: `read_boot_record()` runs from `.preinit_array` in
every image that includes `stm32f4/reset.hpp`, after `.data` and `.bss`,
and leaves RCC_CSR as it found it, so `take_flags()` still reads the whole
history. The map (RM0383 6.1.2, 6.3.18, 5.4.2; the decode is
`stm32f4/boot_record.hpp`'s `stm32f4_boot_cause()`, which the host test
`test/test_boot_cause` walks row by row): a watchdog flag, SFTRSTF or
LPWRRSTF beside the power-on's flags names a reset after the supply event,
warm; PWR_CSR.SBF names a Standby's exit, which is a power reset and reads
like a power-on, warm; PORRSTF (or BORRSTF without it) is cold only when a
two-word mark in `.noinit`, written at every boot, is found lost - with the
mark whole an image of this stratum has started since the supply event,
and the boot is a pin reset after it, warm. What still reads cold that was
not: a pin reset after a power-on with no image that includes this file
started in between, and a flash by a loader that overwrites `.noinit`
before the reset that starts the new image; either costs the USB device's
minimum detach, never a disconnect. The read opens PWR's bus clock for
SBF and closes it again when it found it closed.

## How to use it

```cpp
#include "stm32f4/reset.hpp"

extern "C" void HardFault_Handler() {
    brio::hard_fault_reset<brio::Stm32f4Platform<>>();
}

int main() {
    const uint32_t why = brio::Reset::take_flags();   // once, at boot
    if (why & brio::ResetFlag::watchdog) { /* a recovery boot */ }

    // A watchdog with about a second of rope.
    (void)brio::Iwdg::arm(brio::IwdgConfig{
        .prescaler = brio::IwdgPrescaler::div8,
        .reload = 0x0EEE,
    });
    for (;;) {
        brio::Iwdg::refresh();
        // ... the loop that must keep running
    }
}
```

The wreck of a fault banked before the reboot:

```cpp
// Faults at their own vectors, with the record kept by the program:
brio::Faults::enable(false, true, true);
brio::Faults::divide_by_zero_trap(true);
extern "C" void UsageFault_Handler() {
    my_noinit_record = brio::Faults::take();
    brio::hard_fault_reset<brio::Stm32f4Platform<>>();
}
```

### A clock source's wait under a running watchdog

The HSE's wait in `Clock::init()` (`Rcc::hse_wait_ready()`) and the LSE's
(`RtcDomain::lse_wait_ready()`, seconds at its default bound) serve a
watchdog that runs meanwhile, so a crystal that never starts ends in the
caller's fallback and not in a reset (`stm32f4/watchdog_wait.hpp`). The
IWDG of this family has no window, so a refresh is never early: the waits
write the refresh key at every poll, which serves the IWDG a WDG_SW option
byte starts before any software runs as well as one a program armed, and
leaves a stopped one alone. The WWDG is served only where its window is
open (W = 0x7F); with a window, a refresh from the wait could land before
one the program's own schedule makes early, so the wait refreshes nothing
and ends once the counter has fallen half the way from where it found it
to 0x40, leaving the program the other half to serve its window. A wait
ended that way answers false, as a crystal that did not start does.

## Bench findings

`test_stm32f4_reset` at 180 MHz (PCLK1 45 MHz), nothing wired: `z` runs the
letters that do not reset the board, and letters `i` and `j`, outside it,
reboot it and resume from a `.noinit` token. `z` and `i` ran on the
STM32F429I-DISC1, the 32F469IDISCOVERY and the Nucleo-F446RE, `j` on the
Nucleo-F446RE, `i` and `j` ten times each in alternation there; every figure
below is the same on the three boards unless it names one. What the runs found
of the two watchdogs themselves is on their pages
([../st/iwdg_v1.md](../st/iwdg_v1.md), [../st/wwdg_v1.md](../st/wwdg_v1.md)).

- **The flags accumulate, seen on real resets.** After the flags were
  cleared, a software reset left exactly `SFT | PIN` (0x14000000). With those
  NOT cleared, an IWDG time-out left `IWDG | SFT | PIN` (0x34000000): the
  previous reset's bit still standing. Cleared again, a WWDG window violation
  left `WWDG | PIN` alone (0x44000000), which is RMVF proven in the same run.
  A board just flashed reads `SFT | POR | PIN | BOR` (0x1E000000): the
  supply's two bits from the power-up, and the programmer's own `reset run`
  beside them.
- **PINRSTF is raised by a software reset**, with nothing else beside it
  and the pin untouched - the flag 7.3.21 gives to the pin alone, caught
  standing for an internal source.
- **The LSI, weighed by the IWDG's time-out**: 33535 and 33461 Hz on two runs
  of the STM32F429I-DISC1 (/8 and 0x0EEE, 912 and 914 ms against 955 at 32
  kHz), 35275 Hz on the 32F469IDISCOVERY, 31.4 kHz on the Nucleo-F446RE (971
  to 973 ms over ten runs) - all inside the data sheet's 17 to 47 kHz.
- **The witness reads both ways.** With the watchdog live and LSION
  never written, `Iwdg::running()` is true; at every boot of every
  letter it is false, and the board's backup domain reads RCC_BDCR =
  0x8200 (RTCEN set, RTCSEL = LSI) with LSIRDY clear all the same - an
  RTC's standing select does not force this oscillator, so the witness
  is not spoiled by it.
- **The LSI starts in 116 us** from LSION to LSIRDY (122 us on the
  Nucleo-F446RE), against the datasheet's 15 us typical and 40 us
  maximum - the same order, measured through a polling loop that costs
  some of it.
- **The breadcrumb crosses a real reset, three times over.** A `panic()`
  through `ResetReporter` comes back with its code and context byte
  intact; a UDF and a divide by zero come back as `kernel_fault` with
  the context each fault body was given. With C_DEBUGEN cleared by
  `bin/brio`, `panic()`'s closing BKPT escalates into the fault handler
  - so the reset may come from either path, and the record survives only
  because `hard_fault_reset()` refuses to overwrite a valid one.
- **The two fault legs read exactly what the core writes.** The UDF with
  the three configurable faults disabled: CFSR 0x00010000
  (UFSR.UNDEFINSTR) with HFSR 0x40000000 (FORCED) - the escalation
  caught. The divide by zero with USGFAULTENA and DIV_0_TRP on: CFSR
  0x02000000 (UFSR.DIVBYZERO) with **HFSR zero** - an enabled
  configurable fault is taken at its own vector and escalates nothing.
  Neither leg had an address (MMARVALID and BFARVALID clear, as they
  must be for a UsageFault). SHCSR comes back at its reset value after
  the reboot, so the enables are the program's to make again.
- **A BusFault is taken at its own vector, precise, with the address.**
  With BUSFAULTENA on, a word load from the first address past the
  SRAM (the linker script's end of RAM: 0x20020000 on the
  Nucleo-F446RE, where 0x20020000..0x3FFFFFFF is reserved) comes back
  as CFSR 0x00008200 (BFSR.PRECISERR with BFARVALID), BFAR holding
  that very address and HFSR zero, through the same
  `hard_fault_reset()` body.
- **UNALIGN_TRP turns an unaligned word load into a UsageFault**: an
  LDR from an odd address, written by hand so the compiler cannot split
  it into byte loads, with the trap and USGFAULTENA on, comes back as
  CFSR 0x01000000 (UFSR.UNALIGNED), no address, HFSR zero; CCR reads
  0x200 at the next boot, the trap gone with the reset.
- **The three configurable faults are disabled at reset** (SHCSR reads
  zero at every boot) and the two CCR traps are off (CCR reads 0x200,
  STKALIGN alone).
- **The debug freeze bits stand on a flashed board**: DBGMCU_APB1_FZ
  reads 0x1800 (both DBG_IWDG_STOP and DBG_WWDG_STOP) after `bin/brio`'s
  upload, whose `reset run` does not clear them. They freeze the
  counters under HALT only: every time-out above was measured with them
  set and matches its formula, so a running suite is unaffected by them.

## Not covered yet

Driver gaps (this chapter's option space the stratum does not touch):

- The OPTION BYTES behind this chapter, all of them FLASH_OPTCR's:
  `WDG_SW` (a hardware IWDG started at power-on before any software
  runs), `nRST_STOP` and `nRST_STDBY` (what LPWRRSTF reports on) and the
  BOR level behind BORRSTF. Writing that register belongs to the flash
  chapter and a wrong option byte bricks a board; they are read-only
  facts here, and the driver reads none of them.
- The debug freeze bits as WRITERS. Declined: they are the debugger's,
  they survive every reset but a power-on, and a program that set them
  would hide the very behaviour a measurement is after.
- The MPU, and with it any MemManage fault a program could provoke
  deliberately. It is a chapter of its own and nothing here needs it.
- The FPU's own UsageFault sources (the lazy-stacking faults, CPACR
  access errors): born with the first brio program that executes a float
  instruction.

Implemented, not bench-verified:

- **A clock source's wait under a running watchdog** (above): letter `k`
  on the STM32F411CE, by name, two resets - the LSE in bypass with no
  clock on its pin waited for under the IWDG (the wait must return, the
  reset come after it) and under a windowed WWDG (the wait ends at half
  the counter's way to 0x40, the program refreshes in its window after
  it); written and built, its bench run owed, and the HSE's wait, which
  the board's crystal answers, staged by nothing.
- The MemManage VECTOR. Letter `d` enables and disables it, and no
  letter of this suite takes one: a MemManage needs the MPU (above).
  `test_stm32f4_platform` letter `m` programs one region with no access
  through the MPU's registers, loads a word of it with `Faults::enable()`'s
  MemManage on, and judges the vector's entry, its record (DACCVIOL,
  MMARVALID, MMFAR the word's address) and the load re-executed once the
  handler turned the MPU off; its runs would measure it.
- `boot_cause()` on the bench: host-tested row by row; a power cycle, a
  pin reset after it, a software reset and a watchdog's, each read back by
  a letter that prints it, would measure the map on the silicon.
- LPWRRSTF, never seen set: it needs the `nRST_STOP` / `nRST_STDBY`
  option bytes (above), and with them at their shipped value a Standby
  wake looks like a power-on instead.
- The suite on the STM32F411CE black pill (it builds there, `boards =
  f429zi,f446re,f411ce,f469ni`), and letter `j` on the STM32F429ZI and
  the STM32F469NI: what would measure them is `z`, `i` and `j` on each.
