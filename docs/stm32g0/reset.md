# Reset and the two watchdogs - why the program is running, and how to end it (STM32G0)

This document is for a programmer who wants to know at boot why the
chip reset (a watchdog, the reset pin, a power loss, a software
request), who wants a watchdog that reboots a program that stops
serving its loop, or who needs to end a program on purpose. It covers
the reset flags (`Reset`), the names of the two watchdogs (`Iwdg`, on its
own low-speed oscillator, and `Wwdg`, on the bus clock), the HardFault
handler body that records a fault for the next boot (`hard_fault_reset`) and
the panic reporter that resets (`ResetReporter`); the kernel's panic record itself is
[design/kernel.md](../design/kernel.md)'s.

The watchdogs are blocks ST puts in several families, and their drivers are
written once for all of them: how to use them, what they promise and what the
blocks do are in [../st/iwdg_v1.md](../st/iwdg_v1.md) (version 2 here, with a
window) and [../st/wwdg_v1.md](../st/wwdg_v1.md) (version 2). This page states
what the STM32G0 decides around them.

The smallest use: read why the program is running, once at boot, and
keep a watchdog with about a second of rope:

```cpp
const uint32_t why = brio::Reset::take_flags();   // once, at boot
if (why & brio::ResetFlag::watchdog) { /* a recovery boot */ }

(void)brio::Iwdg::arm(brio::IwdgConfig{
    .prescaler = brio::IwdgPrescaler::div8,
    .reload = 0x0EEE,
});
for (;;) {
    brio::Iwdg::refresh();
    // ... the loop that must keep running
}
```

What decides correctness even there. The reset flags accumulate until
software clears them, so the register is a history and not a cause:
`take_flags()` reads and clears in one step, and a boot that reads
without clearing sees every reset since the last clear. The
independent watchdog, once started, is stopped by a reset alone, its own
included, so the next boot does not inherit one it must feed. A program
that binds `HardFault_Handler` to `hard_fault_reset` gets a record of the
fault on the next boot; nothing binds it for the program.

## Documents of record

RM0444 Rev 6 - 5.1 (the three kinds of reset),
5.4.24 (RCC_CSR), 5.2.14 (the watchdog
clock), 40.10.3 (the debug freeze register) - with DS13560 Rev 5 table
46 (the LSI's 29.5..34 kHz) and table 73 (the IWDG's time-out grid)
behind them, and errata **ES0548 Rev 3, where neither watchdog and no
reset flag has an item on either silicon revision**. The errata's only
LSI item, 2.2.1, is conditioned on "LSI clocks the RTC, or it clocks the
clock security system on LSE" - nothing in this chapter brings that
about, though the bench board's RTC does (see below), and the item's own
workaround is keyed on PWRRSTF, a flag this driver reads.

Driver: `stm32g0/reset.hpp` (`ResetFlag`, `Reset`, `Iwdg`, `Wwdg`,
`ResetReporter`, `hard_fault_reset`). Family fixture
`test/family_stm32g0/reset.cpp` plus four negatives under
`brio check stm32g0`; the bench suite is `test_stm32_platform`.

## What the silicon does

**The flags accumulate, and there is no "the cause."** RCC_CSR's seven
reset flags are set by hardware and "cleared by setting the RMVF bit" -
nothing else takes them down, and 5.4.24 adds that the register is
"reset upon system reset, except for reset flags that are only reset
upon power reset". This register is a history: the AVR's RSTFR habit,
not the SAM's exclusive RCAUSE, so the boot verb is read-and-clear
(`take_flags()`) and what a boot sees is the delta since the last clear.
And **PINRSTF is a catch-all**: 5.4.24 sets it "when a reset from the
PF2-NRST pin occurs OR when a system reset is triggered by any other
source", so it stands beside every other flag and names the pin only
when it stands ALONE. Between the two facts, the cause is not a function
of the register's value, which is why this driver offers masks and no
`cause()` enum.

**RCC_CSR has two owners.** Bits 31..23 are this chapter's; bits 1..0
are LSION/LSIRDY and belong to [clock.md](clock.md)'s `Rcc`. Every write
on either side is a read-modify-write that preserves the other's bits.

**The IWDG** counts the LSI, 29.5 to 34 kHz over the full range (DS13560
table 46), and that range is what a time-out's margin is worked out with. It
has no bus clock gate and no interrupt. Nothing says whether it runs, so there
is no `Iwdg::running()` here; LSIRDY standing with LSION clear is not that
sign, because an RTC on the LSI forces the oscillator too (below).

**The WWDG** counts PCLK. Its gate is RCC_APBENR1.WWDGEN, clear at reset, and
a peripheral with no clock does not answer a read or take a store (5.2.17).
`Wwdg::configure()` and `Wwdg::start()` set the bit, and only a system reset
clears it (5.4.15), so `Wwdg::bus_clock(false)` does nothing.
Its early interrupt is WWDG_IRQn, position 0 of the vector table, shared with
nothing.

**The debug freeze bits need two things.** DBG_APB_FZ1's DBG_IWDG_STOP
and DBG_WWDG_STOP answer a store only with RCC_APBENR1.DBGEN set (clear
at reset), and 40.10.3 says the register is "not reset by system reset" -
so it holds whatever touched it last, across every warm boot.

## Types and verbs

- `ResetFlag` - `low_power`, `window_watchdog`, `independent_watchdog`,
  `software`, `power`, `pin`, `option_loader`, plus `all` and
  `watchdog` (the two watchdogs together).
- `Reset` - `flags()` (non-destructive), `take_flags()` (read then
  RMVF), `clear_flags()`, `pin_only(bits)` (the one reading PINRSTF can
  be trusted for), `software()` (SYSRESETREQ, `[[noreturn]]`).
- `Iwdg`, `IwdgConfig`, `IwdgPrescaler` and `Wwdg`, `WwdgConfig`,
  `WwdgPrescaler` - the two watchdogs: [../st/iwdg_v1.md](../st/iwdg_v1.md)
  and [../st/wwdg_v1.md](../st/wwdg_v1.md) have every verb and the contexts
  it may be called from. `debug_freeze(bool)` writes the bit of either once
  DBGEN is set.
- `ResetReporter` - a panic Reporter that resets, so the breadcrumb is
  read at the next boot.
- `hard_fault_reset<P>(context)` - the HardFault BODY an app binds. It
  does NOT go through `panic()`: a BKPT taken from inside HardFault is
  a lockup on this core. It never overwrites a record that already
  stands, which is what makes it compose with `panic()`.

## How to use it

```cpp
#include "stm32g0/reset.hpp"

extern "C" void HardFault_Handler() {
    brio::hard_fault_reset<brio::Stm32g0Platform<>>();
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

### The LSE's wait under a running watchdog

`RtcDomain::lse_wait_ready()` serves a watchdog that runs meanwhile, so a
32 kHz crystal that never starts ends in the caller's fallback and not in
a reset (`stm32g0/watchdog_wait.hpp`). An IWDG without a window - the one
the IWDG_SW option byte starts at every boot with its reset values, or one
a program armed without a window - is refreshed at every poll: a refresh
is never early there, and the key leaves a stopped IWDG alone. An IWDG
with a window (WIN below RL) has no readable counter, so no refresh can be
placed safely: the wait asks the LSE once and answers false at once. The
WWDG is refreshed only where its window is open (W = 0x7F, the reset
value, the one the WWDG_SW option byte starts it with); with a window the
wait refreshes nothing and ends once the counter has fallen half the way
from where it found it to 0x40, leaving the program the other half.

## Bench findings

`test_stm32_platform` on the Nucleo-G0B1RE at 64 MHz, nothing wired. A
letter is one command key of the suite's console and the group of
verdicts it runs; `z` is the key that runs them all, and letter `i`, outside
it, reboots the board and resumes from a `.noinit` token. What the runs found
of the two watchdogs themselves is on their pages
([../st/iwdg_v1.md](../st/iwdg_v1.md), [../st/wwdg_v1.md](../st/wwdg_v1.md)).

- **The flags accumulate, seen on real resets.** After the flags
  were cleared, a software reset left exactly `SFT | PIN` (0x14000000). With
  those NOT cleared, an IWDG time-out left `IWDG | SFT | PIN` (0x34000000):
  the previous reset's bit still standing. Cleared again, a WWDG window
  violation left `WWDG | PIN` alone (0x44000000), which is RMVF proven in the
  same run.
- **PINRSTF is raised by a software reset**, with nothing else beside
  it and the pin untouched - the catch-all caught.
- **The IWDG's time-out, measured: 940 ms** against 955 ms nominal, so
  **LSI = 32536 Hz** (repeated: 940 ms, 32536 Hz; at /4: 504 ms and
  32507 Hz) - inside DS13560 table 46's 29.5..34 kHz, about 1.7% above
  the 32 kHz nominal. **Confirmed by a second route**: `test_stm32_rtc`
  weighs LSI as a PERIOD, on a TIM16 capture against the core clock, and
  reads 32586 Hz - the two agree to 1.5 per mille, which is more than a
  watchdog's coarse reset and a period capture have any right to.
- **LSIRDY IS NOT A WATCHDOG WITNESS ON THIS BOARD.** It stands with
  LSION clear at every boot, and the reason is not the IWDG:
  `RCC_BDCR` reads 0x8200 - RTCEN set, RTCSEL = LSI - and the RTC
  domain survives every system reset. (Read over SWD and printed by
  letter `a`. It also means ES0548 2.2.1's precondition - LSI clocking
  the RTC - is live on this board, though its trigger, a VDD reset
  without a backup-domain reset, is not something this suite provokes.)
- **The breadcrumb crosses a real reset, twice over.** A `panic()`
  through `ResetReporter` comes back with its code and context byte
  intact; a UDF three instructions later comes back as `kernel_fault`
  with the context the fault body was given. With C_DEBUGEN cleared by
  `bin/brio`, `panic()`'s closing BKPT escalates into the fault handler
  - so the reset may come from either path, and the record survives
  only because `hard_fault_reset()` refuses to overwrite a valid one.
- **The debug freeze bits are writable only with RCC_APBENR1.DBGEN on**:
  without it a store goes nowhere. Being in a register 40.10.3 does not
  reset on a system reset, they stand on warm boots and are clear on
  cold ones.

## On the STM32G071RB

`test_stm32_platform` runs on the Nucleo-G071RB (DEV_ID 0x460, REV_ID
0x2000) and gives every verdict the G0B1RE gives - the reset flags as the
history they are, the breadcrumb, the critical section, SysTick's arithmetic,
`delay_us` - and its real resets, by the two watchdogs among them, behave the
same way. Nothing in this chapter is per-part on the x1 line.

## On the STM32G031K8

`test_stm32_platform`'s letter `i` ran on the Nucleo-G031K8 (DEV_ID 0x466,
REV_ID 0x1003) through a software reset, an IWDG time-out, a WWDG window
violation and time-out, a panic through `ResetReporter` and a deliberate
HardFault, the .noinit token crossing every one intact and the flags
accumulating as they do elsewhere. The IWDG time-out measures this die's
LSI at **31400 Hz** ([platform.md](platform.md)).

**WHEN THIS BOARD'S DEBUG PORT GOES SILENT, THE RESET IS THE ONLY WAY
BACK IN.** Its ST-LINK half can stop answering until the board is
replugged ([../probes/st-link.md](../probes/st-link.md)); in that state nothing can be halted
or reset from the host, and a wedged image is recovered by flashing
another through the ST-LINK's mass-storage flasher, which resets the
part under NRST. That is the way back from a Shutdown entered with the
RTC on LSI, the clock Shutdown switches off ([pwr.md](pwr.md)).

## Not covered yet

Driver gaps (this chapter's option space the stratum does not touch):
- The OPTION BYTES behind both watchdogs: `IWDG_SW` and `WWDG_SW`
  (hardware or software watchdog), `IWDG_STOP` and `IWDG_STDBY` (the
  counter's fate in the low-power modes), and `nRST_STOP` /
  `nRST_STDBY` / `nRST_SHDW`, which are what LPWRRSTF reports on. They
  are read-only facts here; writing FLASH_OPTR is not this chapter's,
  and a wrong option byte is a bricked board.
- The NRST pin's three modes (reset input/output, reset input, PF2
  GPIO) - option bytes again.
- The BOR levels behind PWRRSTF - option bytes again (`flash.hpp`
  decodes them read-only). The PVD, which is the PWR chapter's other
  supply monitor, is built in [pwr.md](pwr.md).

Implemented, not bench-verified:

- **The LSE's wait under a running watchdog** (above): letter `l` of
  `test_stm32_platform`, by name, stages it on the LSE in bypass with
  nothing driving OSC32_IN - under the IWDG without a window (the wait
  outlasting the watchdog's longest period, the reset after it), under a
  windowed WWDG (the wait ended at half the counter's way to 0x40, the
  program's own refresh after it) and under a windowed IWDG (the wait
  answering at once) - and judges each at the next boot. Written; its
  runs on the Nucleo-G0B1RE would measure it.
- LPWRRSTF and OBLRSTF, never seen set. LPWRRSTF needs `nRST_STOP` /
  `nRST_STDBY` / `nRST_SHDW` cleared, and those are option bytes (above);
  with them at their shipped value a Standby or Shutdown wake sets SBF
  or looks like a power-on ([pwr.md](pwr.md)), never this flag. Nothing
  launches the option byte loader.
