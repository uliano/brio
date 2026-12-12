# Reset and the two watchdogs - why the program is running, and how to end it (STM32G0)

This document is for a programmer who wants to know at boot why the
chip reset (a watchdog, the reset pin, a power loss, a software
request), who wants a watchdog that reboots a program that stops
serving its loop, or who needs to end a program on purpose. It covers
the reset flags (`Reset`), the independent watchdog on its own
low-speed oscillator (`Iwdg`), the window watchdog on the bus clock
(`Wwdg`), the HardFault handler body that records a fault for the next
boot (`hard_fault_reset`) and the panic reporter that resets
(`ResetReporter`); the kernel's panic record itself is
[design/kernel.md](../design/kernel.md)'s.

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
independent watchdog's registers do not take a new value until the
start key has clocked the block, which is why `arm()` starts the
watchdog before it configures it, and why a window that no refresh
could ever satisfy is refused before anything is written. And a
watchdog reset stops the watchdog: the next boot does not inherit one it
must feed (measured, against the family lore). A program that binds
`HardFault_Handler` to `hard_fault_reset` gets a record of the fault on
the next boot; nothing binds it for the program.

## Documents of record

RM0444 Rev 6 - 5.1 (the three kinds of reset),
5.4.24 (RCC_CSR), ch. 28 (IWDG), ch. 29 (WWDG), 5.2.14 (the watchdog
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

**The IWDG is on another clock, software cannot stop it, and a reset
can.** It counts LSI, its registers sit in the VDD domain, and 28.3.1
says "Once running, the IWDG cannot be stopped" - a sentence the Stop
and Standby summaries (5.3) finish with the four words that matter,
"except upon a reset". Measured, and worth stating because the family
lore and both other brio targets teach the opposite: the boot after an
IWDG reset outlives its own time-out several times over with nothing
refreshing anything. A program does NOT inherit a watchdog it must feed
for ever. There is still no bit that says whether it runs, and LSIRDY is
not one (below).

**The IWDG's keyed registers do not update until it is started**, and no
part of chapter 28 says so. PR, RLR and WINR are writable only after the
key 0x5555 (28.3.4) and any other key value - the 0xAAAA refresh
included - locks them again. Each has a bit in IWDG_SR that hardware
raises AT THE STORE and drops when the value has crossed into the VDD
domain, and a register read while its bit stands returns the OLD value
(28.4.2/3/5 say so three times). With the watchdog STOPPED the bit never
drops, LSION or no LSION: 5.2.14 is where the reason hides - "if the
IWDG is started ... after the LSI oscillator temporization, the clock is
provided to the IWDG" - so the logic that performs the update has no
clock until the start key. That is why every sequence in 28.3.2 begins
with 0xCCCC, and why `arm()` starts before it configures.

**The WWDG is ST's block, the STM32H5's too**, so its engine is written
once in the IP stratum `st_wwdg/` ([../st_wwdg/README.md](../st_wwdg/README.md):
the comparison of the two chapters and what each family owes) and
`stm32g0/reset.hpp` supplies the G0's traits, `Stm32g0Wwdg`, and the
name `Wwdg`. **The WWDG is the opposite peripheral in every way.** It
counts PCLK through a fixed /4096 and a programmable /2^WDGTB, its bus clock enable
is CLEAR AT RESET (and a peripheral with no clock does not answer a read
or take a store, 5.2.17), and WDGA is "set by software and only cleared
by hardware after a reset" (29.5.1). Its down-counter is FREE-RUNNING
"even if the watchdog is disabled" (29.3.3) and EWIF "is also set if the
interrupt is not enabled" (29.5.3) - so the whole TIMING path is
measurable with WDGA never written, which is what keeps a one-way switch
out of the bench suite's `z`. What is not reachable that way is the
interrupt: with WDGA clear the flag rises and no request is made
(measured), so 29.2's "triggered (if enabled and the watchdog
activated)" is the exact sentence and 29.5.2's bit description is the
loose one.

**A window that cannot be served is refused, on both.** The IWDG resets
if a refresh happens while the counter is above WIN, so WIN = 0 is a
setting in which no refresh is ever legal; a WWDG refresh is legal only
while the counter is at or below W and above 0x3F (29.3.3), so any W
below 0x40 is the same trap. Both are refused by the `*_config_valid()`
predicates. Provoking a reset ON PURPOSE has its own spelling on each:
`Iwdg::force_reset()` refreshes into a closed window,
`Wwdg::force_reset()` clears T6 with WDGA set (29.3.3's own note).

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
- `IwdgPrescaler` (`div4`..`div256`; code 7 is a second spelling of
  /256 and is never written), `iwdg_divider(p)`,
  `iwdg_nominal_ms(p, reload, lsi_hz = 32000)` - the rate is the
  CALLER's argument, because LSI is an uncalibrated RC.
- `IwdgConfig {prescaler, reload, window}` + `iwdg_config_valid` -
  twelve-bit fields, and a zero window refused.
- `Iwdg` - the keys `refresh()` / `unlock()` / `start()`, the update
  bits `status()` / `busy(mask)` / `sync(mask)`, the readbacks
  `prescaler()` / `prescaler_bits()` / `reload()` / `window()`,
  `configure(cfg)` and its compile-time twin `configure<cfg>()`,
  `arm(cfg)` (start, configure, and a closing refresh only when the
  window is disabled - with a live window the counter has just been
  reloaded ABOVE it and a refresh there would be the reset),
  `force_reset()` (the start key, then a refresh into a closed window:
  it ends a stopped watchdog's run too), `debug_freeze()`.
- `WwdgPrescaler` (`div1`..`div128`), `wwdg_step_cycles(p)`,
  `wwdg_timeout_us(pclk_hz, p, t)` - RM0444 29.3.4's formula in 32
  bits, exact at any whole-megahertz PCLK.
- `WwdgConfig {prescaler, window, early_wakeup}` +
  `wwdg_config_valid` - seven-bit window, and anything below 0x40
  refused.
- `Wwdg` (the IP's `StWwdg<Stm32g0Wwdg>`) - `bus_clock(on)` /
  `bus_clock()`, `irq()` (position 0, not
  shared on this family), `cr()` / `cfr()` / `enabled()` /
  `counter()` / `prescaler()` / `window()` /
  `early_wakeup_enabled()`, `configure(cfg)` and `configure<cfg>()`,
  `refresh(t = 0x7F)` (T6 forced set - 29.3.3's Warning made
  structural), `start(t = 0x7F)`, `force_reset()`, the flag
  `flag()` / `clear_flag()` (rc_w0: cleared by writing ZERO) and the
  ISR body `isr()`, `debug_freeze()`.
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
extern "C" void WWDG_IRQHandler() { (void)brio::Wwdg::isr(); }

int main() {
    const uint32_t why = brio::Reset::take_flags();   // once, at boot
    if (why & brio::ResetFlag::watchdog) { /* a recovery boot */ }

    // A watchdog with about a second of rope. arm() starts it first,
    // because the registers do not update before that.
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
verdicts it runs; `z` is the key that runs them all.
Six letters in `z` (53 verdicts) and letters `i` (26 verdicts) and `j`
(20) outside it, each of which reboots the board six times and resumes
from a `.noinit` token.

- **The flags accumulate, seen on real resets.** Leg 1 clears them and
  does a software reset: the next boot reads exactly `SFT | PIN`
  (0x14000000). Leg 2 does NOT clear them and lets the IWDG bite: the
  next boot reads `IWDG | SFT | PIN` (0x34000000) - the previous
  reset's bit still standing. Leg 3 clears them again and violates the
  WWDG's window: `WWDG | PIN` alone (0x44000000), which is RMVF proven
  on the same run.
- **PINRSTF is raised by a software reset**, with nothing else beside
  it and the pin untouched - the catch-all caught.
- **THE IWDG IS STOPPED BY THE RESET IT CAUSES.** Leg 2 arms it at /8
  with a reload of 0x0EEE and is reset 940 ms later; the boot that
  follows then sits for 1500 ms with nothing refreshing anything and
  prints its next line. Had 28.3.1's first sentence been the whole
  truth, that boot would have died at 940 ms and every one after it.
- **The IWDG's time-out, measured: 940 ms** against 955 ms nominal, so
  **LSI = 32536 Hz** (repeated: 940 ms, 32536 Hz; at /4: 504 ms and
  32507 Hz) - inside DS13560 table 46's 29.5..34 kHz, about 1.7% above
  the 32 kHz nominal. **Confirmed by a second route**: `test_stm32_rtc`
  weighs LSI as a PERIOD, on a TIM16 capture against the core clock, and
  reads 32586 Hz - the two agree to 1.5 per mille, which is more than a
  watchdog's coarse reset and a period capture have any right to. The
  setting is deliberately not the reset one, so the time-out itself
  proves the configuration landed: an unconfigured watchdog would have
  taken 512 ms.
- **A keyed IWDG write raises its update bit AT THE STORE** (the read
  right after it already sees the bit) - only the CLEARING waits for
  the peripheral's clock. **With the watchdog stopped it never
  clears**: 626 ms of bounded wait and RVU still standing, with
  IWDG_RLR still reporting 0x0FFF although 0x0ABC was written.
  `configure()` answers false rather than hanging. `arm()`, which
  starts first, answers true and its timing is what the wall clock
  above confirms.
- **A refresh really does re-lock the protected registers**: after
  0xAAAA a bare store into IWDG_PR raises no update bit at all.
- **LSIRDY IS NOT A WATCHDOG WITNESS ON THIS BOARD.** It stands with
  LSION clear at every boot, and the reason is not the IWDG:
  `RCC_BDCR` reads 0x8200 - RTCEN set, RTCSEL = LSI - and the RTC
  domain survives every system reset. (Read over SWD and printed by
  letter `a`. It also means ES0548 2.2.1's precondition - LSI clocking
  the RTC - is live on this board, though its trigger, a VDD reset
  without a backup-domain reset, is not something this suite provokes.)
- **The WWDG's down-counter free-runs with WDGA clear** (0x7F to 0x77
  in 4 ms at /8) and **EWIF rises at 0x40 with the interrupt
  disabled**: 32128 us at /8 and 258048 us at /64, against 63 steps of
  512 and 4096 us. The measurement lands between 62 and 63 steps, and
  the missing step is 29.3.3's own - "the timing varies between a
  minimum and a maximum value, due to the unknown status of the
  prescaler when writing to the WWDG_CR register".
- **EWIF is rc_w0 both ways**: a write of one leaves it standing, a
  write of zero clears it - the opposite discipline to every
  write-one-to-clear register in the other two strata.
- **The early-wakeup INTERRUPT needs WDGA.** With the watchdog
  deactivated, EWI enabled and the NVIC line armed, the flag rises and
  the handler does not run (0 calls in 250 ms). With the watchdog
  ACTIVATED it does: letter `i`'s sixth leg arms the warning on a
  watchdog that is about to reset the board anyway, and the handler
  fires one step before the reset, reading 0x40 out of the counter.
- **The breadcrumb crosses a real reset, twice over.** A `panic()`
  through `ResetReporter` comes back with its code and context byte
  intact; a UDF three instructions later comes back as `kernel_fault`
  with the context the fault body was given. With C_DEBUGEN cleared by
  `bin/brio`, `panic()`'s closing BKPT escalates into the fault handler
  - so the reset may come from either path, and the record survives
  only because `hard_fault_reset()` refuses to overwrite a valid one.
- **WDGA is cleared by the reset** (29.5.1 confirmed): the boot after a
  WWDG reset finds the watchdog disabled, unlike the IWDG's registers,
  which come back at their own reset values.
- **The debug freeze bits are writable only with RCC_APBENR1.DBGEN on**:
  without it a store goes nowhere. Being in a register 40.10.3 does not
  reset on a system reset, they stand on warm boots and are clear on
  cold ones.

- **PR AND RLR WRITTEN BACK TO BACK ARE SAFE ON THIS FAMILY: the
  reload counts from the reload, never from the start.** On the
  STM32F446 a short reload written right behind the prescaler after
  the start key was in force before the start's own count
  ([../stm32f4/reset.md](../stm32f4/reset.md)); here, letter `j`'s first
  leg arms /4 with a reload of 7 (8 counts, about 1 ms) on a watchdog
  the last reset stopped, with LSI off at the call: `arm()` returns
  true 1664..1665 us after the call (PR and RLR crossed at about 930
  us, WINR at 1665) and the reset lands 3133..3134 us after it - eight
  counts after the closing refresh's own crossing, in 12 runs of 12.
  Counted from the start it would have reset the board inside `arm()`.
  A stepwise copy of `arm()`'s sequence, run six times per variant,
  agrees: with RLR written behind PR or only after PVU had cleared, with
  LSI already running or not, the reset is tied to WINR's write.
- **The reload a WINR write performs lands about three prescaled cycles
  after the store, two before WVU drops, and a refresh lands about four
  after its key.** Measured with that stepwise copy at /4 (123 us a
  count): WINR stored at 930 us, WVU clear at 1665 us, and with reload
  R the reset at 1417 + 123 R us for R = 0..6 - the WINR reload's own
  count, the refresh never landing first; from R = 7 on, at 3135 +
  123 (R - 7) us, eight counts after the refresh's. So **a reload of 0,
  1 or 2 resets the board inside `arm()`**, before WVU can drop, and
  any reload under about five prescaled cycles (28.4.4's crossing
  figure) is shorter than the crossing that would confirm it.
- **`Iwdg::force_reset()` on a running watchdog lands about four
  prescaled cycles after the call**: 31394..31411 us at /256 (12 runs;
  7.9 ms a count at this die's LSI), the flags `IWDG | PIN` alone. **On
  a stopped watchdog the window and the refresh go nowhere** (nothing
  in two seconds, `SFT | PIN` from the fallback's reset): the verb
  writes the start key first, and then a stopped watchdog is reset
  683..684 us after the call (12 runs) - the IWDG's clock and four
  counts at the reset setting's /4.
- **THE LIVE WINDOW, served and violated.** /32, RL 999, WIN 499:
  three refreshes 700 ms apart are legal (the window opens 470..542 ms
  in at the datasheet's LSI range, the time-out is 941..1085 ms in);
  `configure()` re-times the RUNNING watchdog to /16 and answers true,
  and a refresh 350 ms after it is legal - under the old timing it
  would have been a reset; a refresh 20 ms after that, with the counter
  far above the window, resets the board 1473..1919 us after the key
  (12 runs; the spread is one /16 count, the key's phase against the
  prescaler), `IWDG | PIN` alone.
- **`Wwdg::force_reset()` resets at once**: WDGA with T6 clear (29.3.3)
  reset the board before the loop after the write could store a single
  stamp, in 12 runs of 12; `WWDG | PIN` alone.
- **THE EARLY WARNING AS A RECOVERY (29.4).** With the WWDG at /8 and
  W = 0x7F, a handler that refreshes on the warning kept the board
  running through five warnings (the counter read 0x40 inside each),
  and the sixth, left alone, ended it in a WWDG reset - 12 runs of 12.

## On the STM32G071RB

`test_stm32_platform` runs on the Nucleo-G071RB (DEV_ID 0x460, REV_ID
0x2000) and scores **53/53** in `z`, every letter and every verdict the
G0B1RE gives - the reset flags as the history they are, the breadcrumb,
the critical section, SysTick's arithmetic, `delay_us`, and both
watchdogs. Nothing in this chapter is per-part on the x1 line, and the
`i` letter's six real resets behave the same way.

## On the STM32G031K8

`test_stm32_platform`'s letter `i` runs its six real resets on the
Nucleo-G031K8 (DEV_ID 0x466, REV_ID 0x1003) and scores **26/26**: the
software reset, the IWDG time-out, the WWDG window violation, the panic
through `ResetReporter`, the deliberate HardFault and the WWDG time-out,
with the .noinit token crossing all six intact and the flags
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
- Letter `j` on the STM32G071RB and the STM32G031K8: it needs their
  boards on the desk (letter `i` is measured on both).
- LPWRRSTF and OBLRSTF, never seen set. LPWRRSTF needs `nRST_STOP` /
  `nRST_STDBY` / `nRST_SHDW` cleared, and those are option bytes (above);
  with them at their shipped value a Standby or Shutdown wake sets SBF
  or looks like a power-on ([pwr.md](pwr.md)), never this flag. Nothing
  launches the option byte loader.
