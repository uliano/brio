# Power control and the sleep sites - the stopping half (STM32G0)

This document is for a programmer who wants the chip to sleep deeper
than the kernel's own idle, which is a plain WFI: the Stop modes, under
the power manager of `util/power.hpp` ([design/power.md](../design/power.md)
is the model, with its depth ladder and its votes), with the kernel's
time kept right across them. `Pwr` is chapter 4 whole; the three sleep
sites are what the power manager drives: the plain site, the timed site
that places an RTC alarm and resynchronizes the tick after the Stop, and
the timed site over a low-power timer.

The smallest use, the timed site under the manager, in outline (the
whole program is under "How to use it"):

```cpp
using Site = brio::Stm32g0TimedSleepSite<
    brio::Stm32g0Platform<>, SysClock,
    brio::TimedSleepConfig{.rtcclk_hz = 32800,
                           .source = brio::RtcClockSource::lse}>;
using Manager = brio::PowerManager<brio::Stm32g0Platform<>, Site,
                                   brio::PowerConfig{}, Blinker>;

extern "C" void RTC_TAMP_IRQHandler() { Site::isr(); }

Site::init();                       // owns the RTC, whole
brio::Tenuto<brio::Stm32g0Platform<>, Blinker, Manager>::run();
```

What decides correctness even there. On the SysTick timebase the
kernel's time stands still inside a Stop, so under the plain site a
program must not take a Stop while a time event is armed (a restriction
stated, not checked), and the timed site lifts it by resynchronizing
the tick from the RTC, which it owns whole. After any wake, every active object that voted speaks to the
manager again, a path with nothing to say with `SleepRequested{none}`:
without it the manager never learns the machine came back, the clock
stays at 16 MHz and the tick stays paused. Under a tickless platform
([platform.md](platform.md)) only the plain site compiles and the
restriction is gone, kernel time running through the Stop. Two things
end a program rather than pause it: Standby and Shutdown return through
the reset vector and are off the ladder on purpose. And a probe leaves a
bit behind, DBG_STOP, that keeps the clocks running inside a Stop
([README.md](README.md), "Upload"): a Stop measured right after a flash
or a debug session is not a Stop.

## Documents of record

RM0444 Rev 6 ch. 4 (PWR) with 5.3 (what the RCC
does to a low-power mode) and table 27 (what each peripheral does in
one), DS13560 Rev 5 table 37 (the wake-up times), and errata ES0548
Rev 3 - **2.2.2 and 2.2.4 are live on this silicon**, 2.2.7 and 2.3.1
are revision A only, which is what makes Standby usable here at all.
Drivers: `stm32g0/pwr.hpp` (`Pwr`, the whole chapter) and
`stm32g0/sleep.hpp` (`Stm32g0SleepSite`, `Stm32g0TimedSleepSite`,
`Stm32g0LptimTimedSleepSite`). Family fixture:
`test/family_stm32g0/sleep.cpp` + seven negatives under
`brio check stm32g0` (two of them refuse a timed site on a
tickless platform). Bench suites: `test_stm32_sleep` for the three
sites (letter j for the third), `test_stm32_tickless`
letter f for the plain site on the tickless platform (a letter is one command key of the suite's console and the group of verdicts it runs).
The waking half of the platform is [platform.md](platform.md) - which
has two timebases, and the sites read differently under each (below); the RTC
that wakes a deep sleep at the second site is [rtc.md](rtc.md) and the
low-power timer that wakes it at the third is [lptim.md](lptim.md).

## What the silicon does

**The sleep mode is two registers in two places.** The Cortex-M0+ has
one bit, `SCB->SCR.SLEEPDEEP`, which says "the next WFI is a deep
sleep"; `PWR_CR1.LPMS` says WHICH deep sleep. Neither is the other's and
both must agree before a WFI does anything but Sleep. `Pwr` owns them
both - SLEEPDEEP is written there and nowhere else in this stratum - so
that "what is armed" is one question with one answer, `Pwr::mode()`, and
so that `Stm32g0Platform::idle()` never has to ask.

**The idle hook asks nothing of this chapter.**
`Stm32g0Platform::idle()` is a DSB, a WFI and an unmask; the depth lives
in SCR and PWR_CR1, which it never writes, so it takes whatever somebody
else armed. That is a fact about the family worth stating beside the
other two targets, where the AVR's `idle()` has to honour a standing SEN
bit and the SAM's carries an erratum guard.

**Seven modes, and only four of them are a ladder a program can resume
from.** Run, Low-power run, Sleep, Low-power sleep, Stop 0, Stop 1,
Standby, Shutdown (4.3). Of the ones a WFI reaches: Sleep keeps every
clock but the CPU's; Stop 0 and Stop 1 stop everything in the VCORE
domain but KEEP SRAM AND REGISTERS, differing only in which regulator
supplies VCORE; Standby and Shutdown power the VCORE domain off and come
back through the RESET VECTOR.

**A Stop entered with the kernel's millisecond tick armed LASTS on a
bare board, and does not under a debugger's DBG_STOP.** 4.3.3: entering
a low-power mode through WFI "is executed only if no interrupt is
pending", and a 1 kHz SysTick raises one every millisecond; but once the
WFI is taken HCLK stops and SysTick with it, so the window is one
instruction wide. Measured: a 250 ms Stop 1 asked for with the tick
armed lasts 250 ms to the RTC's own tick with `DBGMCU_CR.DBG_STOP`
clear, and 1 ms with it set - because with that bit the debug logic
keeps HCLK running inside a Stop, SysTick keeps firing, and every
millisecond ends the sleep. The bit survives every reset but a power-on,
and OpenOCD's `stm32g0x.cfg` sets it at every connection whose examine
finds `RCC_APBENR1.DBGEN` open, so a board under a probe measures a
millisecond Stop unless something clears it. `arm()` pauses the ticker
for the deep rungs and `disarm()` resumes it: it costs NOTHING (a Stop
stops SysTick anyway and kernel time was going to stand still for the
whole sleep either way), it closes the pending-tick window by
construction, and it makes a Stop last whatever a probe left behind.
`Pwr::debug_in_stop()` reads the bit; `bin/brio` clears it after
every flash.

**What comes back from a Stop is not what went in.** 4.3.6 and 5.3: the
system clock on exit is HSISYS and the PLL is off, so a program running
at 64 MHz resumes at 16 with a SysTick reload and a USART divisor meant
for four times that. The site is therefore templated on the Clock task
and restores it - and the place it does so is the power model's own
hook, not a new one: `arm()` runs before the machine stops and
`disarm()` on the FIRST EVENT AFTER THE WAKE, which is exactly "put the
clock back". A program on `ClockSource::internal` pays nothing at all,
because HSIDIV survives a Stop and SWS already reads what the task asked
for. Under a dynamic clock at a rate not on HSISYS (a PLL rate) the
site's `arm()` for the two Stop rungs marks the Stop (the clock's
`stop_armed()`), and until `disarm()` the rate reads unsettled whenever
SYSCLK is off the source of the rate the clock has recorded: a
`delay_us()` asked in the handler
that woke the chip - after any wake under the arm, a handler's
`restore()` between two of them notwithstanding - is refused, false at
once, rather than counted at the recorded 64 MHz on a core at 16 MHz.

**A Stop that does not happen is not an error anywhere in the silicon.**
Table 31: with a wake-up flag standing or an EXTI pending bit set, "the
Stop mode entry procedure is ignored and program execution continues".
So the only honest way to judge a sleep is BY TIME ELAPSED, never by a
flag - which is what every letter of this chapter's suite does.

**Standby and Shutdown need their own flags clear to be entered at all**
(tables 33 and 34): the WUFx bits in PWR_SR1, and the RTC flag matching
whichever RTC event is meant to end the sleep. A stale flag from a
previous life is an entry that silently does not happen - the same fact
with a second cause. `Pwr::enter()` performs the sweep.

**The I/O pulls for Standby are a separate set of registers from the
GPIO's.** In Standby and Shutdown the GPIO block is unpowered, so a
pad's state comes from PWR_PUCRx / PWR_PDCRx, applied only while
PWR_CR3.APC is set - and they are NOT reset by a wake from Standby.

**Per-part variability, and it is real here.** The six wake-up pins are
a SPARSE set (the G031 bonds 1, 2, 4 and 6; the G071 adds 5; only the
G0B1/G0C1 has all six), the pull registers follow the GPIO bonding (port
E is the G0B1/G0C1's alone), and the VDDIO2 monitor exists only where
the second I/O supply does. THE x0 VALUE LINE HAS NO PWR_CR2 AT ALL -
its PWR_TypeDef reserves the offset: no programmable voltage detector,
no supply monitors - and no RRS (its Standby keeps no SRAM) and no
ENB_ULP. All of it is answered by `stm32g0/device_tables.hpp`: every
verb that takes a pin number or a port letter checks it and returns
false rather than writing a bit that is not there, the PVD/PVM verbs
and `sram_retention` / `sampled_supply_monitor` refuse with false on a
part without the register, and `Pwr::has_pvd`, `has_sram_retention`,
`has_sampled_supply_monitor` and `has_dac_supply_monitor` say so at
compile time.

## The ladder, and why it is not the identity

```
  none    -> Sleep      SLEEPDEEP = 0: the CPU clock stops, HCLK,
                        SysTick and every peripheral keep running
  light   -> Sleep      THE SAME MODE
  standby -> Stop 0     SLEEPDEEP = 1, LPMS = 000: every VCORE clock
                        stops, SRAM and registers retained, the main
                        regulator on for the fastest wake
  deep    -> Stop 1     SLEEPDEEP = 1, LPMS = 001: the same, on the
                        low-power regulator - deeper, slower to leave
```

**`light` and `none` are one code, and that is the honest answer rather
than a shortcut.** `util/power.hpp`'s rule is that a target "maps what
it does not have to the nearest SHALLOWER mode - never deeper than
asked". Between Sleep and Stop 0 this family has exactly one thing,
Low-power SLEEP, and it is not a rung a sleep site may take: 4.3.5
reaches it only from Low-power RUN, which means the regulator in
low-power mode and the system clock at or below 2 MHz - a whole-program
decision an application makes, not something to do behind its back for
the duration of one idle. So `light` maps to Sleep, and `armed()` - a
PURE READ of the silicon - answers `none` for it, because that is what
the machine will really do.

**Standby and Shutdown are off the ladder on purpose**, two modes the
silicon has that are deliberately not rungs.
The power model is built on the program RESUMING: "the manager's next
dispatch - of ANY event - first disarms the site and releases the
voters". After this family's Standby or Shutdown there is no next
dispatch (4.3.8: "program execution restarts in the same way as after a
reset"). A site that armed one would leave a manager waiting for a wake
that arrives as a reboot. Both remain reachable through
`Pwr::enter(PwrMode::standby)` as a deliberate one-shot, and their
resumption is the application's boot path reading PWR_SR1 and the TAMP
backup registers.

## The timed site

The plain site carries an honest restriction: with kernel time frozen
for the whole Stop, a program with armed time events must not take one.
`Stm32g0TimedSleepSite` LIFTS it, with the RTC in both roles - the ALARM
is the periodic wake-up timer placed on `TimeEvents<P>::ticks_to_next()`
rounded UP, and the WITNESS is the calendar plus the sub-second counter,
whose elapsed milliseconds minus what SysTick itself counted is the
FROZEN span handed to `Ticker::advance()`.

**The rate rule is directional, and on this target both halves want the
same direction**: state an RTCCLK rate NOT BELOW the true one.
Over-estimating makes the prescalers divide too hard, so the witness
under-reports and the resync under-advances; and it makes the alarm
arithmetic ask for more counts than needed, so the wake lands late. Both
errors land where the kernel's contract allows: at least, never early.

**The site takes the OTHER prescaler split**, and the choice is its
whole resolution. 30.3.4's advice - a high asynchronous factor, to save
current - is right for a calendar and wrong here: PREDIV_S is how finely
the sub-second counter divides a second, and that counter is the site's
only way of measuring a span the tick did not count. The chapter's
default at 32.8 kHz gives 328 steps a second - three milliseconds a
step, three times the kernel tick - and a resync quantized that coarsely
can advance one tick too many and mature an event EARLY. Measured at
that split: a 150 ms deadline comes back at 149 ms.
`rtc_prescalers_for_resolution()` chooses the split instead, and the
config is refused at compile time unless it divides the second at least
a thousand ways.

**The ISR has four acts**, and every one is load-bearing: restore the
clock (4.3.6), acknowledge the flag, resync the ticker, and
hand the machine back to a TICKING sleep - because the never-early bias
guarantees kernel time is still a shade short of the deadline when the
alarm lands, and an RTC wake posts nothing to any queue.

## The third site: the same lift, without the RTC

`Stm32g0TimedSleepSite` OWNS THE WHOLE RTC and cannot share it. Its
resolution IS the prescaler split, its witness is the calendar and its
alarm is the wake-up timer - so an application that wants a real
calendar at the chapter's own low-power split, or either alarm, or the
wake-up timer for a periodic of its own, cannot use it at all.

`Stm32g0LptimTimedSleepSite<P, C, cfg>` lifts the same restriction with a
peripheral almost nothing else wants. 26.5 says an LPTIM on LSE or LSI
is unaffected by Stop 0 and Stop 1 and that its interrupts bring the
device out of them, so ONE BLOCK IS BOTH THE ALARM AND THE WITNESS: a
free-running counter at ARR = 0xFFFF is the witness, its compare
register is the alarm, and its own EXTI direct line (29 or 30) is the
wake path. It is a SIBLING of the RTC site, not a replacement - the same
two verbs, the same four ISR acts, the same directional rate rule, over
`util/power.hpp` as written and beside the other two sites.

**What it owns**: one LPTIM, whole, plus LSEON or LSION in the RCC
(which it turns on and never off). The RTC, both its alarms, its
wake-up timer and its prescaler split stay the application's.

**The source is refused at compile time unless it runs in Stop.** PCLK
stops with the VCORE domain; HSI16 is a clock REQUEST that a
free-running counter never makes (measured - see [lptim.md](lptim.md))
and that ES0548 2.2.4 breaks on a divided HSI anyway. Only LSE and LSI
are rungs.

**The prescaler must leave the counter FINER than the kernel tick**, and
that too is a compile-time refusal: a resync quantized more coarsely
than the tick it repairs can advance a tick too many and mature an event
EARLY. The default /32 on the crystal gives 1024 counts a second - just
over a 1000 Hz tick - and a lap of 64 seconds.

**ONE COUNT IS SPENT ON EACH SIDE, and that is where "never early" comes
from.** A counter reading is a whole number taken at an unknown phase
inside a counter period, so the integer difference of two readings
OVER-STATES the real interval by up to one count - and one count at the
default rate is very nearly one kernel tick. So `resync()` converts
`elapsed - 1` counts and never `elapsed`, and `place_alarm()` asks for
one count MORE than the deadline needs. Without the pair, a 500 ms
deadline matures anywhere in 499..501 ms of wall, a knife edge either
side of its own deadline; with it, 500..501 and never below.

**Three consequences a user must know**, all of them stated because no
register removes them:

1. THE ALARM IS NEVER CLEARED. Nothing may clear `CR.ENABLE` (ES0548
   2.8.1) and `LPTIM_IER` is a disabled-only register (26.7.3), so
   CMPMIE stands for the life of the site and the last compare value
   stays where it was. A round that places no alarm can therefore be
   woken once per counter lap by the previous round's compare. That wake
   is legal by the model - the manager disarms, the site resyncs, the
   next round re-arms - and it costs one loop pass every 64 seconds.
2. AN ARRM IS A LEGAL EARLY WAKE TOO. The lap interrupt is what keeps
   the high word, so it must be armed; `isr()` accumulates, restores the
   clock and returns WITHOUT downgrading the armed mode, so the loop
   idles straight back into the same Stop with the alarm still standing.
3. A MINIMUM DISTANCE IS ENFORCED, because a compare placed behind a
   counter that has already passed it would not match until the next
   lap. The floor is four counts; the write's own cost is measured at
   about 72 us on an LSE kernel clock, a fourteenth of one count, so the
   floor is generous by an order of magnitude.

## Types and verbs

- `PwrMode` {sleep, stop0, stop1, standby, shutdown} with
  `pwr_mode_valid` (LPMS 010 is Reserved and refused),
  `pwr_mode_resets` (does the program come back through the reset
  vector?) and `pwr_mode_stops_clocks`.
- `PvdRising` / `PvdFalling` / `PvdConfig` with `pvd_config_valid`
  (4.2.2's hysteresis rule as a refusal).
- `Pwr` - `bus_clock`, the six raw register readbacks, `range` both
  ways + `range_changing` (VOSF), `rtc_domain_unlock`/`_unlocked` (DBP,
  spelled here too because this is the register that owns it),
  `flash_power_down_stop` / `_lp_sleep` / `_lp_run` + `flash_ready`,
  `low_power_run` both ways + `on_low_power_regulator` +
  `low_power_regulator_ready`, `deep_sleep` (SLEEPDEEP, written here and
  nowhere else), `lpms`, `arm(PwrMode)`, `mode()` (a pure read that is
  total - the Reserved code reads back as the nearest implemented mode),
  `stop_hsidiv_hazard()` (ES0548 2.2.4 as a predicate), `debug_in_stop()`
  / `debug_in_stop(bool)` (DBGMCU_CR.DBG_STOP through its clock gate,
  the gate put back as found - the bit a probe leaves behind that keeps
  HCLK running inside a Stop), `wakeup_pin` /
  `wakeup_pin_enabled` / `wakeup_flag` / `wakeup_pin_present`,
  `standby_flag` (SBF), `internal_wakeup_flag` (WUFI) and
  `internal_wakeup` (EIWUL), `clear_wakeup_flags`, `sram_retention`
  (RRS), `sampled_supply_monitor` (ENB_ULP, offered and never set),
  `pvd_config` / `pvd_enable` / `pvd_below` + `pvd_exti_line` (16),
  `dac_supply_monitor` / `dac_supply_low` - the writing verbs of this
  line all answering bool, false on a part that has not got the bit,
  with `has_pvd` / `has_sram_retention` / `has_sampled_supply_monitor`
  / `has_dac_supply_monitor` as the compile-time form - `has_vddio2`, `apply_pulls`
  (APC) + `standby_pull(port, pin, up, down)`, and `enter(PwrMode)` -
  arm, sweep the flags the chapter demands, DSB, WFI.
- `Stm32g0SleepSite<Clock, TB = Ticker>` - `arm` / `disarm` / `armed`,
  the `util/power.hpp` concept, plus `resume_clock()` (a static clock
  task's `apply()` re-run when SWS says a Stop took the root away, a
  DynamicClock's own `restore()` - the rate in force, never the boot
  one - and neither of them the boot's store into the prefetch) and
  `pauses_tick` (true for the SysTick ticker, whose interrupt the deep
  rungs pause; false for a tickless timebase, which has nothing to
  pause - the `if constexpr` that lets one site serve both programs).
- `TimedSleepConfig` {rtcclk_hz, source, wipe_domain, fast_clock} with
  `timed_sleep_config_valid`.
- `Stm32g0TimedSleepSite<P, Clock, cfg>` - the same three verbs, plus
  `init()`, `ready()`, `place_alarm(ticks)`, `resync()`, `isr()` (the
  four acts) and the readbacks a suite judges it by: `alarm_armed`,
  `last_advance`, `last_reload`, `last_alarm_was_fast`, `prescalers`,
  `fast_hz`, `fast_span_ticks`.

**Under a tickless platform** (`Stm32g0Platform<LptimTicker<>>`,
[platform.md](platform.md)) the picture simplifies: kernel time runs
on an LPTIM that counts through a Stop and the platform's own
`idle_until()` places the next deadline in that LPTIM's compare, so
nothing stands still, nothing needs a resync and no site may own a
second alarm. The plain `Stm32g0SleepSite<Clock, LptimTicker<>>` is the
only site such a program takes - it still arms the depth and still
puts the clock back, and pauses nothing - and BOTH timed sites refuse
it at compile time (`static_assert(!Tickless<P::Timebase> ...)`): the
restriction the plain site carries on the SysTick timebase, no Stop
with an armed time event, is simply gone there, for every program and
without a site's help. Measured (test_stm32_tickless letter f): a
500-tick deadline through a Stop 1 under the manager matures after
488 ms of RTC wall with 500 kernel ticks elapsed, one LPTIM interrupt,
the round closed by the convention and SYSCLK back on the PLL; six
rounds of 150 ticks all at 146 ms (146.5 nominal), not one early.

## How to use it

```cpp
#include "stm32g0/sleep.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
using Site = brio::Stm32g0TimedSleepSite<
    brio::Stm32g0Platform<>, SysClock,
    brio::TimedSleepConfig{.rtcclk_hz = 32800,
                           .source = brio::RtcClockSource::lse}>;
using Manager = brio::PowerManager<brio::Stm32g0Platform<>, Site,
                                   brio::PowerConfig{}, Blinker>;

extern "C" void RTC_TAMP_IRQHandler() { Site::isr(); }

int main() {
    SysClock::init();
    brio::Ticker::init(clock);
    Site::init();                       // owns the RTC, whole
    brio::enable_interrupts();
    brio::Tenuto<brio::Stm32g0Platform<>, Blinker, Manager>::run();
}

// ...and somewhere in an AO:
//   post<Manager>(SleepRequested{SleepDepth::deep, reply_to<Self, SleepVote>()});
// After ANY wake, speak to the manager again - a path with nothing to
// say says it with SleepRequested{none}. With this site that convention
// is load-bearing: without it the manager never learns the machine came
// back, so the clock stays at 16 MHz AND the kernel's tick stays paused.
```

## Bench findings

The reference suite is `test_stm32_sleep` (ten letters in `z`, 71
verdicts, letters i and j being LPTIM1 through a Stop and the third site;
letters `s` and `u` sit outside it because they reboot the
board). NOTHING IS WIRED: the RTC is the wake-up source and the wall
clock, and the backstop is the IWDG, armed
once at about 32 seconds and fed at the top of every letter - it cannot
be turned off again (28.3.1), which is the point. Letter `k`, outside `z`
too, is the one that wants a wire, PB0 to PA10: a USART's start bit ends
a Stop 0. No board has run it.

**THE WALL CLOCK HAS TO BE THE RTC.** Every TIM of this family lives in
the VCORE domain and stops in Stop; SysTick rides HCLK and stops with
it. So the suite runs the calendar on the LSE crystal with the
prescalers split the other way round - PREDIV_A 0 and PREDIV_S 32767,
which puts ck_apre at the crystal's full 32768 Hz and makes the
sub-second counter a 30.5 us stopwatch that keeps counting with every
clock in the chip stopped.

- **A STOP ENTERED WITH THE TICK ARMED LASTS, unless DBGMCU_CR.DBG_STOP
  is set**: 250 ms of 250 with the bit clear and 1 ms with it set - the
  same image, the same letter, the bit written and cleared over SWD;
  with the tick paused, 250 ms in both states. Both sleeps are judged in
  the wall's own ticks, 8191..8212 of RTCCLK: the wake-up timer and the
  calendar count the same root, so no oscillator's tolerance enters, and
  the band is 30.6.6's first period (8192..8208 cycles) widened by the
  readings and the wake path (the Stop 1 exit, the handlers at 16 MHz,
  the PLL's relock: under four cycles). The letter reads the bit
  through its clock gate and judges the state it finds. The site pauses
  the ticker for the deep rungs regardless, which is what makes it
  immune.
- **Kernel time stands still across a Stop**: a 250 ms Stop 1 advanced
  the tick by 0 ms.
- **A Stop drops SYSCLK to HSISYS and stops the PLL**, read at the
  instant of waking (SWS = 0 where the program had been running on the
  PLL), and `resume_clock()` puts it back. Nothing may be printed
  between the WFI and that restore: the console's divisor was computed
  for 64 MHz.
- **Sleep does not stop the timebase**: 32 `idle()` calls advance the
  kernel tick by 32 ms over 30..31 ms of wall.
- **What each rung costs to leave is BELOW THIS DESK'S RESOLUTION, and
  the suite says so instead of guessing.** Thirty-two arm-sleep-wake
  rounds measure 7932..7933 us each for Sleep, 7964 for Stop 0 and
  Stop 1 and 7992..7993 for Stop 1 with the flash powered down - ONE
  WALL TICK (30.5 us) more for a Stop and one more for the flash, where
  DS13560 table 37 puts these wakes at 5.6 us (Stop 0) and 9.0 (Stop 1).
  A round is a whole number of wall ticks (the wake-up timer counts the
  wall's own root), so a cost of c us adds at most ceil(c / 30.5) ticks:
  a Stop's wake (at most 11.2 us) and the PLL's relock (at most 40 us,
  table 47) are two at most, the flash's power-down one, and those are
  the bounds judged. So the measurement is a BOUND that agrees
  with the datasheet, and the ORDERING the ladder's mapping rests on -
  Stop 1 deeper than Stop 0 - is DECLINED as unmeasured: it rests on
  4.1.3's regulator argument and on table 37, and every counter fine
  enough to resolve it stops in Stop.
- **A pending interrupt makes a Stop fall through in microseconds**,
  measured at 0..30 us where 250 ms was armed. Staging it takes a mask:
  setting an enabled NVIC line pending with interrupts on does not leave
  it pending, because the handler runs at once.
- **ES0548 2.2.4 DOES NOT REACH AN RTC WAKE.** With HSIDIV at /4
  (SYSCLK 4 MHz) - the erratum's own condition - a Stop woken by the RTC
  lasted 250 ms, exactly as asked. The erratum is about peripherals that
  REQUEST HSI16 while stopped (the USARTs, the LPUARTs, I2C1); the RTC
  wakes through the internal wake-up line and EXTI 19 and asks for
  nothing. `Pwr::stop_hsidiv_hazard()` is the predicate for the
  peripherals it does reach.
- **A Stop through a REAL KERNEL, with the plain site**: the vote round
  runs, the site is armed at the depth the target really took, the first
  event after the wake ends the round with nothing polling - and a
  500 ms time event matures after 500 ms of KERNEL tick but **723..741
  ms of WALL**, late by about the length of the Stop. That is the plain
  site's restriction, measured rather than asserted.
- **THE TIMED SITE MEETS THE DEADLINE ON THE WALL**: the same 500 ms
  event matures after **501 ms of wall**, with the resync handing back
  500 frozen ticks; and six repeats of a 150 ms deadline come back at
  150..151 ms with NOT ONE EARLY. The alarm lands where the stated
  arithmetic puts it (reload 1025 for 500 ms at the stated 2050 Hz), a
  deadline-less round places no alarm, and a round that never slept
  advances at most a tick.
- **Standby and Shutdown both work, and neither is distinguishable from
  the other by any register this chapter offers.** Both come back
  through the reset vector; both leave PWR_SR1 reading 0x8100 (SBF and
  WUFI standing); and both leave **RCC_CSR carrying NO reset flag at
  all** - not PWRRSTF, which 4.3.9 implies a Shutdown wake should raise,
  and not even the catch-all PINRSTF that every ordinary reset of this
  board sets. So a deep wake is invisible to the reset chapter's own
  register, SBF says only "a deep mode happened", and a program that has
  to know WHICH must leave itself a note. The suite's own note is a TAMP
  backup register - the only storage that survives both - and the RTC,
  which kept counting through the sleep (1156..1825 ms of wall between
  entering and the line printed after the reboot).
- **The PVD's crossing is not stageable here**: VDD is the ST-LINK's
  3.3 V and every threshold this detector has sits below it, so the only
  reading this desk can produce is "above", and that is what it produces.
  What IS measured is the refusal of a backwards hysteresis and that the
  detector's EXTI line is a configurable one.
- **ES0548 2.2.2 cannot reach a caller of this driver**: `wakeup_pin()`
  clears WUFx as part of the configuration, which is the erratum's own
  one-line workaround, and the flag reads clear after arming.
- **The internal wake-up line is enabled out of reset** (PWR_CR3 resets
  to 0x8000), which is why an RTC alarm out of Standby needs nothing set
  in this chapter at all.

### The third site, measured

Letter j of `test_stm32_sleep` runs this site. The figures were read on the
STM32G0B1RE with the same letter over the LPTIM's former driver; no board has
run it over the present one ([../st/lptim_v1b.md](../st/lptim_v1b.md)).

- **A 500 ms deadline through a Stop 1 matures at 501..502 ms of wall
  and never earlier**, with the LPTIM as both the alarm and the witness
  and the RTC untouched; the resync hands back 500 ticks of frozen span
  (judged in 498..501, the site's own conversion of a 500-tick deadline:
  the alarm's extra count, the baseline read up to a count apart from
  the compare's, the handler's read up to a count late, and one tick of
  SysTick before the pause).
  Six repeats of 150 ms all land at 151..152 ms and NOT ONE IS EARLY.
  The band is derived: under one count of the site's 1024 Hz counter
  late by its alarm arithmetic, the wake and the PLL's relock (under
  0.1 ms, tables 37 and 47), one kernel tick for a dispatch that waits
  in idle, the wall's two readings - each term rounded up to a whole
  millisecond, the deadline plus 3 ms.
  The letter synchronizes to a SysTick edge before stamping the wall,
  which is what makes "never early" a fair test rather than a lucky one:
  a deadline armed at an arbitrary phase inside a tick is only N - 1 to
  N milliseconds of real time away, so a wall reading of 499 for a
  500 ms deadline would be honest and would prove nothing.
- **The alarm arithmetic is exact**: a 500 ms deadline at 1024 counts a
  second places the compare 513 counts ahead - `ceil(500 x 1024 / 1000)`
  plus the one count that pays for the phase of the reading it is
  measured from.
- **THE SITE REALLY DOES NOT NEED THE RTC.** The same letter puts the
  calendar on 30.3.4's own low-power split (PREDIV_A 127 / PREDIV_S 255)
  - a resolution the RTC-backed site refuses at COMPILE TIME - arms
  ALARM A for the application, and still meets a 300 ms deadline through
  a Stop with the alarm standing untouched afterwards. That is the whole
  reason the third site exists. (The wall is a coarse instrument at that
  split - one sub-second tick is 1/256 s, about 4 ms - so the letter
  prints its own quantum and allows for it; the fine-split rounds above
  are where "never early" is judged.)
- **A deadline-less round places no alarm at all**, and a round that
  never slept advances kernel time by at most one tick.

### The USART and the LPUART as Stop wake sources

Measured with the serial drivers before their present form; no suite repeats
it today ("Not covered yet" of [../st/usart_v4.md](../st/usart_v4.md)).

- **A serial port is a CLOCK-REQUEST peripheral and that is a different
  mechanism from HSIKERON.** 33.5.21: when `usart_pclk` is gated the
  interface asks for its KERNEL clock back on the falling edge of its RX
  line (`usart_ker_ck_req`), the oscillator is started ON DEMAND, the
  frame is received on it, and if the wake-up event is not verified the
  clock is released again and the core never wakes. `RCC_CR.HSIKERON`
  (`Rcc::hsi_kernel_request()`, clock.md) is the other thing entirely:
  it keeps HSI16 running unconditionally, which costs current and buys
  the start-up time back.
- **All three of 33.5.21's wake sources bring this part out of Stop 0**
  through USART2 on HSI16, from a byte a host sent while the core was
  down: start bit at 9600 and at 115200, RXNE at 9600, address match at
  9600 - WUF seen once each, the RTC backstop never firing, the Stop
  lasting exactly as long as it took the poke to arrive.
- **THE BYTES SURVIVE**, all four of them at both rates, first byte
  0xA5. A start-bit wake at these rates loses nothing.
- **An LPUART on the 32768 Hz crystal wakes it out of Stop 1** and keeps
  the character too (lpuart.md) - the arrangement the peripheral exists
  for.
- **ES0548 2.2.4 REPRODUCES HERE**, which it did not on the RTC. With
  HSIDIV = /4 the same poke did not wake the same Stop - WUF never rose
  - and the sleep ran to the RTC wake-up timer's full length, with that
  timer as the control that the Stop itself was working. The difference
  from the RTC's negative result above is exactly the one the erratum
  names: a USART makes a clock request and the RTC makes none. **And
  HSIKERON does not rescue it**: the same leg with HSI16 kept running
  still did not wake, so 2.2.4 reaches further than the request path.
  Recorded as measured, not explained. **THE WAY ROUND IT IS THE
  KERNEL**: the same divided HSI with the USART kernel-clocked by the
  LSE wakes on the start bit and keeps every frame - measured with the
  far chip as the sender on USART1
  ([usart.md](usart.md)), the HSI16 kernel failing the same leg. A
  program that divides HSISYS and wants a USART wake puts that USART on
  the LSE; `Usart::wake_from_stop()`'s comment says the same where the
  wake is armed.
- **WUF IS A LEVEL LIKE ORE**, and a handler that leaves it standing
  with WUFIE set re-enters until the watchdog reboots the board. The
  signature under halt-and-dump is IPSR 44, ISR bit 20 standing and the
  wake counter frozen at one. The `Uart` task clears it when the
  wake option is named; anything arming the wake through the RESOURCE
  under a task that was not compiled for it owes the clear itself.

LETTER `k` OF `test_stm32_sleep` JUDGES THE WAKE WITH NO SECOND CHIP; it has
not run yet, and the figures above were read by other programs. LPTIM1, on
the crystal, counts through the Stop and drives one low pulse on PB0,
which a jumper takes to USART1's RX: a start bit and four zeros, so the
character 0xF0. On the LSE at 2048 baud and on HSI16 at 9600 it judges
that the Stop lasted until the pulse and not until the RTC's backstop,
that `wakes()` moved by one and that the character is whole. The case of
ES0548 2.2.4, HSI16 with HSISYS divided by 4, is printed and not judged.

Three rules for a letter that measures a sleep: a console DRAIN placed
between arming a deadline and stamping the wall puts tens of
milliseconds INSIDE the measurement (enough to make a 500 ms event look
25 ms early); a verdict printed between `arm()` and `disarm()` is four
milliseconds of frozen span the resync then hands back; and a shared interrupt vector whose body is chosen by a variable
must have that variable set by every letter that drives the peripheral
by hand, or a warm run inherits the previous letter's behaviour.

## On the STM32G071RB

`test_stm32_sleep` runs on the Nucleo-G071RB (DEV_ID 0x460, REV_ID
0x2000) and scores **50/50**, every letter and every verdict the G0B1RE
gives: all four depths, both sites, the entry preconditions, the flash
power-down and the Standby and Shutdown letters outside `z`. Measured
there, one arm-sleep-wake round costs **7933 us in Sleep, 7964 in Stop 0
and 7993 in Stop 1** (the same 7993 with the flash powered down), and a
250 ms Stop 1 with the kernel tick still armed lasted its full 250 ms
with DBGMCU_CR.DBG_STOP clear - the same two states this suite measures
on the other die.

**AND THE TWO DIES DO NOT AGREE ABOUT WHAT A SHUTDOWN WAKE LOOKS LIKE.**
A STANDBY wake is the same on both: `PWR_SR1.SBF` stands and RCC_CSR
names no reset source at all, so a deep wake is invisible to the reset
chapter's own register. A SHUTDOWN wake is not. On the G0B1RE it looks
exactly like the Standby one - SBF standing, RCC_CSR empty. On the
G071RB it is **4.3.9's power-on reset, literally**: SBF is CLEARED with
everything else and RCC_CSR comes up holding **PWRRSTF with the
catch-all PINRSTF beside it** (0x0C00 0000). So the evidence a deep wake
leaves is an EXCLUSIVE OR across this family, which is how letter `u`
judges it: something is always left behind, and exactly one of the
two things is - a boot that reads only SBF is reading the wrong register
on half the family. Neither register tells Standby from Shutdown on
either die, which is why a program that has to know leaves itself a note
in a backup register, as this letter does.

**TWO PER-PART FACTS the reserve reads and this suite judges rather
than assumes**: the G071 bonds FIVE of the six wake-up pins (WKUP3 is the
G0B1/G0C1's) and has no PWR_PUCRE/PDCRE, port E being absent - so
`pwr_wakeup_pin_count()` is 5 there and 6 on the G0B1RE, and a pin the
part has not got is REFUSED rather than written.

## On the STM32G031K8

`test_stm32_sleep` scores **50/50** in `z` on the Nucleo-G031K8 (DEV_ID
0x466, REV_ID 0x1003), with `s` 6/6 and `u` 6/6 outside it, the ladder,
the two sites and the vote round all as they are elsewhere. Its wall is
the RTC on the **LSE crystal**, the timed site states 32800 Hz for it
as on the other two boards, and a 500 ms deadline through Stop 1
matures at **501 ms** of that wall with six 150 ms rounds at 150..151 ms
and none early.

**WKUP1, WKUP2, WKUP4 AND WKUP6 - four of the six.** The G071 bonds five
and the G0B1/G0C1 all six, so letter `a`'s census walks all six in turn
and claims that each one the reserve names takes the enable and each one
it does not is refused, which is one claim on all three parts instead of
a minimum no small package can meet.

**SHUTDOWN POWERS THE LSI DOWN, SO AN RTC ON LSI CANNOT END ONE.**
DS12992 3.7.4 names the LSI beside the PLL, the HSI16 and the HSE in
Shutdown's list of what is switched off, where the Standby paragraph
above it does not - and it is measurable: a Shutdown entered with the
RTC on LSI and the wake-up timer armed for one ck_spre period leaves the
board silent until NRST brings it back, four minutes later on the bench.
So letter `u` SKIPS BY NAME whenever the wall is on LSI, and runs
where it is on the crystal - which on this board it is: **6/6**, the
Shutdown ended by the wake-up timer 1485 ms of calendar later, and the
wake reported as a literal power-on reset (RCC_CSR 0x0C000000 = PWRRSTF
+ PINRSTF, SBF clear), the G071's signature and not the G0B1's; letter
`s` - Standby, where the LSI would survive too - scores 6/6 with
**PWR_SR1.SBF standing and RCC_CSR empty**, the G0B1's. The exclusive-or
letter `u` judges holds on all three dies.

## Not covered yet

Driver gaps (this chapter's option space the stratum does not touch):
- **The VBAT charger** (PWR_CR4.VBE/VBRS): it drives current into a
  battery this desk has not got.
- **The BOR levels**: they are OPTION BYTES, and writing one belongs to
  the flash chapter's provisioning verb, not to a register here.
- **SLEEPONEXIT and SEVONPEND**: two Cortex bits whose use is a kernel
  design decision - brio's loop returns to the idle path rather than
  staying in a handler - and not a power one.
- **Low-power run and Low-power sleep as a RUNG**: no sleep site takes
  them, because putting a whole program at 2 MHz is not something a
  sleep site may do behind an application's back. Low-power run is a
  RATE instead - `PowerRegime::low_power_run` on a `Clock<>` in
  [clock.md](clock.md), where the ordering rules of 4.3.2 and 4.1.4 are
  sequenced by the task and measured; Low-power sleep (a WFI from
  low-power run) is what a `SleepDepth::light` idle becomes there and
  is not staged as such.

Implemented, not bench-verified: `sram_retention` across a real Standby,
`sampled_supply_monitor`, the VDDIO2 monitor, the DAC supply monitor,
and the Standby pull registers with APC actually set. `Pwr::range(2)`,
`low_power_run` both ways, VOSF and REGLPF are bench-driven by the
dynamic clock's suite ([clock.md](clock.md)), which also found THE PART
WAKES FROM A STOP 1 IN LOW-POWER RUN WITH HSIDIV KEPT (4.3.6): LPR and
REGLPF standing after the wake, SYSCLK on HSISYS/8 - and that a Stop 0
ARMED from low-power run stops the clocks like any Stop and wakes back
into low-power run; which regulator held VCORE during it is not
observable from a register (a meter question).

The LPTIM site's own gaps: letter j states LPTIM1 on the LSE for every
board (each fits a crystal), so LPTIM2 as the site's instance and the LSI as
its source are configurations the family fixture compiles and the negatives
fence, and never ran; and the
once-a-lap wake that consequence 1 predicts (a standing compare firing
64 seconds after a deadline-less round) is argued from the registers
and has not been sat out on the bench. That match is served as a lap:
`alarm_armed()` rises only once the round's own compare has landed (its
CMPOK served) and falls at disarm(), and `isr()` takes a compare match
with it down for a lap - acknowledged, the clock restored, the Stop and
the round's baseline left alone - where it used to consume the baseline
and put the machine back on Sleep. Letter j stages it awake (a compare
placed, the round disarmed, a Stop armed with nothing waiting, the old
compare's count waited past, the site judged still armed for a Stop); it has
not run on a board.

The serial wake's own gaps: letter `k` of `test_stm32_sleep`, its
repeatable proof, has not run; USART3's EXTI line is published and never
armed (USART2 woken from Stop 0 by a host's byte, USART1 from Stop 0 and
Stop 1 by the far chip - [usart.md](usart.md)); an LPUART has
been woken from Stop 1 alone; and nothing REFUSES a USART wake on an
HSI16 kernel under a divided HSI - `Pwr::stop_hsidiv_hazard()` answers
the question at run time, and a compile-time refusal is born with the
first `Clock` that divides HSISYS (none does today).

Not stageable on this desk, and said so rather than left silent: the PVD
crossing and the wake-up PINS (both want a supply or a wire this bench
does not have), and SLEEP CURRENT, which is the number this whole
chapter exists for and which needs a meter on the supply - a bench of
its own, not a letter of this suite.
