# CLKCTRL - the clock controller (AVR DA, DB and EA)

This document is for every programmer of the stratum, because the clock
is the first thing every program does: it sets the rate the CPU and the
peripherals run at (CLK_PER) and states that rate, once, as a type that
every clocked driver computes its divisors from. `avrxt/clock.hpp` has
the controller's blocks as resources - `Oschf`, `Osc32k`, `Xosc32k`,
`Xoschf`, `Pll`, `MainClock`, `ClockTimebase` and `ClockFailure`, each a
monostate (a class whose state is static, with no instances) over one
block's registers, present where the part has the block - and two tasks
over them (a task, in brio, is the driver layer over a resource that a
program names and calls; these two are called from `main()`, and the
second from an active object too, a component of a brio program with
its own event queue, served one event at a time by the kernel,
[../learn/introduction.md](../learn/introduction.md)): `Clock`, the static main
clock, whose rate `hz` is a compile-time constant, and `DynamicClock`,
which changes the rate under a running program after telling every
driver it lists. `avrxt/delay.hpp`'s `delay_us(clock, us)` waits by the
same rate. The model behind both, one rate truth in a static and a
dynamic regime, is [design/clock.md](../design/clock.md).

The smallest use is the clock of the AVR128DB48 board, from "How to use
it" below:

```cpp
using SysClock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;   // PA0/PA1 crystal
constexpr SysClock clock;
int main() {
    const bool from_crystal = SysClock::init();   // false: OSCHF at 24 MHz instead
    Serial::init(clock, 460800);
    ...
}
```

Line by line: `SysClock` names the clock type - the source, XOSCHF's
crystal on PA0/PA1, and its rate; the third argument, the main
prescaler, is left at its default `ClockDiv::div1`, so `SysClock::hz`,
CLK_PER, is the constant 24000000 the compiler folds into every divisor
computed from it. `clock` is an empty tag object of that type: the
argument a driver's init takes so that it learns, at compile time, which
clock it runs under; it holds no data. `SysClock::init()` brings the
hardware to that rate: on the DB it sets OSCHF to 24 MHz and selects it,
then starts the crystal, waits for it and switches to it; it returns
true when the crystal runs, and false when the crystal did not start,
OSCHF at the same 24 MHz then staying the main clock, so `hz` is still
true to OSCHF's accuracy. `Serial::init(clock, 460800)` is the first
driver's init, a `Uart` ([usart.md](usart.md)) computing its baud
divisor from `SysClock::hz`. The other two dies spell the same lines
with their own sources: the AVR128DA48 board's is
`Clock<ClockSource::external, 24'000'000>`, an external clock into PA0;
the AVR64EA48 board's is `Clock<ClockSource::crystal, 20'000'000>`, its
20 MHz quartz on a part whose OSCCFG fuse runs OSCHF at 20 MHz, where
`init()` reads the fuse first and also writes MCLKTIMEBASE ("The AVR EA"
below).

What decides correctness even there:

- **`SysClock::init()` first, before every driver's init.** A driver
  reads the rate from the type, not from the hardware, and nothing
  checks the order: a `Uart` initialized before the clock computes its
  divisor for 24 MHz while the part still runs at its reset clock (OSCHF
  at 4 MHz on the DA and the DB, so a sixth of the baud asked; on the
  AVR EA OSCHF at the fuse's rate over 6), and nothing refuses it. The
  divisor is right once `init()` brings CLK_PER to `hz`; what the driver
  did before that ran at the wrong rate.
  `delay_us` called before the init counts cycles of a rate the part
  does not run at either.
- **OSCHF must be able to produce CLK_PER**, because OSCHF is the
  fallback that keeps `hz` true when an external source does not start.
  On the DA and the DB the source rate must be one OSCHF runs at (1, 2,
  3, 4, 8, 12, 16, 20 or 24 MHz), and the type refuses any other at
  compile time. On the AVR EA OSCHF runs at the one rate its OSCCFG fuse
  chooses, 16 or 20 MHz: the type names that rate as a claim (an
  internal source's own rate, or the fourth argument `oschf_hz` beside a
  crystal or a clock), the compiler checks that it is 16 or 20 MHz and
  that a prescaler takes it to `hz`, and `init()` reads the fuse; on a
  mismatch it writes nothing and returns false, the part stays at the
  fuse's rate over 6 and every divisor computed from `hz` is wrong. A
  program that discards the answer of `init()` does not see it.
- **The source's pads.** The crystal takes PA0/PA1 and an external clock
  PA0, which leave the PORT while XOSCHF is enabled; the DA has no
  crystal oscillator, and a `crystal` source does not compile there (its
  24 MHz input is `ClockSource::external`).
- **The part's maximum.** CLK_MAIN is refused at compile time above
  24 MHz on the DA and the DB and above 20 MHz on the AVR EA; the EA's 20
  MHz needs a 4.5 V supply, which no code checks ("Not covered yet").
  A build that defines `F_CPU` must define it equal to `hz`, or `Clock`
  does not compile.

The rest of this page, in order: the documents of record; what the
silicon does on the DA and the DB (the sources, the main clock, clock
failure detection, the DB's errata); the types and verbs; how to use
it, one example per use; the bench findings on the AVR128DB48 and the
AVR128DA48, with the PLL measured through the TCD and the task's two
deliberate restrictions; the AVR EA's chapter (its differences, its
offer item by item, its verbs, its use, its cost and its bench
findings); and what is not covered.

## Documents of record

AVR128DB28/32/48/64 data sheet DS40002247B
(CLKCTRL chapter, electricals 39.10 and 39.3), errata DS80000915F
(2.5.1-2.5.4); for the DA parts DS40002183A (CLKCTRL chapter 11,
electricals 37.5.1) and DS80000882C (2.4.1); for the AVR64EA28/32/48
DS40002443A (chapter 12, the OSCCFG fuse 8.8.2.3, electricals 35.10) and
DS80001048D (no CLKCTRL item) - the EA's chapter is its own section
below. Driver: `avrxt/clock.hpp` (resources `Oschf`, `Osc32k`,
`Xosc32k`, `Xoschf`, `Pll`, `MainClock`, `ClockTimebase` (EA),
`ClockFailure`; tasks `Clock`, `DynamicClock`), `avrxt/delay.hpp`; the target-independent contracts in
`util/clock.hpp`. The clock model (one rate truth, static and dynamic
regimes, the switch that asks, then tells) is [design/clock.md](../design/clock.md); this page is the
peripheral. Reference test: `test_avr_clock` (CLKOUT on PA7 to an
oscilloscope, on the board whose PA7 is free); the dynamic regime is bench-verified under a running
console (24 -> 12 -> 2 MHz at 115200). The suite is driven from its
console a letter at a time - a letter is one command key of the suite's
console and the group of verdicts it runs: `1` to `7` on the DA and the
DB, with `8` and `9` on the board that fits a 32.768 kHz crystal (the
AVR128DA48 board), and `r` and `1` to `8` on the AVR EA. A board whose
crystal is fitted but does not run says so in its board file
(`board::xosc32k_runs` false, the AVR64EA48 board's) and every verdict
that needs the crystal running declines there, with that reason; `a` runs every
letter the image carries (this suite has no `z` or `y` set), and `s`
toggles, on the DA and the DB, a step mode in which each rate is held
until a key.

## What the silicon does

This section is the DA's and the DB's; the AVR EA's differences are its
own section, "The AVR EA" below.

The clock controller feeds CLK_MAIN, and from it CLK_CPU and CLK_PER
(the same rate on this family), from one of four sources through a
prescaler; other clocks run asynchronously to it (the RTC's, the WDT's,
the BOD's, the TCD's). The clock-control registers are protected
(CCP: a key written to CPU.CCP within four instructions of the access
- `_PROTECTED_WRITE`; interrupts are ignored for those four
instructions, DS40002247B 7.4.6), all but three (DS40002247B 12.5.5,
12.5.6, 12.5.8): the tune register OSCHFTUNE and the flag register
MCLKINTFLAGS, which the driver writes with a plain store, and the
status register MCLKSTATUS, which it only reads. After any reset the
device runs from OSCHF at 4 MHz (or from OSC32K, per the OSCCFG fuse).

**Sources.**

| Source | What | Rates | Notes |
|--------|------|-------|-------|
| OSCHF | internal HF oscillator | 1, 2, 3, 4, 8, 12, 16, 20, 24 MHz | calibrated +-2 % (60 C), +-3 % (85 C), +-5 % over VDD and temperature at >= 4 MHz; 1-3 MHz +-6..10 %, uncalibrated. Manual tune -32..+31 steps of ~0.4 %; auto-tune against a 32 kHz crystal. Starts in 24-30 us from idle/standby, 220-600 us from power-down |
| OSC32K | internal 32.768 kHz ULP | 32.768 kHz | 29.5 .. 36 kHz (+-10 %); also feeds RTC/WDT/BOD; 950 us start-up from power-down |
| XOSC32K | crystal on PF0/PF1, or a 32.768 kHz clock on PF0 | 32.768 kHz | start-up 1k..64k cycles selectable (300 ms typ., 1 s in low-power mode); load 18 pF (8 pF low-power); the RTC's precise clock and OSCHF's auto-tune reference |
| XOSCHF | crystal on PA0/PA1 (DB only), or a clock on PA0 | crystal 4-24 MHz, clock up to 32 MHz | frequency-range setting (drive), start-up 256/1k/4k cycles; the pins leave the PORT while enabled |
| PLL | x2 or x3 from OSCHF or XOSCHF | in 16-24 MHz, out 32-48 MHz | lock ~10 us; clocks the TCD only - it is not a main-clock source; runs only while the TCD requests it. With SOURCE = XOSCHF it runs only from an external clock, never a crystal (errata 2.5.4): `Pll::start` refuses that combination |

**Main clock.** `CLKSEL` picks OSCHF / OSC32K / XOSC32K / EXTCLK (the
XOSCHF block: crystal or external clock per its source bit); the
prescaler divides by 1, 2, 4, 6, 8, 10, 12, 16, 24, 32, 48, 64;
CLK_MAIN must not exceed 24 MHz (at any VDD from 1.8 to 5.5 V).
Switching is safe at run time: the source to switch to must be running
(an external one stable) before it is selected - a selected source
that never toggles leaves a switch pending that only a reset clears;
SOSC says a switch is in progress. `CLKOUT` puts CLK_PER on PA7.
Each oscillator has a RUNSTDBY bit: on, it runs even when nothing
requests it (so a later request sees no start-up time) and in standby
sleep; off, it runs only when requested. The main clock itself always
runs in active and idle, and in standby only if requested.

**Clock failure detection** (the DB and the EA; the DA has none). The CFD watches one source - the main
clock, XOSCHF or XOSC32K - for edges; after 8 reference-clock cycles
of silence it sets a flag, raises an interrupt (regular `CLKCTRL_CFD`
or the NMI) and, if the main clock is the one watched, forces CLKSEL
back to the start-up source at its reset rate and disables CLKOUT. The
start-up source is OSCHF: 4 MHz on the DB, the fuse's rate on the EA. On
the DB the OSCCFG fuse may name OSC32K instead (8.8.2.3); `DynamicClock`
selects OSCHF at 4 MHz itself, in the failure's interrupt, whatever it
finds there: the failure overwrites CLKSEL at one instant, and a store of
an older value behind it, a start's selection or `clkout()`, would select
the crystal again. Over a crystal that gives no more edges such a store
leaves a switch that waits: no other selection is taken (12.3.2, and so
measured), and the core stays on OSCHF at its reset rate. The chapter
(12.3.7.1) names nothing else that changes: the driver takes XOSCHF to
stay enabled. Of the main prescaler it does not speak, and it
returns to its reset value, no division on the DB and /6 on the EA, which
from a low rate would RAISE the rate (a DB at 24 MHz over 64 finds itself
at 4 MHz): the interrupt writes the prescaler on record back. A standing
flag asks for its interrupt only while the detector is enabled.
A test bit forces the condition. The interrupt
re-triggers every ten OSC32K cycles while the condition holds. Once
enabled with the NMI type, the CFD registers are read-only until a
reset - a lock-in for safety-critical use.

**Errata (DS80000915F, the DB's).** 2.5.1 (A4): EXTS not set for an external
clock with RUNSTDBY and no requester - request it (RTC/TCD) before
checking. 2.5.2 (A4): RUNSTDBY does not keep external sources on in
sleep. 2.5.3 (A4/A5): PLLS never set with RUNSTDBY and no requester.
2.5.4 (A4/A5): the PLL does not run from an XOSCHF crystal, only from
an external clock. Bench silicon: A5.

## Types and verbs

Resources - thin typed views of the controller's blocks (every write to
a control register through CCP; `Oschf::tune()`, `ClockFailure::clear()`
and, on the EA, `ClockTimebase::write()` store to an unprotected
register directly):

| Resource | Verbs |
|----------|-------|
| `Oschf` | `set_hz(hz)` (one of the nine rates; immediate, also while it is the main clock; false, touching nothing, for a rate OSCHF does not produce), `run_standby(bool)`, `autotune(bool)` (needs a running XOSC32K; the clear waits 5 us for the auto-tune's value to land in TUNE, so a `tune()` right after it holds), `tune(-32..31)` / `tune()`, `stable()` |
| `Osc32k` | `run_standby(bool)`, `stable()` |
| `Xosc32k` | `start_crystal(Xosc32kStartup, low_power, run_standby)`, `start_external(run_standby)` (both stop a running oscillator first: CSUT/SEL are latched while enabled, so the new configuration always lands - at the price of the start-up time again), `stop()`, `enabled()`, `stable()`, `wait_stable(spins)`, `force_on(bool)` / `forced_on()` (RUNSTDBY on a running oscillator). `stable()` answers only while something REQUESTS the oscillator or it is forced on (below) |
| `Xoschf` (DB, EA) | `start_crystal(hz, XoschfStartup, run_standby)`, `start_external(hz, run_standby)` (both stop first: SELHF/FRQRANGE/CSUTHF are latched while enabled), `stop()`, `enabled()`, `stable()`, `wait_stable(spins)`, `range_for(hz)` |
| `Pll` (DA, DB) | `start(PllSource::oschf/xoschf, PllMultiplier::x2/x3, run_standby)` -> bool (false, writing nothing, when the source cannot drive the PLL on this silicon: errata 2.5.4), `source_ok(PllSource)`, `stop()`, `locked()`, `multiplier()`, `source()`; the arithmetic `pll_output_hz(in_hz, mul)` (0 outside the specified 16-24 MHz in / 32-48 MHz out) |
| `MainClock` | `select(MainSource::oschf/osc32k/xosc32k/extclk)` -> bool (switch completed), `source()`, `switching()`, `prescale(ClockDiv)`, `clkout(bool)` (PA7) |
| `ClockFailure` (DB, EA) | `watch(CfdSource::main/xoschf/xosc32k, forced)` (`forced`: the test bit in the same store, 12.3.7.3.1's run-time test of a non-main source), `stop()`, `interrupt(on, nmi)`, `test(force)`, `failed()`, `clear()`, ISR body `cfd()` -> the main source now in effect |

Tasks - what an application names ([design/clock.md](../design/clock.md)):

| Task | Verbs |
|------|-------|
| `Clock<ClockSource, source_hz, ClockDiv, oschf_hz>` | `init()` -> bool (running from the requested source), `matches_fuse()` (true where FRQSEL sets OSCHF's rate; the EA's one fuse read), `hz`, `is_static = true`; `oschf_hz` the fallback's OSCHF rate, the source's own on the DA/DB and the fuse's claim on the EA (below); sources `internal`, `crystal` (DB, EA), `external` (DB and EA via XOSCHF; DA directly on PA0, asked of TCD0 first because EXTS answers only while the clock is requested, and selected only when it answers), `osc32k`, `xosc32k` (forced on while it is waited for, the force dropped once the main clock requests it; the wait runs on OSC32K, selected first and forced for it, the force given back when the crystal takes over and kept with OSC32K as the fallback; a running watchdog kicked through the wait in Normal mode, the wait cut to half its period in Window mode) |
| `DynamicClock<Boot, Users...>` | `init()`, `init<hz>()` / `init(hz)` (a starting rate), `hz()`, `state()`, `run_begins()`, the keyed `set(RateKey, hz)` -> `RateChange` (the power manager's clock round, the one switch), `failure_isr()` and `follow_failure()` (the DB and the EA), `can_run_at(hz)`, `lists<U>`; `is_static = false` |
| vocabulary | `ClockDiv`, `clock_divisor()`, `div_for()`, `oschf_frqsel()` (DA/DB), `clock_timebase_for()`, `MainSource`, `CfdSource`, `PllSource`, `PllMultiplier`, `Xosc32kStartup`, `XoschfStartup` |
| waits | `delay_us(clock, us)`, `delay_us_runtime(cycles_per_us, us)`, `cycles_per_us(hz)`, `delay_cycles(n)` (raw cycles: for clocks below 1 MHz) (`avrxt/delay.hpp`) |

## How to use it

**The static main clock** - the one line every application has:

```cpp
using SysClock = brio::Clock<brio::ClockSource::crystal, 24'000'000>;   // PA0/PA1 crystal
constexpr SysClock clock;
int main() {
    const bool from_crystal = SysClock::init();   // false: OSCHF at 24 MHz instead
    Serial::init(clock, 460800);
    ...
}
```
Other fixtures: `Clock<ClockSource::internal, 4'000'000>` (no external
parts, the reset rate), `Clock<ClockSource::external, 16'000'000>` (a
clock on PA0), `Clock<ClockSource::internal, 24'000'000, ClockDiv::div6>`
(24 MHz oscillator, 4 MHz CLK_PER), `Clock<ClockSource::osc32k, 32'768>`
(a 32 kHz main clock for a sleepy application - the USART cannot
follow it, and a 1024 Hz tick interrupt cannot be served at 32 cycles
per tick: `Ticker::pause()` first, `delay_cycles()` to wait, the RTC
hardware keeps counting).

**The dynamic regime** (rate changes under a running program):

```cpp
using Boot = brio::Clock<brio::ClockSource::crystal, 24'000'000>;
using SysClock = brio::DynamicClock<Boot, Serial, Adc<0>>;   // the users it commits
SysClock::init();                    // 24 MHz (or init<4'000'000>(): start at 4)
brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::reply_to<Me, brio::RateOutcome>()});   // during run(): the one switch, a clock round
                                     // the round: the users asked, the prescaler, then told
```

**A 32 kHz crystal** for the RTC and for OSCHF auto-tune, started
FORCED ON - nothing requests it yet, and unrequested it does not run:

```cpp
Xosc32k::start_crystal(Xosc32kStartup::cycles64k, false, true);   // forced on
...
if (Xosc32k::wait_stable()) Oschf::autotune(true);   // OSCHF trimmed against it
Ticker::init();                      // the RTC driver picks XOSC32K when it is stable
```

`wait_stable()` polls up to 0x00FFFFFF times, seconds, and a watchdog
running meanwhile is served: kicked at every poll in Normal mode; in
Window mode the crystal is asked once and the answer is false, this verb
not knowing the CPU's rate to time half a window (`SourceWait` in
`avrxt/clock.hpp`). A program under a windowed watchdog starts its
crystal before it arms the window, or waits for it in its own loop.

**Trimming OSCHF by hand** (a few tenths of a percent per step):

```cpp
Oschf::tune(+3);                     // ~+1.2 %
```

**CLK_PER on a pin** (PA7) to measure it:

```cpp
MainClock::clkout(true);
```

**Clock failure detection** in a safety-minded application: watch the
crystal, take an interrupt, let the hardware fall back to OSCHF, and
answer through the clock type. A fixed `Clock`'s `failure_isr<P>()`
answers with a clock fault (`CrystalFaultPanic<P>`, a panic by
default); a `DynamicClock`'s `failure_isr()` selects OSCHF, where a store
has covered the fall's own selection, writes the prescaler back,
which the fall has reset, and records the fall - the
state `failed`, the rate OSCHF's reset rate over the prescaler in force
(4 MHz over it on the DB, the fuse's rate on the EA) - and
`follow_failure()` tells every user, in main context
([../design/clock.md](../design/clock.md), "Three situations"):

```cpp
// excerpt: SysClock a DynamicClock over a crystal boot, Supervisor an
// active object of the program's whose ClockLost handler calls
// SysClock::follow_failure()
ClockFailure::interrupt(true);              // regular interrupt (nmi=true locks the config)
ClockFailure::watch(CfdSource::main);
ISR(CLKCTRL_CFD_vect) {
    if (SysClock::failure_isr()) { brio::post<Supervisor>(ClockLost{}); }
}
// the kernel tick (RTC) is unaffected; until the forced commit every
// delay_us() runs on the failed rate's index, longer, never shorter
```

A failure can also land while `DynamicClock` is still bringing a rate up.
Its sequences go on after the interrupt has returned, so each one asks,
as its last act, whether the crystal was lost on the way, and ends on
OSCHF at its reset rate with `hz()` that rate over the prescaler read
back:

- **`init()` and `init(hz)`** answer false, `state()` is `failed`, and
  `follow_failure()` is owed before another start. The question reads the
  detector's flag as well as the interrupt's record, so a start before
  `sei()`, whose vector is still waiting, answers false too. It does not
  read CLKSEL, which the start itself has written. A failure that comes
  behind the question finds the start made and its answer true; it is the
  program's failure vector that tells, as at any later moment.
- **A clock round** answers `failed`, whether the failure landed while
  the prescaler moved or while the users were being told. In the second
  case some of them hold the divisors of a rate that is gone:
  `follow_failure()` gives every user the fallback's.
- **A start over a failure nobody has followed** answers false and does
  nothing: call `follow_failure()` first, then `init()` to bring the
  crystal back. The users then hold the fallback's divisors over a core
  at the crystal's rate, a console at the wrong baud among them, until
  they are told: the next clock round does it, or, before the kernel
  runs, each driver's own `init(clock)` or `commit(SysClock::hz())`.
- **An interrupt that comes late**, the failure having fallen while
  interrupts were masked: its flag is taken down by `follow_failure()` and
  by the beginning of a start, the two places where the failure it tells of
  is dealt with. So a flag the interrupt finds is always a failure to
  record, whatever CLKSEL reads. The price is the detector's own run-time
  test over another source (12.3.7.3.1), which raises the same flag and
  leaves the main clock where it is: make it with the interrupt off and
  poll the flag, or the clock takes it for the main clock's failure and
  goes to OSCHF.
- **`MainClock::clkout()`** reads, changes and stores the register that
  holds CLKSEL too, inside the one protected window in which no interrupt is
  taken, the NMI included (7.4.6). What is left is the silicon's own move
  in the cycles between that read and that store: the interrupt, right
  behind, records the failure and selects OSCHF again. Over a crystal that
  is really dead the switch to it stays waiting until a start brings it up;
  a crystal that came back by itself before that would take the core with
  it, unrecorded.

A start whose crystal never comes up is not a failure of this kind: no
detector has anything to report, `init()` answers false from OSCHF at the
crystal's nominal rate, and `hz()` is true. After a failure the same
false leaves the clock where `init()` told the users it is, and
`init(hz)` does not move the prescaler to `hz`.

**The PLL** - the TCD is its only consumer on this silicon, and the
only way to clock a timer above CLK_MAIN's 24 MHz ceiling. Set OSCHF
to 16-24 MHz first (it is the PLL's input, not the main clock's), then
start the PLL and point the TCD at it ([tcd.md](tcd.md)):

```cpp
Oschf::set_hz(24'000'000);                                    // the PLL's input
Pll::start(PllSource::oschf, PllMultiplier::x2);              // 48 MHz out
TcdPwm<TcdRoute::def>::init(clock, {.clock = TcdClock::pll, .source_hz = 48'000'000,
                                    .hz = 100'000, .dead_time_ticks = 24});
// PLLS sets as soon as the TCD requests it; it stays 0 until then.
```

## Bench findings (`test_avr_clock`, rev A5, CLKOUT on PA7)

- Every OSCHF rate (24, 20, 16, 12, 8, 4, 3, 2, 1 MHz) and every main
  prescaler (24 MHz / 1 .. 64, down to 375 kHz) appears on CLKOUT as
  expected; the console (9600 baud, retuned before each switch)
  follows all of them.
- The 24 MHz crystal reads 23.995 MHz on the bench scope (the
  instrument's 200 ppm, not the crystal's).
- OSCHF manual tune at 16 MHz is NOT 0.4 %/step over the range: -32 ->
  14.56 MHz (-8.8 %), -16 -> 15.22 (-4.7 %), 0 -> 15.97 (-0.2 %), +31 ->
  17.96 (+12.4 %): about 0.28 %/step downward, 0.4 %/step upward (the
  data sheet's "0.4 % typ." holds upward). The suite retunes its
  console to these measured rates and stays readable at every step.
- OSC32K as the main clock runs (and the Ticker must be paused: a
  1024 Hz ISR cannot be served at 32 cycles per tick).
- XOSC32K never reports stable on the AVR128DB48 board (no 32 kHz
  crystal fitted), forced on or not.
- On the AVR128DA48 board (REVID 0x17), with a 32.768 kHz crystal and an
  external 24 MHz clock fitted: THE TWO EXTERNAL SOURCES ANSWER ONLY
  WHEN REQUESTED. XOSC32K enabled with RUNSTDBY clear never reported
  stable; forced on (RUNSTDBY) it did, a little over a second at 64k
  cycles of start-up. With a clock on PA0 nobody had requested, EXTS
  read 0; with TCD0 on EXTCLK and enabled, EXTS was set within three
  polls - the probe `Clock<external>::init` now makes on the DA before
  it selects the source, and the main clock then runs from it (the
  console at 460800 on the external 24 MHz).
- Clock failure, forced with the test bit while watching the main
  clock: CLKSEL falls back to OSCHF AND the OSCHF frequency is reset to
  4 MHz (FRQSEL reads 0x3 afterwards - the data sheet's "Reset
  frequency" is literal), CLKOUT is disabled by hardware, the regular
  interrupt fires every 305 us (= 10 OSC32K cycles: 1638 hits in 500
  ms) while the condition holds; clearing the test bit, the flag, and
  re-initialising the clock recovers fully.
- **A failure inside a start or a round** (`test_avr_clock` letter c,
  60 runs of 60 on the AVR128DB64, a 24 MHz crystal). Forced with
  the test bit at growing leads, 1723 of 5760 failures landed inside `init()`
  and 2294 of 5760 inside `init(hz)`. Each left the core on OSCHF, `hz()` and
  the index the silicon's own, and the answer false, but for those behind
  the start's last question: 40 in all, at most three a walk. Forced
  in a round's user, asked or told, 960 of 960 answered `failed`. Placed
  every 2 to 5 cycles from the crystal's EXTS to the end of each sequence,
  the same; the window behind a start's last question, where it answers
  true, is 25 cycles of `init()` and of `init(hz)` in the release listing.
- **The test bit strikes over OSCHF as well**, ahead of the crystal's
  selection, where no crystal's failure can fall: 2175 of the 4017 inside a
  start found the crystal not ready. The start answers false on the
  fallback all the same, and so it does where its own selection of the
  crystal covers the failure: that came seven times by itself in the 120
  walks, and 480 of 480 staged.
- **The time the test bit takes**, the main clock watched: 12 OSC32K cycles
  over OSCHF, 62 over the crystal, counted on the RTC, 24 strikes each, one
  cycle fewer in three of the 48.
- **A CLKSEL stored over a failure**, interrupts masked between the two:
  recorded by the interrupt, 480 of 480, the crystal live, and CLK_PER
  counted over two ticks is `hz()`. The same with PA0 made a clock's input
  with no clock on it: the interrupt's own selection of OSCHF is not taken,
  MCLKSTATUS keeps the switch waiting, the core runs OSCHF at 4 MHz over
  its rung, and the next start brings the crystal back, 480 of 480.
- **XOSCHF disabled while it is the main clock is no failure to the
  detector**: enabled and watching a millisecond before, it did not move
  the main clock, and the core stood until the watchdog's reset. A crystal
  stopped by its own register cannot stand in for one that fails.
- **The fall resets the main prescaler on the DB as well**: from a core at
  half the crystal's rate the failure's interrupt finds MCLKCTRLB 0x00,
  3466 times of 3466, and leaves the rate's own 0x01. A `delay_us()` of 20
  ms at 1.5 MHz, the crystal failing as it starts, lasts 192 ticks of 1024
  a second: 4 MHz over 16 makes 123 of it, and the tick's own handler,
  about 95 of the 244 cycles between two ticks at that rate, the rest. Left
  at 4 MHz it would end in 9, where 20 ms are 20.
- **A standing flag enters only while the detector is enabled**: raised
  with the vector off or masked, it waits; with the detector stopped no
  interrupt comes once it is let in, and it comes when the detector is
  enabled again. Followed while it stood, and the crystal brought back,
  nothing was recorded, 960 times of 960. The test bit over XOSCHF by its
  own name raised the flag and left the main clock on the crystal, 96 times
  of 96.
- **The detector watching XOSC32K raised nothing** on the AVR128DB64
  board (REVID 0x15, rev A5; `test_avr_clock` letter 6, its crystal
  running and reported stable): CFDSRC 0x2 (XOSC32K), the test bit set in
  12.3.7.3.1's own order - CFDEN cleared, the flag cleared, CFDTST written
  with CFDEN in one store (`watch(CfdSource::xosc32k, true)`) - and the
  flag polled after 20 ms read clear, the main clock untouched; with the
  interrupt then enabled, no entry in 20 ms; the test bit written after
  the enable instead (12.3.7.3.2's order, the main clock's) gave the same
  nothing, and so did the crystal stopped under the watch. The main-clock
  legs of the same letter pass. The letter prints this as a finding and
  judges nothing on this source.
- MCLKSTATUS: OSCHFS reads 0 while OSCHF is not the main clock and
  nobody requests it, RUNSTDBY notwithstanding - the status follows the
  REQUEST, as the register note says of the signal; it reads 1 whenever
  OSCHF is the main clock. PLLS stays 0 without a requester (the TCD).
- **An oscillator's RUNSTDBY, measured through sleep** (`test_avr_sleep`,
  numbers in [platform.md](platform.md)): with the bit CLEAR the
  oscillator really does run only when requested, so an enabled XOSCHF
  whose RUNSTDBY is 0 never reports stable while another source drives
  CLK_PER - selecting it IS the request, and the switch is what starts
  it. With the bit SET it costs nothing to wake from a standby sleep;
  with it clear the restart costs 1.45 ms on this board's 24 MHz
  crystal and 302 us on OSCHF - of which ~270 us is the voltage
  regulator, not the oscillator (`SLPCTRL.VREGCTRL.PMODE = FULL`
  removes it and leaves the data sheet's 24-30 us). That is what the
  task's hard-wired RUNSTDBY buys, and what it costs is standby
  current.
- `Uart::commit` needs TWO frame times after DREIF before the clock
  may change (measured: one frame plus 1 us corrupts the last byte at
  several rates) - the contract is stated in [usart.md](usart.md).

**The PLL, measured through its only consumer** (`test_avr_tcd` test
`f`, rev A5): a TCD cycle of 3200 counter ticks, timed in CLK_PER
ticks against the 24 MHz crystal, gives OSCHF 16 MHz 4808 ticks, x2
2404, x3 1603, and OSCHF 24 MHz 3205, x2 1602. Because every leg runs
from the same oscillator the ratios ARE the multipliers, free of
OSCHF's own error: 2x measures 2.000 and 2.001, 3x measures 2.999, and
16 MHz x3 lands on the same 48 MHz as 24 MHz x2. PLLS sets within one
read of the TCD being enabled on the PLL. Errata 2.5.3 observed
directly: with RUNSTDBY = 1 and no requester, PLLS stays 0 through
65535 polls. Errata 2.5.4 observed as a refusal: with this board's
XOSCHF in crystal mode `Pll::source_ok(xoschf)` is false and
`Pll::start(xoschf, ...)` returns false with PLLCTRLA untouched.

**On the AVR128DA48** (REVID 0x17, rev A7, the board's 24 MHz external
clock into PA0, 5 V; `test_avr_clock` 25 verdicts with the two letters
only the boards with a 32.768 kHz crystal build, CLKOUT on PA7 from boot):

- The OSCHF sweep, the twelve prescalers of the external clock and the
  manual tune behave as on the DB, the console following at 9600; the
  clock failure detector is absent from the part and its letter says so.
- **XOSC32K** forced on comes up within 1.5 s (ten runs of ten).
- **`Clock<xosc32k>` as the main clock** (letter 9, ten runs): `init()`
  reports the crystal, MCLKCTRLA reads XOSC32K, and CLK_PER timed by a
  TCB across 32 periods of a TCD on EXTCLK (1048576 external-clock
  cycles each) reads 45815 ticks against 45813 nominal - **+22 to +43
  ppm**, the two crystals' difference (`test_avr_rtc` letter 9 measures
  it at 38..39 ppm) in steps of the 21 ppm a tick is there.
- **OSCHF runs at EXACTLY the external clock's rate while that clock is
  CLK_PER.** A TCD on OSCHF timed by a TCB at CLK_PER (32768 OSCHF
  cycles a period, eight periods): at TUNE 0, 0 ppm in nine runs of ten
  and -15 in the tenth, where TUNE -1 reads -3436..-3788 ppm and TUNE +1
  +3302..+3664 - a step either side, the oscillator runs free. With OSCHF
  itself as CLK_PER, timed against the 32.768 kHz crystal through the RTC,
  the same TUNE 0 reads -156..-277 ppm whether or not a TCD requests the
  external clock. So OSCHF is pulled onto the external clock when that
  clock is CLK_PER and OSCHF's free-running rate is within a step of it -
  on this die's calibration, at this bench's temperature. An OSCHF
  measured against the DA's external clock near 24 MHz measures the
  lock, not the oscillator (`test_avr_tcd` letter f: OSCHF 24 MHz
  reads 3200 ticks of 3200).
- **Auto-tune** (letter 8, ten runs of ten): TUNE -16 takes OSCHF to
  -49154..-49344 ppm of the crystal; AUTOTUNE then brings it to
  -126..-338 ppm (TUNE settles at 0), keeps it there with a TCD
  requesting the external clock (-126..-300), and OSCHF keeps that rate
  once AUTOTUNE is cleared (-129..-257). With no crystal running the
  auto-tune moves nothing (-48634 -> -48720): 11.5.5's "the crystal must
  be enabled".
- **Clearing AUTOTUNE copies the tune AFTER the write returns**: TUNE
  read in the next instructions still held the -16 written before
  AUTOTUNE was set, and 3 us later the auto-tune's 0. A `tune()` written
  in between was overwritten by the late copy - measured: TUNE 0
  written right after the clear left OSCHF at -4.9 %. `autotune(false)`
  now waits the copy out (120 CPU cycles, 5 us at 24 MHz; the copy
  crosses from the auto-tune's 1 MHz clock); a TUNE of 5 written at once
  after it is kept, eight of eight in each of ten runs.
- **The PLL from the external clock** (`test_avr_tcd` letter f, twelve
  runs): with SOURCE = 1 - the DA's EXTCLK, its only HF input - a TCD
  on EXTCLK counts 3200 CLK_PER ticks per 3200-tick cycle and the same
  TCD on the PLL x2 counts 1600: the multiplier against its own source,
  exact. Errata 2.4.1 (the DA's twin of the DB's 2.5.3) as on the DB:
  PLLS stays 0 with RUNSTDBY and no requester, sets at once with the TCD
  requesting.

The task's two restrictions are DELIBERATE positions, not gaps: it
accepts only source rates OSCHF can also produce, so the CFD
fallback keeps `Clock::hz` true (a 7.3728/11.0592/14.7456 MHz UART
crystal goes through the resources - `Xoschf::start_crystal(hz)`
takes any 4-24 MHz - at the price of a false fallback rate); and it
hard-wires RUNSTDBY on for OSCHF/OSC32K, trading standby power for
no start-up wait - an opt-out knob appears when a sleepy application
asks for it.

## The AVR EA (DS40002443A ch. 12)

The same controller in shape - CLKSEL, the twelve prescalers with the
SAME codes (12.5.2; the header names them `CLKCTRL_PDIV_DIV2_gc` where
the DA/DB's say `CLKCTRL_PDIV_2X_gc`, so `ClockDiv` is written as the
chapter's numbers and `test/family_avrxt/clock.cpp` holds them against both
sets of names), OSC32K, XOSC32K, the clock failure detector, CCP on
every control register - with four differences that make it an engine
of its own:

- **OSCHF runs at ONE rate, chosen by a fuse.** `FUSE.OSCCFG.OSCHFFRQ`
  (8.8.2.3): 0 = 20 MHz, 1 = 16 MHz; OSCHFCTRLA has RUNSTDBY and
  AUTOTUNE and no frequency field (12.5.8). The CPU reads the fuse at
  0x1052 and only UPDI writes it. The `Clock` type names the rate as a
  CLAIM - an internal source's own rate, or the fourth argument
  `oschf_hz` beside a crystal or a clock (defaulting to the source's
  rate) - asserted to be 16 or 20 MHz; `init()` checks it against the
  fuse with one read (`matches_fuse()`) and on a mismatch writes
  NOTHING and returns false: the part keeps its reset clock.
- **The reset clock is OSCHF over /6** (12.3.3; MCLKCTRLB resets to
  0x11): 3.33 MHz from a 20 MHz fuse.
- **CLK_MAIN tops at 20 MHz, and only from 4.5 V** (35.10.5, table
  35-14: 5 MHz from 1.8 V, 10 MHz from 2.7 V, 20 MHz from 4.5 V,
  -40..85 C; 8 / 16 MHz to 125 C). brio asserts the part's 20 MHz
  (`clk_main_max_hz`, the device tables) and no supply: the rows are
  the reader's.
- **MCLKTIMEBASE** (12.3.6, 12.5.7; not under CCP): the count of CLK_PER
  cycles that is one microsecond or more, rounded UP - the time base the
  ADC's and the PGA's internal timings and the TWI's bus time-out count
  in (31.3.2, 31.3.3.4, 27.3.3.1). Too small (the reset 0 included) makes
  those delays short. It is a CLKCTRL register and a pure function of
  CLK_PER, so the CLOCK owns it: `ClockTimebase` is its resource, every
  `Clock::init()` writes `clock_timebase_for(hz)`, and every
  `DynamicClock` switch rewrites it - BEFORE the prescaler when the rate
  rises, AFTER it when the rate falls, so it never covers less than a
  microsecond. No driver writes it.

**The silicon's offer, item by item:**

| Item | Section | In brio |
|------|---------|---------|
| OSCHF at the fuse's 16 or 20 MHz | 8.8.2.3, 12.3.4.1.1 | used: `ClockSource::internal` with the rate as a claim checked by `matches_fuse()` |
| The main prescaler, /1../64 | 12.5.2 | used: `ClockDiv`, `MainClock::prescale`, the fallback's prescaler resolved at compile time (`div_for(oschf_hz, hz)`) |
| XOSCHF crystal 4-20 MHz on PA0/PA1, CSUTHF 256/1k/4k, RUNSTDBY | 12.5.12, 35.10.3 | used: `Xoschf::start_crystal` (4k cycles by default), `ClockSource::crystal`; no FRQRANGE field on this die (`range_for` is 0) |
| XOSCHF external clock on PA0, up to 20 MHz | 12.3.4.2.1, 35.10.4 | used: `Xoschf::start_external`, `ClockSource::external` (not on the bench board: a crystal sits on PA0) |
| XOSC32K crystal or clock, CSUT 1k..64k, LPMODE | 12.5.11 | used: `Xosc32k`, the DA/DB's resource unchanged (same register) |
| OSC32K | 12.5.10 | used: `Osc32k` |
| Auto-tune against XOSC32K | 12.3.7, 12.5.8 | used: `Oschf::autotune` - the field is two bits in the header (code XOSC32K = 1), one documented: written with the code, cleared whole (the device tables' `oschf_autotune_on/field`); the clear waits 120 cycles for the TUNE copy (0.75 us + 3 CLK_MAIN, 12.5.9) |
| Manual tune, -32..+31, 0.2 % a step typical | 12.5.9, 35.10.1 | used: `Oschf::tune`; bit 5 mirrored into 7:6 by the hardware |
| OSCHFCTRLA bits 3:2 (reset 0x0C on paper, undocumented) | 12.5.8 | declined: never written whole, every write a read-modify-write of the bit it means |
| MCLKTIMEBASE | 12.3.6, 12.5.7 | used: `ClockTimebase`, owned by the clock (above) |
| Clock failure detection: main / XOSCHF / XOSC32K, INT or NMI, test bit | 12.3.5 | used: `ClockFailure`, the DB's resource unchanged; the fallback is OSCHF at the fuse's rate ("at its reset frequency") |
| CLKOUT on PA7 | 12.5.1 | used: `MainClock::clkout`, on from boot in `test_avr_clock`, whose letter 6 B judges the hardware's clear of it at a clock failure |
| The supply grade | 35.10.5 | declined as a parameter (the reader's; above) |
| PLL, FRQSEL | - | absent on this die: `Pll` and `Oschf::set_hz` do not exist here (refused by name) |

**Types and verbs on the EA.** As above, less `Pll`, `oschf_frqsel()`
and `Oschf::set_hz` (absent), plus `ClockTimebase::write(cycles)` /
`read()`, `clock_timebase_for(hz)`, and on `Clock` the fourth argument
`oschf_hz` and `matches_fuse()`. `Clock::init()` sequence: the fuse
check; RUNSTDBY on OSCHF (read-modify-write); the fallback prescaler;
CLKSEL to OSCHF and its status waited; TIMEBASE; then, for a crystal or
a clock, XOSCHF started and EXTS waited (0xFFFF polls), and the switch -
where the fallback's prescaler differs from the source's, the one that
lowers CLK_PER in between goes first.

**How to use it on the EA:**

```cpp
// The bench board: a 20 MHz quartz, the part fused at 20 MHz (the factory OSCCFG 0x00).
using SysClock = brio::Clock<brio::ClockSource::crystal, 20'000'000>;
// The internal oscillator claimed at the fuse's 20 MHz, CLK_PER 5 MHz:
using Slow = brio::Clock<brio::ClockSource::internal, 20'000'000, brio::ClockDiv::div4>;
// An 8 MHz crystal on a part fused at 16 MHz: the fallback is OSCHF / 2.
using Xtal8 = brio::Clock<brio::ClockSource::crystal, 8'000'000, brio::ClockDiv::div1, 16'000'000>;
```

A `DynamicClock` over a 20 MHz source reaches the rates 20 MHz over a
divider gives in whole hertz - /1, /2, /4, /8, /10, /16, /32, /64 - and
refuses /6, /12, /24, /48 (3.33, 1.67, 0.83, 0.42 MHz are not whole);
`delay.hpp`'s per-rate dispatch still expands those four branches, dead
flash on this source (a cost note, not a fault).

**Cost.** `Clock::init()` on the EA: one fuse read, five protected
writes (RUNSTDBY, prescaler, CLKSEL, XOSCHFCTRLA, CLKSEL), one store of
TIMEBASE, and the status polls. A `DynamicClock` switch at a rate known
at compile time adds ONE store of a constant (TIMEBASE) to the
prescaler's protected write; at a rate chosen at run time it adds a lookup of the rate's index and a 32-bit
compare with the current rate to place that store - counted in
`test_avr_clock`'s listing, against the run-time `div_for`'s divisions
it already pays.

**Bench findings (AVR64EA48 rev B1, REVID 0x21, 5 V; `test_avr_clock`'s
EA letters from the console, CLKOUT on PA7, 30 of 30 in ten runs of ten -
the board's 32 kHz crystal does not run, its page and its board file's
`board::xosc32k_runs`, so every verdict timed on that crystal declines
with that reason: letter 1 runs its ladder untimed, letters 2 and 4
decline whole, and letters 3, 5 and 6 run what needs no ruler).**

- Reset state, read at the reset vector over UPDI: MCLKCTRLA 0x00,
  **MCLKCTRLB 0x11** (DIV6, PEN, as 12.5.2 says), MCLKSTATUS 0x02
  (OSCHFS), **MCLKTIMEBASE 0x00**, **OSCHFCTRLA 0x00 - not the 0x0C of
  12.5.8**: bits 3:2 read 0 at reset on this silicon; NVMCTRL.CTRLB
  0x30 (FLMAP 3).
- `Clock<crystal, 20 MHz>::init()` (pin_check, the console): CLKSEL
  EXTCLK with EXTS set on the board's 20 MHz quartz, MCLKCTRLB 0,
  MCLKTIMEBASE 20, XOSCHFCTRLA 0xA1 (CSUTHF 4k, RUNSTDBY, ENABLE),
  OSCHFCTRLA 0x80 after the RUNSTDBY read-modify-write; the console's
  USART2 at BAUD 174 for 460800 (64 x 20 MHz / (16 x 460800) = 173.6).
- `Clock<internal, 20 MHz, div4>` (family_probe): CLKSEL OSCHF,
  MCLKCTRLB 0x03 (DIV4, PEN), MCLKTIMEBASE 5 - 5 MHz, PA7 toggling.
- Letter r (ten runs of ten): the reset state as above, read by the
  program itself before its init - OSCHFCTRLA 0x00 at every reset,
  printed rather than judged (one die is no contract for bits the data
  sheet leaves undocumented) - the
  fuse's 20 MHz matching the type's claim, TIMEBASE 20 and the prescaler
  off after the init. Whether the init's read-modify-write keeps
  OSCHFCTRLA's bits 3:2 is not judged on this part: they read 0 at reset,
  where keeping them and clearing them look alike, and the letter skips
  that check with the reason.
- **TIMEBASE follows every rate** (letter 1, ten runs of ten): across the
  twelve prescalers from the 20 MHz crystal MCLKTIMEBASE reads
  ceil(CLK_PER / 1 MHz) after every switch - through `DynamicClock::set()`
  for the eight whole-hertz rates, which it reaches, and by hand for the
  four fractional ones, which it refuses - and 20 again at the end.
- Without the ruler (ten runs of ten): TUNE written past either end
  reads back -32 and +31 and 0 once written back (letter 3);
  `Clock<osc32k>` selects OSC32K and leaves TIMEBASE at 1, and
  `Clock<crystal>` takes the 20 MHz quartz back (letter 5).
- **The clock failure detector's fallback resets the prescaler**
  (letter 6 B, ten runs of ten): with CFDSRC on the main clock and the
  test bit, CLKSEL reads OSCHF, CLKOUT is cleared by the hardware, and
  MCLKCTRLB reads 0x11 - DIV6 with PEN, its reset value - so CLK_PER
  falls to the fuse's 20 MHz over 6, 3.3 MHz: 12.3.5.1's "changed back
  to its Reset frequency" covers the prescaler too. The interrupt runs
  (two or three entries in the window), and `Clock<crystal>::init()`
  recovers the quartz with CLKOUT set again. The rate after the fallback
  is not timed (no ruler).
- **The detector does not watch an XOSC32K that never started** (letter
  6 A): with XOSC32K enabled and forced on, and its crystal not
  oscillating, CFDSRC on XOSC32K gives no interrupt in 20 ms either
  without the test bit or with it (ten runs of ten) - 12.3.5.1's
  "the selected source is active" read as running; so the test bit's
  verdict needs a running crystal and declines here.
- Letter 7 (ten of ten): MCLKSTATUS with the crystal as the main clock
  has EXTS set and no switch pending; RUNSTDBY toggles through CCP. That
  the two writes keep bits 3:2 is skipped here for letter r's reason:
  they read 0.
- **XOSCHF's start-up per CSUTHF** (letter 8, twelve runs of twelve):
  from the protected write to EXTS, with OSCHF (untuned) as the ruler,
  15 / 52 / 203..208 us for 256 / 1k / 4k cycles - the counted cycles at
  20 MHz (12.8 / 51.2 / 204.8 us) and a microsecond or two, the board's
  quartz up at once; EXTS reads 0 a millisecond after `Xoschf::stop()`
  in every run. The floor of that verdict is the counted cycles less
  OSCHF's 3 % (an exact floor failed by 2 us: the ruler, not the
  oscillator). `Clock::init()`'s wait for the crystal is 0xFFFF polls of
  `SourceWait`'s loop, 8 to 10 cycles each, 26 to 33 ms at 20 MHz - over
  a hundred times the slowest start-up seen; letter 8 times that wait
  beside the start-ups (below, not bench-verified on the AVR EA).

## Not covered yet

Driver gaps:

- The AVR EA's supply grade (5 / 10 / 20 MHz from 1.8 / 2.7 / 4.5 V,
  35.10.5): declined as a parameter - the type asserts the part's 20 MHz
  and the reader of the table above owns the supply. A 20 MHz `Clock` on
  a 3.3 V EA board compiles and runs out of specification.
- The AVR EA's `DynamicClock` booted below its source rate: `Boot` must
  be the source at /1, so an EA board under 4.5 V cannot boot a dynamic
  regime from a 20 MHz source at a legal rate (a static `Clock` at its
  prescaled rate can) - born with the first sleepy EA application.
- Errata 2.5.1 (A4 silicon): `Clock<external>::init` waits for EXTS
  before anything requests the source, which on A4 never sets - the
  init as written always falls back to OSCHF there (documented
  above, not worked around; B0 and A5 unaffected).

Implemented but not bench-verified:

- A crystal's failure inside `DynamicClock`'s starts and rounds, measured
  on the AVR DB (above): the NMI form (its type locks the detector until a
  reset) and the whole on the AVR EA, the prescaler written back and
  MCLKTIMEBASE with it, are in no letter. Nor is the OSCCFG fuse on OSC32K
  on the DB, where the failure's interrupt alone selects OSCHF: it takes a
  fuse write to stage. Those are read in the listing. Nor is a crystal that
  dies by itself under the core: the test bit makes every failure here.
- Letter 8's timing of `Clock::init()`'s wait for the crystal, a
  `SourceWait` of 0xFFFF polls with a mask nothing sets, on the AVR64EA48
  (the board the letter's start-ups were measured on): its verdict, that
  the wait outlasts the slowest start-up, is derived above and not run.
- `Clock<xosc32k>::init()`'s wait for a crystal that never starts, a
  time: OSC32K selected first with the prescaler off, then 18023 polls of
  8 to 10 cycles, a few instructions of assembly whose cost is theirs and
  not an inliner's - 4 s at OSC32K's fastest, 6.2 s at its slowest
  (`xosc32k_start_polls` and `SourceWait`, their arithmetic beside them
  in `avrxt/clock.hpp`) - the answer false and OSC32K running. A board
  whose 32 kHz crystal does not oscillate (the AVR64EA48 board's) would
  time the wait; the crystal that runs is measured above.
- Every wait for a clock source under a running watchdog (`SourceWait`
  in `avrxt/clock.hpp`): the watchdog's configuration read from WDT.CTRLA,
  where the WDTCFG fuse puts it at boot (8.8.2.1, 22.3.1) and a program's
  `Watchdog::arm()` writes it, after a write still synchronizing
  (STATUS.SYNCBUSY, 22.3.6) is waited out - three watchdog cycles at the
  most, so a watchdog armed or switched off just before costs the wait
  that time and refuses no source. In Normal mode the wait gives a WDR at
  its start and after every poll: a WDR is safe at any time there
  (22.3.3.1) and needs no
  timing, the period restarting at most every two to three watchdog
  cycles, its own synchronization (22.3.6). In Window mode it gives none -
  a WDR inside the closed window resets the part (22.3.3.2), and nothing
  tells where the window stands - and a boot step of `Clock::init()` cuts
  its polls to what is left of half the open period once the cycles it
  spends outside them are counted (`source_wait_own_cycles`,
  `xosc32k_outside_cycles`, counted in the release listing): on the 32 kHz
  path the wait's budget is built before the switch to OSC32K, and the
  watchdog's
  1.024 kHz is OSC32K divided by 32 (22.1, 26.2), so a watchdog cycle is
  exactly 32 CPU cycles; on the high-frequency paths (XOSCHF's start on
  the DB and the EA, the DA's external clock asked of TCD0, its three
  waits one budget) a watchdog cycle is counted at its shortest, OSCHF
  10 % slow against OSC32K 10 % fast (`oschf_cycles_per_wdt()`, 19176
  cycles at 24 MHz). A program's own `Xosc32k::wait_stable()` and
  `Xoschf::wait_stable()` do not know the CPU's rate: in Window mode they
  ask once and answer false. `test_avr_clock` 9's watchdog legs, on the AVR128DB64,
  would measure it: Normal mode at 8 ms, 16 ms and 1 s on the 32 kHz path
  (the crystal taken, no reset), Window mode at 1 s (the crystal refused
  within half the open period, timed in CLK_PER cycles of OSC32K, between
  bounds counted in the release listing), a wait built right after a
  CTRLA write (the whole budget left, kicked as the configuration in force
  says), and the high-frequency path's wait with a mask nothing raises
  under 8, 16 and 32 ms in Normal mode and a window in Window mode (no
  reset; every leg timed against its length); written and built, the
  bench run owed.
- On the AVR EA, the verdicts of `test_avr_clock` that need the 32 kHz
  crystal running (the bench board's does not run - its page): the
  prescaler ladder's rates, OSCHF's accuracy at the fuse's rate, the
  tune curve, the auto-tune and the late TUNE copy, OSC32K's rate and
  the crystal as CLK_PER, the clock failure detector's test bit on
  XOSC32K and the rate after its fallback on the main clock - each
  measures on a board whose 32 kHz crystal runs; `ClockSource::external` on the EA (the board puts a
  crystal on PA0); `Clock<internal, 16 MHz>` (the bench part is fused
  at 20 MHz).
- `ClockSource::external` on the DB and the PLL from its XOSCHF (no
  external clock on the DB board, and errata 2.5.4 makes the PLL need
  one); `run_standby` on the PLL beyond the 2.5.3 / 2.4.1 observation;
  A4 silicon (the DB board is A5); the auto-tune's accuracy under a
  temperature change (one bench temperature); the clock failure detector
  watching XOSC32K: on the AVR128DB64 its flag never rose, forced in
  either order or with the crystal stopped (the finding above) - what
  would settle it is Microchip's answer, or a run on another DB die (an
  AVR128DB48 board with a 32 kHz crystal).
- The detector's run-time test written in one store with the enable
  (`ClockFailure::watch(src, true)`, 12.3.7.3.1) on the boards off the
  desk: the AVR64EA48's letter 6 A takes that order and is compiled only
  (its finding above was taken in the two-write order), and every
  AVR128DB48, AVR128DA48 and AVR64EA48 image that builds the clock moved
  with the change; only the AVR128DB64's ran.
