# Platform - what the kernel stands on (AVR DA, DB and EA)

This document is for a programmer putting a brio program on an AVR DA,
DB or EA. It describes what the kernel stands on here. A brio kernel
asks the chip for a handful of things, stated by the kernel's
`Platform` concept (a concept is a compiler-checked set of requirements
on a type;
[design/kernel.md, "Platform: what the machine provides"](../design/kernel.md#11-platform-what-the-machine-provides-kernelplatformhpp)):
a way to mask interrupts for a critical section, a way to sleep until
the next interrupt without losing one that arrives at the wrong moment,
a source of time, a breakpoint for a panic, and a record a panic leaves
for the next boot. `AvrPlatform` is this family's answer, with the
PIT-driven `Ticker` as its time ([rtc.md](rtc.md)). Beside it the page
covers three services of the same silicon: the short busy-wait a driver
uses for a hardware setup time (`delay_us`), the sleep controller and
the regulator (`Sleep`, `Vreg`, and `AvrSleepSite`, through which the
power manager arms a sleep deeper than IDLE), and the reset controller
and the watchdog (`Reset`, `Watchdog`). The power manager is
`util/power.hpp`'s active object that asks a program's other active
objects before the chip sleeps deeper
([design/power.md](../design/power.md)); an active object is a
component of a brio program with its own event queue, served one event
at a time by the kernel
([the learning route's introduction](../learn/introduction.md)).

These are not peripheral drivers in the tasks-over-resources sense:
they are the services the kernel names in `kernel/platform.hpp` and
`kernel/panic.hpp`, and the two silicon blocks that make the panic
breadcrumb mean something. They live in one document because they are
one story - how a program on this silicon waits, how it stops, and how
the next boot finds out why.

The smallest use is a program's platform line and its target glue. An
excerpt: `SysClock` is the program's clock type (the board file's
`board::Clock`, [clkctrl.md](clkctrl.md)) and `First` and `Second` are
its two active objects, each declared elsewhere in the program
([the first program](../learn/first-program.md) reads a whole program of
this shape on another board):

```cpp
using P = brio::AvrPlatform;
...
ISR(RTC_PIT_vect) { brio::Ticker::pit(); }   // timebase tick + idle wakeup

int main() {
    SysClock::init();           // the board's HF source -> CLK_PER
    brio::Ticker::init();       // RTC/PIT timebase (runs in IDLE sleep)
    sei();

    brio::Tenuto<P, First, Second>::run();  // never returns
}
```

Line by line: `P` names the platform type once, and every kernel
template the program writes takes it (the queues, the time events, the
kernel `Tenuto`, whose template arguments are the platform and then the
program's active objects from the highest priority to the lowest); `ISR(RTC_PIT_vect)` is avr-libc's way of writing the
interrupt handler of a vector, here the RTC's periodic interrupt, whose
body `Ticker::pit()` advances the kernel's tick; `SysClock::init()`
brings the main clock up ([clkctrl.md](clkctrl.md)); `Ticker::init()`
starts the periodic interrupt at 1024 Hz; `sei()` enables interrupts;
and `run()` is the kernel loop, which never returns and calls
`AvrPlatform::idle()` whenever every queue is empty.

What decides correctness even there:

- **The program binds the tick's vector.** The kernel binds no vector.
  A program that leaves `RTC_PIT_vect` unbound gets avr-libc's
  `__bad_interrupt`, a `jmp 0`: the first tick restarts the program
  from its first instruction, without a hardware reset and without the
  RETI that clears CPUINT's LVL0EX, so the restarted program takes no
  level-0 interrupt again until a real reset (15.5.2; inferred from the
  data sheet, not measured). One that binds
  it to a body that does not call `pit()` runs with a kernel whose time
  never moves.
- **`idle()` takes whatever sleep mode is already armed.** It sleeps in
  IDLE, where every peripheral keeps running and any interrupt wakes
  the core, unless `SLPCTRL.CTRLA.SEN` is already set; then it takes
  the armed mode instead, on purpose, for the power manager ("Types and
  verbs" below). A program that arms STANDBY or POWER-DOWN with
  `Sleep::arm` and does not disarm it turns every empty turn of the
  loop into that sleep, and only the wake-up sources that mode keeps
  can bring the loop back (the kernel's tick, the PIT, wakes STANDBY and
  POWER-DOWN alike, measured under "The sleep modes" below).
- **No interrupt handler interrupts another.** The kernel relies on it
  ([design/kernel.md, "The model in one page"](../design/kernel.md#1-the-model-in-one-page)),
  and on this core it holds because every vector stays at CPUINT's
  normal priority level ("What the silicon does" below). Nothing in
  brio raises a vector to level 1; a program that writes
  `CPUINT.LVL1VEC` breaks the promise for that vector.
- **`break_here()` halts only under a debugger.** The panic path's
  breakpoint is the `BREAK` instruction, a NOP when the on-chip debugger
  is not active: a panic with no debugger attached continues into its
  reporter, the type that decides what a panic ends in (the default,
  `kernel/panic.hpp`'s `HaltReporter`, returns at once and `panic()`
  then loops for ever with interrupts masked; "How to use it" below
  ends one in a reset instead).

The rest of this page, in order: the documents of record; what the
silicon does (sleep, reset, the watchdog, waiting on this core,
interrupt priority, and the AVR EA's differences with its sleep modes
and the offer inventoried item by item); the types and verbs; how to
use it, one example per task; the bench findings (the delay paths, the
critical section and the idle contract measured to the cycle, then the
sleep modes, the wake-up latency measured from the partner board and
the power manager on this target); what is not covered.

## Documents of record

AVR128DB28/32/48/64 data sheet DS40002247B -
SLPCTRL chapter 13, RSTCTRL chapter 14, WDT chapter 22, the CPU's
Configuration Change Protection in 7.4.6 - plus errata DS80000915F
(item 2.2.4 is code here; clarifications 3.3.1 and 3.4.1 rewrite two
of those chapters' tables) and, for the DA parts, DS80000882C, which
lists no SLPCTRL, WDT or CPU item at all; for the AVR64EA28/32/48
DS40002443A (SLPCTRL 13, RSTCTRL 14, WDT 21, CCP 7.4.6) and DS80001048D
(2.2.3, the DB's 2.2.4 word for word, on revisions B1 and B2). Drivers:
`avrxt/platform.hpp` (`AvrPlatform`, this target's realization of
the kernel's `Platform` concept), `avrxt/delay.hpp` (the short-wait
role), `avrxt/sleep.hpp` (`Sleep`, `Vreg`) and `avrxt/reset.hpp`
(`Reset`, `Watchdog`). Reference tests: `test_avr_platform`,
`test_avr_sleep` and `test_avr_power` (a test suite's console takes
one command key per group of verdicts, which this page calls a letter;
`z` runs a suite's single-board set and, on `test_avr_sleep`, `y` the
set that needs the partner board).

## What the silicon does

**Sleep (SLPCTRL, 13).** One register arms it: `CTRLA.SMODE` picks
IDLE / STANDBY / PDOWN and `CTRLA.SEN` enables the SLEEP instruction.
Arming alone does nothing - "the SLEEP instruction must be executed to
make the device go to sleep" (13.3.1), and the wake-up sources must be
configured and enabled, with global interrupts on, before it runs: with
no enabled interrupt that reaches the armed mode, only a reset comes
back. `CTRLA` is **not** under CCP - only `VREGCTRL` is (13.3.5). The
register file and SRAM are kept through sleep (13.2), and a debugger
break wakes the device whether or not an interrupt is pending (13.3.4)
- which is why a sleep observed under a debug session is not the sleep
the silicon does on its own.

The three modes differ in what keeps its clock and in what may wake it.
**Tables 13-2, 13-3 and 13-4 are rewritten by errata DS80000915F
clarification 3.4.1**; what follows is the clarified version.

| | IDLE | STANDBY | POWER-DOWN |
|---|---|---|---|
| Runs | everything but the CPU | WDT, BOD, EVSYS, NVM always; RTC, CCL, AC, ADC, DAC, OPAMP, TCA, TCB only with their own `RUNSTDBY`; never the TCD's clock | PIT, WDT, sampled BOD, EVSYS - and nothing else, the RTC's COUNTER included |
| Main clock | runs | only if something requests it | stopped |
| Wakes on | any interrupt | PORT pin (async configuration), BOD VLM, MVIO, RTC (counter functions with `RUNSTDBY`), TWI address match, CCL (`RUNSTDBY`), USART start-of-frame, TCA/TCB/ADC/AC left running | PORT pin, BOD VLM, MVIO, PIT, TWI address match, CCL only when fully asynchronous (`FILTSEL` = 0, `EDGEDET` = 0) |
| Wake time | 6 CLK_PER cycles | + oscillator and regulator start-up | + the longer power-down start-ups |

`VREGCTRL.HTLLEN` (high-temperature low leakage, Power-Down only) cuts
that last column further, to the PORT pin, BOD VLM, MVIO and the PIT:
chapter 13 requires the TWI address-match and CCL wake-ups to be
disabled while it is set, "to avoid unpredictable behavior".
`VREGCTRL.PMODE` chooses the regulator's profile - AUTO ("Normal": the
regulator drops to low power in standby and power-down, and whenever
OSC32K is the only clock running) or FULL ("Performance": full drive in
every mode, so no regulator start-up on the way out).

**RUNSTDBY: the peripheral's flag is the one that decides.** Two
different bits carry that name - a peripheral's, and each oscillator's -
and the bench says they do different jobs. A peripheral's `RUNSTDBY` is
a request: it keeps that peripheral clocked in standby and, through the
request, keeps the main clock and the oscillator behind it running,
whatever the oscillator's own flag says. An oscillator's `RUNSTDBY`
keeps that oscillator running when nothing requests it - which never
makes a stopped peripheral count, and buys exactly one thing: no
start-up time on the way out of the sleep (measured below, and it is
worth 1.5 ms on this board's crystal). The corollary for a driver
writer: a peripheral that must survive standby needs its own
`RUNSTDBY`; an oscillator with the bit clear is not even startable
while something else drives CLK_PER, because it only runs when
requested - selecting it as the main clock is the request.

The one erratum that reaches into ordinary code lives here.
**DS80000915F 2.2.4**, all silicon revisions: a store to an address
>= 64 immediately followed by a write to `SLPCTRL.CTRLA` loses that
write, and the documented workaround is a NOP before the CTRLA write.
The same item has a second half - a store to an address >= 64 followed
by an `ST`/`STD` to an address **< 64** (the low I/O space: VPORT,
GPIOR) loses that write too, where the workaround is a NOP or using
`OUT` instead of `ST`. Nothing in the stratum guards that half, and
nothing needs to yet: for a compile-time address in the low I/O space
GCC emits `out`/`sbi`/`cbi`, which is the documented workaround, and a
scan of the built images finds zero `sts` stores below 0x40 in any of
them. A runtime-computed pointer into that space would be the
exposure, and the stratum has none: the one pin a request carries at
run time, `PinRef`, holds the PORT and stores into its `OUTSET`/`OUTCLR`
in the extended I/O space ([port.md](port.md)). The
DA errata of record (DS80000882C, 10/2021) carries no twin item, but
it predates the DB one (first published in DS80000915E, 04/2024), so
its silence is not evidence: the NOP costs one cycle and is emitted on
both families.

**Reset (RSTCTRL, 14).** Six sources - power-on, brown-out, the RESET
pin, the watchdog, a software write, the UPDI - each with a flag in
`RSTFR`. Two facts decide how the flags must be used: they are
**write-one-to-clear**, and they **accumulate**. Nothing but software
clears them, except that a power-on reset clears everything but PORF
and a brown-out clears everything but PORF and BORF (14.5.1). Software
that never clears `RSTFR` therefore reads the history since power-up,
not the last reset. A software reset is a CCP-protected write of
`SWRR.SWRST` and starts about 150 ns later (14.3.2.1.5).

**SRAM across a reset is not promised.** The data sheet states that
RAM is kept in sleep (13.2) and lists what each reset clears (table
14-1, corrected by errata 3.3.1 to add a "reset of BOD configuration"
column and to mark BOD as resetting the UPDI); SRAM appears in neither
list, for any source including power-on. The C runtime is what leaves
`.noinit` alone. That is why `take_panic_record()` checks a magic word
before believing what it finds: cold RAM makes the check necessary,
not merely prudent.

**Watchdog (WDT, 22).** A counter on the 1.024 kHz output of OSC32K,
asynchronous to CLK_PER, running in Active mode and every sleep mode,
and surviving a main-clock failure. `CTRLA.PERIOD` (non-zero enables
it) and `CTRLA.WINDOW` share one encoding, 8 ms to 8 s in eleven
steps; the nominal times are 7.8125 ms .. 8 s, not the round numbers.
`WDR` restarts the period. In Window mode the closed period comes
first and a WDR inside it resets the device exactly as a missing one
does - but **the window is activated by the first WDR after it is
enabled** (22.3.3.2), so that first one is never judged. Both `CTRLA`
and `STATUS.LOCK` are CCP-protected (22.3.7); `CTRLA` must not be
written while `STATUS.SYNCBUSY` is set (22.3.6), and a WDR needs two
to three WDT cycles to synchronize. `LOCK` is one-way in software:
once set, `CTRLA` is read-only until a reset or a debugger, so a
locked watchdog cannot be disabled by the program it is watching.
`FUSE.WDTCFG` supplies `CTRLA`'s reset value, and a non-zero PERIOD
there sets `LOCK` at boot.

**Waiting on this core.** The AVR executes one instruction in a known
number of cycles from flash, with no prefetch, cache or wait states,
so counting cycles is timing - which is why the short-wait role is a
cycle loop here and a hardware counter (DWT CYCCNT, SysTick, mcycle)
on the cores that have one.

**Interrupt priority: one level in use, so no handler nests.** The I
bit of SREG is not cleared when an interrupt is entered, nor set by
RETI (7.6.3); what holds the other vectors off is the interrupt
controller. Every vector but the NMI is at priority level 0 out of reset
(15.3.2.4.3), a level-0 handler is interrupted only by the one vector
`CPUINT.LVL1VEC` raises to level 1 or by an NMI (15.3.2.4.2), and
`CPUINT.STATUS.LVL0EX` is set while a level-0 handler executes and
cleared by its RETI (15.5.2). Nothing in brio writes `LVL1VEC`, so every
handler runs to completion with no other handler over it, which is the
kernel's one-boundary promise; the AVR EA's CPUINT is the same chapter
under the same numbers (DS40002443A 7.6.3, 15.3.2.4, 15.5.2). The one
way to break it from inside a handler is a second RETI before the
handler's own: a handler folded into a call to another by the
compiler's identical code folding runs its epilogue after that RETI
([README.md](README.md), "Build").

**On the AVR EA** (DS40002443A ch. 13, 14, 21): the same core (AVRxt,
the same instruction timings, a two-byte return address, CCP with the
IOREG key, 7.4) and the same three blocks with three differences. SLPCTRL
is CTRLA alone (13.4): the same three modes, no VREGCTRL and no
regulator control anywhere - `Vreg`/`VregPower` do not exist there,
refused by name - and no regulator start-up to pay at the wake either:
13.3.2.2 still names "the time it takes to start the regulator if it has
been switched off", table 13-4 lists one oscillator start-up only, and
the bench sides with the table (below). The software-reset bit is called SWRE
(the device tables' `software_reset_bm`, the same bit 0 under CCP); and
UPDIRF is also set by a high-voltage UPDI enable (14.5.1). `.noinit` and
the stack: `.noinit` lands after `.bss`, `__stack` at 0x7FFF; SRAM is in
no row of the reset table (14.3.2.1.8), so the breadcrumb's magic word
stays. The idle path's NOP before every SLPCTRL.CTRLA store is
DS80001048D 2.2.3's workaround there. The delay paths are the DB's to
the cycle; only the rate moves (20 MHz on the EA board: 20 cycles a
microsecond, `delay_mult(20 MHz)` = 20480 exactly), and from a 16 or
20 MHz source four of a `DynamicClock`'s twelve rates are not whole
hertz ([clkctrl.md](clkctrl.md)).

**The AVR EA's sleep modes** (13.3.2.1, tables 13-1 to 13-4; the
clarifications of the DB's errata have no EA counterpart):

| | IDLE | STANDBY | POWER-DOWN |
|---|---|---|---|
| Runs | everything but the CPU | WDT, BOD, EVSYS always; RTC, CCL, ADC, TCA, TCB only with their own `RUNSTDBY` (table 13-1); the AC and the DAC with theirs (30.3.5, 32.3.3 - table 13-1 omits them, table 13-3 lists the AC's wake) | PIT, WDT, BOD, EVSYS |
| Main clock | runs | only if something requests it | stopped, whatever an oscillator's `RUNSTDBY` says (12.3.8) |
| Wakes on | any interrupt | a PORT pin, TWI address match, BOD VLM, RTC and CCL with `RUNSTDBY`, USART start of frame, TCA/TCB/ADC/AC left running | a PORT pin, TWI address match, BOD VLM, the PIT, the CCL on an asynchronous path (`FILTSEL` = 0, `EDGEDET` = 0) |
| Wake time | 6 CLK_PER cycles | + one oscillator start-up | + one oscillator start-up |

Two rows of that table are wider than the DA/DB's. **Every pin senses
fully asynchronously** (18.3.3.1, "the pulse width needed to trigger an
interrupt is less than one CLK_PER cycle"): one edge of any pin wakes the
device from power-down, where on the DA/DB only Px2 and Px6 do and the
other pins need both edges or a level (their 18.3.3.1) - the device
tables' `all_pins_fully_async`, and `Pin::fully_async` true on every EA
pin. And the start-of-frame detector is a STANDBY source only (table
13-3: neither IDLE nor POWER-DOWN). With `FUSE.BODCFG`'s ACTIVE at
ENABLEWAIT a wake waits for the BOD (13.3.2.2), which has nothing to
wait for while the BOD runs continuously asleep too - the bench board's
fuse, so its current is in every sleep below.

**The silicon's offer, item by item (sleep):**

| Item | Section | In brio |
|------|---------|---------|
| SMODE IDLE / STANDBY / PDOWN, SEN | 13.5.1 | used: `SleepMode`, `Sleep`, `AvrSleepSite` (the ladder the identity) |
| The NOP before a CTRLA store | DS80001048D 2.2.3 | used: in every store (`Sleep`, `AvrPlatform::idle()`), checked in the listings |
| A peripheral's `RUNSTDBY`: RTC, CCL, ADC, TCA, TCB, AC, DAC | 24.9, 29.3.4, 31.3.6, 22.3.6, 23.3.6, 30.3.5, 32.3.3 | used: each driver's `run_standby` field (`Ccl::enable(true)` for the CCL), the EA's ADC engine's included ([adc.md](adc.md)) |
| An oscillator's `RUNSTDBY`: OSCHF, OSC32K, XOSC32K, XOSCHF | 12.3.8 | used: `Oschf::run_standby`, `Osc32k::run_standby`, the start verbs' flag; what it buys is the wake's start-up, in standby only (measured below) |
| Every pin's asynchronous sense | 18.3.3.1 | used: `Pin::configure({.sense})` on any pin, any edge |
| The PORT's and the PIT's event slots in sleep | 18.3.4, 24.13.17, 16.3.3 | used: `EvPin<P, slot>`, `EvPitDiv<div, slot>` ([evsys.md](evsys.md)) |
| The TWI client's address match, SCL held until the clock is back | 27.3.5 | used: `I2cClient` ([twi.md](twi.md)) |
| The USART's start-of-frame detection | 25.3.4.2 | used: `arm_start_of_frame()` / `disarm_start_of_frame()` ([usart.md](usart.md)) |
| The CCL's asynchronous path | table 13-3 note 3 | used: `LutConfig` with no filter and no edge detector ([ccl.md](ccl.md)) |
| The BOD's VLM wake, its sleep mode (CTRLA.SLEEP under CCP), ENABLEWAIT | 19, 13.3.2.2 | declined: no BOD driver ("Not covered yet") |
| UPDI's CLKREQ (the system clock kept in sleep for a debugger) | 33.3.10 | declined: a debugger's knob, not a program's |
| Regulator control | - | absent on this die (no VREGCTRL): `Vreg` refused by name |

## Types and verbs

`AvrPlatform` (`avrxt/platform.hpp`) is the `Platform` concept for
this target: the RAII `CriticalSection`, an object whose constructor
masks and whose destructor, at the end of the block that declares it,
restores (save SREG, `cli`, restore -
so guards nest and a guard entered with interrupts masked leaves them
masked), `idle()`, `break_here()`, `now()` and the compile-time
`ticks_per_second` over `Ticker`, `atomic_width` = 1, and
`panic_record()` - a `PanicRecord` in `.noinit`. Two readbacks beyond
the concept let a program (and the suite) check what the others did:
`sleep_armed()` reads `SLPCTRL.CTRLA.SEN`, `interrupts_enabled()`
reads `SREG.I`. And `in_handler()`, the concept's optional member a
service called from an interrupt handler asks for (kernel/platform.hpp's
`HandlerAware`), reads `CPUINT.STATUS`'s three executing bits, LVL0EX,
LVL1EX and NMIEX, each set while a handler of its level runs and cleared
by its RETI (DS40002247B 15.5.2 on the DB, DS40002183A 14.5.2 on the
DA, DS40002443A 15.5.2 on the EA: one register, one offset, the same
bits): never `SREG.I`, which a handler leaves set and a critical section
clears. `idle()` sleeps in IDLE unless a deeper mode is already
armed, in which case it takes that one instead - see `AvrSleepSite`
below.

`avrxt/delay.hpp` is the short-wait role: `delay_us(clock, us)` reads
the rate from the `Clock` type and never from `F_CPU`, and no division
ever runs at wait time. A static clock's rate folds; a `DynamicClock`
can only run at one of the discrete rates its type enumerates
(`rate_count` / `rate_hz(i)` / `rate_index()`, from the twelve main
prescalers), so `delay_us` dispatches on the current rate's index into
per-rate branches expanded at compile time: a constant `us` folds to
the exact loop inside its branch, a runtime `us` picks the rate's
Q4.12 loops-per-us factor (`delay_mult`, rounded up at compile time)
and runs one shared 16x16-multiply tail - exact at every reachable
rate, sub-MHz included. `delay_us_runtime(cycles_per_us, us)` stays as
the stored-byte pattern for code that holds a rate but not a clock
type (whole cycles per us: gross below 1 MHz), `delay_cycles(n)`
counts raw cycles for rates below 1 MHz. Every path rounds UP: a setup
time is "no less than", by construction and not by a tuned constant.

`avrxt/sleep.hpp` is the mechanism of chapter 13, and only the
mechanism. `SleepMode` names the three modes; `Sleep` arms one
(`arm`), disarms (`disarm`), reads back what is armed (`armed`,
`armed_mode`), executes the instruction (`sleep`) and offers the
bounded verb an application usually wants, `enter(mode)` = arm + sleep
+ disarm. The pair (`arm` and `sleep`) exists as separate verbs for the callers that must
close the lost-wake-up window themselves: arm first, then mask, test
the condition and put `sei` and `sleep` back to back - which is exactly
the sequence `AvrPlatform::idle()` emits for IDLE. `Vreg` (the DA and
the DB; not named on the EA, which has no `VREGCTRL`) covers
`VREGCTRL` through its CCP key: `power(VregPower)` / `power()` for the
regulator profile, `high_temp_low_leakage(bool)` / `()` for HTLLEN -
and **enabling HTLLEN returns false, writing nothing, while any TWI
client or the CCL is enabled**. That refusal is chapter 13's warning:
a rule stated in a comment and not enforced is a rule the next program
breaks.

`AvrSleepSite`, in the same header, is this target's `SleepSite` (the
power model of [../design/power.md](../design/power.md)): it maps the
model's depth ladder onto SMODE - `none` disarms, `light` = IDLE,
`standby` = STANDBY, `deep` = PDOWN - and does nothing else. This family
realizes every rung, so the model's "map an absent rung to the nearest
shallower one" rule is the identity here and `armed()` reads back
exactly what was asked.

**The site only arms; the SLEEP instruction stays the kernel loop's.**
That is why `AvrPlatform::idle()` is IDLE by default rather than IDLE
only: if `SEN` is already set when it runs, something above the kernel
armed a mode on purpose, so `idle()` leaves that arming alone and takes
it - `sei` + `SLEEP`, and no disarming store on the way out, because the
arming is the power manager's to clear (it does so on the first event it
dispatches after the wake). With nothing armed it arms IDLE, sleeps
and disarms. This one branch is the whole of what the power model
needs from the target; there is no new kernel hook.

The policy otherwise stays out of this header. Standby and power-down
gate clock domains and shorten the wake-up list, so entering them is a
decision about the whole application - which peripherals must survive,
which oscillator must stay up for them, what is allowed to wake the
program. That negotiation is `util/power.hpp`'s; this header is the
mechanism underneath it.

`avrxt/reset.hpp` has two resources. `Reset` reads why we are running
- `flags()` peeks, `take_flags()` reads and clears in one verb (the
one to call first at boot), `clear_flags()` wipes - and `software()`
performs a software reset, never returning. `ResetFlags` names the six
sources and keeps the raw byte. `Watchdog` covers chapter 22:
`arm(period, window)`, `off()`, `clear()` (the WDR), `sync()` (the
bounded wait that says the configuration is now in force),
`busy()`, `locked()`, `lock()`, `enabled()`, `period()`, `window()`,
and the free `wdt_time_us()` for the nominal duration of a `WdtTime`.

## How to use it

**Wait for a hardware setup time.** The common case, with a constant:

```cpp
brio::delay_us(clock, 10);            // folded to an exact cycle loop
```

**Wait by an amount computed at run time**, or under a `DynamicClock`:

```cpp
brio::delay_us(clock, cs_setup_us);   // fixed-point loops, no division
brio::delay_cycles(200);              // when the clock is below 1 MHz
```

**Guard data shared with an ISR** (and let the guard nest):

```cpp
{
    brio::AvrPlatform::CriticalSection cs;
    snapshot = shared_counter;
}                                     // SREG restored, not blindly sei'd
```

**Report the previous reset at boot**, breadcrumb and cause together:

```cpp
const brio::ResetFlags why = brio::Reset::take_flags();      // read + clear
const auto record = brio::take_panic_record<brio::AvrPlatform>();
if (record) {
    brio::print(serial, "panic code ", record->code,
                " context ", record->context,
                why.watchdog ? " (watchdog reset)" : " (other reset)",
                brio::crlf);
}
```

**End a panic in a reset instead of a halt** - the composition
`kernel/panic.hpp` advertises, since the breadcrumb is written before
any reporter runs:

```cpp
struct ResetReporter {
    [[noreturn]] static void report(brio::PanicCode, uint8_t) {
        brio::Reset::software();
    }
};
brio::panic<brio::AvrPlatform, ResetReporter>(brio::PanicCode::kernel_fault, id);
```

**Let the watchdog catch a hang**, with the same breadcrumb (the
watchdog writes no record of its own; one a `panic()` wrote before the
reset survives it, "Bench findings" below):

```cpp
brio::Watchdog::arm(brio::WdtTime::ms250);   // then WDR from the main loop
brio::Watchdog::clear();
```

**Use Window mode** (a WDR too early is a fault too). The window is
armed only after the configuration has synchronized and the first WDR
has activated it:

```cpp
brio::Watchdog::arm(brio::WdtTime::ms250, brio::WdtTime::ms64);
(void)brio::Watchdog::sync();     // the new configuration is in force
brio::Watchdog::clear();          // activates the window; never judged
```

**Sleep when there is nothing to do.** The kernel does this for you;
the shape is what makes it race-free:

```cpp
cli();
if (nothing_to_do()) {
    brio::AvrPlatform::idle();    // sei + SLEEP: no wakeup can slip in
} else {
    sei();
}
```

**Sleep deeper than IDLE, deliberately.** The shape is: arm what must
wake you, make sure its clock survives the mode, then enter. A standby
sleep around a PIT wake-up, with a TCB that has to go on counting
through it:

```cpp
brio::Pit::init(brio::PitPeriod::cyc4096);        // 125 ms, interrupt on
brio::Tcb<1>::init({.mode = brio::TcbMode::capture,
                    .clock = brio::TcbClock::div1,
                    .run_standby = true});        // ITS OWN flag: the request
brio::Sleep::enter(brio::SleepMode::standby);     // interrupts on, wake armed
```

Nothing else is needed to keep CLK_PER alive: the TCB's request does
it. Set the oscillator's own `RUNSTDBY` when the point is a fast
wake-up instead (`brio::Oschf::run_standby(true)`), and keep
`Vreg::power(VregPower::performance)` for the case where even the
regulator's start-up matters.

**Sleep deeper than IDLE, under a kernel.** `Sleep::enter` is for code
that owns the moment. An active-object program instead asks its power
manager, which asks everyone else - the negotiation is
[../design/power.md](../design/power.md); what belongs to this target is
one type name in the declaration and one branch in `idle()`:

```cpp
using Pm = brio::PowerManager<brio::AvrPlatform, brio::AvrSleepSite,
                              brio::PowerConfig{}, Bus, Sensors>;
using K = brio::Tenuto<brio::AvrPlatform, Sensors, Bus, Pm>;
...
brio::post<Pm>(brio::SleepRequested{brio::SleepDepth::standby,
                                    brio::reply_to<Supervisor, brio::SleepVote>()});
```

The wake source is still armed by the application, and it must be one
the armed mode can reach: the manager negotiates whether the program may
stop, not whether it can come back. The kernel loop's `idle()` then
takes the armed mode by itself, and the manager disarms on the first
event it dispatches afterwards.

## Bench findings

Established by `test_avr_platform`, on the 24 MHz crystal. Every
figure is CLK_PER cycles between two hardware-latched stamps of a
32-bit TCB pair, with the cost of two back-to-back stamps (70 cycles)
subtracted and interrupts masked.

- **The folded path is EXACT.** `delay_us(clock, N)` with a static
  clock and a constant `N` measures the nominal cycle count with zero
  overhead, at 1, 2, 5, 10, 50 and 100 us alike: 24, 48, 120, 240,
  1200, 2400 cycles. The compiler emits an in-line down-counting loop
  (`ldi r24,0x08 / dec / brne` for 1 us) - no call, no arithmetic.
- **The runtime path costs a constant 122 cycles** at a static rate,
  whatever the length: nominal + 122 at 1, 2, 5, 10, 50 and 100 us
  alike - the Q4.12 multiply, the slice bookkeeping and the one extra
  loop turn that replaces an exact ceil. `delay_us_runtime(cpu, us)`,
  the stored-byte pattern, takes a SHORT path for a `us` under 256
  (every setup time a driver keeps in a byte): one 8 x 8 MUL, the
  quarter rounded up, `_delay_loop_2`'s 4-cycle turns - 39 cycles for
  1 us at 24 MHz counted in the SPI host's listing (the rate byte's
  `lds` 3, `mul` 2, `movw` 1, `eor` 1, `adiw` 2, two `lsr/ror` pairs
  4, `sbiw` 2, `breq` 1 and six turns of `sbiw/brne` 23), 38 measured
  as what a 1 us `cs_setup_us` adds to an SPI request
  ([spi.md](spi.md)), 24 more for each further microsecond. Called
  with both operands loaded from RAM it measures 42, 66, 138 and 258
  cycles for 1, 2, 5 and 10 us on `bench_avr`'s ruler, its stopwatch
  floor subtracted and the two loads in them: the nominal plus 18. With
  constant operands it folds to its bare turns - the suite's
  `delay_us_runtime(24, 1) alone` line, 24 cycles, six turns. A `us` of
  256 or more takes the fixed-point tail.
  Every path honours "at least" at every length tested.
- **A dynamic clock costs 157 cycles per call with a runtime `us`, and
  SIX with a constant one.** The rate is dispatched by INDEX into
  branches folded per rate, so no arithmetic derives the rate at wait
  time: a constant `us` lands in its branch's exact folded loop (24006
  measured for a nominal 24000 - the six cycles are the index chain),
  a runtime `us` selects the branch's Q4.12 factor into the shared
  tail (157..160 cycles, identical at 24, 12 and 1.5 MHz; the suite
  caps it at 200, so a division in the wait path - 693 cycles - cannot
  come back unnoticed). The per-microsecond cost stays exact: 24000
  cycles per 1000 us at 24 MHz, 12000 at 12 MHz.
- **Sub-MHz rates are exact.** At 1.5 MHz (24 MHz divided by 16, a
  rate the prescaler really reaches) the per-rate factor is exactly
  0.375 loops/us (1536 in Q4.12): 1000 us measures a 1502-cycle
  slope = 1001 us. Whole-cycles-per-us rounding
  (`cycles_per_us(1'500'000)` = 2, which is what the stored-byte helper
  does) runs every delay 4/3 long. What no arithmetic fixes at such
  rates is granularity and overhead in TIME: one loop turn is 4 cycles
  and the 157-cycle dispatch is ~105 us of them - below roughly 1 MHz
  a microsecond-denominated busy-wait is out of its domain, and the
  honest tools are the folded path and `delay_cycles`.
- **`delay_cycles` rounds up to a multiple of four and costs 39
  cycles** on top: 43, 47, 139, 1039 cycles for 4, 8, 100, 1000.
  Crossing the 16-bit chunk boundary is honest - 262152 cycles (65538
  loops, one full 0xFFFF chunk plus a remainder of 3) measures 262201,
  i.e. the same 39 plus 10 cycles for the extra loop's arithmetic.
- **A critical section is three cycles** (`in` / `cli` / `out`), two
  nested are eight. Entered with interrupts already masked it leaves
  them masked; the inner exit of a nested pair restores rather than
  enables; the outer exit gives the caller its own state back.
- **Waking from IDLE costs six CLK_PER cycles.** With the same alarm
  stamping the clock inside its own ISR, the interrupt lands 24043
  cycles after the arming when the CPU slept and 24037 when it spun -
  a six-cycle difference, exactly 13.3.3.2's figure.
- **The CPU really stops.** Over the same 32 ticks a counter turns
  ~13600 times awake and exactly 32 times asleep, one per wake.
  `idle()` returns only after an interrupt has fired, leaves
  `SLPCTRL.CTRLA` at 0 and interrupts enabled, and waits at most one
  tick period. An unfinished console line leaves the USART's DRE
  interrupt armed, and THAT is then what does the waking - one wake per
  frame, every ~250 cycles at 460800. Letter `f` so proves the wake from
  a sleep the tick finds, and the idle contract's second half with a
  loose bound (at most 40 turns for 32 ticks); letters `w` and `k`
  below are the contract's two halves to the cycle and to the turn.
- **The generated sleep sequence is right.** In the disassembly the
  `sei` is immediately followed by `sleep`, the disarming store to
  `SLPCTRL.CTRLA` is immediately preceded by the erratum's NOP, and the
  arming store is preceded by an `ldi` - not by another store, which is
  what 2.2.4 actually forbids.
- **No edge position loses the wake** (letter `w`, on the
  AVR128DB48). TCB0's compare, started by the store that enables it,
  raises its interrupt `pos` cycles later, `pos` = 0..255, against the
  kernel's own shape - a masked check, `idle()`, until one edge, and in
  a second pass until two, the second `pos` + 2 cycles after the first,
  so that it walks across the handler, `idle()`'s tail, the loop's
  re-check and the next sleep entry - on the three paths `idle()` has:
  arming IDLE itself, taking an IDLE armed beforehand (a power
  manager's), and taking an armed STANDBY with both timers running in
  standby. TCB3, restarted at every try, is the rescue a lost wake would
  wait for: 0 of 1536 tries lost, none late. The profile says why. An
  edge at any instruction before the `sei` reaches the loop at ONE fixed
  instant - the first 29 positions on the arming path, 23 on the armed
  one - and that run joins the plateau of the edges that find the core
  asleep with no step: an interrupt pending when SLEEP executes is taken
  exactly as one arriving on the sleep's first cycle (the core pays the
  wake rather than skipping the sleep), and SEI's one-instruction shadow
  (DS40002198B, SEI: the instruction after it runs before any pending
  interrupt) is what keeps a pending edge out until the SLEEP has been
  issued. The second pass shows the same on the way back: an edge during
  the first edge's handler is served right after its RETI, one during
  `idle()`'s tail or the loop's re-check waits for the next `sei` and
  is taken by the sleep it enters, one after it finds the core asleep.
- **What the wake costs, in CLK_PER cycles at 24 MHz.** From an edge
  that finds the core asleep to the caller's loop: 130 on the arming
  path, 126 on the armed one (the four are the disarming NOP and store),
  most of it the suite's TCB0 handler, which saves fifteen registers
  (about 90 cycles with its response and RETI, taken awake). `idle()`
  itself, its sleep and its wake included, is 29 cycles: 122 for an
  `idle()` whose interrupt is already pending, less 93 for the same
  interrupt taken awake through `sei`, `nop`, `cli`. Beside them the
  core's own figures:
  a response of six cycles (table 15-1: the ongoing instruction, the PC
  pushed, the vector's JMP), five more when the interrupt wakes the core
  (15.3.2.3) plus IDLE's six-cycle wake (13.3.3.2), and four for RETI.
  STANDBY, with the main clock kept by the timers' `RUNSTDBY` request:
  138 to 158 cycles, the more the sooner the edge follows the sleep's
  entry - 12 to 28 over IDLE.
- **One kernel turn per interrupt** (letter `k`). A `Tenuto` pack of
  three quiet AOs, two with a periodic time event, turned as `run()`
  turns it with the PIT the only interrupt: 100 turns over 100 ticks,
  with `idle()`'s own IDLE and with IDLE armed beforehand alike (the
  verdict allows one turn either side, for the phase of the window's
  first and last tick). A quiet turn costs 323 cycles measured with an
  interrupt pending, so that its `idle()` returns as soon as it has taken
  it: 122 are that `idle()`, 201 the turn's own - `TimeEvents::process()`
  (eight registers saved, the 32-bit tick read under a mask, the head of
  the armed list found not due), three empty queues in `step()` and the
  same three again under `idle_if_empty()`'s mask. 13.5 us at 24 MHz,
  1.4 per cent of the 1024 Hz tick period.
- **The ring is lock-free on this silicon and loses nothing.**
  50000 elements pushed by a 20 kHz TCB interrupt and popped in the
  main loop arrive in order, uncorrupted, in 625 ms with zero pushes
  refused. Overrun on purpose and a full ring refuses instead of
  overwriting: exactly 63 (capacity) queued, the OLDEST 63 in order,
  1129 refusals counted. The kernel's `EventQueue` counts its
  overflows and saturates at 65535 rather than wrapping.
- **The timebase measures +8843 ppm fast** against the crystal (1024
  ticks in 23786556 CLK_PER cycles instead of 24000000) - the same
  OSC32K error rtc.md reports from its own measurements. `now()` never
  goes backwards and advances one tick at a time across low-byte wraps.
- **The breadcrumb survives real resets, both kinds.** After a
  watchdog reset `RSTFR` reads exactly 0x08 and `take_panic_record()`
  returns the magic, code and context `panic()` wrote, with a second
  take returning nothing; after a software reset from inside a
  reporter it reads 0x10 and the record is equally intact. A boot
  after a clean take reports no record at all. The `.noinit` token the
  suite carries for itself crosses all six resets unchanged.
- **The watchdog behaves as chapter 22 says, including the trap.** The
  WDTCFG fuse is off on this board, so `LOCK` is clear and `CTRLA`
  starts at zero. `arm()` returns before its configuration is running:
  a WDR issued immediately after enabling Window mode does not violate
  it. And even after `sync()`, ONE WDR is not a violation - it is what
  activates the window (22.3.3.2). Two WDRs, 5 ms apart, inside a
  62.5 ms closed window: watchdog reset, `RSTFR` 0x08. `lock()` reads
  back, makes `arm()` refuse with nothing written, and is released by
  the next reset.
- **The watchdog counts through the sleep, in STANDBY and in
  POWER-DOWN** (22.2). Armed at 64 ms with the CPU put back to sleep at
  every 1024 Hz tick - awake a few microseconds a tick - it resets the
  device after **66 ticks** in both modes: its period plus the enable's
  synchronization into its own 1.024 kHz clock. A watchdog that counted
  only while the CPU ran would have needed 64 ms of awake time. Both
  clocks are OSC32K's, so the count does not move with that
  oscillator's error. The ten other periods, 8 to 8192 cycles of the
  1.024 kHz clock, time the same through STANDBY on the AVR128DB64
  (letter i, ten runs of ten): each reset came N + 2 or N + 3 ticks after
  the arm (10 ticks at 8 cycles, 8195 at 8192), the bound N + 1 .. N + 4.
- **`in_handler()` is CPUINT.STATUS's**: true in a vector (the `Uart`'s
  DRE), false in the body and under a critical section
  (`test_avr_serial` H on the AVR128DB64, ten runs of ten).
- **`break_here()` falls through as a plain NOP** with no debugger
  attached - the suite goes on running past it.
- **A UPDI flash shows as `RSTFR` 0x20**, which is how a fresh boot
  after `brio flash` is told apart from every other start.
- **On the AVR128DA48** (REVID 0x17, rev A7, the board's 24 MHz
  external clock, 5 V) every figure above repeats: the
  folded delay exact, the runtime path 122 cycles, the dispatch's fixed
  cost 157, the watchdog through STANDBY and POWER-DOWN 66 and 67 ticks,
  the reset flags the same. The idle contract, letters `w` and `k`,
  fifteen runs of each, all green and identical run to run: an edge
  that finds the core asleep reaches the loop in 130 cycles on the
  arming path and 126 on the armed one, the pending-edge plateau 29 and
  23 positions long, STANDBY 136 cycles (the slowest try 162 for one
  edge, 232 for two), the rulers' constant 46; a quiet kernel turn 323
  cycles, its `idle()` 122, the same interrupt awake 93 - `idle()`
  itself 29. The DA's core and sleep controller pay the DB's figures to
  the cycle.

### The sleep modes

Established by `test_avr_sleep`, whose single-board set `z` runs on
rev A5 at 5 V with nothing wired. Two instruments carry every number
below: a 32-bit TCB pair counting CLK_PER says whether the main clock
ran, and the RTC counter says whether the 32 kHz domain did, both read
across one PIT period of 4096 CLK_RTC cycles. The two rulers measure
the same interval, which is what makes the third number possible: 4096
CLK_RTC cycles measure 2966514 CLK_PER ticks against the 24 MHz
crystal, so this board's OSC32K runs at 33137 Hz - **+11 000 ppm**, one
tick being 30.18 us.

- **The erratum's NOP is where it must be.** Every store to
  `SLPCTRL.CTRLA` in a built image is preceded by the NOP, with only
  `ldi`/`mov`/`ori` ever between the two - never another store, which
  is what 2.2.4 forbids. A deliberate high-address store immediately
  before `arm()` still arms.
- **HTLLEN is refused, not merely deprecated.** With the CCL enabled,
  and again with a TWI client enabled, `high_temp_low_leakage(true)`
  returns false and `VREGCTRL` is untouched; with both off it is
  accepted; disabling is never refused. `PMODE` survives an HTLLEN
  write and vice versa (they share one CCP-protected byte).
- **`Sleep::enter(idle)` is the platform's `idle()` under application
  control.** Sixteen sleeps on a 2 ms TCB alarm return only after the
  interrupt, leave `SEN` clear and interrupts enabled, and span at least
  sixteen alarms by the alarm's own count: a loop that only turns while
  the CPU runs turns once per alarm asleep, and more than a hundred
  times per alarm over the same span awake (the letter prints both
  counts). The platform's own `idle()`, entered with interrupts masked
  as the kernel enters it, returns on the alarm's interrupt.
- **Standby really stops CLK_PER.** Over one 125 ms PIT period the
  stopwatch counts 2972823 ticks awake and **178 asleep** - the 7 us of
  code between the wake-up and the read. The PIT interrupt is what
  comes back, and `SLPCTRL` is disarmed on the way out.
- **The peripheral's RUNSTDBY is the whole chain.** Same sleep, four
  configurations, CLK_PER ticks counted through it: crystal with the
  TCB's flag clear **178**; crystal with it set **2970833** (its own
  oscillator flag on) and **2971371** (that flag off); OSCHF with it
  set **2966515** (oscillator flag off) and **2967628** (on). The
  oscillator's own `RUNSTDBY` changes nothing while a peripheral is
  requesting; without the peripheral's flag, nothing counts. The two
  sources' counts differ by OSCHF's own error against the crystal, a
  few hundred ppm either way - inside the OSC32K ruler's own wander
  between two legs (the crystal's count moves 600 ppm from run to run),
  so no verdict rests on it and the source in force is read back from
  CLKCTRL instead.
- **Every unit's own RUNSTDBY decides, unit by unit (letter o).** One
  125 ms standby per leg, the PIT the backstop, each unit with its flag
  and without:
  - TCA0 at CLK_PER/64 counts 46452..46479 across the sleep against
    46448..46469 awake over the same PIT period, and 758..759 without
    the flag - the 2 ms of console drain before the sleep, nothing
    during it ([tca.md](tca.md));
  - AC0 on PD2 against its DACREF, the pad driven by EVOUT from a PIT
    divider at 32 Hz: with RUNSTDBY its CMP interrupt ends the sleep at
    the first edge, without it the PIT does - the interrupt WORKS with
    CLK_PER stopped ([ac.md](ac.md));
  - ADC0 started by the event system (the same divider) converts in
    standby with its RUNSTDBY and its RESRDY ends the sleep; without the
    flag nothing converts and the PIT ends it ([adc.md](adc.md));
  - OP0 as a follower of VDD/2 on that converter's input, its pad pulled
    up: with RUNSTBY the conversion in standby reads 2044..2046 of 4096,
    the awake value; without it the op amp is off and the pad reads
    3545..3548 - NOT the rail: the same pad with the op amp released
    (disabled, OUTMODE off) reads 4094..4095 under the same pull-up, so
    an op amp
    switched off by the sleep keeps loading its output pad
    ([opamp.md](opamp.md));
  - TCD0's ramp, overflowing every 43.7 ms, ends an IDLE sleep and
    never a STANDBY or POWER-DOWN one, on CLK_PER and on OSCHF kept
    running by its own RUNSTDBY alike ([tcd.md](tcd.md));
  - DAC0 at 1.5 V on the AVR128DB64 board's analog net, AC0 at 1.0 V
    watching it: without the DAC's RUNSTDBY the net falls in standby and
    the comparator ends the sleep, with it the output holds and the PIT
    does; and AC0's OUT event runs in standby, a TCB counting the
    square's 4 rising edges in the 125 ms sleep (ten runs of ten).
- **A TCB wakes the CPU from standby by itself** when its chain is
  complete: its 2 ms period ends the sleep after 47909 CLK_PER ticks
  (nominal 48000, the missing 91 being the counter's restart). The same
  TCB with `RUNSTDBY` clear never fires - the PIT has to end that sleep.
- **A pin wakes from standby AND from power-down, with no wire.** EVSYS
  is alive in every sleep mode, so a PIT divider routed to `EVOUT` on
  PD2 drives that pad while the CPU sleeps and PD2's own (fully
  asynchronous) edge sense picks it up. One pad interrupt ends the
  sleep in both modes, with the stopwatch frozen at 176 / 161 ticks and
  a 1 s PIT backstop that never gets to fire. The event system
  therefore keeps ROUTING while every clock but the 32 kHz one is
  stopped.
- **Power-down stops the RTC counter and keeps its PIT.** With
  `RUNSTDBY` set on the counter: across a standby sleep it advances
  4129 CLK_RTC ticks (the PIT period), across a power-down sleep **33**
  - which is the 1 ms of settling after the wake, i.e. nothing at all
  during the sleep. CLK_PER is dead in power-down whatever any
  `RUNSTDBY` says (162 ticks, the post-wake tail), and the PIT
  interrupt still arrives.
- **`RTC.CNT` read at the instant of a wake is STALE.** It returns the
  value it had when the SLEEP instruction ran, in both deep modes; read
  1 ms later it is right. The read is synchronized into CLK_PER (26.10)
  and that path needs the clock back and a CLK_RTC edge. Anything
  timing a sleep by the RTC counter must settle first - the suite does,
  and prints the raw read as the finding it is.
- **What an oscillator's RUNSTDBY buys is the wake-up.** Measured as
  CLK_RTC ticks (30.18 us) between the PIT's own edge and the woken
  program, with a spinning baseline subtracted: crystal with its
  `RUNSTDBY` set **0 ticks**, cleared **+48**; OSCHF with it set **0**,
  cleared **+10**. The partner board's 41.7 ns ruler puts real numbers
  on those three classes below.
- **`PMODE` shortens the OSCHF restart in that sweep** (+10 ticks in
  Normal against **+1 in Performance**) and changes nothing on the
  crystal (+48 either way). WHY it helps there and not always is the
  next section's finding. With HTLLEN set, the PIT still wakes the
  device from power-down.

On the **AVR128DA48** (rev A7, 5 V; `z` twelve runs, all green) the
same letters measure the same rules: this die's OSC32K runs at 32827 Hz
(+1800 ppm), CLK_PER stops in standby (177 ticks counted asleep, the
code around the sleep), the peripheral's `RUNSTDBY` is what keeps a
counter running on the external clock as on OSCHF, a TCB with a
complete chain wakes the CPU by itself, and TCA, AC, the event-started
ADC and the TCD keep the DB's standby behaviour. The DA has no op amp:
letter `o` converts a pad driven high from PORT instead (4095 awake
and asleep), the op amp's half skipped. On the 30.5 us RTC ruler of
letter `g` the external clock with OSCHF held up costs nothing over
awake, with nothing held up 5 ticks (the regulator), and `PMODE = FULL`
removes them; OSCHF restarting costs 6, FULL removes those too.

On the **AVR64EA48** (rev B1, 5 V, the board's 20 MHz quartz, the BOD
continuous asleep; `z` ten runs of ten, 56 verdicts, every figure the
spread of the ten) the same letters measure the same rules, less the
regulator's - letter `a` checks the surface and the NOP, and the
regulator verbs do not exist. CLK_PER stops in standby (175 ticks
counted asleep against 2532756..2534296 awake over the PIT period); the
peripheral's `RUNSTDBY` keeps a counter running on the crystal and on
OSCHF whatever the oscillator's own flag, OSCHF reading 0.86..0.93 %
slow against the quartz; a TCB with a complete chain wakes the CPU by
itself (39861 ticks of a 40000-tick period); EVOUT on PD2 wakes the
device from both deep modes, the stopwatch frozen at 174; power-down
stops the RTC counter (33 ticks, the settle) and keeps its PIT, and CNT
read at the wake is stale. On the 30.9 us RTC ruler of letter `g` the
crystal and OSCHF kept alive cost nothing over awake (29 and 30 against
29), OSCHF restarting costs the same 30 beside a running crystal and with
nothing else running - no regulator start-up, to the tick - and the
crystal restarting 49, twenty ticks of 0.62 ms. Letter `o`: TCA0 counts
39581..39604 through a standby with `RUNSTDBY` against 39581..39609
awake, 633 without (the code around the sleep), and AC0's CMP interrupt
ends a standby with its `RUNSTDBY` and never without - table 13-1 leaves
the AC off its standby list, 30.3.5 and table 13-3 are right. Letter `p`
wakes the device from power-down on ONE edge of each of six pads - EVOUT
on PD2, PA7 and PC7, a LUT's asynchronous output on PA6 and PD3, and PE3
on PC7's net, each sensing its own drive, a falling sense alone and a
rising sense alone - four of them pins the DA/DB sense only partially
asynchronously ([port.md](port.md)); a LUT's output and EVOUT
both drive their pads through power-down.

### Wake-up latency, measured from the partner board

A sleeping chip cannot time its own return: the only clock power-down
leaves running is the PIT's, and the counter that would measure the
restart is the one the mode stops. So the ruler is off-chip.
`test_avr_sleep`'s two-board set `y` drives the desk's SAM C21 over a
one-wire command link: the peer raises the stimulus
pin (this board's PE2) by a compare match of a free-running 32-bit
stopwatch of its 24 MHz crystal, through its event system to the pad;
this board's PORT ISR raises an echo pin (PE3) as its first statement,
and that edge captures the same stopwatch through the peer's EIC and
event system. One tick is 41.7 ns. Medians of eight shots; every figure
below is the median of twelve runs, its spread beside it where it moved.

- **The fixed cost of the measurement is 20 ticks - 833 ns** (19..21).
  That is the AWAKE baseline: the peer's compare-to-edge path, the wire,
  this chip's interrupt latency and the ISR prologue up to the store, the
  peer's capture path. Every number below includes it and is read against
  it.
- **IDLE costs 27 ticks, 7 more than awake** (26..27) - 292 ns against
  the six CLK_PER cycles (250 ns) 13.3.3.2 promises and
  `test_avr_platform` f counts on-chip.
- **STANDBY, five clock configurations** (medians, and the whole point
  is the last two):

  | main clock | other oscillators | `PMODE` | ticks | us |
  |---|---|---|---|---|
  | crystal, its `RUNSTDBY` clear | - | Normal | 35500 (35069..36054) | 1479 |
  | crystal, its `RUNSTDBY` set | - | Normal | 42 (41..42) | 1.8 |
  | OSCHF | crystal still oscillating | Normal | 562 | 23.4 |
  | OSCHF | crystal still oscillating | Performance | 562 | 23.4 |
  | OSCHF | all stopped | Normal | 7510 (7509..7513) | 313 |
  | OSCHF | all stopped | Performance | 562 | 23.4 |

- **THE REGULATOR IS PAID FOR SEPARATELY, AND ONLY WHEN THE DEVICE
  REALLY LETS GO.** `VREGCTRL`'s AUTO profile drops to low power "in
  Standby and Power-Down, and whenever OSC32K is the only clock
  running" (13.3.5) - and the bench reads that sentence strictly: an
  oscillator left running by its own `RUNSTDBY` keeps the regulator at
  full drive even when it is not the main clock source. Beside a
  running crystal, an OSCHF restart out of standby is 23.4 us and
  `PMODE` moves it by nothing; stop the crystal and the same restart
  becomes 313 us, of which `PMODE = FULL` removes 290. The 24-30 us of
  table 13-5 is the oscillator; the other 290 us is the regulator.
- **A crystal main clock costs about 1.5 ms to restart** on this board,
  in standby and in power-down alike, and no regulator profile touches
  it: its own start-up buries everything else, and it is the one figure
  here that moves from run to run (by about 40 us). Kept alive by its
  `RUNSTDBY` it costs 42 ticks - 22 ticks, 917 ns, over the awake
  baseline, which is standby's own six cycles plus the synchronization.
- **POWER-DOWN has no oscillator to hold the regulator up**, so the
  Performance profile earns its keep unconditionally there:

  | main clock | `PMODE` | ticks | us |
  |---|---|---|---|
  | crystal | Normal | 35583 (35124..35994) | 1483 |
  | OSCHF | Normal | 7510 (7504..7514) | 313 |
  | OSCHF | Performance | 562 | 23.4 |

  Same three classes as standby, and the OSCHF figures are the same
  313 us / 23.4 us: power-down is not slower than a standby that has
  been allowed to drop everything - it is that same case, made
  unavoidable.
- **A pin edge wakes from power-down every time.** The stimulus arrives
  on a Px2 pin, one of the two fully asynchronous positions of every
  port (port.md), which is what makes an edge a wake-up source with
  every clock in the device stopped. Eight shots per configuration,
  three configurations, twelve runs, no misses.
- **A TWI address match wakes from both deep modes, and the wire pays.**
  This board as a client at 0x42, the SAM C21 as the host on the desk's
  I2C pair writing three bytes at 100 kHz and timing the tenure on the
  same stopwatch: **393.5 us with this board awake, 393.5 us out of
  standby** with the main clock kept alive (the 1.8 us wake is invisible
  under a 10 us SCL bit) and **1865 us out of power-down** (1835..1891)
  - the 1.48 ms crystal restart measured above, held on SCL by the client
  from the address match until the first serviced byte. The frame
  arrives intact in all three cases. Only the ADDRESS MATCH is a wake-up
  source: the data interrupts that carry the rest of the frame are not,
  so a program that goes back to sleep after the match stalls the
  tenure with the host holding SCL.
- **A USART start bit wakes from standby, and what it costs the frame
  is a rule** - see usart.md, whose start-of-frame section this suite
  closes.
- **The CCL wakes from standby when it has RUNSTDBY, and from
  power-down when its clock survives the mode** - see ccl.md.

**On the AVR128DA48** (rev A7, 5 V, the same SAM C21 and wires; `y` ten
runs of ten, every figure the spread of the ten medians). The DA's main
clock is an external clock on PA0 - no start-up and no `RUNSTDBY` of its
own - so the one oscillator it can hold up in standby is OSCHF, and the
suite's "crystal" legs are there the external clock with OSCHF's
`RUNSTDBY` set or clear:

- Awake 20 ticks (833 ns), IDLE 26..27: the DB's baseline exactly.

  | main clock | held up in standby | `PMODE` | ticks | us |
  |---|---|---|---|---|
  | external clock | nothing | Normal | 3138..3142 | 130.8 |
  | external clock | OSCHF (its `RUNSTDBY`) | Normal | 44..45 | 1.9 |
  | OSCHF | OSCHF itself | Normal | 40 | 1.7 |
  | OSCHF | OSCHF itself | Performance | 25 | 1.0 |
  | OSCHF | nothing | Normal | 3504..3508 | 146.1 |
  | OSCHF | nothing | Performance | 532 | 22.2 |

  and out of POWER-DOWN: the external clock 3152..3166 (131.7 us), OSCHF
  3507..3509 (146.2 us), OSCHF with `PMODE = FULL` 532 (22.2 us).
- **The same rule, a faster regulator.** The DA's wake from a sleep that
  let everything go is the regulator's start-up - about 125 us at 5 V,
  where the DB's is 290 - plus the oscillator's own 16 us when OSCHF has
  to restart (22.2 us under FULL, the DB's 23.4); the external clock adds
  none, and an OSCHF held up by its own `RUNSTDBY` keeps the regulator
  at full drive for it as well, exactly as the DB's running crystal did.
- **A TWI address match** costs the bus nothing out of standby with OSCHF
  held up (the tenure is the awake 393.4 us) and 128..129 us out of
  power-down - the regulator, held on SCL.
- The start-of-frame detector's rule holds on the DA's restart times
  too, with one new boundary: see usart.md.

**On the AVR64EA48** (rev B1, 5 V, the 20 MHz quartz, the BOD continuous
asleep; the same SAM C21 and wires, the link on USART1 ALT1 - its TXD
PC4 jumpered onto the PE0 net, the stimulus and the echo on PE2 and PE3;
`y` ten runs of ten, 47 verdicts, every figure the spread of the ten
medians). Every train runs with the PIT's interrupt off and the watchdog
as its escape hatch, for the reason the crystal gives below:

- Awake 41..43 ticks (1.75 us: the 20 MHz vector and the jumpered net),
  IDLE 53..54 - 12 more, 500 ns against the six cycles' 300 ns.

  | main clock | held up in standby | ticks | us |
  |---|---|---|---|
  | crystal, its `RUNSTDBY` clear | nothing | 14732..14792 | 615 |
  | crystal, its `RUNSTDBY` set | the crystal | 51 | 2.1 |
  | OSCHF | the crystal (its `RUNSTDBY`) | 275 | 11.5 |
  | OSCHF, its `RUNSTDBY` set | OSCHF | 54..55 | 2.3 |
  | OSCHF | nothing | 275 | 11.5 |

  and out of POWER-DOWN: the crystal 14723..14754 (614 us), OSCHF 275
  (11.5 us) with its `RUNSTDBY` set or clear - power-down stops it
  either way (12.3.8).
- **NO REGULATOR START-UP ON THIS DIE.** OSCHF's restart costs 220..221
  ticks - 9.2 us - over the kept OSCHF, beside a running crystal or with
  every other oscillator stopped, out of standby or out of power-down:
  the same to the tick every time. That is tOSCHF_ST's 10 us typical
  "from the wake-up event to code execution" (table 35-10) and nothing
  more; table 13-4's "six clock cycles + one OSC start-up" is the whole
  bill and 13.3.2.2's regulator clause is never met. The DA/DB's rule -
  hold an oscillator up or pay the regulator - does not exist here: a
  wake on OSCHF costs 9 us whatever else stopped, and an oscillator's
  `RUNSTDBY` buys exactly its own start-up. The suite prints these
  figures rather than judging them: table 35-10 gives tOSCHF_ST no
  limits and the chapter does not say whether the part stops its
  regulator, so one die is no contract; what it judges is each wake's
  counted floor (CSUTHF's 4096 cycles) and the kept clock's few cycles.
- **A crystal's restart is its build-up plus CSUTHF's count, and its
  history moves it.** Cold - 100 ms after the crystal last ran, nothing
  else waking the device - the 20 MHz quartz restarts in 0.61..0.67 ms:
  the 4096 counted cycles (204.8 us) and about 0.41 ms of build-up, which
  a start from a running chip does not show ([clkctrl.md](clkctrl.md):
  203..208 us). The first shot of every train is the slow end
  (0.65..0.67 ms against 0.61..0.62, unexplained). With the PIT's 250 ms
  backstop left on, one or two shots of eight - the ones the two
  periods' beat puts just after a PIT wake, which had restarted the
  crystal - came back in 0.16..0.39 ms; with it off, none in
  eighty-eight. A wake timed from outside is a wake from a known
  history, or it measures the history.
- **One edge on PE2, PC6, PE0 or PC4 wakes the device from power-down**
  (letters `k` and `q`): the stimulus on PC6 costs the crystal's restart
  as on PE2 (14708..14799 ticks), a start bit's single falling edge on
  PE0 and on PC4 ends a power-down the 1 s backstop never reaches - two
  more pins neither Px2 nor Px6.
- **A TWI address match** costs the bus nothing out of standby with the
  crystal kept (393.4 us awake and asleep) and 596..629 us out of
  power-down: the crystal's cold restart, held on SCL.
- The start-of-frame detector's rule holds at the EA's three restart
  times, 460800 included: see usart.md.

### The power manager on this target

Established by `test_avr_power` at 5 V with nothing wired.
It is the only suite here that runs the KERNEL: the object under test
is an active object, so the rounds go through real queues and real
dispatch, and only the loop is the suite's.

- **The ladder maps one-to-one onto SMODE.** `SLPCTRL.CTRLA` reads
  0x00, 0x01, 0x03, 0x05 for `none`, `light`, `standby`, `deep`, and
  the site and the manager both read back the depth that was asked -
  this family has every rung, so the model's map-it-shallower rule is
  the identity here.
- **The kernel's own idle hook takes the armed mode.** With `standby`
  armed by the manager and nothing else changed, `Tenuto::idle_if_empty()`
  stops the CPU for real: over 32 ticks a counter that only turns while
  the CPU runs turns ~13500 times awake and **exactly 32 times asleep**,
  one per PIT wake. The mode STAYS armed across a wake that says nothing
  to the manager, so the program stops again on the next empty turn.
- **A standby wake beside a clock the sleeper keeps alive costs 10-12
  CLK_PER cycles.** Measured as a whole PIT period from a stamp taken
  with interrupts masked to the wake ISR's own stamp: 23052 cycles
  asleep against 23042 spinning. The stopwatch has `RUNSTDBY` on both
  halves - which is what lets it time the sleep at all, and which by
  the chain rule above keeps the crystal running - so this is the
  "kept alive" row of the latency table (1.8 us there includes a wire
  and the partner's capture path), not a cold restart.
- **A full round costs 3771 CLK_PER cycles - 157 us** from the `post()`
  of the request to the site being armed, with two voters answering
  through the kernel. That is the price of the negotiation, and it is
  paid once per sleep, not once per wake.
- **The deadline guard works on the real timebase.** With a periodic
  time event one tick away, a `deep` request is refused and no voter is
  even asked; the same request with the nearest deadline 1000 ticks away
  is accepted, as is one with nothing armed at all. A `light` request is
  never guarded.
- **A `BusMaster` mid-transfer really refuses.** With a transfer in
  flight the round aborts and nothing is armed; the other stakeholder is
  still asked first, because the manager waits for unanimity rather than
  stopping at the first no. Posting the engine's completion makes the
  identical request succeed.
- **Restrictions clamp.** Under `restrict(light)` a `deep` request arms
  `SLPCTRL.CTRLA` = 0x01, and since the clamped depth is the shallow
  rung, no voter is asked. Nested locks: the
  shallowest live one wins, releasing it falls back to the other,
  releasing twice does not release someone else's, and a moved lock
  keeps the right alive until the mover's scope ends.
- **The first event after a wake disarms and releases.** `CTRLA` returns
  to 0x00, `sleep_armed()` reads false, the manager forgets the round
  and every voter it asked gets `Resume{standby}` - and the
  `SleepRequested{none}` that carried the wake still replies ok.
- **A round into POWER-DOWN sleeps for real (letter f).** The same
  two-voter round arms `SMODE` PDOWN, and the kernel's idle hook takes
  it: across a sleep entered right after a tick edge the RUNSTDBY
  stopwatch counts **134 CLK_PER cycles** where the same tick spun
  counts 23024..23041 - power-down stops CLK_PER whatever any RUNSTDBY
  says - and one PIT interrupt ends it. The site stays armed across the
  wake, and the first event after it disarms and posts
  `Resume{deep}`.
- **A `PowerLock` taken and released in a real ISR leaves the counts
  whole.** TCB0 at 20 kHz takes a standby restriction on one interrupt
  and releases it on the next (3133 turns) while the main context takes
  and releases a light one 20000 times: inside its scope the ceiling is
  always light, outside it only standby or deep, and with every lock
  gone the ladder reads deep again - no count lost or leaked, in every
  run of twelve.
- **The timebase's own error shows up in the sleeping window.** The
  RUNSTDBY stopwatch counts 743000-744000 CLK_PER ticks across 32 PIT
  ticks where 1024 Hz exactly would be 749984: OSC32K running ~0.8 %
  fast, the same +8000-to-+11000 ppm this desk measures everywhere else.

**On the AVR64EA48** (rev B1, the board's 20 MHz quartz; the suites
from the console): `test_avr_platform` green, every letter in ten
runs of ten - the delays derived from the
20 MHz rate (1 us = 20 cycles = 5 loops, the dynamic regime 20 -> 10 ->
20 MHz and 1.25 MHz with its exact Q4.12 factor 1280), the critical
section, idle, the ring and queue, the timebase, the idle promise (w:
no lost wake on any of the three paths; k: one turn per wake), and the
breadcrumb across the six resets of letter i, SWRE's software reset
among them; `test_avr_power` green (a to f: the ladder, a real
standby round, the deadline guard, the voters, the standing
restrictions, a power-down round) - the power model over the EA's
three modes with no regulator verb - in twelve runs of twelve. Letter
b prints the wake cost on every part rather than judging it: each leg
is the shortest of eight PIT periods, so the two differ by the wake's
cost and by OSC32K's wander between the legs, which no data sheet
bounds and which on this part is as large as the cost (a few hundred
ppm of a tick, [rtc.md](rtc.md)); the wake beside a clock the
stopwatch keeps alive measured -3..+12 CLK_PER cycles here (19567..19591
asleep, 19561..19585 spinning, shortest of eight). In every EA release image each
SLPCTRL.CTRLA store follows a non-store instruction (the NOP of
DS80001048D 2.2.3's workaround, or a load between it and the store).

## Not covered yet

Driver gaps:

- **Idle detection and the `RUNSTDBY` policy.** The power manager
  (`util/power.hpp`, `AvrSleepSite`) is built and the negotiation runs,
  but nothing decides WHEN a program has nothing left to do - something
  has to post the request - and no driver-wide policy says which
  peripherals must survive which depth. Both are application knowledge
  by design ([../design/power.md](../design/power.md), "What is
  deliberately not here").
- **`FUSE.WDTCFG`.** The driver reads the consequences (`LOCK`,
  `CTRLA`'s reset value) but writes no fuse: fuse programming is a
  UPDI-time concern, not a runtime one.
- **The BOD**, and with it the voltage-level monitor that tables 13-4
  lists as a wake-up source in both deep modes. Chapter 15 (the AVR EA's
  19) has no driver at all yet - so neither the BOD's sleep mode (its
  CTRLA.SLEEP, under CCP) nor its sampled mode is a verb, and what a
  wake pays for a BOD started at the wake (tBOD_ST, 30 us typical on the
  EA, DS40002443A table 35-15, with `FUSE.BODCFG`'s ENABLEWAIT) is
  unmeasured: the boards' fuses keep it continuous.

Implemented but not bench-verified:

- **The AVR EA's ADC in a real standby**: the EA engine writes its
  `run_standby` field ([adc.md](adc.md)); letter `o` keeps the
  TCA's and the AC's legs on the EA, and an ADC leg there - a conversion
  that ends a Standby by its RESRDY, as the DA/DB's does - would measure
  it.
- **`test_avr_power` b's wake cost**: printed, not judged - the two
  legs differ by the wake's cost and by OSC32K's wander between them,
  which no data sheet bounds.
- **The DAC's `RUNSTDBY` in a real standby on the AVR DA and the AVR
  EA**: measured on the AVR128DB64 alone (above), the other boards being
  off the desk.
- **What makes the AVR64EA48 board's first crystal restart of a train
  about 40 us slower than the rest** (0.65..0.67 ms against 0.61..0.62,
  every run): the shot follows the longest run of the oscillator; a
  sweep of how long the crystal ran before the sleep, and how long it
  slept, would separate the two.
- **`break_here()` with the OCD active.** The NOP half is proven; the
  half that halts in the debugger needs a debug session, which no
  console suite can be.
- **Three of the six reset flags.** POR, BOR and EXTRF are decoded and
  printed but this suite causes none of them - it can reach WDRF,
  SWRF and (through the programmer) UPDIRF only. A power cycle and a
  RESET-pin pulse are desk actions, not verdicts.
- **The watchdog through a clock failure.** 22.2 promises it; a
  crystal that stops is a desk action no suite can stage.
- **The two wake-up sources no second board can produce**: MVIO and the
  BOD's voltage-level monitor. The suites prove the PORT pin, the PIT,
  a TCB, the CCL, a USART start bit and a TWI address match.
- **HTLLEN's other half.** That a TWI address match and the CCL STOP
  waking the device once HTLLEN is set is an ABSENCE, and the driver
  refuses the combination that would need it - asserted in situ, with
  a client really enabled, rather than measured.
- **The sleep CURRENT.** Every figure here is about time, not
  microamps: what `PMODE`, `HTLLEN` and a stopped oscillator actually
  save is a bench-supply measurement this desk cannot make. It is the
  one thing the power manager cannot be judged on from inside the chip.
