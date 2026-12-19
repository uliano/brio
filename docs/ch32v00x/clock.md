# RCC (CH32V00x)

This document is for a programmer bringing a CH32V006 or a CH32V003 to
the rate the program wants, and for one who needs the clock block
itself: the roots, the peripheral gates, the clock output pad, the
clock monitors. It covers the clock tree of RM ch. 3 as this stratum
drives it, where brio's clock model
([design/clock.md](../design/clock.md)) meets a doubling PLL and one
divider. A static `Clock<src, hz, xtal_hz>` names the root and the rate
and is the one truth every driver derives from: a driver asks the clock
type for its rate and computes its own divisors from it, nothing is
read from the hardware. A `DynamicClock` walks the HPRE ladder at run
time with its users committed first. `Rcc`, under both, is the block
itself: the roots, the switch, the output, the monitor, the peripheral
gates. The program's clock type, with `init()` called once at the top
of `main()`, is what the other pages call the clock task.

The smallest use is the clock type `blink`, the maintained example,
names (this fragment adds a serial port beside it): the HSI doubled by
the PLL to the part's 48 MHz, one rate for the whole run (the "How to
use it" block below shows the moving clock; "a program with one rate
names `Clock<...>` alone"):

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll, 48'000'000>;
constexpr SysClock clock;

int main()
{
    const bool clock_ok = SysClock::init();            // HSI x2 -> 48 MHz
    const bool serial_ok = Serial::init(clock, console_baud);
    const bool tick_ok = brio::Ticker::init(clock);
    ...
}
```

`SysClock` is the type, `clock` an empty tag object of it, the argument
every driver's `init` takes to learn the rate (its functions are all
static: the type has no object of its own to hold); `init()` sets the
flash's wait states for the rate first, writes the divider, starts the
PLL on the HSI and switches the system clock to it. A third template
argument names a crystal instead: `Clock<ClockSource::pll, 48'000'000,
24'000'000>` doubles the bench boards' 24 MHz crystal on PA1/PA2.

Three things decide whether that works. `init()` runs before any
driver's: a driver computes its divisor from the rate the type claims,
so a port or a ticker initialized on a chip still at its 8 MHz reset
rate with a 48 MHz clock type runs six times too slowly until `init()`
has run (its divisor is written once, from the claimed rate), and
nothing refuses it. The rate must be the root's (the HSI's 24 MHz, the
crystal's, or either doubled by the PLL) divided exactly by one of
HPRE's dividers (1 to 8, then 16, 32, 64, 128, 256), and no more than
48 MHz: any other rate is a compile error, never a rounded one, and so
is a crystal outside 4 to 25 MHz. And `init()` answers false when a
root never reports ready or the switch never takes, within a bounded
number of turns; the program decides what to say about it (a program
with a console can print the answer beside the clock's name), and the
drivers it then initializes compute their divisors from a rate the chip
is not running at.

The rest of this page, in order: the documents of record; what the
silicon does, the two parts' differences among it; the types and verbs;
how to use it, the moving clock; the bench findings, the whole ladder
of rates and the crystal against a host's clock among them; and what is
not covered.

## Documents of record

The CH32V00X reference manual V1.5 (3.3 for the
tree, 3.4 for the registers), the CH32V006 datasheet V2.0 (the HSI's
and LSI's accuracy, the MCO's pad). The header is
[brio/ch32v00x/clock.hpp](../../brio/ch32v00x/clock.hpp); the reference
suite is `test_ch32_clock` (a suite's letter, below, is one command key
of its console and the group of verdicts it runs, `z` the key that runs
the image's set of letters, a letter outside it run by its own
key).

## What the silicon does

- **Three roots for SYSCLK**: the 24 MHz internal RC (HSI, on out of
  reset, factory-calibrated through HSICAL and nudged by a five-bit
  HSITRIM), the HSE (a crystal of 4 to 25 MHz on PA1/PA2, or a clock
  into PA1 with HSEBYP) and the PLL, which has no ratio to choose - it
  doubles its source, the HSI or the HSE undivided (PLLSRC), so 48 MHz
  comes from the HSI or from a 24 MHz crystal and a PLL from a crystal
  above 24 MHz cannot be. The crystal pads are handed to the
  oscillator by one AFIO bit whose sense differs per part
  ([pin.md](pin.md)); HSERDY says the oscillator runs, and a root
  switch waits for it within a bounded turn count.
- **One divider, HPRE**, between SYSCLK and HCLK: sixteen codes, 0..7
  dividing by 1..8 and 8..15 by 2, 4, 8, 16, 32, 64, 128, 256 - three
  dividers with two spellings. Its reset value is /3, so the chip wakes
  at 8 MHz. There is no APB prescaler: the peripheral buses run at
  HCLK.
- **The 128 kHz LSI**, the watchdog's and the auto-wakeup's root,
  lives with the reset flags in RCC_RSTSCKR (LSION/LSIRDY).
- **Two supervisors, one of them the CH32V006's alone**: the CSS
  (CSSON) watches a ready HSE and, on its failure, switches SYSCLK to
  the HSI, turns the HSE and the PLL off, raises CSSF and the NMI and
  brakes TIM1 - on both parts; the SCM (SYSCM_EN) watches the system
  clock, raising SYSCLK_FAILIF, braking TIM1 and, if enabled,
  interrupting on the RCC line - and the CH32V003 has no such monitor
  (its CTLR bits 23:20 are reserved: `Rcc::has_monitor`).
- **MCO on PC4** outputs SYSCLK, the HSI, the HSE or the PLL, on both.
- **The flash wants wait states by rate**, the part's table: 0 to 15
  MHz, 1 to 24, 2 to 48 on the CH32V006 (RM 18.3.1); 0 to 24 and 1 to
  48 on the CH32V003.

## Types and verbs

[brio/ch32v00x/clock.hpp](../../brio/ch32v00x/clock.hpp): `Clock<src,
hz, xtal_hz>` is the static main clock - `internal` (HSI through
HPRE), `crystal` or `external` (the HSE at the rate named third,
through HPRE), `pll` (the HSI doubled, or the crystal named third
doubled: `Clock<ClockSource::pll, 48'000'000, 24'000'000>`), the rate
and the crystal checked at compile time against the divider table and
the HSE's 4..25 MHz, `init()` setting the wait states first, handing
the crystal pads to the oscillator and returning false for a root that
never comes ready. `DynamicClock<Boot,
Users...>` is the runtime regime in the AVR's shape: Boot names the
root at its undivided rate, `init<hz>()` / `init(hz)` start at another
rate of its set, and the one switch is the power manager's clock round
(the keyed `set(RateKey, hz)`), which asks every user (one with work in
flight answers busy and the round waits), moves HPRE - wait states
raised before a rise and lowered after a fall - and tells every user,
answering `done`, `busy`, `refused` or, when the crystal fails inside it,
`failed`;
over an HSE boot, `failure_isr()` (the NMI's body) and
`follow_failure()` take the security system's fall to the HSI
([../design/clock.md](../design/clock.md), "Three situations");
`rate_changes()` counts the writes of the rate record and
`rate_settled()` says whether the record names the rate the core runs,
false inside a switch, `init()` and `restore()`, and in the wake of a
Standby the sleep site armed (it calls `stop_armed()`) where the root is
not the HSI - what a busy-wait asks
([../qingke/README.md](../qingke/README.md), "A wait when the rate moves
under it"); `switching()` says a switch, or `init()`'s or `restore()`'s
sequence, is in progress. The per-rate table of
[brio/ch32v00x/delay.hpp](../../brio/ch32v00x/delay.hpp) indexes by the
discrete-rate surface (`rate_count` 16, `rate_hz(i)`, `rate_index()`).

`restore()` puts the rate back after a Standby: the root up, then the
divider and the wait states of the rate in force. After a crystal's fall,
or with one landing inside it, it does not bring the failed root back: it
answers true, the system clock the HSI, the record the HSI over the divider in force, and
the root's return is `init()`'s. It answers false only for a root that does
not come back with no failure raised. `init()` with a fall landing inside it
ends in the same state and answers false, `follow_failure()` owed (a fall
after its last test, a few instructions before the return, leaves it true and
`state()` `failed`, as any later one does). Both put SYSCLK on the HSI
themselves as their last act: a crystal that fails while the PLL locks is
stopped, the PLL is not (RM 3.3.6 stops it only where it is the system
clock), and the switch to it may follow. A clock round ends with the same
act and answers `failed`, and `done` with `state()` `failed` for a fall past
its own last test. `init(hz)` answers false with nothing done from a crystal's
fall, followed or not, until an `init()` has brought the root back: it is that
call that tells the tick.

Each of them tells the kernel tick a rate loaded before the telling - a round
every user, `init()` after a fall the tick alone - so a crystal that fails
in the middle of it tells the tick the HSI's rate first and the clock tells it
the root's after. Both ask about the failure behind the telling, and the last
act tells the tick the HSI's again. A round asks nothing where the root is
`ClockSource::internal`; the PLL pays the question, one load and one branch a
round, over the crystal and over the HSI alike.

`Rcc` is the resource: the HSI and its trim, the
HSE (`hse()`, `hse_ready()`, `hse_bypass()`) and its CSS (`css()`,
`css_failed()`, `clear_css_failed()`), the LSI, the PLL's state and
source (`pll_from_hse()`) and its stop (`pll_stop()`), the way back to the
HSI (`sysclk_to_hsi()`, its wait bounded), the switch and the divider as
they stand,
the MCO, the monitor and its failure flag (writing nothing and
reading false on a part without one), and `clock(bus, mask, on)` /
`reset(bus, mask)` for the peripheral gates on the HB, PB2 and PB1
buses - the verbs every configuring driver opens its own gate with.

## How to use it

```cpp
using Boot = brio::Clock<brio::ClockSource::pll, 48'000'000>;
using SysClock = brio::DynamicClock<Boot, brio::Ticker, Serial>;
constexpr SysClock clock;

SysClock::init();                 // 48 MHz, two wait states
Serial::init(clock, 115200);      // asserts it is among the users
brio::Ticker::init(clock);
// during run(), the one switch: the power manager's clock round
// (HPRE /8, 0 waits, the users told; a byte on its way out is waited for)
brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::reply_to<Me, brio::RateOutcome>()});   // during run(): the one switch, a clock round
```

A program with one rate names `Clock<...>` alone and every driver
folds the rate at compile time.

### The HSE's wait under a running watchdog

`Clock::init()`'s wait for HSERDY serves a watchdog that runs meanwhile,
so a crystal or a clock that never starts ends in the init's false and
not in a reset (`ch32v00x/watchdog_wait.hpp`). The independent watchdog
has no window (RM 4.3), so a refresh is never early: the wait
writes the refresh key at every poll, which serves the one the IWDG_SW
user option starts at every boot as well as one a program armed, and
leaves a stopped one alone. The window watchdog is refreshed only where
its window is open (W = 0x7F); with a window the wait refreshes nothing
and ends once the counter has fallen half the way from where it found it
to 0x40, leaving the program the other half.

## Bench findings

The reference suite is `test_ch32_clock` (32 verdicts in `z` on the
CH32V006K8U6, 30 on the CH32V003F4P6), rooted on the 24 MHz crystal
both bench boards carry through the PLL - so every letter is a
measurement of the HSE path, and the console reading clean at 115200
its first proof. On the CH32V006K8 it is two images: the second, letters
`h` and `k` (5 verdicts in its `z`), boots on the crystal ITSELF.

- **The ladder holds at every rung.** 48 -> 24 -> 16 -> 12 -> 6 -> 3 MHz
  and back: at each rate the HPRE code and the wait states are what
  the tables say, twenty 500-us waits are exactly ten ticks (the
  ticker and the delay table committed), and the console - committed to
  the new HCLK - prints its line clean, which is the proof that HCLK
  landed within the UART's tolerance of the claim (the actual baud
  reads 115384 or 115107 at every rung). A rate no divider reaches is
  refused with nothing changed.
- **The LSI is ready 17 us after LSION** (862 HCLK cycles, 56 polls),
  and drops its ready bit once stopped.
- **The HSI trim takes a step each way**, and on a crystal root the
  console's rate does not move with it. What a step is worth in hertz
  needs a counter on the MCO.
- **The monitor turns on and sees no failure** on a running clock
  (the CH32V006); on the CH32V003 the verb writes nothing and reads
  false. The MCO takes its selections; a PB1 gate opens, resets and
  closes, on both.
- **The HSE**: on both boards the crystal is on and ready at boot, the
  PLL's source reads the HSE, the crystal pads read as the
  oscillator's in each part's own sense (the CH32V006's bit clear, the
  CH32V003's set), and the CSS arms on the ready HSE and reports no
  failure, then disarms. A failure itself is not provoked (an NMI this
  suite does not bind).
- **The tree at boot** after `Clock<pll, 48 MHz, 24 MHz>::init()`: SWS
  = PLL, HPRE = 1, HSE and HSI on, the trim at 16, PLL locked from the
  HSE, LSI off, the part's wait states.
- **THE CRYSTAL AS SYSCLK ITSELF** (letter `h`, the second image, ten
  runs): `Clock<crystal, 24 MHz, 24 MHz>::init()` from reset leaves SWS
  the HSE, HPRE 1, the HSE on and ready with its pads the oscillator's
  and no bypass, the PLL never turned on, the wait states for 24 MHz,
  no clock failure - and the console at 115200 on it.
- **The roots against a host's clock** (letter `k`, by name: 30 000 ticks
  between two console lines, time-stamped as they arrive by a host on
  an NTP-disciplined clock, the probe's bridge between them): the
  crystal as SYSCLK read 25 to 38 ppm fast of the host over 30 s (three
  runs), the PLL's 48 MHz from it 38 and 40 ppm (two) - one oscillator,
  within the bracket's resolution of a millisecond or so of arrival
  jitter, some 40 ppm. The HSI's PLL at 48 MHz, which the other suites
  run on, reads 0.5 per cent slow: the sleep suite's long AWU windows
  give the LSI 125.71 kHz on its STK and 125.07 kHz on the host's clock
  ([sleep.md](sleep.md)).
- **A fall of the clock under a wait restarts it in full** (the CH32V006,
  twenty runs, TIM2 timing the part before the fall and the part after it at
  each one's own rate; the least the two parts add up to is given). The fall
  is made by hand on the PLL over the HSI, 48 MHz to 24 - SYSCLK to the HSI,
  the PLL stopped, then the failure's two verbs - 100 us into
  `delay_us(400)` (`test_ch32_wait` letter `a`): 904 or 905 us in all. The
  wait goes on counting 48 cycles a microsecond, the failed root's rate, so
  what is left after the fall lasts twice the time asked: late, never early.
- **`delay_us()` is refused where the rate is not settled** (letters `e` and
  `f`, the same runs): asked by a handler inside a switch, and by the handler
  that woke the core from a Standby, before `restore()`; the same handler is
  served outside the switch and once the rate is back.
- **`restore()` around a fall** (letter `g`, the same runs): after a fall
  nobody has followed, and with one landing inside it, it answers true,
  SYSCLK on the HSI, the record the HSI over the divider in force. 60 falls a
  run, 4 cycles apart over the last 240 of its 266, 54 of them inside.
- **`init()` around a fall** (letter `h` on the CH32V006, forty runs over two starts
  of the chip). `init()` over a running tree takes 212 cycles and is walked again
  in every run, 120 falls each, the same counts in all forty: 41 a run landed
  inside and past the store that clears the failed state. `init<24'000'000>()` is
  refused once the kernel runs, so its 120 falls are staged once a start, as the
  program starts, and every run behind that start judges the one reading. The two
  starts read the same: 2902 cycles with the divisions that find its divider, 92
  falls inside and past that store. Both walks go from before the clock's first
  store to past the return, and each of those falls
  left SYSCLK on the HSI, the record the HSI over the divider, `state()`
  `failed`. Both calls answered false, but for 6 of the 41 and one of the 92,
  which fell past the last test and were answered true. The few ahead of that
  store are undone by the call, the root back. `init()` after a fall nobody
  followed, staged in every run, brings the tick back to its rate: 10 ticks in
  10 ms. After a fall that was followed, staged at the same two starts,
  `init<24'000'000>()` is refused and moves nothing, SYSCLK on the HSI, the
  record and the tick the core's; behind an `init()` it serves again.
- **A fall while the rate is told** (letter `i`, twenty runs on the CH32V006,
  one fall a run in each call, made by a clock user listed ahead of the tick): a
  round from 48 MHz to 24 answers `failed` and `init()` false. Both end on the
  HSI, the record what the core runs at, 12 MHz and 24, and the tick with it: 10
  ticks in 10 ms. Without the question behind the telling the same falls
  left 5 ticks, the round answering `done` and `init()` true.

## Not covered yet

Driver gaps, each with its reason:

- The LSI as SYSCLK: no user, and a program that wanted it would want
  the whole power chapter with it.
- The ADC prescaler and clock mode bits of CFGR0: the ADC chapter's.
- The RCC interrupt line (the ready flags' interrupts, the failure
  interrupt) as an ISR body: nothing waits on a root asynchronously
  yet; `Rcc::failure_interrupt()` exists for the day the monitor gets
  a handler.
- A root switch at run time (PLL on or off under a running program):
  by design not a DynamicClock rate - the divider is what a running
  program changes - and the power phase is where the question of
  running from the HSI alone gets asked.

Implemented but not bench-verified, each with what would measure it:

- **The HSE's wait under a running watchdog** (above):
  `test_ch32_watchdog`'s letter `k` stages it on a board with no crystal
  (the CH32V006F8's): the HSE as the PLL's source with nothing on PA1 and
  PA2, waited for under the independent watchdog at a period shorter than
  the wait, then under a window watchdog with a window. Its runs would
  measure it.

- The rates of the divided rungs in hertz and the trim steps' worth:
  the ladder is proven by the console reading clean at each rung
  (within UART tolerance) and by tick counts that the rate itself
  clocks, and the roots are measured against the host (above); letter
  `k` at a divided rung, or the trim stepped on the HSI's image, would
  put the rest in parts per million.
- The system clock monitor's failure path and the CSS's, with the
  dynamic clock's `failure_isr()` and `follow_failure()` behind it: a
  failure needs a crystal that stops, which a soldered one does not;
  the CSS's NMI also needs a handler bound by the program that arms it.
  The falls measured above are made by hand on the PLL over the HSI, no flag
  raised and no NMI. The security system's own flag and vector, a fall from
  a root on the HSE, and what the PLL does when its crystal fails while it
  locks, want a board with a crystal that can be stopped.
- **A fall between the divider's store and the telling**, inside a round: no
  letter makes one there. Read in the code: the users are then not told, and the
  last act restarts the tick the switch held.
- `delay_us()` refused inside `init()` and `restore()` has no letter: it is
  argued from the mark `rate_settled()` reads, which both raise.
- The bypass (`ClockSource::external`, a clock into PA1 with HSEBYP):
  compiled and refused where the chapter refuses (the rate outside
  4..25 MHz, a PLL past 48 MHz, a rate not named); both bench boards
  carry a crystal on PA1/PA2, so a board with an oscillator's output on
  PA1 instead would measure it.
