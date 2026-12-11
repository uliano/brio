# OSC32KCTRL - the 32.768 kHz oscillators (SAM C21)

This document is for a programmer who needs a slow clock: a 32 kHz
source for a generic clock generator, the RTC's clock, a timebase that
runs through standby, or the 32 kHz crystal where the board carries
one. The block has three roots - OSCULP32K, the ultra-low-power RC that
always runs; OSC32K, the accurate internal RC, off out of reset; and
XOSC32K, the crystal oscillator - and the register that chooses the
RTC's clock. `Osculp32k`, `Osc32k` and `Xosc32k` are the three roots,
`Osc32kctrl` the block, each a monostate (a class whose state and
functions are all static, with no instance to create).

The smallest use, the first block of "How to use it" below - OSC32K
started with its production trim and given to a generator:

```cpp
Osc32k::init(Osc32kConfig{
    .calib = Osc32k::factory_calib(),   // 21.5.9 - not optional
    .enable_32k = true,                 // or nothing can reach it
});
Gclk<5>::configure(GclkConfig{.source = GclkSource::osc32k});
```

Line by line: `factory_calib()` reads the production trim out of the
NVM software calibration area ([nvm.md](nvm.md)); `init()` writes the
oscillator's whole register with that trim and the 32 kHz output
enabled, starts it and waits for its ready flag, bounded (2 000 000
polls); and `Gclk<5>::configure()` sources generator 5 from it
([clock.md](clock.md)).

What decides correctness even there. The trim is the caller's to pass:
an OSC32K started without it runs untrimmed, measured 44 % fast below.
At least one output must be enabled, or the oscillator is a clock
nothing can reach - `init()` refuses that configuration, a field that
overflows and a locked oscillator, answering false and writing
nothing; a false after the write means the ready flag never rose, and
the trim is only committed once it does. A generator still pointed at
an oscillator when it stops can never be moved again, so a generator
is moved first and the oscillator stopped after (the third block
below). The block's bus clock is on out of reset (the device header's
MCLK_APBAMASK reset value) and nothing here touches it; every verb is
a setup verb with no guard of its own and no masking, and `isr()` is
the body the program's SYSTEM_Handler calls beside the four other
blocks that share IRQ 0.

## Documents of record

SAM C20/C21 data sheet DS60001479M ch. 21, with the
calibration area in 9.4 - and errata DS80000740S, where **neither item
touching this chapter applies to this silicon**: 1.1.1 (the CFD's
automatic switch fails when XOSC32K is requested by the GCLK) is marked
for E/G/J revision **B only**, and 1.22.1 (the CFD cannot reach the safe
clock when the input is stuck high) is marked only in the **N-family
row**. Both are the shape of trap `dmac.md` already records: read the
row, not the column. Driver: `samc21/osc32kctrl.hpp`. Family fixture
`test/family_samc21/osc32kctrl.cpp` plus one negative under
`brio check samc21`; the bench suite is `test_samc_osc32k`, which
measures with `samc21/freqm.hpp` (a suite's letter, cited below, is
one command key of its console and the group of verdicts that key
runs).

## What the silicon does

**Three slow roots, and only one of them is free.** OSCULP32K is enabled
by a power-on reset and runs until the next one - there is nothing to
start and nothing to wait for. OSC32K is off at reset and must be
enabled, trimmed and waited for. XOSC32K needs a crystal on the board.

**OSC32K is not calibrated until software calibrates it**, and this is
the fact worth carrying away. 21.5.9 is blunt: the production value
"must be loaded from the NVM Software Calibration Area into the OSC32K
register (OSC32K.CALIB) by software to achieve specified accuracy". An
oscillator enabled without it runs at whatever an untrimmed RC does -
measured here, **44% fast**. The value lives in the area `samc21/nvm.hpp`
already reads, and `Osc32k::factory_calib()` is the one call that closes
the loop.

**An oscillator's output is separate from the oscillator.** EN32K and
EN1K gate the two outputs, and 21.6.4 requires the one a consumer wants
to be enabled *before* the GCLK or the RTC is pointed at it. An enabled
oscillator with both outputs off is a clock nobody can reach - which the
driver refuses as a configuration rather than leaving it to be
discovered.

**CALIB is committed on ready.** "When writing the calibration bits, the
user must wait for the STATUS.OSC32KRDY bit to go high before the new
value is committed" (21.6.4) - so writing a trim and measuring
immediately reads the old frequency.

**A generator cannot be moved off a stopped source.** Not in this
chapter at all, but in GCLK's 16.6.2.6: a generator releases its old
source only once the new one is ready. Stop an oscillator while a
generator still points at it and that generator can never be
re-sourced - the GENCTRL write does not complete. Point the generator
somewhere running *first*, then stop the oscillator.

**WRTLOCK is one-way until a power-on reset**, on both internal
oscillators. The worst it does is freeze a working configuration, but
nothing short of unplugging the board undoes it, so every configuring
verb checks the lock and refuses rather than writing into it.

**The RTC's clock is chosen here**, in RTCCTRL.RTCSEL, among all six
oscillator outputs - even though the RTC is another chapter. 21.6.7 asks
for the RTC to be disabled before the selection changes; this driver owns
the register, and the RTC driver states that ordering as its caller's
obligation ([rtc.md](rtc.md)).

**The watchdog's clock is not chosen at all**: the WDT takes OSCULP32K's
1.024 kHz output, always, internally requested (21.6.6). So trimming
OSCULP32K moves every watchdog timeout with it.

## Types and verbs

**`RtcClock`** - the six RTCSEL codes: `ulp_1k`, `ulp_32k`, `osc_1k`,
`osc_32k`, `xosc_1k`, `xosc_32k`.

**`Osc32kctrl`** - the block: `status` and the decoded `osc32k_ready`,
`xosc32k_ready`, `clock_failing` (STATUS.CLKFAIL), `clock_switched`
(STATUS.CLKSW); `flags`/`armed`/`clear_flags`/`arm`/`disarm`/`isr`; and
`rtc_clock()` both ways. Note the interrupt line is shared - IRQ 0
carries MCLK, OSCCTRL, OSC32KCTRL, PAC and SUPC together - so a handler
must ask each block in turn and `isr()` answers only for this one.

**`Osculp32k`** - `calib()` both ways (five bits), `locked()`, `lock()`.
Nothing to enable.

**`Osc32kConfig`** / **`Osc32k`** - `calib` (seven bits),
`enable_32k`/`enable_1k`, `startup`, `run_standby`, `on_demand`.
`factory_calib()` fetches the production trim; `config_valid()` refuses a
field overflow and the both-outputs-off case; `init()` configures, starts
and waits for ready; `retrim()` changes the trim of a running oscillator
and waits for the commit; `stop()`, `lock()`, and the readbacks `reg`,
`enabled`, `locked`, `ready`, `calib`.

**`Xosc32kConfig`** / **`Xosc32k`** - the same shape plus `crystal`
(XTALEN: a crystal, or an external clock on XIN32 alone), and the failure
detector: `failure_detector(on, prescale)`, `switch_back()` (CFDCTRL.
SWBACK). Its `init()` has a generous default bound because a crystal
takes hundreds of milliseconds; a false return means the crystal is not
oscillating, which on a board without one is the correct answer rather
than a fault.

## How to use it

**Start OSC32K properly**, which means with its production trim:

```cpp
Osc32k::init(Osc32kConfig{
    .calib = Osc32k::factory_calib(),   // 21.5.9 - not optional
    .enable_32k = true,                 // or nothing can reach it
});
Gclk<5>::configure(GclkConfig{.source = GclkSource::osc32k});
```

**Give the RTC a clock**, before the RTC is enabled:

```cpp
Osc32kctrl::rtc_clock(RtcClock::ulp_1k);
```

**Stop an oscillator safely** - move whatever points at it first:

```cpp
Gclk<5>::configure(GclkConfig{.source = GclkSource::osculp32k});  // always running
Osc32k::stop();
```

## Bench findings

From `test_samc_osc32k` (3 letters, 31 verdicts and one skip), measured with
`samc21/freqm.hpp` against OSC48M. Nothing to wire.

**THE SCALE, first.** Every absolute frequency below is a ratio against
OSC48M multiplied by a NOMINAL 48 MHz - and OSC48M, weighed against the
crystal, is about **5100 ppm SLOW on this die** with a +-5% calibration
spec and a thermal wander of its own ([clock.md](clock.md)). So these
numbers overread by about half a per cent, they move a little between
power-ons, and the suite judges each trimmed oscillator against its
table's 25 C band (OSC32K 29.491..36.044 kHz, table 45-54; OSCULP32K
30.801..34.730 kHz, table 45-56) widened by the reference's own 5 %
(table 45-57). The per-step and percent-class findings below
are unaffected; the crystal-scale values live in
[clock.md](clock.md).

- **The production trim is worth 44%.** OSC32K started with CALIB at
  zero - what a caller who never read 21.5.9 gets - measures
  **47312 Hz** against a nominal 32768. Retrimmed with the production
  value (65 on this die) it measures **32995 Hz**, six per mille off.
  The chapter's insistence is not decoration.
- **OSCULP32K's trim is a coarse knob**: the factory value (14 on this
  die) gives 32979 Hz, and moving it by 8 steps drops the oscillator to
  25801 Hz - about 900 Hz per step. Since the watchdog runs on this
  oscillator, a program that trims it moves every timeout.
- **The two internal RCs are indistinguishable at one operating point.**
  Trimmed, they land within a couple of per mille of each other and of
  nominal - around 32960..33010 Hz for both - and which of them is
  nearer flips between runs. 21.6.5's ordering ("OSCULP32K should be
  preferred whenever power requirements are prevalent over frequency
  stability and accuracy") is about stability across conditions, and a
  single measurement at room temperature cannot see it, so no verdict
  here asserts the ordering. The OSCULP32K figures are consistent with
  the measurements in [freqm.md](freqm.md) and [reset.md](reset.md) -
  all of which share the OSC48M scale rather than witnessing it
  independently.
- **XOSC32K, on a board that carries the crystal.** The 32.768 kHz
  crystal is optional on the board design; the bench board does not fit
  it and its page forbids enabling XOSC32K
  ([samc21j.md](../boards/samc21j.md)), so letter a of
  `test_samc_osc32k` starts it only where a constant in the suite says
  the crystal is there, and skips otherwise. On a board WITH one, the
  flag rises inside the bound with `startup` 0, a generator takes the
  crystal, and the meter weighs it at 32545..32553 Hz on OSC48M's
  scale - a scale that is itself some seven per mille off on that die,
  which puts the crystal within OSC48M's own error of nominal and says
  no more: a per-cent ruler tells a 32 kHz resonance from an inverter
  ringing on its load capacitors, it does not grade a crystal that is
  good to tens of ppm (the 24 MHz crystal is the ruler for that,
  [rtc.md](rtc.md)'s instrument). After the disable the READY FLAG
  STANDS FOR A WHILE - a few tens of microseconds, the order of one
  32 kHz period - and then falls; a verdict taken at the store reads it
  still set.
- **A generator cannot be moved off a stopped source** (16.6.2.6):
  stopping OSC32K while generator 5 still points at it leaves that
  generator unroutable and every later measurement empty. The rule is
  to point the generator at something running first.

## Not covered yet

Driver gaps (not built):

- **The CFD's event output** (EVCTRL.CFDEO): the failure detector can
  raise an interrupt and not an event, because nothing here consumes
  one - the generator code is not even published; born with its first
  user (the EVSYS fabric itself is [evsys.md](evsys.md)'s).
- **A ClockUser relationship.** These oscillators feed generators, and
  nothing here tells a driver its clock moved: this target has no
  dynamic clock, a position [clock.md](clock.md) states, and the question
  reopens with its first consumer.

Implemented but not bench-verified:

- **XOSC32K's start on a board with no crystal**: a false return from
  the bounded wait rather than a hang. The bench board forbids enabling
  XOSC32K, so letter a skips there; a board with PA00/PA01 free and no
  crystal would measure it.
- **XOSC32K beyond its start and its frequency**: the startup codes
  other than 0 (the crystal is only ever started with no masking), the
  external-clock mode (XTALEN clear - it needs a clock source on
  XIN32, which no board here drives: the bench board fits no 32 kHz
  crystal and forbids enabling XOSC32K, the board that measured one has
  its crystal there), the failure detector and
  `switch_back()` (a crystal failure has to be induced: clearing XTALEN
  under a running detector, the way [clock.md](clock.md) induces one
  on the 24 MHz block, is the candidate, not tried here), `enable_1k`,
  and the crystal's
  ACCURACY - measured only on OSC48M's per-cent scale, where the 24 MHz
  crystal would give it in ppm.
- `on_demand` on either internal oscillator: set and read back, never
  observed to gate anything. (`run_standby` on OSC32K is observed
  across a standby, both ways - [clock.md](clock.md) records what a
  peripheral's request does with and without it.)
- `lock()` on any of the three: writing it would freeze the
  configuration until someone unplugged the board, so no test sets it.
