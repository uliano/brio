# The clock model

This page decides how a program and its drivers know the rate the
chip runs at: the clock is a type the application names once, its
rate is the one truth every divisor and delay is derived from, and a
rate change at run time asks every clocked driver whether it may move,
waits for none of them, and tells each one the rate the hardware
reached. It is written for an embedded programmer used to an
`F_CPU` macro and a vendor's clock configuration tool, and says what
replaces each. The shape of a given tree (which oscillators, which
prescalers or PLL parameters, which rates are reachable) is that
target's business, documented in that target's folder.

The smallest use: `using SysClock = brio::Clock<ClockSource::crystal,
24'000'000>;` (the AVR spelling; each family's `clock.hpp` has its
own parameters), `SysClock::init()` first thing in `main()`, and the
tag object `constexpr SysClock clock;` passed to every driver that
needs the rate. The prerequisite that decides correctness: **no
`F_CPU`-style macro exists in the build**, so a vendor header that
needs one stops compiling on purpose, and a driver initialized with a
dynamic clock must be in that clock's list of users or the build
stops.

Contracts and helpers: `util/clock.hpp` (pure, no hardware). The AVR
DA/DB/EA realization: `avrxt/clock.hpp` (`Clock`, `DynamicClock` over
the CLKCTRL resources, [the AVR clock controller page](../avrxt/clkctrl.md))
and `avrxt/delay.hpp` (`delay_us`).

## One truth for the rate

The rate at which the CPU and its peripherals run has exactly one
authoritative source: the clock type the application names. Not a
build macro, and not a number repeated in a driver. Drivers ask the
clock:

- `clock_hz(clock)`: the current rate. A `constexpr` for a static
  clock, so divisors fold at compile time, and a value for a dynamic
  one. Drivers write the same line either way.
- `Clock::init()` first thing in `main()`: brings the tree up and
  reports whether the requested source is running.

The clock is a monostate type (a class with no instances and only
static members), and the application also declares an empty tag
object (`constexpr SysClock clock;`) to pass where a driver needs the
rate (`Serial::init(clock, baud)`, `delay_us(clock, 10)`), the same
idiom as `print(serial, ...)`.

## Two regimes, one shape

- **Static.** `is_static == true`, `hz` a compile-time constant. The
  common case: the tree is configured once and never moves. Divisors
  fold; a wrong assumption is a compile error.
- **Dynamic.** `is_static == false`, `hz()` a value; `init()` starts it
  at its boot rate and `init<hz>()` or `init(hz)` at another rate of its
  set (starting at a rate is not a change: nobody is asked or told; the
  rate a frequency names where two share it, [below](#a-rate-named-by-its-frequency)).
  It has no public switch: during `run()` a rate changes through the
  power manager's clock round alone (`RateRequested`,
  [power.md](power.md#the-clock-round)), whose keyed switch answers a
  `RateChange`: `done`, `busy` (a user had work in flight and nothing
  moved), `refused` (not a rate of the set, or a user cannot follow it)
  or `failed` (the hardware did not reach the rate). The application
  speaks hertz; which prescaler or PLL setting produces them is the
  target's detail, never the caller's. A dynamic clock's rate is
  nevertheless one of a discrete set the type knows in full (the boot
  rate over the target's prescalers), and the type says so:
  `rate_count`, `rate_hz(i)` and the run-time `rate_index()` expose the
  set and the current position in it. That is what lets rate-derived
  arithmetic be expanded per rate at compile time and selected by an
  index byte at run time (the target's `delay_us` dispatches this way
  and never divides at wait time) instead of being recomputed from
  `hz()` as a value. A dynamic clock whose rate can move under a wait
  in progress (the STM32F4's, the STM32G0's, the STM32G4's, the
  STM32H5's and the three QingKe families') also
  counts every write of its rate record and answers the count with
  `rate_changes()`. A wait reads it to see that the rate moved.

The two are sibling types with the same driver-facing surface: a
driver written for `init(clock)` and `clock_hz(clock)` serves both,
and adds three functions, `serves(hz)`, `prepare(hz)` and `commit(hz)`,
to serve the dynamic one (below).

### Realizations

Common to all: `Clock<ClockSource::internal, hz>` and
`Clock<ClockSource::crystal, hz>` spelled identically, `Clock::hz` as
the one rate truth, `clock_hz(clock)` and the `ClockUser` contract
(`util/clock.hpp`), and `delay_us(clock, us)` reading its budget from
it. What differs is the shape of the dynamic regime, which is where
each family's own clock tree shows through, and the sources beyond
the two every part has.

| stratum | realization | beyond the contract |
|---|---|---|
| avrxt | `Clock<src, hz, div, oschf_hz>` and `DynamicClock<Boot, Users...>` (`avrxt/clock.hpp`) | the dynamic set is the boot rate over the twelve main prescalers; its one switch, the power manager's clock round, asks the users, switches, then tells them; the clock failure detector's fall (OSCHF at its reset rate, the prescaler read back) is the `failed` situation on the DB and the EA, the fixed clock's answer a clock fault; `ClockSource` adds `external`, `osc32k`, `xosc32k`; on the AVR EA OSCHF runs at the rate its OSCCFG fuse chose, so that rate is a claim in the type (`oschf_hz`, the fallback's rate under a crystal), checked against the fuse at boot, and the clock owns MCLKTIMEBASE; the EA has no PLL and its dynamic set boots at the source's rate; `delay_us` returns nothing, having no cap |
| samc21 | `Clock<src, hz>` alone (`samc21/clock.hpp`) | no dynamic clock, by position: every peripheral has a generic clock channel of its own, so "one rate for everything" is not this family's shape (below); `Clock` builds `internal` alone today, the crystal and the DPLL being resources the program runs the CPU from by hand; `ClockSource` adds `dpll` |
| stm32g0 | `Clock<src, hz, regime>` and `DynamicClock<Rates<R0, R1, ...>, Users...>` (`stm32g0/clock.hpp`) | a rate is a tuple (root, VCORE range, regulator) and the dynamic set an explicit pack of such tuples, R0 the boot rate; `PowerRegime` sequences table 13's latency and the range around a switch; `restore()` after a Stop; `ClockSource` adds `pll`, `lsi`, `lse` (the 32 kHz roots under ST's names) |
| stm32f4 | `Clock<src, hz, hse_hz, hse_mode>` and `DynamicClock<Rates<R0, R1, ...>, Users...>` (`stm32f4/clock.hpp`) | the STM32G0's model with the APB prescalers unpinned: `pclk1_hz`/`pclk2_hz` beside `hz` (45 and 90 MHz at 180) and `apb_hz(clock, bus)` for a peripheral's own rate, `clock_hz` still HCLK; the sources spell the root (`hsi`, `hse`, `pll_hsi`, `pll_hse` with the HSE's rate and mode); a rate is a tuple of five (root, regulator scale, over-drive, flash latency, both APB prescalers) and the frequency ladders are keyed on the part class in the device tables, a rate refused where no manual was read; the dynamic switch is not direction-aware because it cannot be: neither the PLL nor the scale nor the over-drive bits may be written while the PLL is SYSCLK, so every switch parks on the HSI and everything after the park is a rise; `restore()` after a Stop re-runs the rate in force telling no user; the HSE's clock security system's fall to the HSI is the `failed` situation, the pack naming the HSI rate |
| stm32h5 | `Clock<src, hz, hse_hz, hse_mode, plls>` and `DynamicClock<Rates<R0, R1, ...>, Users...>` (`stm32h5/clock.hpp`) | the STM32F4's model (a rate a tuple, every switch parking on the HSI) with the kernel PLLs held still: PLL2 and PLL3 run through every switch, so the pack's rates share them, the HSI's divider and PLL1's root, and the switch is a sequence of its own, not a rate's `init()`; the STM32F4's spelling of the sources plus the CSI's two (`csi`, `pll_csi`); every bus at HCLK; the kernel clocks of the PLLs' other outputs named in the type too (`plls`), so the one-truth rule covers them; `restore()` after a Stop; the HSE's clock security system's fall to the HSI is the `failed` situation, a fixed clock's answer a clock fault. Detail: [The STM32H5 realization in detail](#the-stm32h5-realization-in-detail) |
| stm32g4 | `Clock<src, hz, regime, hse_hz, hse_mode>` and `DynamicClock<Rates<R0, R1, ...>, Users...>` (`stm32g4/clock.hpp`) | the STM32F4's model (a rate a tuple, every switch parking on the HSI16) with one PLL that feeds SYSCLK alone, so the switch IS each rate's own sequence, private to the fixed `Clock` and reached by the `DynamicClock` and `init()`; the tuple is (root, core voltage range - range 1 boost, range 1 normal or range 2, named by the program below 150 MHz - flash latency), every bus at HCLK; the AHB at /2 held 1 us on 7.2.7's rule and on the range's own; the latency never under the HSI16's in its range, so a Stop's wake and the crystal's fall land on a latency that serves them; the HSI16 never turned off by a switch; `restore()` after a Stop; the HSE's clock security system's fall to the HSI16 is the `failed` situation, a fixed clock's answer a clock fault ([the STM32G4 clock page](../stm32g4/clock.md)) |
| ch32v00x | `Clock<src, hz>` and `DynamicClock<Boot, Users...>` (`ch32v00x/clock.hpp`) | the AVR's shape, the simplest of all: one root (the HSI, a crystal or an external clock of 4 to 25 MHz, or `ClockSource::pll`, a fixed doubler of either) and one divider, HPRE, so the dynamic set is the boot rate over the divider's ladder; its one switch, the power manager's clock round, asks the users, moves the divider, then tells them, the flash wait states raised before a rise and lowered after a fall; `restore()` puts the rate back after a Standby, from which the core wakes on the HSI; `lsi` is named and refused; the HSE's clock security system's fall to the HSI is the `failed` situation; `delay_us` on the STK counter, refused at a tick period or more |
| ch32vx03 | `Clock<src, hz, xtal_hz>` and `DynamicClock<Rates<R0, R1, ...>, Users...>` (`ch32vx03/clock.hpp`) | the STM32F4's model (a rate a tuple, every switch parking on the HSI) for the family's own reason: the PLL's fields take a write only with the PLL off and the PLL will not stop while it is SYSCLK; the peripheral prescalers are pinned by a cap (PB1 halved above 72 MHz), the tuple carries the USB and ADC dividers, `restore()` puts the tree back after a wake, and `delay_us` is refused at a tick period or more. Detail: [The CH32V203 and CH32V303 realization in detail](#the-ch32v203-and-ch32v303-realization-in-detail) |
| ch32x035 | `Clock<internal, hz>` and `DynamicClock<Boot, Users...>` (`ch32x035/clock.hpp`) | the CH32V00x's shape with less under it: one root, the 48 MHz HSI (no PLL, no crystal oscillator, no clock switch), and one divider, HPRE, sixteen codes from /1 to /256 and /6 out of reset; its one switch, the power manager's clock round, asks the users, moves the divider, then tells them, the flash wait states raised before a rise and lowered after a fall; no bus prescaler at all, so `pclk_hz` is `hz` for every block; `restore()` writes the current divider again, which no sleep of this part needs; `delay_us` on the STK counter, refused at a tick period or more ([the CH32X035 clock page](../ch32x035/clock.md)) |
| rp2040 | `Clock<src, hz, crystal_hz, peri>` alone (`rp2040/clock.hpp`) | no dynamic clock yet, and a tree of a shape none of the others has: not one root feeding prescaled buses but a generator per clock domain, each with its own mux and its own fractional divider, so clk_sys, clk_peri, clk_adc, clk_usb and clk_rtc are five independent rates and there is no bus prescaler at all. The task therefore states two numbers, `hz` for clk_sys and `pclk_hz` for clk_peri, and the fourth template parameter picks which of them clk_peri follows: clk_sys undivided by default, or the crystal, under which the serial ports keep their rate through every change of clk_sys, which is the shape a dynamic clock would be built on here; `ClockSource` is `crystal` and `pll` only (the ring oscillator has no exact rate to be a truth, and `internal` is not declared), the PLL ratio searched exactly at compile time from the crystal; `delay_us` is `cortexm/delay.hpp`'s on clk_sys |
| rp2350 | `Clock<src, hz, crystal_hz, peri>` alone (`rp2350/clock.hpp`) | the RP2040's model with this chip's tree: a generator per domain again, with a fourth root under clk_ref (a low-power oscillator in the always-on domain), one generator more, no clk_rtc at all, and dividers of 16.16 where the RP2040's were 24.8, so the task states three numbers, `hz` for clk_sys, `pclk_hz` for clk_peri and `ref_hz` for clk_ref, that last one being what the tick generators divide; the tick generators are a block of their own here, one per consumer, and what they hand out is the microsecond the timers, the watchdog and the RISC-V platform timer all count, which is why `delay_us` is not `cortexm/delay.hpp`'s on this family but a wait on that counter, one implementation for both instruction sets, immune to a clk_sys switch under it, one microsecond of resolution as the price; two CTRL registers of this tree are passwords, where a masked write is a refused write |
| host | none | the host tests run on the virtual clock of `HostPlatform`; nothing there has a rate |

`delay_us` is one name with one difference of contract: on every
target but the AVR it is capped below one kernel tick and refuses (a
`bool`, nothing spent) a wait that long, a tick or more being
`TimeEvent` territory, where the AVR's has no cap and returns nothing
(`avrxt/delay.hpp`; `cortexm/delay.hpp` for the Cortex-M families
that ride SysTick's counter; `qingke/delay.hpp` for the three QingKe
families, on their STK;
`rp2350/delay.hpp` on a timer that is neither core's, because that
chip's two architectures do not share one).

#### The CH32V203 and CH32V303 realization in detail

The STM32F4's model: a rate is a tuple and every switch parks on the
HSI, here for the family's own reason (PLLMUL, PLLSRC and PLLXTPRE take
a write only with the PLL off, and the PLL will not stop while it is
SYSCLK), so the static task's `init()` is the dynamic switch and one
order serves both directions; the peripheral prescalers are pinned by a
cap rather than a ladder, `pclk1_hz`/`pclk2_hz` beside `hz` (PB1 halved
above 72 MHz, PB2 never) with `pclk1_hz_at(hclk)` the arithmetic a
user told the new rate derives its own bus rate from, and
`timclk1_hz`/`timclk2_hz` for the doubling a divided bus gives its
timers; the tuple carries two members the F4's has not, the USB divider
(48 MHz or nothing) and the ADC's, the one that can be out of
specification at a legal rate; `ClockSource` adds `pll` and `external`,
and the PLL's input divider, its input and output ranges and the USB
prescaler's fourth code are device-class facts read from the part table,
not constants of the file; `restore()` after a wake that dropped the
tree to the HSI; `delay_us` on the STK counter, refused at a tick period
or more; the CH32V303 (CH32V30x_D8) has the CH32V203C8's tree (PLLXTPRE
by one or two, USBPRE's three codes, the same PLL ranges), so its parts
state those facts with the same values, and the ADC clock's 75 % duty
its class adds is a function that asks the die (`Rcc::adc_duty_75()`), a
lot's bit.

#### The STM32H5 realization in detail

Every bus runs at HCLK, all four prescalers kept at 1 because the AHB and
APB domains are rated to the core's 250 MHz, so `apb_hz(clock, bus)`
answers `hz`. The PLLs' other outputs are rates the type states too:
`plls`, a `PllOutputs`, names PLL1's Q and R and PLL2's and PLL3's P, Q and
R in hertz, each PLL's ratio is searched at compile time, and a driver's
kernel-clock choice is checked against the rate the type states. `init()`
parks on the HSI first and so works from any state the tree is in; it
turns off the oscillators the type does not use and asks for every driver
to be set up again. `restore()` puts the same type's tree back after a
Stop and asks nothing of the drivers whose kernel clock it brings back.
The `DynamicClock` boots through its first rate's `init()` and switches by
a sequence of its own that never stops PLL2 and PLL3: a peripheral on a
kernel PLL keeps its clock through every switch, and the pack is held at
compile time to what makes that true - one HSI divider, one PLL2 and PLL3
setting, no rate on PLL1's Q or R, one root for PLL1 while a kernel PLL
runs, one HSE. A kernel PLL found stopped (after a crystal's failure, or
stopped by the program) is started again by the next switch, and by the
next `restore()` unless the crystal that fed it is known dead. A rate
whose source is not the HSI keeps the wait states the HSI needs, so that a
Stop's wake or the security system's fall, which put the core on the HSI
with the latency as it was, never fetch too fast.
The regulator is at VOS3 up to 100 MHz and at VOS0 above, never at VOS1 or
VOS2 (ES0565 2.2.18's workaround taken on every silicon revision) unless
the rate is a `FourScaleClock`, refused at run time on the revisions the
erratum names, and the
change of scale runs from SRAM with interrupts masked (35 us measured at
64 MHz). `init()` also enables the instruction cache unless
`IcacheMode::off` is passed, after an MPU region has made the flash's
read-only and OTP area non-cacheable, since a cached CPU read there is a
bus fault (measured). The page of the silicon's facts is
[the STM32H5 clock page](../stm32h5/clock.md).

## A rate named by its frequency

A dynamic clock whose set is an explicit pack (the STM32F4, the STM32G0,
the STM32G4, the STM32H5, the CH32V203 and CH32V303) may hold two rates at one frequency: 48 MHz
from a PLL on the internal RC oscillator and 48 MHz from a PLL on the
board's crystal are different tuples, with different accuracy, start-up
and behaviour across a Stop. A program that asks for a rate by its
frequency - `init(hz)`, a clock round's `RateRequested{hz, reply}`
([power.md](power.md#the-clock-round)) - is then answered by one rule,
`util/clock.hpp`'s `rate_named_by_hz()`, which every such clock's
`index_of(hz)` applies:

- one rate at that frequency: that rate;
- **the crystal is the default**: where the twins are one rate fed by the
  crystal or an external clock (bare, or through a PLL) and the others by
  an internal RC oscillator, the frequency names the crystal's rate. A
  board that fits a crystal fits it to be used, and a rate on it is the
  accurate one;
- twins fed alike (two from the crystal, or two from an RC oscillator,
  such as 16 MHz in two voltage ranges on the STM32G0): the frequency
  names no rate, and the request by frequency does not compile - the
  power manager takes the request by index alone, and posting the
  frequency's form stops the build with a message that names the remedy
  (`util/power.hpp`'s `post()` for that case). A run-time `init(hz)`
  answers false there, and `init<hz>()` does not compile.

The RC twin of a crystal's rate, and either of two twins fed alike, is
named exactly by its index, `RateIndexRequested{SysClock::index_of<Rate>(),
reply}`, `index_of<Rate>()` reading the index from the rate's type. The
RC rate has real uses the default does not take away: it is running
already when a Stop ends (the STM32F4 and the CH32 wake on the HSI), so a
program that wakes, works briefly and stops again avoids the crystal's
start-up and the PLL's lock each time; and at a low rate, where an
oscillator's own current is a large share of the chip's, a program may
choose the RC's draw over the crystal's accuracy (the data sheet's
figures decide, part by part). Where every
rate of the pack is at a frequency of its own, the request by index is not
taken either (the frequency says everything), and a clock whose set is a
prescaler ladder over one root (the AVR, the CH32V00x, the CH32X035) names
its equal rungs one divider, so its frequency always names a rate.

**The one stated exception is the STM32H5's USB clock**: there the
48 MHz the USB device needs comes by default from the HSI48, the internal
RC oscillator trimmed against the host's frames by the clock recovery
system, and a PLL on the crystal is chosen by name - the RC is the default
there because it needs no crystal and no PLL output, and both paths were
clean on the bench ([the STM32H5 USB page](../stm32h5/usb.md)). It concerns
a peripheral's kernel clock, not a rate of a dynamic clock's pack, and no
other family's USB is concerned.

## A rate change asks, then tells

When a dynamic clock switches, every driver that derived something from
the old rate must adopt the new one, and none may be cut in the middle
of work timed by the old rate - a frame in a shift register, an I2C
tenure, a conversion. An event posted to an active object would be
served after the switch, too late, so the users are not told through
queues; and a driver that waited for its own hardware inside the switch
would hold a cooperative kernel still for as long as its work takes.
So a switch asks first, waits for nobody, and tells after:

- the users of a dynamic clock are a compile-time list of types in the
  clock's template arguments (`DynamicClock<Boot, Serial, Twi0>`),
  exactly like the active-object list of `Tenuto` or a
  `Subscribers<...>` list;
- each user satisfies the `ClockUser` concept (`util/clock.hpp`), three
  static members checked where the list is written: `serves(hz)`, a
  constant expression saying whether the driver can follow a clock at
  `hz` at all (a counter's width, a converter's floor); `prepare(hz)`,
  which answers `ready`, `busy` or `cannot` from the state the driver
  already keeps and waits for nothing, not even the frame in a shift
  register; and `commit(hz)`, which loads the dividers for the rate the
  clock has reached and waits for nothing either (the one exception is
  a wait the silicon forces on the divider's write, such as the
  STM32G0 converter's disable and enable around CKMODE, bounded and a
  few microseconds);
- the clock's switch - the keyed `set(RateKey, hz)` the manager makes,
  over the clock's private prepare, commit and abandon - asks every
  user, all of them (a later `cannot` is never hidden by an earlier
  `busy`), switches only when all are ready, runs the hardware's
  sequence and then calls every user's `commit()` in list order, at the
  rate the silicon reached. The fold over the pack unrolls into direct
  calls, no table, no RAM beyond the clock's one byte of prepared rate;
- a clock whose set is an explicit pack (the STM32G0, the STM32F4, the
  STM32G4, the STM32H5, the CH32V203 and CH32V303) checks every user's `serves()` against every
  rate of the pack at compile time; one whose set is implied by a
  prescaler ladder (the AVR, the CH32V00x, the CH32X035) checks it for
  the rate an `init<hz>()` names and answers `cannot` at its switch for
  the others, so a user that cannot serve the slowest rungs refuses
  those rungs and not the type;
- a failed switch (an oscillator that did not start, a PLL that did not
  lock) goes back to the rate it left, tells nobody but the kernel tick,
  and answers `failed`; where the rate left does not come back either,
  the clock lands on the internal oscillator's rate the pack names -
  undivided on the STM32F4, STM32G0 and STM32G4 (16 MHz), the HSI at the
  pack's HSIDIV on the STM32H5 - and tells every user that rate, the one
  the silicon is at. On the STM32F4,
  STM32G0, STM32G4 and STM32H5 the pack must name that rate (the build
  refuses a pack without it: the STM32G4's wherever its type is used,
  the others' at the switch, `commit()`), so the index
  the clock keeps names it too. On the CH32V203 and the CH32V303 the
  landing is the pack's fastest rate on the HSI, 8 MHz or a divided one,
  and the switch does not compile without one unless every rate of the pack
  is on the HSI;
- the reverse check: a driver initialized with a dynamic clock asserts
  `clock_follows<Clock, Driver>()` in its `init(clock)`. It must be
  among that clock's users, or the build stops with a message naming
  it. A forgotten user cannot silently keep the old rate. A driver that
  cannot follow a round refuses a dynamic clock instead, with a
  `static_assert(Clock::is_static, ...)` whose message says why; the
  clock lint prints the drivers that do neither ("The clock lint",
  below).

The kernel tick where it rides the core clock is held across the switch:
the clock calls its `hold()` before the hardware moves and its
`commit()` restarts the count, so no tick runs at the new rate on the
old reload and the switch's own time is lost to kernel time - late,
never early.

What each kind of user answers: a UART is busy while a byte is in its
ring, its FIFO or its shift register (`tx_idle()` false) and cannot
follow a rate no divisor makes its baud at (its `serves()` stays true:
the baud is a run-time value, so the check is `prepare()`'s and, after a
failure, `fail_over()`'s); a bus host (SPI, I2C) is
busy while a transfer is in flight on its engine, a polled host being
always ready - its `prepare()` does not see a request running in the
loop, which is why an active object that calls a polled host itself must be
named a voter of the round under the preemptive kernel
([spi-bus.md](spi-bus.md), "Transaction economics") - and an SPI host cannot follow
a rate at which no division of its bus honours the ceiling it was given;
an I2C target is ready whenever its timing takes a write with the block
enabled, and busy while its bus is or an event it raised is unread where
the write needs the block disabled ("The I2C target", below); a converter is busy while a
conversion runs, and a stream is its owner's to stop first; the kernel
tick where it rides the core clock is always ready and restarts its
period at the commit, losing the phase of the tick in progress, late and
never early; a timer keeps its period in ticks, so on the families
whose timers refuse a dynamic clock it is not a user at all.

The drain is the program's. `busy` is an answer, not a wait: a program
that has just printed a line and wants the clock moved lets the line
out first - the console's transmit edge, then its tail
([serial.md](serial.md), "A baud change never waits") - and asks
again. Bench code does it through `util/test_wait.hpp`'s
`drained_switch()`.

### One solver, three callers

Every value a user derives from the rate - a divisor, a timing
register, the division an SPI host clamps its requests to, a cycle
count a wait keeps, a rate a getter answers - comes from ONE pure
function of the rate and of the figures `init()` was given: `constexpr`,
touching no register and no static, answering a value or "none at this
rate" (`i2c_timing_for()`, `spi_rate_for()`, a UART's divisor
arithmetic and the like, each family's own). It has three callers and
no fourth route: `init()` calls it with `clock_hz(clock)` and refuses
on none; `prepare(hz)` calls it with the rate asked and answers
`cannot` on none; `commit(hz)` calls it with the rate reached and
writes what it answers. A value two of the three derived by two routes
would disagree the day one route changes - which is how a commit that
restates a divisor and leaves the cached rate beside it stale comes to
be written. What `commit()` must remember that no register holds and
`init()` does not keep (a row asked for, a bus chosen) is stored by
`init()` under `if constexpr (!Clock::is_static)`, so a fixed image
stores nothing more.

The rule costs a fixed program nothing, and is kept that way on
purpose. Under a static clock nobody calls `serves()`, `prepare()`,
`commit()` or `fail_over()` (unless `init()` does), so they are not
compiled into its image. `init()` is not routed through `commit()` to
share code: through `init()` the rate is a constant and the solver
folds; through `commit()` the run-time figures `init()` stored come back
as loads, and the division with them (measured on the AVR's UART: 80
bytes more and a 32-bit division). Where `init()` already reaches the
body `commit()` runs, that body stays `init()`'s, and what `commit()`
adds is a test in front of it.

### A rate the driver cannot make is refused before the switch

A user that says yes to a rate and then keeps its old figure in silence
is the defect this section rules out. Only the refusals the RATE decides
are meant - not a pad in use, a multiplexer the instance lacks, a
register that reads back wrong:

- where the rate alone decides (a fixed timing row, a converter's
  window, a field's legal range), `serves(hz)` answers it - at compile
  time for every rate of the pack where the clock's set is an explicit
  pack, and at the switch, as `cannot`, for a rung a user does not serve
  where the set is a prescaler ladder;
- where a figure given at run time decides (a baud, a period, a pulse
  width, an SPI host's ceiling, an I2C row and its filters, the kernel
  clock a program selected), `serves()` is true and `prepare(hz)`
  answers `cannot` from the solver;
- `busy` is for the moment and only for it: the power manager asks a
  busy user again and ends the round on a `cannot`
  ([power.md](power.md#the-clock-round));
- a user that is not running - never initialized, or released - answers
  `ready` and commits nothing, and its driver says which fact tells and
  what else can share that fact: a register of the instance more often
  than not (a UART's enable bit; an SPI host's bus gate and its host
  role; an I2C target's own addresses; the mode, clock and count a timer
  task wrote, which the AVR's timer tasks read back), which another
  driver of the same instance can hold too - so a clock lists one driver
  per instance, or each says how it tells the other apart;
- every user that can answer `cannot` has `fail_over(hz)`: false at
  such a rate and no register written, so `follow_failure()` answers
  `failed` rather than leave a stale figure unsaid. A user without it
  is told by `commit()` and follows by definition;
- `commit()` keeps a failure path, because three callers reach it with
  no `prepare()` before: an `init()` that calls it, the forced commit of
  a user without `fail_over()`, and the landing on the internal
  oscillator after a failed switch. At a rate it cannot make - there and
  in a `fail_over()` that answers false - its registers stay as they
  were, and every figure it caches that describes the hardware is
  recomputed so that it tells the truth at the new rate with the kept
  register (a bus rate, a wait's cycle count). ONE exception: the SPI
  host's ceiling. There the old division runs too fast once the bus has
  risen and "no ceiling" faster still, so the clamp becomes the SLOWEST
  division the bus has, and the host's `fail_over()` answers false over
  it: the clamp is never dropped.

### The I2C target

An I2C target is a user an outside party drives: its timing (the data
setup and hold a STM32 or CH32 target times from its kernel or bus
clock) follows the rate, but its traffic is the far host's and no vote
can stop it. What its round does depends on the register that holds the
rate-dependent field:

- WHERE THE FIELD TAKES A WRITE WITH THE BLOCK ENABLED (FREQ on the
  older generation, whose write the chapter conditions on its range
  alone), `prepare()` answers `ready` and reads nothing, and `commit()`
  writes that field alone and touches nothing else - control bits and
  flags stand as they were, and the commit cuts no tenure. The rest of the
  timing (CCR and TRISE there) is the controller's and a target does not
  read it;
- WHERE THE FIELD NEEDS THE BLOCK DISABLED (TIMINGR on the newer
  generation), the disable is the block's reset: it releases the lines,
  resets the state machine and clears the flags. So `prepare()` answers
  `busy` while the bus is busy or while any event the program has not
  read stands - an address match, a byte received, a STOP, the host's
  NACK, an error - since a commit over it would lose it; and `commit()`
  writes in the chapter's order - disable, read back, write, enable -
  putting back as found the standing control bits the disable clears
  and the program may have changed since `init()` (the one that refuses
  bytes, NACK on that generation, above all): a target told not to
  answer stays silent after a round. THE WINDOW: the
  outside party is not held between `prepare()` and `commit()`, and a
  START can land in the switch's own time, which on a family whose
  switch restarts a PLL includes that restart. `commit()` re-derives
  anyway and the disable cuts what is on the wire. What the far host
  sees of a cut tenure is not measured on any family; by the chapters, a
  target that stretches holds SCL from its address match until the
  cycle releases the lines, and one that does not stretch (NOSTRETCH)
  can acknowledge whole tenures inside the window and lose them at the
  cycle. Nothing counts either case, and quieting the far end around a
  round is the protocol's business; each driver's page states its
  window.

### The clock lint

`brio check` prints the clock lint (`cli/clock_lint.py`, whose help
states its heuristics) after its fixtures, over the stratum and the core
and IP strata it includes: every function template that takes a clock,
reads its rate and neither asserts `clock_follows` nor refuses a
dynamic clock. A REPORT, fatal nowhere: a function that reads the rate
at each call and keeps nothing (a bus-rate helper, a wait on the rate
index, a flash verb's refusal) is waived in its header by a comment the
lint reads - `// clock-lint: <reason>` above the template, or a
`// clock-lint-begin: <reason>` ... `// clock-lint-end` group - and the
lint prints every waiver with its reason, for a reader to check. The
proofs are the fixtures: a user's `<driver>_not_listed_by_the_dynamic_clock`
negative TU, a positive TU that lists it in a `DynamicClock` and
compiles its four verbs on every part, and a refusing driver's negative
TU passing it a dynamic clock.

The lint sees one shape, a rate read with neither guard; it does not see
a user that asserts `clock_follows` and then keeps a stale figure, or
says yes to a rate it cannot make. The rules of this section were read
user by user against the clock users of the AVR DA, DB and EA, the
STM32F4, the STM32G4, the STM32H5, and the CH32V203 and CH32V303; the other families with a
dynamic clock - the STM32G0, the CH32V00x and the CH32X035 - have not
been, and their I2C targets are among what the lint prints there. A
family with no dynamic clock type gets the lint's lines under a heading
that says so: none of them can meet a round yet.

### Three situations

A dynamic clock tells three situations apart with one byte of state
(`state()`, `util/clock.hpp`'s `ClockState`):

| situation | how the clock knows | the switch |
|---|---|---|
| `boot` | the reset value | the direct `set()` and `prepare()`: no other object exists to ask |
| `running` | `run_begins()`, which the kernel calls as `run()` begins where the program names the clock in its managed platform type (`Managed`, [power.md](power.md#the-commitment)) | the direct forms answer `refused` and `cannot`; the keyed `set(RateKey, hz)` is the one switch, made by the power manager in its clock round |
| `failed` | the security system's interrupt body, `failure_isr()` | none until `follow_failure()` has told every user |

**No free switch.** A dynamic clock has no public `set()`: program code
that calls one - from `main()` or from an active object's dispatch -
finds a private member and does not compile (a negative fixture per
family with a dynamic clock, each of the two). The switch it does
offer takes a `RateKey`, which only the power manager can make, whose
clock round asks every voter to finish what it has and hold, then
switches ([power.md](power.md#the-clock-round), "The clock round"): the
key's default constructor is private and its one friend,
`RateKeyIssuer` (`util/power.hpp`), makes one for `PowerManager` alone,
so a key made anywhere else does not compile either. Before the kernel
runs, the rate is the one `init()` or `init(hz)` started at. The rule
stops the accidental switch, not the deliberate one: a pointer to the
private member smuggled out by code written for the purpose is out of
its scope. Two checks stand behind it. At compile time, a platform that
declares a dynamic clock says its switch belongs to a manager, and the
kernel's `run()` over a pack that lacks one does not build
(`kernel/tenuto.hpp`). At run time, the clock's own unkeyed path
refuses once the state is `running`, and so does `init(hz)`, the
starting rate, once the kernel runs or the crystal has failed. A bench
letter switches the same way, through a round driven outside every
kernel (`util/test_rate.hpp`'s `RateRound`, which refuses inside a
dispatch: a program whose kernel runs posts to its own manager).

**A crystal's failure concerns every program, fixed or dynamic.** Where
the family has a security system (the clock failure detector on the AVR
DB and EA, the clock security system on the STM32F4, the STM32G4, the
STM32H5 and the CH32V203 and CH32V303), the silicon itself moves the core to the
internal oscillator when the crystal stops. A fixed `Clock`'s
`failure_isr<P>()` answers with a clock fault - `CrystalFaultPanic<P>`,
a panic by default, or a type of the program's own - because nothing in
a fixed program can follow a new rate. A `DynamicClock`'s
`failure_isr()` records the fall: the state `failed`, the rate in
force - read back from the silicon (the root in use, a PLL's factors,
the dividers), so a body that lands inside a switch records what the
silicon holds, and the switch, seeing the state, reads the record again
as it leaves the tree, restarts the tick it held at that rate, and
answers `failed` - and the kernel tick
reloaded at once where it rides the core clock (the users marked
`clock_tick`), so kernel time neither races nor crawls; it touches
nothing else, because the STM32F4's, the STM32G4's, the STM32H5's and
the CH32's failure arrives on the non-maskable interrupt, which can cut a register sequence inside a
masked section. `follow_failure()`, in main context, then makes the
tree consistent with the fallback (its prescalers and wait states) and
moves every user to the fallback's rate with no `prepare()`, the tick
included: each user's `fail_over(hz)` where it has one, its
`commit(hz)` otherwise. What was in flight is lost and said so: a bus
host's `fail_over()` claims a transfer it finds under the interrupt mask
(its state set idle, so a completion racing the claim ends nothing),
silences it outside the mask (its `recover()`) and owes the requester
the answer `clock_lost_status`, which it tells once through its
`clock_lost()` edge: where the program declares its clock, the power
manager runs `follow_failure()` in its next dispatch, rung at the
kernel's next turn once the failure body has counted the failure (the
body itself posts nothing: [power.md](power.md), "The forced commit"),
and tells every bus object it votes with, which reads its
engine's edge and answers the requester; elsewhere the program reads the
edge and posts the completion; a converter stops its conversion; a UART whose baud the
fallback cannot make answers false and is left as it was.
`follow_failure()` answers `done` when every user follows, `failed`
when one cannot, and `refused` when there was no failure. On a clock
whose set is a prescaler ladder (the AVR, the CH32V00x) the set is the
dead root's over the divider, not the silicon's: after the forced
commit `fallen()` holds and every switch is refused until an `init()`
whose root truly comes back, after which a round's switch tells the
users; an `init()` whose root stays dead keeps `fallen()`, and since no
switch can follow, it tells every user the rate the silicon runs after it, by
the forced commit's verbs.
The pack must name the fallback where the clock indexes its rates (the
HSI's rate on the STM32F4, the STM32H5 and the CH32, the HSI16's on the
STM32G4), checked where the
body is bound. From the body on, a `delay_us()` begun after it
dispatches on a rate index whose rate is never below the silicon's, so
it stays "at least" until the forced commit. A `delay_us()` the failure
cuts is the other case. On the STM32F4, the STM32G4, the STM32H5, the
CH32V203, the CH32V303 and the CH32V00x the
body counts its write of the record (`rate_changes()`), and the wait
starts again in full, counted at the rate the record's index names, which on
the QingKe families may be faster than the core's (the pages of the two core
strata, [Cortex-M](../cortexm/README.md) and
[QingKe](../qingke/README.md), each under "A wait when the
rate moves under it"). A bus driver's own waits on the STM32F4, the
STM32G0, the STM32H5 and the QingKe families (an SPI host's select setup,
an I2C host's `unstick()` half bit) are this watched wait, bound to the
clock by the driver's `init()` (`delay_bound()`, `cortexm/delay.hpp` and
`qingke/delay.hpp`) and never to a rate the driver stored; a driver that waits on a rate stored at its
last commit keeps that rate until `follow_failure()` tells it the
fallback's.
On the STM32H5 the silicon also stops the PLLs the crystal fed, the
kernel PLLs among them: a peripheral on one has no kernel clock after the
fall, `follow_failure()` answers `failed` when a kernel PLL of the pack is
left stopped (the crystal fed it) or a user cannot follow, and the next
round to a rate of the pack starts them again once the crystal does.
The STM32G0's stratum drives no HSE, so its clock has no `failed`
situation, and the CH32X035 has no crystal oscillator; the CH32V00x's
fixed and dynamic clocks both take the CSS's fall over an HSE boot.

**A failure inside a sequence that brings a rate up** - `init()`,
`init(hz)`, a round's switch, `restore()` - is ended by the sequence,
because it goes on after the interrupt returns. On the AVR DB and EA the
silicon selects the internal oscillator and leaves the crystal enabled, so
a start that has not selected it yet selects it again, and the crystal is
left enabled at the end too. On the STM32F4, the
STM32G4, the STM32H5, the CH32V203, the CH32V303 and the CH32V00x the silicon
stops the crystal, but a sequence that has not started it yet starts it
again, and a PLL that was locking is not left in the state the sequence
expects. Left alone, the core could end on the crystal's rate, or on a PLL
with no input, under a record that says it runs on the internal
oscillator: every delay and every divisor computed from `hz()` wrong, and
the tick with them. The contract is one for the four entries. The clock
ends on its internal oscillator with the crystal and the PLL it fed
stopped, `hz()` is the rate the core runs at, the tick rides it,
`state()` is `failed` and `follow_failure()` is owed. A start
answers false. A round answers `failed`, for a failure that lands while the
users are being told the rate as well: the question is asked again behind
them, since the tick among them can have been told the crystal's rate after
the failure told it the internal oscillator's. One that lands after the
call's last question, a few instructions before the return, leaves the answer
as it was: `state()` names it, as it names any later one. `restore()` answers true,
because the program can go on: false is kept for a root that does not come
back with no failure raised, which a sleep site turns into its clock fault.
A start called over a failure nobody has followed answers false, and a
`restore()` true; neither enters the dead root. On the CH32V00x `init()`
tries the root again there, and answers true when it came back; the AVR's
clock has no `restore()`. The security system fires
only once the crystal has been ready, so one that never starts is a bounded
wait that runs out, not a failure. Each family's clock page says
what its silicon does at each instant and how its sequence ends.

## What does not move, and what the caller owes

- **The kernel timebase does not move, where the target keeps it off
  the core clock.** Time events, `now()`, timeouts and the idle wake-up
  run from a timebase the CPU rate does not reach (the RTC's PIT on
  the AVR DA/DB, the LPTIM on the crystal of the STM32G0's tickless
  platform): a rate change is invisible to the kernel and to every
  active object's timing (measured: a 50-tick periodic timer through
  ten switches, none early). The SysTick ticker the Cortex-M families
  share rides the core clock instead and is a `ClockUser` that
  restarts its period at a switch, losing the phase of the tick in
  progress and the switch's own time - under a tick where the switch
  waits for no crystal, a crystal's start (milliseconds) where it does
  - late and never early, which is why a
  rescaling program on the STM32G0 is a tickless one; on the SAM C21,
  which has no dynamic clock, the question does not arise.
- **The caller picks the moment.** A driver's `prepare()` answers busy
  for the work its own engine holds, but a request waiting in a bus
  object's queue is that object's: a switch between two tenures
  changes the rate the next one runs at. While the kernel runs, the
  switch is the power manager's clock round: it asks every bus object to
  finish its tenure and hold, switches, and releases them
  ([power.md](power.md)). Before `run()` the caller is setup code, with
  nothing on the wire.
- **`delay_us` follows the clock.** The short-wait role ("at least N
  microseconds", for hardware setup times inside drivers, never for
  waiting in an active object) reads its cycle budget from
  `clock_hz(clock)`: folded for a static clock, computed for a dynamic
  one. How the wait is produced is per target (a cycle-calibrated loop
  where the core is deterministic, a hardware counter where it is
  not). Where a dynamic clock counts its rate's moves (`rate_changes()`),
  a wait that a move cuts starts again at the new rate. The move can be
  a crystal's failure, or a preempting dispatch's clock round under
  Rubato. The wait then lasts at least the time asked, and at most the
  part served before the move and the whole request again, plus each
  part's rounding and the moving context's own time: about twice the time
  asked where the new rate's count is the core's own. It is more where a
  crystal's fall leaves the wait's table at a faster rate than the core's:
  on the CH32V00x up to three times the time asked
  ([the QingKe stratum](../qingke/README.md#a-wait-when-the-rate-moves-under-it)
  has the bound of each family). A
  second move inside the same wait adds another request. Such a clock
  also answers `rate_settled()`, false while its record (the rate it
  believes the core runs) names a rate the core is not running: a switch
  from its first store to its return, and every wake of a Stop (on the
  CH32V00x, of a Standby) the sleep
  site armed until the system clock runs the record's source again (the
  mark stands from the site's `arm()` to its `disarm()`, so a second Stop
  under one arm is covered too; the STM32G4, which has no sleep site,
  keeps a simpler mark, [the Cortex-M stratum page](../cortexm/README.md)
  says how; the CH32X035's sleeps keep its rate and need none). A wait asked then is refused, false at once: a wait the
  function serves is never early, and these are the waits it does not
  serve.

## The other targets: the SAM C21's static clock, the STM32G0's tuple

**The SAM C21 has no dynamic clock.** Every peripheral there has a
generic clock channel of its own, so "one rate for everything" is an
AVR assumption and no program has asked to rescale; the question
reopens with its first genuine consumer, together with the users' list
([the SAM C21 clock page](../samc21/clock.md)).

**What one family measured, and what it does not settle.** A family
that can do both was made to choose between a fixed clock plus sleep
and clock adaptation on an event-logging load, in joules: without
voltage scaling the active current is `I0 + k * f` and a slower clock
costs more per cycle, so adaptation cannot win on compute and its one
asset is the wake it avoids; and the same experiment found that how
the program watches for its events is worth a factor of about 1.7,
more than any clock choice (a frugal watcher on a fixed clock beat the
adaptive program by 27 %). On a family without voltage scaling, that
is the argument for leaving the clock alone. The STM32G0 has a second
voltage range and a low-power regulator whose whole point is running
at 2 MHz cheaply, the one lever the AVR lacks, so there the question
is open, not answered.

**The STM32G0 has one, and its rate is a tuple.** The consumer that
opened it is a low-power-run program: SYSCLK at 2 MHz from HSISYS/8 on
the low-power regulator, the kernel clocks on HSI16 and the crystal,
the tickless timebase, waking on the RTC, the LPTIM or a pad and never
on a clock-requesting peripheral (ES0548 2.2.4: a divided HSISYS
cannot be woken from Stop by a USART or an I2C, measured). The shape,
as built ([the STM32G0 clock page](../stm32g0/clock.md)):

- **A rate is a tuple, not a divisor.** On the AVR a dynamic clock's
  rate is the boot rate over one prescaler and the discrete set is an
  array the type indexes. Here a rate is (the SYSCLK source and rate,
  the VCORE range, the regulator): 64 MHz on the PLL in Range 1;
  16 MHz on HSISYS in Range 2; 2 MHz on HSISYS/8 on the low-power
  regulator. The reachable rates come from two disjoint families
  (HSI16 over 2^k, and the exact M/N/R ratios of the PLL) with no
  single prescaler to index, so the discrete set is an explicit pack
  the program names, `DynamicClock<Rates<R0, R1, ...>, Users...>`,
  each member a static `Clock<source, hz, regime>` resolved at compile
  time to its HSIDIV or PLL setting, its flash latency (the Range 1
  and Range 2 columns both exist) and its regime, `R0` the boot rate;
  `rate_count`, `rate_hz(i)` and `rate_index()` keep this page's
  discrete-rate surface unchanged, and `delay_us` dispatches by index
  as on the AVR (`delay_rates`, a table built at compile time over
  that surface).
- **The switch is direction-aware and interleaves two ladders the AVR
  has not got.** The users are asked before the switch and told after
  it in both directions (this page's contract), and the target's own
  steps sit between. Rising: low-power run left and REGLPF clear, the
  range up and VOSF clear, then the rate's own `apply()` (the wait
  states up, then the root). Falling: the rate's `apply()` (the root, the wait states down, the range down,
  and the low-power regulator last, because 4.3.2 wants the clock at
  or below 2 MHz before it). A static `Clock<>` in Range 2 or
  low-power run is that falling sequence on its own, so it stands
  alone as a boot clock and its `apply()` is exactly the body a switch
  runs, `init()` being `apply()` plus the one store a boot owns and a
  switch must not repeat, this family's flash prefetch default; a
  Range 1 rate refuses a core it finds in Range 2, because raising it
  is the orderer's step. Measured, every rung as the type claims and
  the CPU at the claimed rate on the crystal's scale; a switch costs
  48 us (64 to 16) to 384 us (2 MHz low-power run to 64: REGLPF, VOSF,
  the PLL lock).
- **The list of users is small by construction, and that is the G0's own
  gift.** The kernel-clock multiplexers (RCC_CCIPR) take a peripheral
  off SYSCLK: a USART or LPUART on HSI16 or the crystal, an LPTIM on
  the crystal, the ADC on HSI16, the RTC and the IWDG never on it at
  all, and on the tickless platform the kernel timebase is off it too.
  A low-power program's users are therefore few. The inventory as
  built: the `Uart` follows (a `ClockUser` that is busy while a byte is
  on its way out and reloads BRR at the commit, and folds to ready and
  an empty commit for a port on HSI16 or LSE, so a console left there
  never notices a switch); `BasicTicker` and
  `SysTickCounter` follow (a new reload; the ticker's period restarts
  and loses the phase of the tick in progress and the switch's own
  time, late and never early);
  the `Adc` follows in a PCLK mode (the next larger division when the
  configuration's own would put fADC over its ceiling, a pure function
  of configuration and rate, the AVR precedent; a no-op in the
  asynchronous mode); the timers refuse (every period, prescaler and
  capture is in PCLK cycles, and no `commit` can promise the same
  periods at the prescaler's granularity, so a rescaling program keeps
  its timers on what does not move, the LPTIM and the RTC); the FDCAN
  and the window watchdog take the bus rate as a number and keep it
  (the CAN's bit timing wants a fixed tq clock and its PLLQ/HSE roots
  are not built; the watchdog's timeout scales with PCLK and a
  rescaling program re-arms it). Where the AVR listed every clocked
  driver, the G0 lists the ones it chose not to move off SYSCLK.
- **A Stop is a rate change no user was told of.** The part comes
  out of Stop 0/1 on HSISYS with the PLL off, HSIDIV and LPR kept; the
  dynamic clock's `restore()` re-runs the current rate (`rate_index()`)
  telling no user (the users hold the divisors for exactly that rate)
  or finds it in force (every HSISYS rate; a 2 MHz low-power-run
  program wakes in low-power run, measured) and does nothing. The
  plain sleep site calls it at `disarm()`, which the manager reaches at
  the wake convention, after the active object the deadline was for
  has run, at 16 MHz with the PLL off; a program that wants its rate
  back before any active object runs calls `restore()` from the wake's
  own interrupt handler (legal there: it does nothing while a switch
  is in progress in thread mode). And HSISYS is never left divided
  behind a PLL rate: the divider a program climbed from is written
  back to 0 after every switch onto the PLL, or a Stop would land on
  2 MHz instead of 16 with ES0548 2.2.4's hazard along.
- **The four steps the design named as unbenched** (the HSIDIV write
  under a running core, the PLL's refusal while running, a wait-state
  decrease, and Range 2 with its own latency column) all ran on
  silicon in the dynamic clock's own suite, and behaved as the
  chapters say.

What the build enforces: a driver initialized with a dynamic clock is
among its users or does not compile (`clock_follows`); a rate outside
a pack's `init<hz>()` does not compile; a Range 2 rate above 16 MHz and
a low-power-run rate above 2 MHz do not compile; the timers and the
three USART personalities without a `commit` refuse a dynamic clock
at their `init`.

## Reference

| Entity | Header | Role |
|--------|--------|------|
| `ClockUser` (concept) | `util/clock.hpp` | what a dynamic clock's user must offer (`serves(hz)`, `prepare(hz)`, `commit(hz)`) |
| `ClockReady`, `RateChange`, `ClockState` | `util/clock.hpp` | a user's answer, a switch's answer, the clock's situation |
| `RateKey` | `util/clock.hpp` | the key of the switch while the clock is `running` |
| `CrystalFaultPanic<P>` | `util/clock.hpp` | a fixed clock's default answer to a crystal's failure |
| `users_serve`, `users_prepare`, `users_commit` | `util/clock.hpp` | the folds every family's clock calls over its users |
| `clock_hz(clock)` | `util/clock.hpp` | the rate of either kind of clock |
| `clock_follows<C, Driver>()` | `util/clock.hpp` | the reverse check for a driver's `init(clock)` |
| `Clock<...>` | each family's `clock.hpp` (the realizations table) | that family's static clock, its parameters the tree's |
| `DynamicClock<...>` | the families with one (the realizations table) | that family's dynamic clock over a boot clock or a pack of rate tuples |
| `delay_us(clock, us)` | `avrxt/delay.hpp`, `cortexm/delay.hpp`, `qingke/delay.hpp`, `rp2350/delay.hpp` | the short wait, "at least"; `delay_rates<Clock>` in `util/delay_rate.hpp` the per-rate table of a dynamic clock |

Target pages: [the AVR page](../avrxt/README.md),
[the SAM C21 clock page](../samc21/clock.md),
[the STM32G0 clock page](../stm32g0/clock.md),
[the CH32X035 clock page](../ch32x035/clock.md).
