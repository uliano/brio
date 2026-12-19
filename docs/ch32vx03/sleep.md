# PWR and the sleep sites (CH32V203 and CH32V303)

This document is for a programmer who wants a brio program on a
CH32V203 or a CH32V303 to stop its clocks while it has nothing to do
and still keep its time, to put the chip in Standby on purpose and
learn at the next boot that it did, or to watch the supply. A program
needs nothing of it to sleep at all: when every queue is empty and no
bus master but the core is at work, the kernel's idle path already
takes the plain Sleep, the core clock stopped and nothing else
([platform.md](platform.md)). What this page adds is every depth below
that, and the one fact of this family that governs all of them.

Three headers carry it. `Pwr` ([pwr.hpp](../../brio/ch32vx03/pwr.hpp))
is the power controller, a monostate (a class with only static members,
never instantiated: one block, one set of state): the pair of bits that
names the mode, the regulator's setting in a Stop, the supply monitor,
the wake-up pad, the two flags a boot reads, and what a Standby keeps of
the RAM. `Ch32vx03SleepSite<Clock, config>` and
`Ch32vx03TimedSleepSite<P, Clock, config, site_config>`
([sleep.hpp](../../brio/ch32vx03/sleep.hpp)) are this family's sleep
sites for [the power model](../design/power.md). In that model a
program does not put the chip to sleep itself: it posts a request to a
power manager, `PowerManager` in `util/power.hpp`, which is an active
object (a component of a brio program with its own event queue, served
one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)); the manager
asks every active object listed as its voter whether it agrees, and on
a unanimous yes has the sleep site arm one rung of an ordered ladder of
depths - `none` (no request), `light`, `standby`, `deep`. The site only
writes the mode into the registers; the kernel's idle path executes the
instruction that sleeps when the queues next run dry. Here `light` is
the Sleep, `standby` a Stop on the main regulator and `deep` the same
Stop on the low-power one. The timed site adds an alarm, placed on the
program's next deadline, and a witness, the RTC's counter read after
the wake, by which the kernel's tick count is advanced over the span its
own counter did not see. `BusActivity`
([bus_activity.hpp](../../brio/ch32vx03/bus_activity.hpp)) is the count
of bus masters other than the core at work, which the platform
publishes as `bus_masters_active()`.

The smallest use, the first block of "How to use it" below:

```cpp
using Site = brio::Ch32vx03SleepSite<Clock>;
using Power = brio::PowerManager<P, Site, brio::PowerConfig{}, Voters...>;
```

Line by line: `Site` is a type alias for the plain site over `Clock`,
the program's clock task type (the type whose `init()` brought the tree
to its rate, `SysClock` in [clock.md](clock.md)'s smallest use); the
site takes it not for the rate but to put the clock back after a Stop,
which leaves the chip on its 8 MHz HSI. `Power` is the manager's type:
`P` the platform (`brio::Ch32vx03Platform<>`,
[platform.md](platform.md)), `brio::PowerConfig{}` its configuration at
the default (a request for `standby` or deeper refused when the next
armed time event is nearer than two ticks, `min_deep_ticks`), and
`Voters...` the active objects it asks before each sleep. The manager
is an active object like the others: its type goes into the program's
`Tenuto<P, ...>` list, and an active object that knows the program is
idle posts it `SleepRequested{depth, reply}` from its handler
([design/power.md, "The round: unanimity among stakeholders"](../design/power.md#the-round-unanimity-among-stakeholders)).

What decides correctness even there:

- **No sleep while a bus master works.** In a sleep of any depth on
  the CH32V203C8T6 and the CH32V303VCT6 no bus master but the core gets
  a cycle (measured, "A sleep of any depth starves every other bus
  master" below; a program cannot read whether its die is one of
  those), so the
  site refuses every rung but `none` while `bus_masters_active()` is
  above zero, and the round is lost. A DMA channel holds one count from
  the verb that sets its EN to the verb that clears it - a channel whose
  block has completed with EN still set counts until a verb clears it,
  which the engines do at completion - and a USB
  controller holds one from its pull-up to its detach. The program then
  stays awake, its idle path returning at once, for as long as the
  transfer runs.
- **The clock task named is the clock task run, and the clock comes
  back on the manager's next event.** A Stop leaves the chip on the
  HSI with the PLL and the HSE off, and the site's `disarm()` re-runs
  `Clock::init()` when SWS says so (a DynamicClock's `restore()`): a
  site named over another type puts the tree back at that type's rate,
  and nothing checks it. The manager calls `disarm()` on the first
  event it receives after the wake, so until then every handler runs on
  the HSI with its divisors computed for the program's rate. A
  `delay_us()` on a `DynamicClock` is refused there, false with no time
  spent (`arm()` marks the clock, `stop_armed()`), unless the rate in force
  is on the HSI, divided or not, which the wake leaves standing; on a fixed
  `Clock` it is served at the type's rate on a core at the HSI's 8 MHz over
  HPRE as the program left it, late under a PLL's rate and early under a
  crystal below 8 MHz. That is
  why the model asks a wake path with nothing else to say to post the
  manager `SleepRequested{none}`
  ([design/power.md, "The first event after a wake disarms"](../design/power.md#the-first-event-after-a-wake-disarms)).
  A tree that does not come back - the clock task's answer false - goes
  to the site's last template argument, `OnClockFault`, whose default
  panics (`SleepClockPanic`, [design/power.md](../design/power.md)); a
  program that would rather carry on names a type of its own.
- **No armed time event across a Stop on the plain site.** The core's
  STK counter counts HCLK, which a Stop stops, so kernel time stands
  still for the whole Stop; a program with an armed time event must
  not take one on the plain site, and that restriction is stated, not
  checked - the manager's deadline guard refuses a deep round only when
  the next deadline is nearer than `min_deep_ticks`. A time event armed
  across such a Stop matures late by the whole span slept. The timed
  site, the second block below, lifts the restriction.
- **A way back from a Stop armed first.** Only an EXTI line ends a Stop
  (the table under "What the silicon does"): a pad's line, the supply monitor's, or the RTC
  alarm's line 17, which the timed site arms for its deadline.

The timed site adds two of its own. `Site::init()` answers false when
the RTC could not be brought up (a clock select already taken by
another source with `wipe_domain` not given, an oscillator that never
reported ready, a synchronization that never settled), and the site
then works as the plain one minus every timed property, so the program
reads the answer.
And the alarm's vector must be bound to the site's body by the program,
`BRIO_CH32_VECTOR(rtc_alarm_handler) { Site::isr(); }`, under the
crt's name for it (the crt is the startup code that runs before
`main()`, `ch32vx03/src/glue/startup_ch32vx03.S`): `init()` enables
that line in the interrupt controller, and a vector the program leaves
unbound is a weak alias of the crt's `default_handler`, a spin loop, so
the first alarm stops the program there with no fault and no message.
On the CH32V303's images, built with the F extension, and with the
project's `CH32VX03_HPE` option on (a CMake option of the `ch32vx03/`
project, chosen at configure, on by default), that binding is a naked
trampoline whose body must do no floating-point work; a body that does
float work binds with `BRIO_CH32_VECTOR_FLOAT` ([platform.md](platform.md)).

The rest of this page, in order: the documents of record; what the
silicon does (the three modes and their pair of bits, the starvation of
every other bus master in a sleep and the count that answers it, what a
Stop costs and what comes back from one, what a Standby keeps, the
supply monitor and its two tables, the wake-up pad and its flag, the
debugger's bits, what the chapter has not got); the types and verbs of
the three headers; how to use it, in five uses; the bench findings, on
each part; and what is not covered.

Three low-power modes behind one pair of bits, a regulator with two
prices, a supply monitor, a pad that wakes the chip from the deepest of
them - and, on this family, one fact that decides the whole chapter: in
a sleep of any depth no bus master but the core gets a cycle.

## Documents of record

The CH32F/V20x_V30x_V31x reference manual V2.3 (chapter 2 for
the modes, the regulator, the PVD and the two registers, with 2.3.4's
note giving each RAM retention bit its address range; 33.2.1 for the
regulator trims that live in the extended register and 33.2.3 for the
die word the PVD's table is keyed on; 34.2.1 for the debug module's
low-power and watchdog bits; 3.4.10's LPWRRSTF for what a Standby leaves
behind; chapter 2 applies to the whole family, and its per-class notes
are on the RAM-retention bits alone), the CH32V203 datasheet V2.8 (the
pin tables of 3.2, where the wake-up pad is PA0 on every package) and
the CH32V303/305/307/317 datasheet V3.5 (2.5's low-power paragraphs,
which keep "32KB of SRAM" through a Standby, and the pin tables of 3.2,
PA0/WKUP on every package). Drivers:
[brio/ch32vx03/pwr.hpp](../../brio/ch32vx03/pwr.hpp),
[brio/ch32vx03/sleep.hpp](../../brio/ch32vx03/sleep.hpp) and
[brio/ch32vx03/bus_activity.hpp](../../brio/ch32vx03/bus_activity.hpp).
Reference suite: `test_vx03_sleep` (a suite's letter is one command key
of its console and the group of verdicts it runs; `z` is the key that
runs every letter but the four that enter Standby or reset the board,
`w`, `r`, `x` and `g`, each run by name).

## What the silicon does

### Three modes, one pair of bits

2.3's table 2-1, with the entry conditions of 2.3.2 to 2.3.4: the
machine has three low-power modes and they are named by two bits -
PFIC_SCTLR.SLEEPDEEP, which is the core's, and PWR_CTLR.PDDS, which is
this block's:

| Mode | SLEEPDEEP | PDDS | What stops | What ends it |
|------|-----------|------|------------|--------------|
| Sleep | 0 | 0 | the core clock, and nothing else | any interrupt or wake event |
| Stop | 1 | 0 | HSE, HSI, PLL and every peripheral clock; SRAM, the registers and the pin states are kept | an EXTI line, interrupt or event |
| Standby | 1 | 1 | the same, and the regulator too | the WKUP pad's rising edge, an RTC alarm, the NRST pad, an IWDG reset - and, measured, any armed EXTI line - each through a power reset |

Neither bit means anything without the other, which is why one verb
writes the pair and one verb reads it back - and although SLEEPDEEP
alone decides whether a sleep is deep, that verb takes PDDS down with it
for a shallow rung too, because 2.3.2 states both as Sleep's entry
conditions and because it makes "nothing armed here reaches Standby" a
fact of the registers. Arming is not sleeping: the
instruction belongs to the kernel's idle path
([platform.md](platform.md)), and that split is what lets
[the power model](../design/power.md) place a mode without a new kernel
hook.

Standby has a second exit the table adds in a note - "any event can also
wake up the system, but the system will not be reset after wake-up".
Half of that is true here and half is not, measured on both parts: the
alarm's line armed as an interrupt and the same line armed as an event
alone ended a Standby, and on the CH32V203 a pad's line armed as an
event did too, an exit 2.3.4 does not list at all - and every one of
them came back through the reset vector and not through the instruction
after the wait. So an ordinary EXTI line is a way out of this mode, and
there is no way out of it that returns. The independent watchdog is one
of the documented exits and is measured as one on both parts: its reset
ended a Standby some 200 ms after it was armed, with IWDGRSTF and
PORRSTF both standing at the boot.

### A sleep of any depth starves every other bus master

This is the chapter's governing fact on this family, and it is not in
the chapter: measured on the silicon of the CH32V203C8T6 and the
CH32V303VCT6 and recorded in [README.md](README.md), in a sleep no bus
master but the core gets a cycle, and two CH32V203C8T6 chips of
different lots move exactly the same bytes of a DMA block across it
([dma.md](dma.md)). The CH32V303CBT6 moves a DMA block's pipeline across
one sleep as the others do and the whole block across ten, which is not
yet explained ([dma.md](dma.md)); a program cannot
read which kind of die it runs on, so the mechanism below holds on every
die. A memory-to-memory DMA started just before the sleep moves the
handful of items already in its pipeline and then nothing until the core
wakes; the CH32V203's USB device controller cannot reach its packet
memory, so an armed endpoint loses the host's bytes and an enumeration
dies in its first control transfer; and the CH32V303's host/device
controller, whose buffers are the program's RAM, sends IN packets full
of zeros where it could not read them and never gets an enumeration
past its descriptors ([usbfs.md](usbfs.md)). The clocks run - a timer on
the peripheral bus and the core's own counter count the whole sleep -
and no software mitigation short of staying awake works.

So the rule here is not "a program that uses the bus must not sleep", it
is a mechanism. Every driver whose peripheral is a bus master keeps one
count while it is working:

- a DMA channel, of either controller where the part has two, from the
  moment EN goes up to the moment it comes down, counted in the DMA
  controller's ledger, which every verb that sets or clears EN goes
  through, every engine's and every task's included
  ([dma.md](dma.md)) - and EN stays set when a
  non-circular block completes here, so a channel nothing has taken
  down still counts, which is what the registers say too;
- a USB controller - the CH32V203's device controller or the
  host/device controller of either part - from its pull-up to its
  detach.

The kernel's idle path reads that count and sleeps only at zero; above
zero it returns at once with interrupts enabled, which the Platform
contract allows and which leaves the loop spinning and the bus served.
The sleep sites read the same count and refuse to arm any rung over it -
a vote already lost, without a voter having to be written. A program is
free to idle whatever it is doing, and the silicon's own state decides.

What that costs, measured: an `idle()` that returns at once is some
thirty to forty HCLK cycles against the up-to-a-millisecond a tick-ended
sleep takes, and a memory-to-memory block of 65535 items went on running
across eight of them and completed with its data moved. The USB consoles
are the other half of the proof: with the ordinary kernel loop, idle
path and all, the device enumerates, is configured and carries its
bytes with no receive overrun and no controller error, on both parts.

### What a Stop costs, and what comes back from one

Per 2.3.3, LPDS prices a Stop: with it clear the regulator stays in its
normal mode, with it set it goes low-power, and RAMLV on top of that
(valid, per its own note, only with LPDS set) puts the RAM in its
low-voltage mode for "the lowest power consumption". What either saves
is a current, and this desk has no meter: the driver enforces the
interlock, states the bits, and measures neither. What the first of
them costs is measurable and is measured: thirty microseconds more at
the wake on the CH32V203C8T6 and sixty on the CH32V303VCT6, which is one
and two periods of the only clock a stopped core still counts (sixteen
wakes on each regulator, and the difference divided).

The alarm that ends a Stop lands one count of the ruler after the value
it was written with, on both parts - but on the CH32V303VCT6 the same
alarm served awake arrives on the value itself, where the CH32V203C8T6's
is one count late awake too. Either way a Stop ends late and never
early, which is the direction the timed site's arithmetic is built for.

What comes back is not what went in. Per 2.3.3 the HSI is the system
clock after the wake, with the PLL and the HSE off - so a program
running at 144 MHz resumes at 8; measured, SWS reads the HSI at every
wake. The plain site is templated on the clock task for exactly this:
SWS is read, and where it is not what the task promised the task is
re-run (under a dynamic clock, its own restore(), for the rate in
force). Putting a PLL rate on the board's crystal back takes about two
milliseconds on the CH32V203C8T6 and one and a third on the CH32V303VCT6,
nearly all of it the crystal's own start-up.

And so does the independent watchdog, which is the opposite of what a
reader of 7.1 would expect: measured on both parts, a watchdog armed for
two hundred milliseconds and refreshed immediately before a Stop of two
seconds did not reset the board in the sleep - the reset arrived 208 to
215 milliseconds after the wake. So a watchdog is not a way back out of
a Stop on this family, and a program that stops for longer than its
time-out is not reset for doing so. A Standby is the opposite: on both
parts the same watchdog, armed after an alarm two seconds out, ended the
Standby - at 225 ms on the CH32V303VCT6 and 228 to 230 ms on the
CH32V203C8T6 - and the debug module's watchdog freeze bits read clear,
so neither answer is the probe's.

Kernel time stands still for the whole of a Stop, because the core's STK
counter counts HCLK. Two things follow, and both are answered in the
idle path rather than in the site: the timebase is paused and its
pending bit cleared immediately before the instruction - with the WFE
idiom this core's idle uses, a tick that is merely pending would end the
sleep before it began - and it is resumed when the instruction returns,
after the handler that ended the sleep, which the core runs first
because the idle path sleeps with interrupts unmasked. That costs
one tick, knowingly: a tick already fired when the sleep begins is
dropped instead of served. The timed site repairs it at no cost, its
witness measuring the wall and subtracting only the ticks the counter
served; without a timed site a deep sleep is legal only with no
deadline armed, which is the model's own restriction.

The core's own state comes through a Stop whole: on the CH32V303VCT6 the
thirty-two f-registers and fcsr, loaded before a Stop and compared after
it, came back bit for bit, with mstatus.FS still Dirty. After a Standby
nothing of the core survives - the wake is a reset, and the crt switches
the unit on again.

### What a Standby keeps

Per 2.3.4 four bits decide what of the RAM survives, and the register
description keys them by device class in a way that is easy to misread.
On the CH32V20x_D6 - every part of that series but the CH32V203RB -
R2KSTY and R2KVBAT govern the whole 20 KB and the other two do not
exist; on the D8 classes - the CH32V203RB and every CH32V303 - the first
pair is a 2 KB bank and the second a 30 KB one, and 2.3.4's own note
gives their addresses: 0x2000_0000 to +2K, and +2K to +32K. The verbs
are therefore named for the banks and not for the sizes, and what the
first one covers is a constant of the part.

Measured on the CH32V303VCT6, bank by bank: with nearly all of its 64 KB
painted, a Standby with R2KSTY kept the whole first bank and nothing of
the second, R30KSTY the whole second and nothing of the first, both of
them the two banks whole, and neither nothing - and nothing above 32 KB
survived any of them, which is the datasheet's "32KB of SRAM". A word
that was not kept did not come back as zero but as another value, and a
control across a software reset kept every painted word.

And those bits are write-only on that die. Bits 16 to 20 of PWR_CTLR -
the four retention bits and RAMLV - read back zero whatever was written,
there and over the debug link, and they still act: so a read-modify-write
of the register, any of them, writes them away, and a Standby entered
after one keeps nothing - measured, every painted word lost in every
bank, until the bits went into the store that sets PDDS. They read back
on the CH32V203C8T6, and on the CH32V303CBT6, where the four set
together read 0xF0000. The driver therefore keeps the program's choice of
them in RAM and every store to PWR_CTLR carries it - the RTC chapter's
DBP included - and its readbacks of those five bits are that copy, the
silicon's being unreadable where it matters. The copy starts at zero at
every boot, so the first store after a boot writes the bits to zero
whatever a reset left in them, and a program states its retention again
before every Standby.

And the D6's number is the class's largest array: four parts of the
CH32V203 carry ten kilobytes and not twenty, and the note says nothing
about them. The constant is the manual's number bounded by what the
part has, which is the most that can honestly be said without a
measurement.

Two more facts of the same section. PWR_CTLR's bits 16 to 20 "can only
be reset by backup" while every other bit of the register is reset by a
Standby wake; and PWR_CSR "remains unchanged after woken up from Standby
mode", which is what makes its two flags readable at the next boot.

There is a third flag in another chapter that might have been part of
this story and is not: RCC_RSTSCKR's LPWRRSTF (3.4.10), a "low-power
reset" whose cause the register description never states. Measured on
both parts, a Standby wake does not raise it: what the reset chapter's
register carries at that boot is PORRSTF and nothing else (beside
IWDGRSTF when the watchdog ended it), so the power-on flag and a Standby
exit are indistinguishable there and PWR_CSR.SBF is the only thing that
tells them apart. Which is also why SBF is worth reading before
anything clears it.

### The supply monitor, and the table that is the die's

Per 2.2.2 the PVD compares VDD against one of eight thresholds and
reports the answer in PWR_CSR.PVDO - one while the supply is below the
threshold - with about 200 mV of hysteresis (figure 2-3, and the tables
state each level's falling edge). Its output is also wired to EXTI line
16, so a supply crossing the threshold can be an interrupt or a wake
event.

What a level is worth in millivolts is not a fact of the part number.
2.4.1 gives two tables, one for dies whose FEATURE_SIGN.VLEVEL reads 1
(a supply specified from 2.4 V) and one for dies where it reads 0 (from
1.8 V), and 33.2.3 adds that the register is to be believed only where
its low byte is the inverse of the next - a die that fails the test
being read as the 2.4 V kind. So the millivolts are a run-time question
here: the driver reads the die and answers, and the constexpr forms take
the supply level as an argument for a program that knows it.

And that validity test earns its keep. On the CH32V203C8T6 and the
CH32V303VCT6 FEATURE_SIGN reads 0xE339E339 - this family's own erased
pattern, the word never having been programmed - whose low byte is not
the inverse of the next, so the driver falls back to the 2.4 V table as
33.2.3 prescribes. A reader that believed the bit would have taken the
other one. On the CH32V303CBT6 it reads 0xE33901FE, a word that passes
the test with VLEVEL clear, and the driver takes the 1.8 V table there.

The two datasheets do not quite agree with the manual about that table.
Their tables 4-4 (the CH32V203's) and 4-4-1 (the CH32V303's, for VLEVEL
1) put fifteen of the sixteen thresholds 10 to 30 mV above 2.4.1's -
2.39 V rising at the lowest level against 2.37, 3.31 against 3.29 at the
highest - and the sixteenth, level 6 rising, 10 mV below it (3.17 against
3.18), with the hysteresis stated as 80 mV rather than drawn as about
200; the CH32V303's table 4-4-2, for VLEVEL 0, is the manual's 1.8 V
table to the millivolt.
The driver's numbers are the manual's, the register's own document; no
threshold has been crossed on either board to tell the two apart.

### The wake-up pad, and the flag two sources share

Per 2.4.2, EWUP forces PA0 to an input with a pull-down and makes its
rising edge a Standby exit; with the bit clear the pad is an ordinary
pin. Both datasheets' pin tables name it PA0-WKUP on every package.

WUF is the flag it raises - and per 2.4.2's own wording an RTC alarm
raises the same one, so a program that arms both learns from it only
that it was woken. SBF is the other flag: it says the machine entered
Standby, and it is what a program that came back through the reset
vector reads to know where from. Both are cleared by write-one bits of
PWR_CTLR that read as zero always, and CWUF's own note says the flag
falls two system clocks after the store - measured, both clears land
within a hundred HCLK cycles of the store, verbs and all.

WUF is the wake's flag and not the event's, which the chapter does not
say and the bench does: an alarm served with the core running leaves it
clear, on both parts, and so do rising edges on the pad with EWUP set and
the core running on the CH32V203C8T6, while a Standby ended by that same
alarm comes back with it standing. So it is read at the boot beside SBF and nowhere else
- and between the two of them a program can tell the documented exits
(the alarm, the pad) from an ordinary EXTI line's and from the
watchdog's, which set SBF alone.

### The debugger's bits

Per 34.2.1 the debug module's configuration register - a core CSR at
0x7C0 on this family, not a peripheral register - carries three bits
that keep FCLK and HCLK running through Sleep, Stop and Standby, and,
further up, the bits that freeze each watchdog and each timer while the
core is in its debug state. Any of the first three set turns a sleep
measurement into a fiction. The driver reads them and offers no writer
at all, because a csrw to that CSR from the running program resets the
part on this silicon ([README.md](README.md)).

The probes on this bench leave the three low-power bits clear, which is
what makes every span below the silicon's own and not the debugger's -
and it is the first thing the suite prints. The register reads 0x0 on
the CH32V203C8T6 and the CH32V303CBT6 behind their WCH-LinkEs and on
the CH32V303VCT6 behind a CH549 link - and 0x307 after an
  attach through a WCH-LinkE at firmware 2.10, which keeps the clocks
  running through Sleep, Stop and Standby until the word is cleared
  (measured; the probe's page says so).

### What this chapter has not got

There is no flash power-down bit here (PWR_CTLR [15:9] is reserved,
where the sister family carries FLASH_LP), no low-power run mode (2.3
lists three modes and no fourth), and no auto-wake-up unit: the alarm
that ends a Stop on this family is the RTC's, reached through EXTI line
17 (2.3.5). The regulator's two voltage trims live in the extended
register (33.2.1, LDOTRIM and ULLDOTRIM, 1.1 V out of reset), and the
third bit of that register that belongs to low power - whether the
crystal keeps oscillating through one, the CH32V20x_D8's alone - is the
clock chapter's, because it is about the oscillator.

## Types and verbs

### pwr.hpp

`PwrMode` names the three modes and `pwr_mode_resets` /
`pwr_mode_stops_clocks` are the two questions worth asking of one.
`StopRegulator` and `StopConfig` are what a Stop costs, with
`stop_config_valid` the chapter's interlock.

`Pwr` is the block, monostate, and every verb opens its bus gate first
because the register answers nothing through a closed one.

- `bus_clock` / `open` / `ctlr` / `csr`: the gate and the two registers.
- `arm` (with or without a `StopConfig`) and `mode`: the mode pair
  written together and read back off the silicon.
- `stop_config`: LPDS and RAMLV, set or read - RAMLV from the kept copy.
- `wait_for_interrupt`, `wait_for_event`, `enter`: the instruction, in
  its two forms, and the deliberate one-shot that arms and stops. The
  bare WFI sleeps past every pending interrupt while mstatus.MIE is
  clear (measured, [platform.md](platform.md)), so it is a verb for a
  caller that sleeps unmasked.
- `wakeup_flag` / `standby_flag` / `clear_wakeup_flag` /
  `clear_standby_flag` / `clear_flags`: the two flags and their
  write-one clears.
- `wakeup_pin`, `wakeup_port`, `wakeup_pin_number`, `wakeup_pad_bonded`:
  EWUP and the pad it claims.
- `pvd` (a run-time level or a constant one), `pvd_level`, `supply_low`,
  `supply_level`, `pvd_rising_mv`, `pvd_falling_mv`, `arm_pvd`,
  `arm_pvd_event`, `pvd_isr`, `pvd_exti_line`: the supply monitor, its
  two tables and its line. `feature_sign` and `pwr_supply_level` are the
  die's word and the reading of it.
- `retain_ram`, `retain_ram_on_vbat`, `retain_upper_ram`,
  `retain_upper_ram_on_vbat`, `ram_retention_bytes`,
  `has_upper_ram_retention`: what a Standby keeps, per class, the
  readbacks being the driver's kept copy; `retention_readback` is what
  the silicon returns for the five kept bits.
- `core_voltage`, `low_power_voltage`: the regulator's two trims.
- `debug_cr`, `debug_in_sleep`, `debug_in_stop`, `debug_in_standby`,
  `debug_holds_clocks`: read-only, and the reason is above.

The kept copy itself is device.hpp's - `pwr_ctlr_kept`, the five bits
`pwr_ctlr_kept_bits`, and `pwr_ctlr_store()`, the one store to PWR_CTLR
that both this chapter and the RTC chapter's DBP go through - because two
chapters write that register.

### sleep.hpp

`Ch32vx03SleepSite<Clock, config>` is [the power model](../design/power.md)'s
site: `arm`, `disarm`, `armed`, with `resume_clock` the verb that puts
the tree back and `enter_standby` the door the ladder does not have.
The ladder is `light` to Sleep, `standby` to a Stop on the main
regulator, `deep` to a Stop on the low-power one; `armed()` reads the
silicon and answers `none` for the shallow rung, because Sleep is what
the kernel's plain idle does anyway. Every `arm()` clears PDDS whichever
rung it is given, so no rung can reach Standby.

`Ch32vx03TimedSleepSite<P, Clock, config, site_config>` adds the RTC in
both roles - the alarm on EXTI line 17 as the wake, the counter as the
witness of the span slept - and so lifts the restriction that a program
with armed time events must not Stop. Beside the model's three verbs it
has `init` (route the clock, start the oscillator, set the prescaler,
point EXTI line 17 at the alarm), `ready`, `alarm_armed`, `place_alarm`,
`counts_for`, `ticks_for`, `resync`, `last_advance`, `last_counts`, and
`isr`, the four-act body the application binds to the alarm's vector.
That binding is not optional: `init()` enables the vector's line in the
interrupt controller, and an unbound vector on this target's crt is a
spin. The site also owns the RTC whole - the domain gate, the clock
select, the prescaler and the alarm - so a program using it does not
drive that counter elsewhere.

The alarm's EXTI line is open only while an alarm of the site's own
stands. The alarm register has no enable and is write-only (RM 6.3.9,
6.3.10), the counter raises the alarm event whenever it reaches the
value, and the register keeps that value through every reset but the
backup domain's (6.2.2): an alarm a `disarm()` left in the register -
after a wake by another interrupt - or one written before the boot would
otherwise end a later Stop that placed none, and its vector would put
that round back on Sleep. So `init()` leaves the line's interrupt and
event disabled, `place_alarm()` enables both after the write with the
flags cleared, and `disarm()` - and an `arm()` into Stop that places no
alarm because no time event waits; an `arm()` into Sleep leaves the line
as it was - disables them and clears what stood, and so does the alarm's vector once
it has served the alarm. A line enabled nowhere raises no flag
([pin.md](pin.md), the EXTI section), so a match while it is closed wakes
nothing. The two enable registers are every line's: the Exti verbs mask
interrupts around each read-modify-write, so the manager's handler and
another context configuring another line lose no bit to each other.

`TimedSleepConfig` states the RTC's rate and the tick wanted out of it,
`timed_sleep_divider` and `timed_sleep_tr_hz` derive the prescaler and
the ruler, and `timed_sleep_config_valid` refuses what the prescaler
cannot make. The rate rule is directional: state a rate not below the
true one, and both halves err the way the kernel's time contract allows
- the alarm lands late and the resync advances short, never the
opposite.

### bus_activity.hpp

`BusActivity` is the count itself: `active`, `entered`, `left`. The
platform publishes the same number as `bus_masters_active()`. The count
saturates rather than wrapping and there is no verb to reset it: an
unbalanced increment leaves the program awake, which wastes current,
and a leak is a bug to find rather than a state to paper over.

## How to use it

A Stop under the power manager, with the clock put back on the way out:

```cpp
using Site = brio::Ch32vx03SleepSite<Clock>;
using Power = brio::PowerManager<P, Site, brio::PowerConfig{}, Voters...>;
```

The same with kernel time kept honest across the Stop - the RTC's alarm
placed where the nearest deadline is, its counter read as the witness:

```cpp
using Site = brio::Ch32vx03TimedSleepSite<P, Clock>;   // the crystal, a 1024 Hz tick
if (!Site::init()) { /* no crystal on this board: a plain site is what is left */ }
BRIO_CH32_VECTOR(rtc_alarm_handler) { Site::isr(); }
```

Standby, which is not a rung and does not come back the way the others
do - the way back armed first, the SRAM to keep named, the flag read at
the next boot (`Site` here is the plain site of the first block; the
timed site has no such verb):

```cpp
(void)brio::Pwr::wakeup_pin(true);        // PA0's rising edge - or the RTC's alarm
brio::Pwr::retain_ram(true);              // the first bank: 2 KB on a D8 class, all of it on the D6
brio::Pwr::retain_upper_ram(true);        // the 30 KB above it, where the class has it
Site::enter_standby();
// ... at the next boot:
if (brio::Pwr::standby_flag()) { brio::Pwr::clear_flags(); }
```

The supply monitor, as a warning ahead of a brown-out:

```cpp
(void)brio::Pwr::pvd<brio::PvdLevel::level5>(true);
(void)brio::Pwr::arm_pvd(true);           // EXTI line 16, both edges
const bool low = brio::Pwr::supply_low();
const uint16_t mv = brio::Pwr::pvd_rising_mv(brio::PvdLevel::level5);
```

Asking what the sleep path asks, from a program:

```cpp
if (P::bus_masters_active() != 0) { /* a transfer is up: no sleep of any depth */ }
```

## Bench findings

THE RULER for everything a stopped core is timed with is the RTC's own
clock: the crystal over thirty-two makes a count of 976 us, and the
prescaler's live down-counter under it makes the finest span this
silicon can measure while its core is stopped ONE RTCCLK PERIOD, thirty
microseconds. Every letter that stops or stands the chip by arms the
RTC's alarm as its way back first, and a Standby is entered only once
that counter has been seen counting.

**The alarm a disarm leaves behind is taken down, on both parts.**
Letter e's first leg places an alarm 200 ms out, disarms before it
fires, arms a Stop with nothing waiting and waits past the old count
awake: the vector never ran, the Stop is still armed, the line is
closed, and the old alarm matched (ALRF up) with no flag raised on the
closed line. Letter a judges the line closed after `init()`. Ten runs of
each on the CH32V203C8T6 and ten on the CH32V303CBT6, all passed.

### On the CH32V203C8T6

`test_vx03_sleep` at 96 MHz from the board's crystal, with the RTC on
its 32.768 kHz one: **52 pass, 0 fail, 3 skipped** in `z`, ten runs
alike - the skips the two halves of the pad letter that want an edge
from outside the board, and the letter that wants a wire from PA6 to
PA1. The by-name letters - `w`, which enters Standby three times, each
ending in a reset, `r` (five resets), `x` (one) and `g` (one) - were
measured on this part and not run with today's suite: the Standby, the
retention and the watchdog findings below are theirs.

**The debug module holds nothing up.** DBGMCU_CR reads 0x0 with the
probe attached, its three low-power bits clear, so every span below is
the silicon's own.

**A light sleep is the tick's.** With the shallow rung armed, two
`idle()` calls covered the 4 to 937 us to the next tick, and the tick
counted through them.

**The count of bus masters, and what it saves.** At rest the count is
zero. A memory-to-memory block of 65535 items raises it to one at the
EN transition; across eight `idle()` calls - 185 HCLK cycles in all,
some twenty-three each, against the up-to-a-millisecond a tick-ended
sleep costs - the channel went on moving items, and the block completed
in 4094 us with its data moved. A channel left enabled after its block
still counts one, and `stop()` is what releases it. The USB pull-up
raises the same count on its own (eight `idle()` calls, 175 cycles) and
the detach releases it. And the proof outside the suite: the CDC
console runs the ordinary kernel loop, idle path and all, and
enumerates, is configured and carries its bytes with no receive overrun
and no controller error.

**A Stop, and what the wake costs.** Asked for 205 counts (200 ms) on
the main regulator, a Stop slept 200.8 to 201.1 ms and overshot the count its
alarm named by 1068 us. OF THAT, 1007 us IS NOT THE SLEEP'S: the same
alarm served with the core awake arrives that late too, so this block
raises its event one count of the ruler after the value written. What
is left - SOME SIXTY MICROSECONDS - is the wake itself. The tick did
not advance across the sleep (the STK counts HCLK, which a Stop stops),
SWS read the HSI at the wake, and the first counter read after it owed
30 us of synchronization, which is one RTCCLK period exactly as 6.2.3
asks.

**What the low-power regulator costs at the wake: 30 us.** One period
of the ruler, which is under its resolution for a single sleep - so it
was measured over sixteen Stops of each kind, the tree left on the HSI
throughout: 560 periods of overshoot in all against 576, a difference
of exactly one period a wake.

**Putting the tree back: about 2 ms**, nearly all of it the crystal's
own start-up; measured on the core's counter at the HSI rate it runs at
until the switch.

**The timed site, under a real kernel.** A 500 ms time event, a
`PowerManager` with one voter, the loop's own `idle_if_empty()`: the
site placed the alarm 512 counts out, the Stop ran, the resync handed
the ticker 502 ticks and the event matured 502 ms later on the wall
and 502 to 503 ms later on the kernel's tick - late by two or three
milliseconds and never early. The first event after the wake ended the round, the manager
disarmed on its own, and the clock came back to the program's rate.

**The vote round.** One not-ok ends it with nothing armed; a standing
lock clamps a deep request to the rung it names, and that rung, the
shallow one, is armed with no vote; a deadline nearer than the manager's floor
refuses the round before any voter is asked; with every vote yes the
site arms, and SLEEPDEEP reads back set with PDDS clear. AND THE
REFUSAL THAT IS THE SILICON'S: with a DMA channel enabled the site
refuses every rung and the round is lost, while `none` still takes.

**A pad's EXTI line ends a Stop.** With an instrument outside the board
driving a rising edge into PA0, a Stop armed with a three-second RTC
backstop ended on the edge after 436 to 1566 ms - the edge detection is
asynchronous and needs no clock. With nothing driving the pad, the
backstop ended it at its three seconds.

**Standby: three ways in, one way out.** The RTC alarm's line as an
interrupt, the same line as an EVENT ALONE, and A PAD'S line as an
event all ended a Standby - and all three came back THROUGH THE RESET
VECTOR, 2010 ms after the alarm was placed for the first two and 1486
ms for the third, which is when the edge arrived. SBF stood at every
one of those boots; WUF stood at the two the alarm ended and was CLEAR
at the one the pad's line ended. RCC_RSTSCKR carried PORRSTF and not
LPWRRSTF. The `.noinit` token written before the sleep came back intact
with the first RAM bank's retention bit set, and the two write-one
clears put both flags down in 86 HCLK cycles.

**The independent watchdog does NOT count through a Stop.** Armed for
about 200 ms of its own LSI and refreshed immediately before a Stop
asked for two seconds, it did not reset the board in the sleep: the
Stop ran its full two seconds and the reset arrived 215 ms after the
wake, with IWDGRSTF at the next boot. Twice, to a millisecond.

**A Stop at every rate of a DynamicClock** (ten runs). On the
crystal's PLL at 96, 144 and 48 MHz and on the bare HSI: each Stop ended
by the alarm on the HSI, the site's `disarm()` - the clock's own
`restore()` - put back the rate in force, and the core's counter
measured 96 006 to 96 010, 144 006 to 144 016, 48 002 to 48 006 and
8 041 to 8 044 kHz against the RTC after it.

**What a Standby keeps** (three runs). 3328 words painted from just
above the linker's sections, all of them in the one bank this class
has: a software reset kept every one; a Standby with R2KSTY kept every
one and a Standby without it none, no lost word reading zero; each
Standby ended by the alarm 2008 ms after it was placed, SBF and WUF
standing, PORRSTF alone.

**The independent watchdog ENDS a Standby** (six runs). Armed at /32
with a reload of 249 after the alarm was placed two seconds out, it
brought the board back 228 to 230 ms after the alarm was placed,
IWDGRSTF and PORRSTF standing, SBF set and WUF clear - the watchdog's
exit and not the alarm's - with no watchdog running into the new boot
and DBGMCU_CR reading 0x0 at it.

**The supply monitor.** The eight thresholds walked from the bottom up
never read low on this board, which places its rail above the highest
of the die's table (3290 mV rising). The crossing itself therefore
wants a supply that can be varied; the line the detector's output sits
on was proved with 9.5.1's software trigger instead, which reached the
PVD's own vector in 1 us and left the flag cleared by the driver's
handler body.

**The alarm's own write window: 33 to 60 us** against a count of
976 us, which is what makes the timed site's floor of four counts a
margin and not a guess.

**Sizes.** The whole suite is 44560 bytes of text on the CH32V203C8; on
the 32 KB tier it builds as the two group images its header declares,
26556 and 26332 bytes of the 28672 available.

### On the CH32V303CBT6

`test_vx03_sleep` at 96 MHz from the board's crystal, the RTC on the
board's 32.768 kHz crystal: **56 pass, 0 fail, 3 skipped** in `z`, ten
runs alike, the skips the CH32V203C8T6's three. Of the by-name letters,
r and l ran on this part (below); the KEY's letter p was not pressed.

**The debug module freezes nothing**: DBGMCU_CR reads 0x0.

**The retention bits read back** - the four set together read 0xF0000,
where the CH32V303VCT6's read zero - and the first bank covers 2048
bytes of the part's 32 KB, the second bank the rest.

**The same Sleep and the same count.** A light sleep ended by the tick
after two `idle()` calls and 276 to 997 us; a memory-to-memory block of
65535 items counted one, eight `idle()` calls cost 264 to 275 HCLK
cycles and the channel ran on (the block done in 4093 us, EN still up
counting one, `stop()` releasing it); the USB pull-up counted one, eight
calls 255 to 260 cycles, the detach releasing it; DMA2's first channel
counted one and was refused every rung while it ran.

**A Stop.** The alarm served awake arrives 1007 us past the count it
names, as on the CH32V203C8T6; a Stop asked for 205 counts slept 200.4
to 201.3 ms and overshot that count by 1068 us, 61 us of it the wake;
the first read owed 22 us of synchronization, and the tree came back in
2118 to 2127 us of HSI time. Sixteen Stops of each: 560 periods of
overshoot on the main regulator and 576 on the low-power one.

**The timed site**: the alarm placed 512 counts out, the resync handing
the ticker 502 ticks, a 500 ms event matured at 502 ms on the wall and
503 ms on the kernel's tick.

**The supply monitor: FEATURE_SIGN reads 0xE33901FE**, a valid word with
VLEVEL clear, so the 1.8 V table (2190 to 2880 mV rising); never low up
to 2880 mV; the software trigger on line 16 reached the PVD's vector in
1 us.

**A Stop at every rate of a DynamicClock**: the core's counter measured
96 006 to 96 011, 144 010 to 144 016, 48 001 to 48 004 and 8 034 to
8 043 kHz against the RTC after each.

**The floating-point unit across a Stop**: a Stop of 51 counts ended by
the alarm on the HSI, 32 of 32 f-registers and fcsr (0x75) back bit for
bit, mstatus.FS still Dirty.

**The alarm's own write window: 34 to 60 us** against the same 976 us.

**Size.** 47432 bytes of text.

### Both desk parts: the retention bits across a reset, and the site on the LSI

**Bits 16 to 20 of PWR_CTLR outlive a reset** (letter r, one run on each
of the CH32V203C8T6 and the CH32V303CBT6): at the boot after a software
reset, and after a Standby ended by its alarm, the bits read back exactly
as the leg had set them (0x10000 on the CH32V203C8T6; 0x30000, 0x10000
and 0x20000 on the CH32V303CBT6), and no bit stood that the leg had not
set - 2.4.1's closing note ("can only be reset by backup") on these
dies. The driver does not rely on it: its copy starts at zero and its
first store writes over them. Each bank came through a Standby whole
when asked for and lost every painted word when not.

**The timed site on the LSI** (letter l, ten runs on each part): the site
takes the internal oscillator's rate as the datasheet's upper bound, so
one deadline lands late on it and never early. Weighed against the
crystal the LSI ran at about 38800 Hz on the CH32V203C8T6 and 41700 Hz
on the CH32V303CBT6 (the tick 669 of the stated 1035 in a second on the
first); the same 500 ms deadline, 512 crystal counts and 513 slept on
the crystal, became 518 counts on the LSI and a Stop of 774 to 775 ms
on the first part and 720 to 721 on the second, ended by the LSI's
alarm and not the rescue - the RTC on the LSI counts through a Stop -
and inside the derived ceiling over the datasheet's slowest LSI (1207
ms).

**A microsecond wait in the wake's window** (`test_vx03_wait` letter `f`,
twenty runs on each part, 96 MHz from the crystal): the handler that ends a
Stop runs with SYSCLK still on the HSI, and its `delay_us(20)` is refused;
refused again in the wake of a second Stop under the same arm, the rate put
back between the two and the wait served there; served after `disarm()`.

### On the CH32V303VCT6

`test_vx03_sleep` at 96 MHz from the board's crystal, the RTC on the
board's 32.768 kHz crystal, `z` and the by-name letters `w`, `r` (five
resets), `x` and `g`; it was not run with today's suite.

**The debug module holds nothing up**, and here it freezes nothing
either: DBGMCU_CR reads 0x0.

**The retention bits read back zero.** All four set together, and RAMLV
beside them, read 0x0 on the silicon and over the debug link, the BKP
clock open or not; the driver's verbs answer the kept copy.

**The same Sleep and the same count.** A light sleep ended by the tick
after two `idle()` calls and 404 to 644 us; a memory-to-memory block of
65535 items counted one, eight `idle()` calls cost 321 to 330 HCLK
cycles and the channel ran on (the block done in 4095 us, the data
moved, EN still up counting one, `stop()` releasing it); the
host/device controller's pull-up counted one, eight calls 283 to 308
cycles, the detach releasing it. And DMA2's first channel counts one
too and is refused every rung while it runs.

**A Stop, and a count the Stop adds.** The alarm served awake arrives
ON the count it names. A Stop asked for 205 counts slept 200.5 to 201.0
ms and overshot that count by 1037 us - one count of the ruler and
sixty microseconds - so in a Stop the alarm reaches the core one count
later than awake. The tick did not advance, SWS read the HSI at the
wake, the first read owed 21 to 22 us of synchronization, and the tree
came back in 1344 to 1389 us of HSI time. Sixteen Stops of each: 544
periods of overshoot on the main regulator and 576 on the low-power
one - 61 us more a wake.

**The timed site, under a real kernel**: the alarm placed 512 counts
out, the resync handing the ticker 501 ticks, a 500 ms event matured at
501 ms on the wall and on the kernel's tick.

**The vote round**: the CH32V203C8T6's verdicts and DMA2's channel
among the refusals.

**No pad's edge on PA0** reached a Stop - nothing drives the board's key
- and the backstop ended it at 3072 ms; with EWUP set and the core
awake, no edge and WUF clear.

**An edge on the board's wire ends a Sleep.** TIM3's one pulse on PA6,
started with the tick paused and due 500 us later, reached PA1's line
through the wire: the Sleep lasted 501 us of the core's counter, and
line 1's handler ran once, 30 to 32 timer cycles (at 96 a microsecond)
after the edge.

**A Stop at every rate of a DynamicClock.** On the crystal's PLL at 96,
144 and 48 MHz and on the bare HSI: each Stop ended by the alarm on the
HSI, the site's `disarm()` - the clock's own `restore()` - put back the
rate in force, and the core's counter measured 95 999, 143 997, 48 000
and 8 027 kHz against the RTC after it.

**The floating-point unit across a Stop.** The thirty-two f-registers
and fcsr (round-up with four flags standing) loaded, a Stop of fifty
counts ended by the alarm on the HSI, and all of them came back bit for
bit, mstatus.FS still Dirty.

**Standby: the same three ways in.** The alarm as an interrupt, the
alarm as an event alone, and the alarm as a backstop with PA0's line
armed as an event and nothing driving it: three resets at 2010 to 2011
ms, SBF and WUF standing, PORRSTF alone, the `.noinit` token back through
R2KSTY - the kept copy carried by every store - and the two clears in 98
to 100 HCLK cycles.

**What a Standby keeps, bank by bank.** 14 592 words painted from just
above the linker's sections - 285 to 287 of them in the first bank,
7680 in the second, 6625 to 6627 above 32 KB: a software reset kept all
of them; a Standby with both bits kept
the two banks whole and nothing above; R2KSTY alone the first bank and
nothing of the second; R30KSTY alone the second and nothing of the
first; neither, nothing - no lost word reading zero. Written by the
driver's separate read-modify-write stores before it kept a copy, the
same Standbys kept not one word anywhere.

**The independent watchdog through a Standby.** The alarm placed two
seconds out, the watchdog armed at /32 with a reload of 249, the
Standby entered: the board came back 225 ms after the alarm was placed,
in two runs, IWDGRSTF and PORRSTF standing, SBF set and WUF clear - the watchdog, not
the alarm - with no watchdog running into the new boot. Across a Stop
the same watchdog did not count: the Stop ran its two seconds and the
reset came 208 and 209 ms after the wake, in two runs.

**The supply monitor**: FEATURE_SIGN reads the erased 0xE339E339 here
too, so the 2.4 V table; never low up to 3290 mV; the software trigger
on line 16 reached the PVD's vector in 2 us.

**The alarm's own write window: 39 to 56 us** against the same 976 us.

**Size.** 47420 bytes of text; the painted array the retention letter
counts is RAM the image leaves unloaded.

## Not covered yet

Driver gaps, each with its reason:

- **What any of it is worth in current.** Every knob in this chapter -
  the low-power regulator, the RAM's low-voltage mode, the core voltage
  trim, the retention bits - is priced in microamps, and this desk has
  no current meter. What the driver can measure is time, flags, counters
  and the RAM's contents, so the bits are exposed, the interlocks
  enforced, and the comparison left to whoever has a meter. THE SAME
  METER WOULD DECIDE THE OPEN QUESTION OF THIS FAMILY: with the bus
  matrix serving the core alone, a program that moves data can either
  stay awake at a lower clock rate or stop between transfers, and which
  of the two is cheaper is not knowable from the documents.
- **The RAM's low-voltage mode, unused by either site's default.** 2.3.3
  offers RAMLV as "the lowest power consumption" and says nothing about
  what it does to the retention a Stop is chosen for; until a meter and
  a pattern test say otherwise, the configurations this stratum ships
  leave it clear.
- **What the VBAT halves of the retention bits are worth.** R2KVBAT
  and R30KVBAT take a write, but neither board has a separate backup
  supply to remove, so nothing here can tell a bank kept on VBAT from
  one that was never left without VDD.
- **What the first retention bit covers on a 32 KB part.** 2.4.1 names
  "the 20K RAM" for the whole D6 class while the CH32V203C6, F6, G6 and
  K6 carry ten kilobytes; whether the bit reaches the whole of a smaller
  array, or only the low twenty that are not there, is not in the
  document. What would settle it is the suite's letter r - a pattern
  across the array, a Standby, the survivors counted - on one of those
  parts.
- **Remote wake-up and the USB controllers' own suspend.** A controller
  counts itself a bus master from its pull-up to its detach and not from
  packet to packet, which is the conservative reading: whether a
  SUSPENDED controller would let the program Stop is a question for the
  USB chapters and a meter.
- **A supply excursion through a PVD threshold.** The eight thresholds
  are all under both boards' fixed rails, so PVDO never changed state
  and the crossing was proved on the line and not in the analogue: what
  would measure it is a variable supply, or a part run at the bottom of
  its range.

Implemented but not bench-verified, each with what would measure it:

- **Two adjacent counter reads both lagging.** The timed site reads
  the counter twice once the line is open, because a read now and then
  lags it by up to three counts (ch32vx03/rtc.hpp): the second read
  catches a lagging first one. If both lagged past an alarm already
  due, the Stop would wait for another wake. Whether two adjacent reads
  can both lag is not measured: the RTC suite's carry loop run at the
  site's 1024 Hz, counting adjacent pairs, would measure it.
- **A match on the closed line wakes nothing from a real Stop.** Letter
  e's leg is staged awake, and the claim for a Stop rests on 2.3.3 (a
  Stop ends on an EXTI line's interrupt or event); a Stop armed with no
  deadline needs a second wake to come back from, and letter l's console
  rescue is the instrument that would measure it.
- **Letter j on the CH32V203C8T6** - a Sleep ended by TIM3's edge on
  the wire: it builds for that part and its 32 KB tier, and what would
  measure it is a wire from PA6 to PA1, which that board does not carry
  (its PA6 is a pad of SPI1's loopback node); the CH32V303CBT6's board
  has not got it either, and the letter skips there too.
- **The retention banks and the write-only bits of the CH32V20x_D8.**
  The CH32V203RB's two banks fold through the part table like the
  CH32V303's, and the kept copy serves whether that die reads the bits
  back or not; what would measure them is the suite's letter r on a
  CH32V203RB.
- **The wake-up pad as a STANDBY EXIT** - a rising edge on PA0 with EWUP
  armed ending a Standby, the thing EWUP is for. EWUP claims PA0 and the
  bit reads back (and does not outlive the reset its wake is), and edges
  on that pad driven from outside the CH32V203C8T6 while its core ran
  found WUF clear there; letter p enters a Standby and asks for the
  board's KEY on PA0 within 20 s, the RTC's alarm ending it otherwise,
  and run with a hand at the board it would measure the exit.
- **The regulator's two trims as WRITES.** `core_voltage` and
  `low_power_voltage` are read at every boot and never written by the
  suite, because what a lowered core voltage does to the maximum clock
  rate is nowhere in the documents: what would measure it is a meter
  for the saving and a rate sweep for the price.
