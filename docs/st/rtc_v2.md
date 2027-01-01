# RTC and TAMP, versions 2 and 3 of ST's real-time clock

This page is for a programmer who needs a calendar that keeps time across
resets, an alarm or a periodic wake that a sleeping chip can be woken by, or
a few words of memory that outlive the program. The block that has them is
ST's real-time clock, and three versions of it share one driver:

| Version | Chips | What is different |
|---|---|---|
| 2 | STM32F4 | the flags sit among the control bits, and the tamper inputs and the backup registers are inside the clock's own block |
| 3 | STM32G0, STM32G4 | a status, a masked status and a clear register; the tampers and the backup registers in a block of their own, TAMP |
| 3 of the STM32H5 | STM32H5 | the same as 3, with a binary counter of 32 bits, a flag the hardware can clear, and a TAMP that can hold an erase back |

The calendar, the alarms, the wake-up timer and the calibration take the same
words in the same order in all three, at other offsets, so
`brio/st/rtc_v2.hpp` is written once over the three register descriptions,
and `brio/st/tamp_g0.hpp` once over the two of TAMP. [README.md](README.md)
says what a version is and how its description is proven.

Section numbers without a document are RM0444's, the STM32G0's manual. The
same text is in RM0383 chapter 17 (STM32F4), RM0440 chapters 37 and 38
(STM32G4) and RM0481 chapters 51 and 52 (STM32H5), and a line that holds on
one of them alone names it.

What a chip decides around the block is on its family's page: the power
domain and its gate, the clock's source, the interrupt lines, the pads, how
many backup registers there are, and what was measured on it.
[STM32F4](../stm32f4/rtc.md), [STM32G0](../stm32g0/rtc.md),
[STM32G4](../stm32g4/rtc.md), [STM32H5](../stm32h5/rtc.md).

A program includes its family's `rtc.hpp` and writes the names that header
gives: `RtcDomain`, the family's own, for the domain; `Rtc` for the clock;
`Tamp`, on a chip of version 3, for the backup registers and the tampers.
`Rtc` and `Tamp` are this page's `RtcV2` and `TampG0` over the family's table
of facts, and a program names neither the templates nor the table.

The smallest use, a calendar on the 32.768 kHz crystal, set once and read:

```cpp
// The family's page says how the domain is opened and the crystal started.
if (!brio::RtcDomain::open(brio::RtcClockSource::lse)) { /* no clock */ }

if (!brio::Rtc::calendar_set()) {          // a reset does not stop the calendar
    (void)brio::Rtc::init(brio::rtc_prescalers_for(32'768),
                          {.hour = 12, .day = 1, .month = 6, .year = 27, .weekday = 2});
}
(void)brio::Rtc::wait_sync();              // the first copy of it after a reset

brio::RtcReading now{};
if (brio::Rtc::read(now)) { /* now.time.hour ... now.subsecond */ }
```

An excerpt: the crystal runs already. What decides correctness even here.
**The calendar runs on through every system reset**, so a program that calls
`init()` each time restarts a calendar that was right; `calendar_set()` is
the question to ask first. **Two locks guard the registers**: the power
control's DBP bit, clear after every reset, which `RtcDomain::open()` sets,
and the block's own key, which each verb opens and shuts around its stores.
**Every verb that waits answers**: a stopped clock is a `false` within a
bound, never a hang, and the answers are the program's to read. And **a
tamper erases the backup registers**, on the STM32G0 and the STM32G4 from
sources that a domain reset leaves armed ("The tampers" below).

## Documents of record

| Document | What it gives here |
|---|---|
| RM0383 Rev 4, chapter 17; RM0390 Rev 6, chapter 22; RM0090 Rev 22, chapter 26 (STM32F4) | version 2 |
| RM0444 Rev 6, chapters 30 and 31 (STM32G0) | version 3 and its TAMP; the section numbers of this page |
| RM0440, chapters 37 and 38 (STM32G4) | the same two chapters |
| RM0481 Rev 6, chapters 51 and 52 (STM32H5) | the STM32H5's version 3 and its TAMP |
| ES0287 Rev 6, 2.8.1 to 2.8.5 (STM32F411); ES0298, 2.10.4 (STM32F446) | the copies that can tear, a flag lost behind a latched line, the initialization entered twice |
| ES0548 Rev 3, 2.9.1 (STM32G0B1) | the initialization entered twice |
| ES0565 Rev 9, 2.13.1 to 2.13.3 (STM32H562); ES0621 Rev 3, 2.12.2 and 2.12.3 (STM32H523); ES0683 Rev 1, 2.10.1 to 2.10.4 (STM32H543, H553) | an alarm that repeats under a halted core, the copies that can be wrong, a stray timestamp, a store with DBP clear that hangs the chip |

Drivers: `brio/st/rtc_v2.hpp`, over the register descriptions
`brio/st/regs/rtc_v2.hpp`, `rtc_v3.hpp` and `rtc_v3_h5.hpp`;
`brio/st/tamp_g0.hpp`, over `tamp_g0.hpp` and `tamp_h5.hpp` in the same
directory. Test suite: `test/st/rtc_v2_suite.hpp`, for both ("The suite"
below).

## What the silicon does

**A calendar in a power domain of its own.** Seconds to years in BCD, a
weekday the block counts and never computes, a leap year every fourth; a
sub-second counter; two alarms, a wake-up timer, a trim of the clock and a
timestamp. All of it runs on RTCCLK, which is a 32768 Hz crystal, an RC
oscillator or a division of the high-speed clock, and none of it is reached
by a system reset, by Stop or by Standby. The flag INITS, `calendar_set()`,
tells a fresh boot whether the calendar it found was ever set: it is a year
that is not zero (30.6.4), so a calendar set to the year 0 reads as one never
set.

**Two locks, with different reach.** DBP, the family's, gates the whole
domain. The keys 0xCA and 0x53 in WPR open the block's own lock and any other
value shuts it (30.3.8). On versions 2 and 3 the key is over nearly every
register of the clock; on the STM32H5 over the initialization and the
calibration alone (RM0481 51.3.11), and the driver writes no key there for
the rest. On no version is it over the event flags, the tampers or the backup
registers.

**The prescalers make the second.** RTCCLK over PREDIV_A + 1 is ck_apre, what
the sub-seconds count down at; that over PREDIV_S + 1 is ck_spre, the
calendar's step. 127 and 255 make 1 Hz of 32768 Hz and are what a domain
reset leaves. A large PREDIV_A saves current and a large PREDIV_S gives the
sub-seconds a finer grain: `rtc_prescalers_for()` finds the first and
`rtc_prescalers_for_resolution()` the second.

**Initialization is a stopped calendar.** The time, the date and the
prescalers are written with INIT set, which stops the counters about two
RTCCLK cycles later (INITF). Entering it again within two cycles of leaving
corrupts the calendar, says the errata sheet of every STM32F4 and STM32G0
read (ES0287 2.8.4, ES0298 2.10.4, ES0548 2.9.1). Their workaround is to
clear BYPSHAD and wait for RSF after leaving, and `exit_init()` does it
always, on every version: one or two RTCCLK cycles, and no caller has to
remember. `exit_init_raw()` is the way out without it.

**The calendar is read through copies, or live** (30.3.9). With BYPSHAD clear
SSR, TR and DR are copies taken together, RSF says that one was taken, and
the read of SSR or TR holds the others until DR is read, so a reading ends in
DR always. With BYPSHAD set the counters are read as they run, and an RTCCLK
edge can fall between two of them, so a reading is made twice and compared.
`read()` does what the mode in force asks. Four limits:

- two readings of the copies closer than one RTCCLK cycle, a handler's and the
  program's among them, can differ in the sub-seconds by up to a second: the
  second of them may take new sub-seconds beside the old time. `wait_sync()`
  between them, or BYPSHAD set, answers it;
- the copies want a bus clock at least seven times RTCCLK, which
  `rtc_shadow_read_allowed()` prices;
- they stand still in Stop and in Standby: after one of them `wait_sync()`
  comes before a read, or BYPSHAD stays set;
- **some chips' copies cannot be trusted.** On the STM32F4 the hold can be
  missed (ES0287 2.8.2), on the STM32H523, H533, H543 and H553 a copy can be
  wrong (ES0621 2.12.2, ES0683 2.10.2). Where the family's table says so
  `init()` sets BYPSHAD, `bypass_shadow(false)` does nothing, and `read()`
  answers false until an `init()` has been made. The tables of the STM32F4, of the STM32G4 (whose
  sheet was not read) and of those four STM32H5 say so.

**An armed thing is not written.** An alarm's registers want its enable clear
and, where the version has the flag, ALRxWF up; the wake-up timer's want WUTE
clear and WUTWF up; the timestamp's edge wants its input off. The verbs switch
off, wait, write, read back and switch on again. One that finds its store did
not land - DBP is clear - answers false.

**The alarms** (30.3.6) compare the calendar's fields that their masks leave
in, and the low bits of the sub-seconds: up to 15, or 32 on the STM32H5's
binary counter. With every field masked an alarm comes each second; with *k*
bits of the sub-seconds and nothing else, every 2^*k* ticks. A comparison on
the seconds wants PREDIV_S of 3 at least by the manual's caution, and
`set_alarm()` refuses it under 2.

**The wake-up timer** (30.3.7) counts RTCCLK over 2, 4, 8 or 16, or the
calendar's second, 16 bits or 17. The first flag comes between `reload` and
`reload` + 2 ticks, because the timer starts on its own clock (30.6.6), and
every one after that `reload` + 1 apart.

**The smooth calibration** (30.3.13) leaves out up to 511 RTCCLK pulses, or
puts 512 in, in every 2^20: -487.1 to +488.5 parts per million in steps of
0.954. In the windows of 16 and 8 seconds the low bits of the count are stuck
at zero, and a value they would round is refused. The pulse more wants
PREDIV_A of 3 at least. Version 2 has a second, coarse calibration
(RM0383 17.3.10), of about 4 parts per million a step, and forbids the two
together: each verb refuses while the other is in force.

**The shift** (30.3.11) moves the calendar by a part of a second in one
operation: `subfs` ticks later, or, with `add1s`, a second less those
earlier. It is not done at once: `shift_pending()` stood for twelve ck_apre on
an STM32G0, 47 ms at PREDIV_A = 127 ([its page](../stm32g0/rtc.md)), and no
fresh copy of the calendar comes until it falls. It is refused while another
is pending, beside the reference clock, and while the counter's top bit stands, where the sum could overflow.

**The interrupt leaves through the EXTI**, and there the families differ. On
the STM32G0 and the STM32H5 the lines are direct: nothing to open but the
mask, no bit to clear. On the STM32F4 and the STM32G4 they latch: a rising
edge sets a pending bit of the EXTI's, and two sources share one. A flag that
rises between the handler's look at it and the clearing of the pending bit
makes no new edge and is lost (ES0287 2.8.3). So the handler bodies there
clear the EXTI first and then look at the flags until none stands, three
times at most.

### The tampers

A tamper is an event that erases the backup registers: a level or an edge on
a pad, or something the chip watches inside itself. Its flag stands until the
program clears it, and **while it stands the backup registers read 0 and take
nothing**. On the STM32H5 they do so too while the erase itself runs, which
takes SRAM2 with it, one AHB clock a word (RM0481 table 569 and 6.3.4): a
program that stores a word after a confirmed tamper or after `Tamp::erase()`
first waits for `RtcDomain::sram2_erasing()` to be false. That verb opens the
bus clock that the flag wants, and is not for an interrupt handler.

On the STM32G0 and the STM32G4 the internal ones come armed out of a domain
reset (31.6.1: CR1 resets to 0xFFFF0000). `Tamp::erase_source_armed()` asks
whether anything will wipe the registers; `Tamp::any_armed()` looks at the
pads alone. One internal tamper is the calendar's own end: the last second of
the year 99 raises internal tamper 5 on every version 3, and with that tamper
armed the calendar stands there until it is set again (31.6.1; measured on an
STM32G0 and an STM32H562). With it off the manuals do not say so in as many
words; version 2 goes on to the year 0.

A pad is watched in one of two ways. The edge detector has no filter and no
clock. The filtered one samples the pad at a rate, after a precharge by the
block's own pull-up, and fires on two, four or eight samples in a row. One
bit names the active side for both, with opposite senses (31.6.2), which is
why its two values are called `low_level_or_rising_edge` and
`high_level_or_falling_edge`. One filter serves every input, and it is not
changed while one is armed.

What a detection does differs:

| | Version 2 | TAMP of the STM32G0, STM32G4 | TAMP of the STM32H5 |
|---|---|---|---|
| inputs on pads | 1 or 2 | 2 or 3 | not offered |
| can leave the registers alone | no | an input (`erase_backups = false`) | an internal one, in the potential mode: it blocks them, and the program erases or not |
| can be masked, as a trigger alone | no | an input, with the filter | no |
| its interrupt | one enable for all | one each | one each |
| what else it erases | nothing | nothing | SRAM2, the instruction cache's content, more (RM0481 table 569) |

On version 2 `tamper_arm()` therefore refuses `erase_backups = false`, `masked`
and `interrupt`: the request cannot be met, and arming it otherwise would
erase what the program meant to keep.

### The silicon's offer

| Feature | Taken? | Why |
|---|---|---|
| the calendar, its copies and BYPSHAD | used, both | `read()` follows the mode in force |
| the two alarms, the wake-up timer on its five clocks | used | |
| the binary and mixed modes, SSCLR, ALRxFCLR, WUTOCLR (STM32H5) | used | a counter of 32 bits, an alarm that is its period, flags that clear themselves |
| the smooth calibration, its three windows; the coarse one of version 2 | used | |
| the shift, the summer hour, the reference clock | used | |
| the timestamp: a pad, a tamper, the switch to VBAT | used | |
| the outputs: the calibration's, the alarms' | used | |
| the 12-hour format | declined | `set_calendar()` clears FMT; a program that shows AM and PM converts |
| the inputs, the active tampers and the filter of the STM32H5's TAMP | declined | they belong with the secure half of the chip, which brio does not run |
| the secure and privileged registers (STM32H5) | declined | TrustZone is off in brio's STM32H5 programs |

## Types and verbs

Plain types, the same on every version. Each has a check that a program can
ask at compile time.

| Type | What it holds |
|---|---|
| `RtcDateTime` | hour, minute, second, day, month, year 0..99, weekday 1 (Monday) to 7; `rtc_datetime_valid()` |
| `RtcReading` | a time and the sub-seconds as SSR held them, counting down |
| `RtcPrescalers`, `RtcSetup` | the two divisors; with the counter's mode and BCDU |
| `RtcAlarm`, `RtcAlarmId` | an alarm's fields and masks, each masked as made; a or b |
| `RtcWakeupClock` | `div16`, `div8`, `div4`, `div2`, `ck_spre`, `ck_spre_high` |
| `RtcCalibration`, `RtcCoarseCalibration` | the trims; `rtc_calibration_ppb()` says what one is worth |
| `RtcOutput`, `RtcCalibOutput` | which flag, which division, on the output pad |
| `TamperConfig`, `TamperInput` | the filter; one input |
| `RtcFlag`, `TampFlag` | one bit an event |

`Rtc`, by what a program is doing:

| Verbs | What they do |
|---|---|
| `init(setup, time)`, `init(prescalers, time)`, `init<setup>(time)` | the whole start; false for a value out of range, with nothing written, and when a flag never came |
| `calendar_set()`, `wait_sync()` | was it ever set; wait for a fresh copy |
| `read(out)`, `subsecond()`, `time_of_hour_ms()`, `elapsed_ms(from, to)` | the calendar; the sub-seconds alone; the milliseconds of the hour, for timing a sleep |
| `enter_init()`, `set_prescalers()`, `set_calendar()`, `set_mode()`, `reference_clock()`, `exit_init()` | the start by its steps; each setter is refused outside the mode |
| `set_alarm(id, alarm, interrupt)`, `clear_alarm(id)`, `alarm_enabled(id)` | an alarm, its interrupt and its EXTI line |
| `set_wakeup(clock, reload, interrupt)`, `clear_wakeup()` | the wake-up timer |
| `calibrate()`, `calibration()`, `coarse_calibrate()` | the trims |
| `shift(add1s, subfs)`, `shift_hour(add)`, `daylight_flag()` | a part of a second, the summer hour and its note |
| `timestamp_enable()`, `timestamp_interrupt()`, `timestamp_on_tamper()`, `timestamp_internal()`, `timestamp()` | the timestamp |
| `alarm_output()`, `calibration_output()`, `output2()` | the pads |
| `flag()`, `clear_flags()`, `status()`, `masked_status()` | the event flags, on every version one mask |
| `isr()`, or `alarm_isr()`, `wakeup_isr()`, `tamper_stamp_isr()` | the handler bodies, for the vectors the chip has |
| `irq()`, or `alarm_irq()` and its two siblings; `wake_line_open()` | the lines, for the NVIC and the EXTI |
| `backup()`, `tamper_*()`, `timestamp_pad()` | version 2's backup registers and tampers |
| `unlock()`, `lock()`, `calr_unprotected()`, `exit_init_raw()` and the raw readbacks | for a test; an application calls none |

`Tamp`: `backup(n)` and `backup(n, word)`, and `backup<n>()` checked at
compile time; `arm()`, `disarm()`, `filter_config()` for the inputs;
`internal_tamper(y, on)` for the internal ones, by the manual's number;
`erase_source_armed()`; `flag()`, `clear_flags()`; and the handler body
`isr()`, or `tamper_stamp_isr()` on the STM32G4, where the timestamp and the
tampers share one latched line and must be served together. The STM32H5's has
`block()`, `erase()`, `backup_sram_protected()` and `counter()` beside.

A verb that a version cannot serve does not exist there, and a value it cannot
take is refused: at compile time in the forms with the value between angle
brackets, with a `false` otherwise.

**Which context.** The configuring verbs are read-modify-writes and some wait,
so they are for setup or an active object's handler. An interrupt handler may
call the handler bodies, `flag()`, `clear_flags()`, `read()`, `subsecond()`,
`timestamp()` and `backup()`. Interrupts are masked in one place, over the
three loads that `read()` makes of the copies: a handler's reading among them
would end their hold, and a time of before midnight could meet a date of after.

## How to use it

Each is an excerpt over a domain that is open and a calendar that runs.

**An alarm at half past seven every morning**, on a chip with one RTC vector:

```cpp
constexpr brio::RtcAlarm wake{.hour = 7, .minute = 30, .second = 0,
                              .mask_hours = false, .mask_minutes = false, .mask_seconds = false};
if (brio::Rtc::set_alarm<wake>(brio::RtcAlarmId::a)) {   // the interrupt and its EXTI line with it
    brio::Nvic::enable(brio::Rtc::irq());
}

extern "C" void RTC_IRQHandler() {                       // the name is the chip's
    if ((brio::Rtc::isr() & brio::RtcFlag::alarm_a) != 0u) { /* post an event */ }
}
```

On the STM32F4 and the STM32G4 the line is `Rtc::alarm_irq()` and the body
`Rtc::alarm_isr()`.

**A wake every second**, without the calendar: 2048 ticks of RTCCLK / 16.

```cpp
(void)brio::Rtc::set_wakeup<brio::RtcWakeupClock::div16, 2047>();
```

The handler has to clear each flag before the next rises: a late one is not
served late, it takes the next one's place.

**A trim.** A crystal found 36 parts per million fast:

```cpp
static_assert(brio::rtc_calibration_ppb({.minus = 38}) == -36'239);
(void)brio::Rtc::calibrate({.minus = 38});
```

**A note for the next boot**, version 3's and version 2's:

```cpp
brio::Tamp::backup<0>(0x5F4B4231u);     // STM32G0, STM32G4, STM32H5
brio::Rtc::backup<0>(0x5F4B4231u);      // STM32F4
```

**The time of an event on the RTC_TS pad.** The registers hold it while the
flag stands, so a handler reads them before the body clears it:

```cpp
(void)brio::Rtc::timestamp_enable(true);     // the rising edge
brio::Rtc::timestamp_interrupt(true);

extern "C" void RTC_IRQHandler() {
    const brio::RtcReading when = brio::Rtc::timestamp();   // first
    if ((brio::Rtc::isr() & brio::RtcFlag::timestamp) != 0u) { /* `when` */ }
}
```

`timestamp_enable()` answers true when the change can raise a flag nobody's
edge made, which an input switched off as it watched the falling edge does on
the STM32H5 (ES0565 2.13.3, ES0621 2.12.3): the program clears it some
milliseconds later.

**A tamper input that spares the registers**, version 3's:

```cpp
(void)brio::Tamp::filter_config({.filter = brio::TamperFilter::samples4,
                                 .sampling = brio::TamperSampling::div256});
(void)brio::Tamp::arm({.index = 2, .trigger = brio::TamperTrigger::high_level_or_falling_edge,
                       .erase_backups = false, .interrupt = true});
brio::Tamp::wake_line_open();
brio::Nvic::enable(brio::Tamp::irq());
```

**A stopwatch of 32 bits** at 32768 Hz, the STM32H5's:

```cpp
constexpr brio::RtcSetup free = brio::rtc_binary_setup_for(32'768, brio::RtcMode::binary, true);
(void)brio::Rtc::init<free>();
const uint32_t from = brio::Rtc::subsecond();
// ...
const uint32_t ticks = from - brio::Rtc::subsecond();     // it counts down
```

## What it costs

A reading is one load of CR, one of the status and the three of SSR, TR and DR
through the copies, these three under the interrupt mask; live, one of CR and
six at least. `subsecond()` is two or
three. A handler body on a direct line is a load of the masked status, a store
of the clear register and the loads until the flag reads clear. On a line that
latches it is a store to the EXTI and two looks at least, each a load on the
STM32G4 and three on version 2, which has no masked status. The cycles
measured are on the families' pages.

`init()` takes some eight RTCCLK cycles, 250 us at 32768 Hz, with interrupts
on; `set_alarm()` and `set_wakeup()` about two, where they wait. A calibration
over one that is still being taken waits up to three ck_apre (30.3.13), 12 ms
with PREDIV_A 127, so it is no verb for a loop.

## The suite

One suite judges both drivers for every chip that carries the blocks:
`test/st/rtc_v2_suite.hpp`. It is written against the manuals' description and
asks nothing of the core that runs it. A time is judged in RTCCLK cycles, with
the calendar's second made 64 of them, so that a month's end takes
milliseconds. **It passes on the blocks' models, and on an STM32H562 for
version 3 and its TAMP**, but for the tamper inputs of letter `k`, which that
board's desk gives no pad.

| Letter | What it judges |
|---|---|
| `a` | the two locks: the keys, right and wrong; the lock shut after each verb; the domain's gate, and the verbs that say the store was lost |
| `b` | the writable bits of the alarms' and the wake-up timer's registers, and the bits the other verbs write and take back |
| `c` | the initialization: what it takes, what is refused outside it, its length, twenty in a row |
| `d` | the calendar's boundaries: every month's end, both Februaries; the century on version 2, and on version 3 that the calendar stands at its end or begins the next, which is printed |
| `e` | the reading: 400 through the copies and 400 live, each held against the last and the desk's counter |
| `f` | both alarms: each field right, wrong, and wrong and masked; the sub-seconds' period and phase |
| `g` | the alarms' interrupt: both at one instant, one tick and two apart, none lost; one without its interrupt left to the program |
| `h` | the wake-up timer on its five clocks, each period timed |
| `i` | the shift by its length, that it ends, the refusals, the summer hour; how long it was pending is printed |
| `j` | the calibration's effect in a second, and what it refuses |
| `k` | the tampers: the internal one of the calendar's end, where the calendar then stands; an input on a pad that idles at a level: the erase, what spares the registers, the filter's time, the mask |
| `l` | the timestamp of a tamper; a second event leaves the first |
| `m` | the backup registers; on the STM32H5 the block, the erase, the counter |
| `n` | the STM32H5's binary counter and its mixed mode |
| `o` | the outputs on their pad, where the desk has one |

**On a PC** the models `brio/host/sim_rtc_v2.hpp` and
`brio/host/sim_tamp_g0.hpp` are written from the manuals. The suite runs on
four machines, one a family, each under four cores, from one that reads a
register in two cycles to the slowest the copies allow. The models list each
rule of the manual the driver breaks on the way, and one is a failure. Then the
letters run as on a board, one after the other with no reset between, twice in
order and once from the last to the first, on a console that takes a board's
time: 115200 baud behind a ring of 256 bytes. Letters `h` and `n`, whose times
depend on where the block's dividers stand, begin from eight places of them.
The same program then stages on the models what a board cannot be asked for: a
system reset under a running calendar, RTCCLK stopped under each verb that
waits, the edges of the timestamp's and of the tampers' pads, the switch to
VBAT, and the races: midnight, or a flag that rises, at every phase against
the loads and stores of a reading, of a clearing and of a handler body.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_rtc_v2)
build-cmake/host/test_st_rtc_v2
```

The suite's own strength was measured by breaking the two drivers on purpose:
of 118 changes, 116 fail it. Of the other two, one takes away a comparison
that another covers, and one a clear of RSF that the manual makes needless and
a measurement on an STM32H562 does not ([its page](../stm32h5/rtc.md), "Bench
findings"), which the models do not show.

**On a board** it is the application `test_st_rtc_v2` of the family's project.
**It needs no wire.** It opens the domain on the crystal, waiting for it up to
four seconds, keeps the calendar and the backup registers and puts them back,
late by its own length. A domain found on another clock is reset first, with
all it held. PC13, where the board has nothing against it, is the tamper input
that idles under its pull-up; PB2 shows the outputs on the STM32H5 and the
STM32G4.

**What it leaves out on a board**: what the paragraph above stages on the
models; the effect of the reference clock, which wants 50 or 60 Hz on a pad;
the filter at more than two samples; the errata, staged; the wake from a
sleep, which each family's power suite has; the costs.

## Bench findings

What the suite prints and the manuals leave open, on an STM32H562RGT6:

- **The century's end, its internal tamper off: the calendar stands** at
  99-12-31 23:59:59, as it does with the tamper armed.
- **A shift is pending** (SHPF) for 6 RTCCLK cycles at most with PREDIV_A = 0,
  and for 767 with PREDIV_A = 127, six periods of ck_apre.

The rest is on the families' pages
([the STM32H5's](../stm32h5/rtc.md), "Bench findings").

## Not covered yet

**Driver gaps:**

- the STM32H5's tamper inputs, active tampers and secure registers, and the
  12-hour format: declined above;
- the triggers the alarms and the wake-up timer can give a DMA or a timer:
  born with the first transfer that is paced by one.

**Implemented, not run on silicon in this form:** version 2 (the STM32F4), and
the version 3 and the TAMP of the STM32G0 and of the STM32G4. The families'
pages have what was measured on their chips with the same sequences.

**Judged on no model either:**

- the reference clock's effect. The bit, its conditions and its refusals are
  judged; the model does not follow a reference. The STM32G0's page has a
  measure of it;
- the coarse calibration's effect, which takes 64 minutes to show;
- an underflow of the 32-bit counter, 36 hours at 32768 Hz: its flag is in the
  set and its interrupt's enable is judged.
