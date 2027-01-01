# RTC and the backup registers - the clock that outlives everything else (STM32G0)

The STM32G0's real-time clock is version 3 of ST's block, with the tamper
and backup block TAMP beside it, and their drivers and their document are the
version's: **read [../st/rtc_v2.md](../st/rtc_v2.md) first**, for the
calendar, the alarms, the wake-up timer, the trims, the timestamp, the
tampers, the verbs and the examples. This page holds what the STM32G0 decides
around them: `RtcDomain`, the power domain they live in with its lock, its
clock's source and its crystal; the interrupt lines; the pads; and what was
measured on each chip.

The smallest use, the calendar on the crystal:

```cpp
// The domain is locked at every reset, and RTCSEL is one-way: a board
// whose domain came up on another source must be wiped first, which
// costs the calendar and the backup registers.
if (brio::RtcDomain::selected() != brio::RtcClockSource::lse) {
    brio::RtcDomain::reset();
}
brio::RtcDomain::lse_enable(true);
if (!brio::RtcDomain::lse_wait_ready()) { /* no crystal on this board */ }
brio::RtcDomain::open(brio::RtcClockSource::lse);

brio::Rtc::bypass_shadow(true);        // no RSF dance after a Stop
brio::Rtc::init(brio::rtc_prescalers_for(32768),
                {.hour = 12, .day = 1, .month = 6, .year = 24, .weekday = 6});

brio::RtcReading now{};
if (brio::Rtc::read(now)) { /* now.time, now.subsecond */ }
```

What decides correctness even there. The domain's lock, PWR_CR1.DBP, is
cleared at every system reset (`open()` takes it). The clock source is a
one-way choice until the domain is reset, and the reset costs the calendar,
the alarms and the five backup words; on the Nucleo-G0B1RE the domain comes
up on the internal low-speed oscillator with the RTC already enabled, so a
program that wants the crystal wipes the domain once, while on the
Nucleo-G071RB it comes up empty and needs no wipe ("Bench findings" below).
And a domain reset arms four internal tamper detectors, every one of which
erases the backup registers: `Tamp::erase_source_armed()` is the question to
ask before trusting them. The one vector, `RTC_TAMP_IRQHandler`, serves both
blocks, and a late acknowledgement of the wake-up timer's interrupt deletes
the next interval (a finding below).

## Documents of record

RM0444 Rev 6: 5.2.5, 5.2.6, 5.2.12 and 5.4.23 (the RCC's side of the domain),
4.1.2 (the power control's), the interrupt table (12.3, table 61) and the
EXTI lines (table 65), 25.6.18 (TIM16's input multiplexer); chapters 30 and 31
are the version's page's. Errata: ES0548 Rev 3 2.2.1 and 2.2.11 (live, and
reasons to prefer the crystal), 2.2.6 (live, no way around) and 2.9.1, whose
workaround is in the version's driver.

Code: `stm32g0/rtc.hpp`, the domain, the family's table of facts and the
names. Family fixture: `test/family_stm32g0/rtc.cpp` and the units that must
not compile, under `brio check stm32g0`. Test suites: the version's,
`test_st_rtc_v2`, which no STM32G0 has run ([../st/rtc_v2.md](../st/rtc_v2.md),
"The suite"); `test_stm32_rtc` for the domain and its oscillators.

## What this chip decides

| | |
|---|---|
| registers | RTC at 0x4000 2800, TAMP at 0x4000 B000, on the APB clock RTCAPBEN gates |
| interrupt | one vector for both blocks, `RTC_TAMP_IRQHandler` (line 2) |
| EXTI | line 19 (RTC) and line 21 (TAMP), both direct |
| backup registers | 5 |
| tamper inputs | 3 on the STM32G0B1 and the STM32G0C1, 2 elsewhere |
| internal tampers | 3 to 6 on every part whose header has them: the LSE's monitor, the HSE's, the calendar's end, ST's read-out |
| copies of the calendar | sound: BYPSHAD is the program's choice |

**The RTC lives in a power domain of its own.** VBAT supplies it, the LSE
crystal and the PC13..PC15 pads when VDD is gone (4.1.2); a system reset does
not reach it (30.3.10); Stop, Standby and Shutdown do not stop it (table 155).
`PWR_CR1.DBP` gates the whole of it - RCC_BDCR, every RTC register and every
backup register - and is clear after every system reset.

**RTCSEL is one-way until the domain is reset.** 5.4.23: "Once the RTC
clock source is selected, it cannot be changed anymore unless the RTC
domain is reset, or unless a failure is detected on LSE (LSECSSD is set)".
`RtcDomain::select()` therefore returns a bool and
answers false rather than writing a field the silicon ignores, and
`RtcDomain::reset()` - RCC_BDCR.BDRST - is a separately spelled verb
because of what it costs: the calendar, the prescalers, both alarms, the
wake-up timer, the calibration and THE FIVE BACKUP REGISTERS. Its
sequence is ES0548 2.2.11's own (write 0x0001_0000, read it back so the
pulse is long enough, write 0). After a failure that the LSE's clock-security
system detected, the calendar can go on without the crystal (5.2.10):
`lse_css(false)`, `lse_enable(false)`, `select(RtcClockSource::lsi)`. The LSE
itself is held until a domain reset, and `select()` refuses it.

**The interrupt is one vector and the EXTI is already open.** Table 61
gives RTC and TAMP one line; table 65 makes EXTI 19 (RTC) and 21 (TAMP)
DIRECT lines - no trigger selection, no pending bit, nothing to clear -
and EXTI_IMR1 comes out of reset with both already unmasked. So 4.3.10's
instruction to "configure the EXTI Line 19 to be sensitive to rising
edge" describes a register bit this device has not got; what a wake
really needs is the RTC's own interrupt enable, the NVIC line, and the
IMR bit that is already there.

**Why RCC_BDCR lives in this file and not in `clock.hpp`.** One
register, one owner, as everywhere in brio - and here the owner is the
RTC domain rather than the clock tree, for three reasons: BDCR is
unreachable without PWR_CR1.DBP, so its access discipline is this
domain's; RTCSEL is one-way, and a clock verb whose consequence can only
be undone by wiping a calendar belongs beside the calendar; and the same
register carries RTCEN, LSE and BDRST, which are this chapter's subject
matter. The day `ClockSource::lse` is built, the clock task will ASK
this type for a running LSE rather than start one behind its back.

## Types and verbs

- `RtcDomain` - the gate and the clock. `pwr_bus_clock`, `apb_clock`
  (RTCAPBEN, the register bank's own enable, distinct from RTCEN),
  `unlock`/`unlocked` (DBP), `bdcr()`, `reset()` (BDRST, and what it
  costs), `lse_enable`/`lse_ready`/`lse_wait_ready`, `lse_drive` (a
  setter that REFUSES a raise under a running crystal, 5.2.5),
  `lse_bypass` (refused unless the oscillator is stopped), `lse_css`
  (one-way, with the chapter's own preconditions enforced: the LSE and the
  LSI on and ready, RTCSEL chosen), `lse_css_failed`, `select`/`selected`
  (one-way, but after that failure), `enable`/`enabled` (RTCEN), `lsco`, and
  `open(source, wipe)` - 4.1.2's whole sequence in one call; with `wipe` true
  it resets the domain where another source stands and cannot be left, and a
  domain with no source yet is not reset. Publishes `css_exti_line` (31) and `lse_tim16_ti1_code` (2).
- `RtcClockSource` {none, lse, lsi, hse_div32}, `LseDrive` {low,
  medium_low, medium_high, high}.
- `Rtc`, `RtcFlag`, `Tamp`, `TampFlag`: the version's
  ([../st/rtc_v2.md](../st/rtc_v2.md), "Types and verbs"). `Rtc` publishes one
  thing more, `wakeup_tim16_ti1_code` (3), the wake-up line on TIM16's input.
- `tamper_flag(index)`, `internal_tamper_flag(y)` and
  `tamper_input_valid(input, filter)`: the version's, for this part's inputs.

## How to use it

```cpp
#include "stm32g0/rtc.hpp"

// The domain is locked at every reset, and RTCSEL is one-way: a board
// whose domain came up on another source must be wiped first, which
// costs the calendar and the backup registers.
if (brio::RtcDomain::selected() != brio::RtcClockSource::lse) {
    brio::RtcDomain::reset();
}
brio::RtcDomain::lse_enable(true);
if (!brio::RtcDomain::lse_wait_ready()) { /* no crystal on this board */ }
brio::RtcDomain::open(brio::RtcClockSource::lse);

brio::Rtc::bypass_shadow(true);        // no RSF dance after a Stop
brio::Rtc::init(brio::rtc_prescalers_for(32768),
                {.hour = 12, .day = 1, .month = 6, .year = 24, .weekday = 6});

// One coherent look at the calendar.
brio::RtcReading now{};
if (brio::Rtc::read(now)) { /* now.time, now.subsecond */ }

// A periodic wake-up every 250 ms, and the vector that answers it.
brio::Rtc::set_wakeup(brio::RtcWakeupClock::div16, 512);
brio::Nvic::enable(brio::Rtc::irq());

extern "C" void RTC_TAMP_IRQHandler() {
    (void)brio::Rtc::isr();
    (void)brio::Tamp::isr();   // one vector, two blocks
}
```

## Bench findings

Measured on the Nucleo-G0B1RE at 64 MHz unless a line names another chip, by
sequences of the register accesses the version's driver makes; that driver
itself has not run on this chip. Nothing was wired: TIM16's input
multiplexer reaches LSI, LSE and the RTC's own wake-up signal (25.6.18), so a
64 MHz capture channel weighs all three against the core clock with no pad.

- **THE NUCLEO'S X2 CRYSTAL IS FITTED AND IT RUNS**: LSE starts, LSERDY
  rises, and the period measures **32703 Hz against the core** - 1983 ppm
  from 32768, which is the CORE's own error (inside DS13560 table 44's band
  for HSI16, -1.85..+1.56 %) and not the crystal's. Sixty-four consecutive
  periods span 1952..1968 timer ticks, so the instrument resolves a 32 kHz
  period to a handful of core cycles.
- **LSI measures 32586 Hz on this die**, and that confirms the figure
  `test_stm32_platform` derived from an IWDG time-out (32536 Hz) by a
  completely different route - a period capture against a watchdog's
  coarse reset. The two agree to 1.5 per mille.
- **AN UNFILTERED CAPTURE OF AN INTERNAL CLOCK LINE IS NOT A
  MEASUREMENT, AND ITS ERROR IS TWO-SIDED.** With ICyF = 0 the intervals
  scatter in BOTH directions against a 1965-tick period; with ICyF = 8
  they sit at 1968 with 63 of 64 samples in a narrow band. The two
  settings agree on the PERIOD to 1524..2032 ppm over five runs, so what
  the filter buys is robustness and not a different number - and it is
  needed on the CRYSTAL too, which is why this is a fact about the
  capture path and NOT about ES0548 2.2.1.

  **The two tails are different mechanisms and the second one is not
  obvious.** A missed edge - the capture flag standing while a polling
  loop that also serves a console is elsewhere, the next capture
  overwriting CCR - hands back the distance between edges that are not
  neighbours, and LENGTHENS an interval: seen at up to 62188 ticks on
  the filtered leg. But the BARE leg also OVER-captures, and an extra
  edge SHORTENS one: across five z runs the bare leg's shortest interval
  sat 4, 5, 49, 353 and 754 ticks below the filtered median. So the
  shortest sample is NOT "the period seen from below", and neither a
  mean (dragged up by the long tail) nor a minimum (dragged down by the
  short one) estimates this period. **The MEDIAN does** - it is the one
  statistic both tails have to outnumber - and it is stable to a tick
  run to run where the extremes move by tens of thousands. This is what
  `test_stm32_rtc` quotes and what its band is anchored on.
- **WHAT TISEL CALLS "RTC WAKE-UP" IS THE MASKED INTERRUPT LINE, NOT A
  PULSE.** It rises with WUTF and stays up until the flag is
  acknowledged, so a capture channel sees exactly one edge per
  acknowledgement - and an acknowledgement that arrives late does not
  shorten an interval, it DELETES the next one. 25.6.18's own footnote
  ("requires to enable the RTC interrupt") is the same fact from the
  other side. Measured through the RTC's own vector, the four divided
  clocks come out exact: RTCCLK/16, /8, /4 and /2 all give 31316..31320
  us for 1024 RTCCLK against 31250 predicted, i.e. 2100 ppm, which is
  again the core's error against the crystal.
- **THE FIRST ASSERTION OF WUTF IS SHORT, exactly as 30.6.6 warns**: a
  ck_spre wake-up of two counts measures 1032 ms on its first period and
  2005 ms on every one after it (judged: the period inside table 44's
  band for the HSI16 the kernel tick runs on, the first period at least
  one count and no longer than the period).
- **THE SMOOTH CALIBRATION DOES NOT REACH THE DIVIDED RTCCLK WAKE-UP
  CLOCKS.** On ck_spre the full swing between CALP and CALM = 511
  measures **734..1244 ppm** over ten runs where 30.3.13's range is 975
  (-487.1 .. +488.5), with CALM lengthening the second and CALP
  shortening it every time; the size is printed, not judged, because
  its two legs are weighed seconds apart on a ruler over HSI16, whose
  wander over seconds no table bounds. The same two
  settings measured on a wake-up period built from RTCCLK/16 give 62657
  ticks BOTH TIMES - a swing of exactly zero. The calibrator masks
  pulses into the PRESCALERS, so the calendar moves and the divided
  wake-up clocks do not; no chapter says so, and an application pacing
  something off RTCCLK/16 should know its period is uncalibrated.
- **CALP IS REFUSED WHILE PREDIV_A IS UNDER 3** (30.3.13's "Calibration
  when PREDIV_A < 3": the bit "can not be set to 1" then): `calibrate()`
  answers false for it. The silicon
  drops such a CALP in silence (measured on the STM32F446's twin block,
  [../stm32f4/rtc.md](../stm32f4/rtc.md)), and the RTC domain keeps
  whatever split a program before left in it.
- **An alarm lands AT its match**, not a whole period after it - the
  opposite of the SAM's counter compare: alarm A on a seconds match
  fired with the calendar reading second 5, 0 ms into it, and a
  sub-second alarm at half a second fired 500 ms into its second.
- **The calendar's boundaries are all exact in one second each**:
  midnight, the end of a 30-day month, 28 February into 29 February in a
  leap year and into 1 March in a common one, and the end of a year -
  with the weekday advancing correctly through every one. ADD1H and
  SUB1H move the hour and come back, and **they take effect in the NEXT
  SECOND** (30.6.7's last sentence).
- **A shadow re-synchronization is one RTCCLK period** (under a
  millisecond of kernel tick), and 2000 coherent readings cost 10 ms
  through the shadows against 11 ms bypassing them - so on this family
  the bypass mode's double-read is about as cheap as the shadow's single
  one, and what it really buys is the deleted RSF dance after a Stop.
- **ES0548 2.9.1 did NOT reproduce** in sixteen unguarded back-to-back
  initialization entries, against sixteen guarded ones that also did
  not. Recorded as unreproduced, not disproved: it is a race, sixteen
  tries is not a proof, and the workaround costs one RTCCLK period.
- **The two locks have different reach**, measured: a write to a backup
  register with DBP clear is dropped and the same write with DBP set
  lands; a write to a protected RTC register with
  DBP set and no key is dropped; and a write to a BACKUP register lands
  with the RTC's key never written and is dropped with DBP clear. So the
  RTC's WPR does not cover chapter 31's registers.
- **The five backup registers and the calendar survive a real reset**
  (letter `v` of `test_stm32_rtc`): all five words come back bit for bit
  after a software reset, RCC_BDCR still names its source, INITS still
  stands, and the calendar has kept counting across the reset and across a
  reflash.
- **This board's domain comes up on LSI with RTCEN set** (RCC_BDCR
  0x8200 on a board that has never been told otherwise), which is what
  [reset.md](reset.md) sees from the other side and what makes
  ES0548 2.2.1's precondition - LSI clocking the RTC - true here by
  default. Moving to the crystal takes a BDRST first.
- **RTC_REFIN really drags the calendar onto an outside reference.**
  The reference is a GPIO-driven PB15 paced by TIM2, so it
  is the CORE's second, and the calendar's is the crystal's: with
  REFCKON clear a calendar second measures 64131086 TIM2 ticks, and with
  a 50 Hz reference on the pad it measures 64006056 against the
  64000000 that fifty reference periods are by construction. A 60 Hz
  reference gives 64004301 against 63999960 - one detector, both of the
  chapter's mains rates, the same corrected second. Each is judged
  within 94000 ticks of the reference's second, a bound derived from
  30.3.12's narrow window: every corrected update lands within 1.5
  ck_apre periods of a reference edge, and a mean of eight spans is its
  two end stamps' difference over eight. The two legs need the core and
  the crystal to agree within that same window (a reference made on the
  core walks out of it in one second otherwise); DS13560 table 44 lets
  the HSI16 sit three times farther off, so a die that does is skipped
  with the figure, where this one sits about 0.2 % apart. And the
  control is the strongest part: **a HALTED reference gives the
  crystal's second back with REFCKON still set** (64126458 ticks, judged
  on the crystal's own band, its distance from the first leg's figure
  printed), so the correction is an EDGE and not a mode, exactly as
  30.3.12's "the calendar is updated continuously based solely on the
  LSE clock" says.
- **The correction is quantized at one ck_apre period**, which nothing
  states but the mechanism implies: 30.3.12 reloads the ASYNCHRONOUS
  prescaler, so a corrected second's spread across four measurements is
  about 250000 TIM2 ticks - 3.9 ms, one ck_apre at the default pair -
  where the uncorrected second's spread is 12000.
- **The reference correction can make the sub-second counter SKIP ITS
  ZERO.** A calendar update is normally 0 followed by PREDIV_S; under
  REFCKON the prescaler reload produces its ck_apre edge early, and a
  loop polling RTC_SSR every microsecond steps straight over the zero.
  The symptom is a corrected second measured as exactly twice its
  length. The reliable criterion is an ARRIVAL at PREDIV_S from anywhere
  else, which is the only way the counter can reach its top.
- **RTC_SSR read directly (BYPSHAD set) can be caught mid-transition**,
  and one load is not enough: two consecutive loads that agree are the
  cheapest coherent reading, which is what `subsecond()` makes.
- **The sub-second shift, timed as a length**: with the
  default prescalers one SUBFS unit is 1/256 s, and a shift of 64 makes
  the one second it lands in exactly a quarter longer (80170757 ticks
  against a base of 64128144, where a quarter is 16032036). ADD1S with
  SUBFS 0 adds a whole second to the calendar and moves no sub-second at
  all; ADD1S with SUBFS 64 does both at once, which is the register's
  only atomic ADVANCE. **SHPF stands for about 47 ms** - 46970 us over
  44161 polls, and 46963 us in another run - which is a great deal
  longer than the "as soon as the shift operation has been executed" of
  30.6.10 suggests to a reader. Writing SUBFS clears RSF, as the same
  paragraph's note says.
- **A shift must not be issued at a calendar boundary.** SUBFS is ADDED
  to a counter whose top is PREDIV_S, so a shift issued just after a
  reload leaves SS above the top and the counter then walks DOWN through
  PREDIV_S on its way - which any "arrived at the top" detector reads as
  an update that has not happened. Issued at half a second it stays
  inside the range. 30.3.11's caution about SS[15] is the same fact one
  register wider.
- **TAMP_CR1 comes out of a domain reset with FOUR INTERNAL TAMPERS
  ARMED**. 31.6.1 gives the register the reset value
  0xFFFF0000 and bits 18..21 of that are ITAMP3E..ITAMP6E - LSE
  monitoring, HSE monitoring, the calendar overflow and the ST
  manufacturer readout - every one of which erases the backup registers
  and none of which has a NOERASE bit. Measured on a board that had
  never been told anything about tampering. `Tamp::any_armed()` reads
  the EXTERNAL half only and answers "none" over that reset value;
  `erase_source_armed()` is the question that matters.
- **ARMING A TAMPER INPUT TAKES THE PAD, pulls and all**, which ch. 31
  does not carry. A PA0 driven high by its own port reads 1 in IDR
  before TAMP2E is set and 0 the instant it is, with MODER untouched;
  the internal pulls go the same way. So **no program on this board can
  put an EDGE on a tamper input**, and the "the EXTI sees a pad its
  owner drives" technique has no twin here. What is left is a pad the
  OUTSIDE world holds: TAMP_IN1 is PC13, which carries the user button
  and its external pull-up, and over a pad at a standing active level
  the filtered detector starts its sample train when it is ARMED - so
  the latency from the arming to the flag IS the filter's own N/f.
- **The filter and the sampling rate, measured that way**: 2, 4 and 8
  samples at 128 Hz cost 17465 / 35211 / 66523 us against the 15625 /
  31250 / 62500 the counts and the rate predict, each inside one sample
  period; and two samples at 128 / 32 / 8 Hz cost 19464 / 43032 /
  136944 us. The residue in both is the sampler's own phase at the
  moment of arming, which nothing here controls.
- **31.3.4's caution about the edge detector DOES NOT REPRODUCE.** An
  edge detector armed over a pad already at the active level fires in
  NEITHER polarity (half a second each way), so on this silicon
  TAMPFLT = 00 is an edge detector and not a level one - and since no
  edge is reachable, the edge mode's own latency is not measured here.
- **TAMPPUDIS is real, and it is what makes an unheld pad readable
  either way**: a free PA0 with an active-low detector and the precharge
  ON never fires in a second, and with the precharge OFF the floating
  node drifts down and fires in 349215 us. The pull-up is the block's
  and it wins against nothing at all. The contrast needs a node that
  drifts DOWN, which is the node's business and not the block's.
- **TAMPxMSK outranks the erase**: a masked detector's flag stays clear
  in TAMP_SR over a detection that fires in milliseconds unmasked, and
  the five backup registers survive it although the same configuration
  ASKED to erase them.
- **A tamper fills the timestamp registers with no RTC_TS pad anywhere
  in it** (TAMPTS), to the second of the running calendar. And **TAMPTS
  costs a FILTERED detector nothing**: 19507 us without it against
  19557 with, because 31.3.4's three latency rows are ALTERNATIVES and
  not a sum - a detector already paying the filter's 3 ck_apre pays no
  second helping.
- **A DETECTED TAMPER ERASES ALL FIVE BACKUP REGISTERS**, which is the
  chapter's default.
- **The calendar's own overflow IS a tamper**: 99-12-31 23:59:59 raises
  ITAMP5F, erases the backup registers like any external one, and
  freezes the calendar where it stopped. **A frozen calendar is not a
  dead one** - writing it in initialization mode starts it again, which
  31.6.1's "the calendar is then frozen and cannot overflow" does not
  say. ITAMP3 (LSE monitoring) over a healthy crystal and ITAMP6 stay
  quiet; ITAMP4 watches an HSE this board does not run and stayed quiet
  too, which is a fact about this board and not about the source.
- **The date and the weekday alarm masks both match**: an
  alarm with every mask clear matches the date as well as the time, the
  same four bits read as a WEEKDAY under WDSEL match too, and a weekday
  that is not today's stays silent for five seconds.
- **LSCOEN does not take a pad an alternate function owns.** 5.2.15 puts
  the LSCO additional function on PA2, which on this board is the
  console's own transmit line; setting LSCOEN with LSE selected, holding
  it for 50 ms and clearing it again leaves the console talking - and
  the console printing the verdict is the witness.
- **PB15 is UCPD1_CC2 and comes out of a power-on holding a Type-C
  dead-battery pull-down.** 7.3.16 and SYSCFG_CFGR1's UCPD1_STROBE say
  so (8.1.1: "upon power on, internal pull-down resistors on UCPD1 CC1
  and CC2 pins are enabled"). The pin verb releases it before the pad
  takes RTC_REFIN ([port.md](port.md), "Bench findings"). The same is
  true of PA8, which is CC1.

## On the STM32G071RB

On the Nucleo-G071RB (DEV_ID 0x460, REV_ID 0x2000) what is above holds but
for these.

- **The LSE crystal is fitted on that board too and starts.** Its RTC domain
  comes up EMPTY (RCC_BDCR 0x0000 0000, LSEON clear - not merely
  unselected); the ordinary one-way RTCSEL write claims it, and LSERDY rises
  inside the driver's bounded wait. The crystal measures **32736 Hz**
  against the core (976 ppm off 32768) where the G0B1RE's reads 32703 - both
  of them the CORE's own HSI16 error and not the crystal's.
- **There are TWO external tamper inputs and not three.** The device header
  declares two TAMPxE bits; TAMP_IN3 is the G0B1/G0C1's. TAMP_CR1 still
  comes out of a domain reset at 0xFFFF0000 with the four internal tampers
  armed, and the five backup registers are the same.
- **ARMING A TAMPER INPUT DOES NOT TAKE THE PAD ON THIS DIE.** PA0
  (TAMP_IN2 on both parts - DS12232 and DS13560 agree, so this is not a
  pad map) driven HIGH by PORT reads back 1 with TAMP2E set on the G071RB
  and 0 on the G0B1RE, MODER untouched in both. Neither errata sheet has
  an item for it and no register reports it. So on that die a port output
  can put an edge on a tamper input, and on the STM32G0B1's it cannot.

## On the STM32G031K8

On the Nucleo-G031K8 (DEV_ID 0x466, REV_ID 0x1003) **the crystal runs as on
the Nucleo-64s**: the domain comes up empty, and the crystal measures
**32719..32753 Hz against the core** (the G0B1RE 32703, the G071RB 32736 -
the core's own trim); the LSI of that die reads **31403..31496 Hz filtered**
(the G0B1RE 32536/32586, the G071RB 32295/32339), the slowest of the three.

**RTC_REFIN IS OUT OF REACH ON THIS PACKAGE.** The function has ONE pad
on every G0 of this pack - PB15 - and the LQFP32 bonds no PB15 (DS12992
table 12): with nothing on the pad, REFCKON would be a calendar corrected
by noise.

**THE LEVEL AT AN IDLE TAMPER INPUT IS A PACKAGE FACT, AND THE PRECHARGE IS
ITSELF AN EDGE.** On a package that bonds PC13 that pad is TAMP_IN1, on the
Nucleo-64s the user button, held high by the board. The LQFP32's TAMP_IN1 is
PA4, which nothing outside holds, so the level there comes from 31.3.4's own
precharge, applied before every sample - and it is also why 31.3.4's edge
caution cannot be staged on that package: arming the detector IS the edge (a
rising-edge detector fires 3 us after the arming, a falling-edge one never),
which says nothing about a detector armed over a level that was already
there. **AND THIS BOARD'S FREE PADS LEAN HIGH**: PA4 with the precharge OFF
fires an active-high detector after 19.9 ms as if held (on a board whose
free pads drift down it never does), and PA0 released from a pull-down reads
1 again within 200 ms - so the TAMPPUDIS contrast, which needs a free pad
that drifts LOW, has no stimulus
([../boards/nucleo-g031k8.md](../boards/nucleo-g031k8.md) carries the board
fact).

## Not covered yet

The drivers' own gaps are on the version's page
([../st/rtc_v2.md](../st/rtc_v2.md), "Not covered yet"). This family's:

Driver gaps:
- **RTCSEL = HSE/32**: there is no HSE root in `clock.hpp` yet.

Implemented, not bench-verified:
- **The version's drivers in their present form**, on any STM32G0:
  `test_st_rtc_v2` has run on the blocks' models alone.
- **The outputs on RTC_OUT1 (PC13) and RTC_OUT2 (PA4)**: `Rtc::output2()`
  chooses between them, and the block takes the pad by itself (30.3.15). A
  toggling PC13 disturbs the LSE (ES0548 2.2.6).
- **A tamper on a controlled EDGE.** On the STM32G0B1RE the reason is
  measured rather than assumed (above): arming a tamper input takes the
  pad from its port, pulls included, so nothing inside that chip can
  produce one, and everything the edge detector is asked is asked over
  a STANDING level. On the STM32G071RB the pad STAYS the port's (above),
  so a driven edge is producible there, which would measure 31.3.4's "no
  latency when TAMPFLT = 0". On the STM32G031K8 the precharge is itself the edge
  (above).
- **TAMP_IN3**, which is PE6 on the STM32G0B1 and a port the LQFP64
  does not bond ([port.md](port.md)'s standing per-package gap); its
  ABSENCE on the STM32G071RB and the STM32G031K8 is measured (above:
  the header declares two).
- **`RtcDomain::lse_css` ARMED**, and this is a decline with a reason:
  5.4.23 reads the enable as one-way ("cannot be disabled, except after
  a LSE failure detection") while 5.x's own bit description offers a
  0, and the only way back from a wrong guess would be the domain reset
  this bench must not take. The refusal path IS exercised (disarming one
  that never fired is refused), and the arming is not.
- **The internal timestamp** (ITSE), whose one event is the switch to
  the VBAT supply.
- **`Rtc::timestamp_enable`'s own pad**: the RTC_TS route is PC13 and
  the timestamp is reached here through TAMPTS instead.
