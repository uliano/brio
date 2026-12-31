# RTC and the backup domain (STM32F4)

The STM32F4's real-time clock is version 2 of ST's block, the one with the
tamper inputs and the backup registers inside it. Its driver and its document
are the version's: **read [../st/rtc_v2.md](../st/rtc_v2.md) first**, for the
calendar, the alarms, the wake-up timer, the trims, the timestamp, the
tampers, the verbs and the examples. This page holds what the STM32F4 decides
around them: `RtcDomain`, the gate and the clock of the backup domain the RTC
lives in (PWR_CR.DBP and RCC_BDCR: the LSE crystal, the one-way clock select,
the domain reset); the three interrupt lines; the one pad; the twenty backup
registers; the errata; and what was measured on these chips. A program that
uses `stm32f4/sleep.hpp`'s timed sleep site hands the RTC to it whole and
drives none of this ([pwr.md](pwr.md)).

The smallest use, the domain up on the crystal, and a calendar set if none
survived:

```cpp
#include "stm32f4/rtc.hpp"

brio::RtcDomain::pwr_bus_clock(true);
brio::RtcDomain::unlock(true);
if (brio::RtcDomain::selected() != brio::RtcClockSource::lse) {
    brio::RtcDomain::reset();          // RTCSEL is one-way; this is the way back
}
brio::RtcDomain::lse_enable(true);
if (!brio::RtcDomain::lse_wait_ready()) { /* no crystal on this board */ }
brio::RtcDomain::open(brio::RtcClockSource::lse);

if (!brio::Rtc::calendar_set()) {      // INITS: nothing has ever been set
    brio::Rtc::init(brio::RtcPrescalers{}, brio::RtcDateTime{12, 0, 0, 1, 6, 24, 6});
}
brio::Rtc::wait_sync();
```

Line by line: `pwr_bus_clock(true)` opens the PWR block's bus clock,
without which its registers do not answer; `unlock(true)` sets
PWR_CR.DBP, the write gate of the whole domain, which every system reset
closes again; a domain whose clock source is already something other
than the crystal can only be changed by `reset()`, which wipes the
calendar and the twenty backup registers with it; `lse_enable` starts
the crystal and `lse_wait_ready` waits for it, bounded (`lse_ready_spins`,
about 10 s at 100 MHz, where the bench board's crystal took 0.4 s),
and answers false when there is none; `open()` selects the crystal as
RTCCLK and enables the RTC; `calendar_set()` reads INITS, which says
whether anything ever set the calendar this domain kept; `init()` stops
the calendar, writes the prescalers (the defaults, 127 and 255, make
1 Hz from 32768 Hz) and the date and time (`RtcDateTime` is hour,
minute, second, day, month, year, weekday: 12:00:00 on 1 June of year 24, a
Saturday, weekday 1 being Monday and the century the caller's), and starts it
again; `wait_sync()` waits for the first shadow copy, so a read after it means
something.

What decides correctness even there. The domain keeps running through
every system reset, so a program that calls `init()` unconditionally
restarts a calendar that was right; `calendar_set()` is the question to
ask first. The clock select is one-way and the reset that undoes it
costs every backup register, so a program that keeps a note there
decides before it resets. Every configuring verb waits for a flag of the
RTC's own with a bound and answers false if it never came, which is what
a stopped RTCCLK (no crystal, nothing selected) looks like - the answers
are the program's to read. And an interrupt of this block reaches the
NVIC through the EXTI: the configuring verb opens the EXTI line itself,
the NVIC line is the program's to enable (`Nvic::enable(Rtc::alarm_irq())`
and its two siblings), and the handler calls the ISR
body, which clears the EXTI's pending bit - a handler that does not
re-enters for ever.

## Documents of record

RM0383 Rev 4 5.1.2 and 5.4.1 (the backup domain's access and PWR_CR.DBP),
6.2.8 and 6.3.17 (RTCCLK, RCC_BDCR), 6.3.3 (RCC_CFGR's RTCPRE), 6.3.18 (the
LSI in RCC_CSR), 8.3.15 and its table 25 (what RTC_AF1 does), 10.2.5 and 17.5
(the three EXTI lines and the three vectors); RM0090 Rev 22 8.3.15 for the
F405 class and the F42x/F43x, RM0390 Rev 6 7.3.15 for the F446, whose RTC has
a second tamper input and a second pad. The RTC's own chapters are the
version's page's. Errata: ES0287 Rev 6 items 2.8.1 to 2.8.5, 2.2.10 and
2.2.12 (with the ES0206 2.9.x / 2.2.x and ES0298 2.10.x / 2.2.x twins).

Code: `brio/stm32f4/rtc.hpp` (`RtcDomain`, the family's table of facts and
the names); what each part has, read off its device header, is at the end of
`brio/stm32f4/device_tables.hpp`. The family fixture is
`test/family_stm32f4/rtc.cpp` with six units that must not compile, under
`brio check stm32f4`. Test suites: the version's, `test_st_rtc_v2`, which no
STM32F4 has run ([../st/rtc_v2.md](../st/rtc_v2.md), "The suite");
`test_stm32f4_rtc` for the domain, the crystal and the LSI, whose letters this
page names.

## What this chip decides

**A power domain of its own.** The RTC and its backup registers run from
RTCCLK - LSE, LSI or the HSE divided by RTCPRE - and none of it is in a system
reset's scope (17.3.7): a reset clears the three shadow registers and three
bits of RTC_ISR, and nothing else.

**Two locks, and they cover different things.** PWR_CR.DBP gates the
domain - RCC_BDCR, every RTC register and every backup register - and is
clear after every system reset; on top of it most RTC registers carry a
second lock that only 0xCA then 0x53 into RTC_WPR opens, and that one is
"not affected by system reset". Three things sit outside the key and
inside DBP alone: RTC_ISR[13:8] (the six event flags), RTC_TAFCR and
RTC_BKPxR - measured (bench findings). Writing DBP wants a read back before
its effect can be relied on (5.4.1's own note; ES0206 2.2.9 says the
delay grows with the APB1 prescaler), which `unlock()` does.

**RTCSEL is one-way and BDRST is the way back.** 6.2.8: "once the RTCCLK
clock source has been selected, the only possible way of modifying the
selection is to reset the power domain". A domain reset stops the RTC
and wipes the calendar, the prescalers, both alarms, the wake-up timer,
both calibrations, the timestamp, TAFCR, the twenty backup registers and
the clock choice. It is also ES0287 2.2.12's workaround: a supply dip
can leave the domain without the power-on reset it was owed, and the way
out is a domain reset from a power-on reset flag.

**The three roots.** LSE is a 32768 Hz crystal in the domain, so it
alone keeps the calendar through a loss of VDD; LSI is an RC oscillator
of 32 kHz nominal and 17..47 kHz over the range, outside the domain;
HSE/RTCPRE divides the board's high-speed crystal by 2..31, which 6.2.8
wants set to 1 MHz. The value of RTCPRE is the divider, with 0 and 1
both meaning "no clock", so a 25 MHz crystal reaches 1 MHz exactly at
/25 and an 8 MHz one at /8; a crystal above 31 MHz, or one that is not a
whole multiple of the wanted rate, reaches it at none, and
`rtc_hse_divider_for()` answers 0 there. Because LSE is 32768 Hz by
construction, LSI is uncalibrated and the HSE branch is whatever a board
carries, every rate this driver computes takes RTCCLK as an argument: no
verb pretends to know which root is running.

**The copies of the calendar cannot be trusted** on these parts: ES0287 2.8.2
says that the hold on the higher-order registers can be missed. The family's
table says so to the driver, which keeps BYPSHAD set and reads everything
twice; a program that has made no `init()` in this domain, and finds it with
BYPSHAD clear, calls `Rtc::bypass_shadow(true)` before it reads.

**Three interrupts, three vectors, and the EXTI in between.** Alarms A
and B share EXTI line 17 and RTC_Alarm; the wake-up timer has line 22
and RTC_WKUP; tamper and timestamp share line 21 and TAMP_STAMP. These
are configurable EXTI lines and not the STM32G0's direct ones: the
rising edge must be selected, the mask opened, and the pending bit
cleared in the handler or the vector re-enters for ever. And a shared
line can swallow an event - ES0287 2.8.3: one source's flag rising after
the handler has checked it but before the EXTI's pending bit is
effectively clear never raises the line again. The three ISR bodies
therefore clear the EXTI first and then loop over the standing masked
flags until none stands, three times at most.

**One pad carries the whole chapter's outside.** RTC_AF1 is PC13 on
every part whose manual was read: the tamper input, the timestamp input,
the calibration output and the alarm output are all that one pin, and
table 25 gives their priority - RTC_ALARM over RTC_CALIB over the
inputs. Two consequences, both measured: with an
input function enabled the RTC takes the pad and the core cannot drive
it any more, and RTC_CR is not in a system reset's scope, so an output
left on the pad is still there at the next boot. ES0287 2.2.10 adds that
PC13 transitions disturb the LSE crystal on the LQFP and UFQFPN
packages, which no software can fix.

**Twenty backup registers**, ordinary 32-bit words in the domain: not
reset by a system reset, kept through Standby, powered from VBAT when
VDD goes away - and lost to a domain reset or a tamper detection. They
are this target's second kind of surviving storage, beside the .noinit
breadcrumb, which only a system reset spares. A tamper detection erases
all twenty: this block has no per-input NOERASE bit and no mask, so
there is no way to arm a tamper input and keep a breadcrumb.

## Types and verbs

- `RtcDomain` (monostate) - `pwr_bus_clock(on)` (`Pwr`'s APB1 gate),
  `unlock(on)`/`unlocked()` (PWR_CR.DBP with the manual's read back),
  `bdcr()`, `reset()` (BDRST, the whole domain); LSE:
  `lse_enable`/`lse_enabled`/`lse_ready`/`lse_wait_ready(spins)`,
  `lse_bypass(on)` and `lse_mode(LseMode)`, each refused while the
  oscillator runs, `has_lse_mode()` (the parts whose RCC_BDCR carries
  LSEMOD); the LSI's verbs are `Rcc`'s ([reset.md](reset.md) says why);
  the HSE branch: `hse_divider(div)` in 2..31, refused once a source is
  selected, and its readback; `selected()`, `select(RtcClockSource)`
  (false when a different source stands), `enable(on)`/`enabled()`, and
  `open(source, wipe)` - the whole of 5.1.2's sequence. `ready_spins`
  bounds the register waits, `lse_ready_spins` the crystal's.
  `RtcClockSource::none | lse | lsi | hse_divided`, `LseMode::low_power |
  high_drive`, `rtc_hse_divider_for(hse_hz, want_hz)`.
- `Rtc` and `RtcFlag`: the version's ([../st/rtc_v2.md](../st/rtc_v2.md),
  "Types and verbs"). Here `Rtc` also has the tampers (`tamper_arm()` and its
  siblings), the backup registers (`backup(n)`, `backup<n>()`), the coarse
  calibration, and `timestamp_pad(second)` and `tamper_pad(second)` for the
  parts with a second pad. The vectors are `alarm_irq()`, `wakeup_irq()` and
  `tamper_stamp_irq()`, their bodies `alarm_isr()`, `wakeup_isr()` and
  `tamper_stamp_isr()`; `debug_freeze()` is DBGMCU's bit.
- The parts' facts (`stm32f4/device_tables.hpp`): `rtc_backup_registers()`
  derived from `RTC_TypeDef` itself, `rtc_has_lse_mode()`,
  `rtc_pad_facts()` (how many tamper inputs and where RTC_AF2 is - a
  MANUAL fact, because ST's header declares TAMP2E on every part
  including the ones whose manual has one input), `rtc_af1_port` /
  `rtc_af1_pin`, the three EXTI line numbers and the three vectors.

## Bench findings

On an STM32F411CE black pill with a 32.768 kHz crystal, the core at 100 MHz
from the board's 25 MHz HSE crystal through the PLL, where another board is
not named: the STM32F446RE of a Nucleo and the STM32F469NI of the
32F469IDISCOVERY, whose crystal X3 is fitted (UM1932 4.3.2) and whose PC13
sits on the extension connector with nothing on it. The sequences measured are
those the version's driver makes; the driver itself, in this form, has not run
on these chips. Every frequency is a ratio against the core clock, so a
crystal weighs a crystal; the instrument is RTC_SSR's reload, which a polling
loop locates to a few hundred nanoseconds.

- **The crystal is 32769.18 Hz, +36 ppm** against the core clock over a
  two-second window (letter `b`), and the same +36 ppm comes back three
  more ways: the wake-up timer on RTCCLK/16, on RTCCLK/2 and on ck_spre,
  each weighed over two of its periods. The four agree to
  one part per million, which is the measurement's own floor. The figure
  is printed, not judged: it is the LSE against the HSE's crystal, and
  no board page states that crystal's tolerance (the Nucleo-F446RE's HSE
  is the ST-LINK's, which UM1724 leaves unstated).
- **The crystal starts in 125 ms** when restarted immediately after a
  stop, and 364 ms was measured at a boot that found it stopped - both
  far inside the two seconds the datasheet gives as typical, and the
  reason `lse_ready_spins` is sized where it is.
- **The LSI measures 32123.96 Hz**, 19654 ppm below 32768 and well
  inside RM0383's own 17..47 kHz window (letter `c`). Weighing it costs
  two domain resets, RTCSEL being one-way.
- **An alarm lands 31 microseconds after the second it matches**: alarm
  A on a seconds match raised its handler 3190 core cycles - 31 us -
  after the calendar's own second edge. A sub-second alarm at
  MASKSS = 15, SS = 128 landed 496 ms into the second, which is its
  arithmetic: RTC_SSR reloads to PREDIV_S = 255 at the edge and reads
  128 after 127 periods of the 256 Hz ck_apre, 496.1 ms.
- **Smooth calibration lands on its arithmetic**: against
  an uncalibrated +36 ppm, CALP gave +524 (+488 measured, +488 priced),
  CALM 256 gave -207 (-243 measured, -244 priced) and CALM 511 gave -467
  (-503 measured, -487 priced). The residual on the last is the
  two-second window against the 32-second calibration cycle: the masked
  pulses are spread over the whole cycle, not over the window.
- **The 8- and 16-second cycles keep the scale**: weighed
  over one cycle of their own length, CALM 256 is -243 ppm and CALP +488
  ppm in both (41 uncalibrated, -202 and 529) - CALW8 and CALW16 shorten
  the cycle and stick CALM's low bits, they do not rescale the setting.
- **CALP IS DROPPED IN SILENCE WHILE PREDIV_A IS UNDER 3** (17.3.11's
  "Calibration when PREDIV_A<3"): with PREDIV_A 0, CALR read back 0x4000 for
  CALP with CALW8 and the calendar's rate did not move. `calibrate()` refuses
  CALP there; CALM is taken.
- **Alarm A's hour, date and weekday matches**: with the calendar set three
  seconds short of each match, an hour match (minutes and seconds compared), a
  date match and a weekday match (WDSEL) each fire, and the same alarm one
  unit away stays silent - ten runs of ten.
- **A shift is visible as the length of one second**:
  SUBFS = 128 with PREDIV_S = 255 made the second it landed in 1499 ms
  long, and ADD1S with the same SUBFS put two calendar seconds inside
  1499 ms. The asymmetry is the register's - ADD1S bumps the calendar the
  instant the shift lands and then pushes the next update back.
- **RTC_CALIB counts out on the pad**: 511 rising edges in 0.99938 s of core
  clock at COSEL = 0, and exactly 4 in 4.2 s at COSEL = 1, read through PC13's
  own input register with no instrument. The alarm output follows the flag it
  is pointed at - low with WUTF clear, high with it set, POL = 0. **POL = 1
  inverts it**, and **OPEN DRAIN leaves the high to the board**: in push-pull
  the pad reads high at the first poll after the flag, in open drain 327 us
  later on the Nucleo, whose pull-up on the user button's line charges the
  pad. The black pill hangs only its LED on PC13, which does not lift a
  released pad to a high reading, and PUPDR does not reach the pad the RTC
  owns.
- **ES0287 2.2.10 is not measurable here**: the crystal weighed 36 ppm
  before RTC_AF1 was driven and 36 ppm after a second of 512 Hz on it.
  The erratum stands - the measurement's floor is about a part per million
  and the package is an affected one - but nothing measured moved.
- **The RTC takes the pad, and the board's own pull-up is a stimulus**.
  With no RTC input enabled the core drives PC13 both ways
  and reads it back; with the timestamp enabled the pad reads high
  whatever the core writes, which is table 25's "input floating" on
  silicon - and the GPIO's pull resistors do not reach the pad either
  (a pull-up set in PUPDR leaves the input reading low). So an edge is
  made by driving the pad low with the timestamp off and enabling it,
  and what lifts the released pad is THE BOARD'S: the Nucleo-F446RE's
  button pull-up on PC13 makes a clean edge; the black pill hangs only
  its LED there - a diode's forward drop from the rail - and the pad
  crossed the threshold in 18 to 29 ms on one run and never on others.
  Where the edge came, TSF stands and the frozen registers carry the
  calendar's own second - and reading them AFTER the flag is cleared
  gives all zeros, which is why a handler reads them first.
- **A tamper needs no wire either, and it costs the twenty registers**.
  The filtered detector precharges the pad through its own
  internal pull-up, so "staying high" with two samples at 128 Hz fires
  18 ms after arming against the 16 ms two samples price. All twenty
  backup registers read zero afterwards, and TAMPTS had filled the
  timestamp registers with the second it happened in.
- **The backup registers cross a system reset** (letter `v`): a token in
  BKP0 and nineteen words behind it, written in one run, re-flashed over
  and read back intact in the next - the flash ending in the reset that
  the domain does not see. A loss of VDD is not measured: this board has
  no VBAT cell.
- **RECALPF does not fall while the calendar is stopped**.
  A write to RTC_CALR raises it, and it is cleared on ck_apre - which
  initialization mode stops - so a second smooth setting inside that
  mode is refused until the calendar runs again. Neither manual says so.
- **A torn RTC_SSR read is common, not rare.** A loop polling the
  bypassed sub-second register continuously reads about nine values a
  second that no counter ever held; every one of them looks like a
  reload to a program watching for the 1 Hz edge, which is what turned a
  two-second measurement into 0.23 s before `subsecond()` was made to
  confirm its own load.
- **A coherent calendar read costs 144 core cycles through the shadows and
  182 with them bypassed**, on this family's own reading loop - four
  register loads against six, the bypass paying for the chapter's
  read-everything-twice and the shadow path for ES0287 2.8.2's extra SSR.
  The version's driver makes the bypassed one, with one load more, the mode
  it reads first.
- **ES0287 2.8.4 did not show itself** in 200 consecutive
  initialization-mode pairs with the bare exit, and none with the
  workaround. The erratum is described as depending on
  where INIT's clear and set fall against the RTCCLK edges; 200 pairs at
  this core rate did not hit the window. The workaround stays
  unconditional.
- **Both locks behave as the chapter says** (letter `a`): a backup
  register write with DBP closed does not land and the same write with
  it open does; a store into RTC_CALR with the WPR key locked is dropped
  and the same store after 0xCA/0x53 lands; RTC_TAFCR and RTC_ISR's
  flags take a write with the key locked. A raw store into CALR leaves
  RECALPF standing, so the next one would be lost - which is why
  `calibrate()` waits it out and `calr_unprotected()`, the bench's back
  door, does not.
- The calendar's BCD conversion, INITS, the refusal of a write outside
  initialization mode and four boundaries crossed one second at a time -
  midnight, 29 February in a leap year, its absence in an ordinary one,
  and the year's turn - all hold.
- The family fixture compiles on all twenty-three device headers of the
  pack and the six negatives are refused for their own reasons
  (`brio check stm32f4`).

## Not covered yet

The driver's own gaps are on the version's page
([../st/rtc_v2.md](../st/rtc_v2.md), "Not covered yet"). This family's:

Driver gaps:

- **The second tamper input and RTC_AF2.** `tamper_pad()` and
  `timestamp_pad()` refuse the second pad on a part whose manual gives
  it none, and the F411 is such a part - so the F42x/F43x's PI8 and the
  F446's PA0 are compiled and never armed. Needs one of those boards
  with the suite on it.
- **A part class whose manual is not on the desk gets one tamper
  input**, the one every manual read documents, and the second is
  refused there rather than guessed (the reserve says why). Reading
  RM0401, RM0402, RM0430 or RM0386 would close it.
- **Waking from Stop or Standby on an alarm, a wake-up or a tamper.**
  The interrupts are built and the EXTI lines are open; what enters a
  low-power mode is the power chapter's, and so is the RSF discipline
  after such a sleep. The wake-up timer's wake is measured there, from a
  Stop through the timed sleep site and from a Standby
  ([pwr.md](pwr.md)); an alarm's and a tamper's wake are not.
- **A kernel timebase on this block.** The STM32G0 has an LPTIM ticker
  that counts through Stop; the RTC could be the F4's equivalent. The
  RTC is already the timed sleep site's alarm and witness, repairing the
  SysTick timebase after a Stop ([pwr.md](pwr.md)); a timebase that
  counts on it through the Stop, with no repair, is not built.
- **The other tamper combinations.** Only the filtered detector at two
  samples and 128 Hz is exercised, because every detection spends the
  twenty backup registers: the edge detector, four and eight samples,
  the other seven sampling rates and TAMPPUDIS (the precharge off, which
  needs an outside level to sample) are compiled and unarmed.

Implemented, not bench-verified:

- **The version's driver in its present form**, on any STM32F4:
  `test_st_rtc_v2` has run on the block's models alone.
- **RTC_REFIN (`reference_clock`)** - the three refusals are coded and
  the enable path is compiled; what would measure it is a 50 or 60 Hz
  square wave on PB15 and the calendar's second weighed while it locks
  to it, which needs a generator or a wire this bench does not have.
- **Coarse calibration's effect** - the register, the three refusals and
  the interlock with the smooth calibrator are all measured, but the
  correction itself is not: it modifies the first 2 x DC minutes of a
  64-minute cycle, so a measurement is a 64-minute window against the
  ruler.
- **The HSE branch of RTCSEL** (`hse_divided` with `hse_divider`) -
  compiled, and its refusals proven; never selected on a board, which
  would cost a domain reset and give a calendar as good as the HSE
  crystal and no better. Weighing it is the same two-second window.
- **`lse_bypass` with a real external clock** and **`lse_mode`'s high
  drive** - both register rules are proven (each is refused while the
  oscillator runs), neither state is entered: the board has a crystal
  that starts at low power in 125 ms.
- **The 17-bit wake-up range** (`ck_spre_high`) - the code is compiled
  and the encoding checked; the shortest interval it can be asked for is
  18 hours.
- **VBAT.** The backup registers and the calendar are measured across a
  system reset; surviving a loss of VDD is the manual's statement and
  needs a cell on the board's VBAT pin.
- **The chapter on STM32F42x/F43x silicon.** The driver compiles on
  every header of the pack and the suite ran on the STM32F446 and the
  STM32F411; the STM32F429 board on the desk has no LSE crystal, so the
  suite is not built for it. What would measure it is that board with an
  X2 fitted, or a part of the class on a board that has one.
