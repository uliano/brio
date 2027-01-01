# RTC, TAMP and the backup SRAM - the clock that outlives a reset (STM32H5)

The STM32H5's real-time clock is version 3 of ST's block as this family has
it, with a counter of 32 bits, and the tamper and backup block TAMP stands
beside it. Their drivers and their document are the version's: **read
[../st/rtc_v2.md](../st/rtc_v2.md) first**, for the calendar, the alarms, the
wake-up timer, the trims, the timestamp, the internal tampers, the verbs and
the examples. This page holds what the STM32H5 decides around them:
`RtcDomain`, the backup domain's gate and the clock's source; `BackupSram`, 2
or 4 Kbytes that live in the domain; the interrupt lines and the pads; the
errata; and what was measured. The LSE oscillator is the clock chapter's
`Rcc` ([clock.md](clock.md)).

The smallest use, the calendar on the board's 32.768 kHz crystal - an
excerpt from `main()` after the board's clock task has run
(`board::Clock::init()`, [clock.md](clock.md)):

```cpp
brio::RtcDomain::unlock(true);       // DBP: the domain is write-protected after every reset
brio::RtcDomain::apb_clock(true);    // the register bank's clock
// RTCSEL is one-way: a domain left on another source is wiped first,
// which costs the calendar, the backup registers, the backup SRAM - and
// SRAM2 (below); reset() returns once that erase is over.
bool domain_ok = true;
if (brio::RtcDomain::selected() != brio::RtcClockSource::lse &&
    brio::RtcDomain::selected() != brio::RtcClockSource::none) {
    domain_ok = brio::RtcDomain::reset();
}
const bool lse_on = domain_ok && brio::Rcc::lse_enable(brio::LseDrive::medium_high);
bool lse_up = false;
for (uint8_t i = 0; lse_on && i < 100 && !lse_up; ++i) {   // a crystal starts in about 2 s
    lse_up = brio::RtcDomain::lse_wait_ready();                // each call polls tens of ms
}
const bool rtc_ok = lse_up && brio::RtcDomain::open(brio::RtcClockSource::lse) &&
                    brio::Rtc::init(brio::RtcSetup{},
                                    {.hour = 12, .day = 1, .month = 6, .year = 26, .weekday = 1});
brio::RtcReading now{};
if (rtc_ok && brio::Rtc::read(now)) {
    // now.time is the calendar, now.subsecond RTC_SSR (counting down from 255)
}
```

`RtcSetup{}` is the BCD calendar under the reset prescalers, 128 x 256, one
second from 32768 Hz. Even this smallest use depends on four prerequisites.
**Two locks guard the domain**: the power controller's DBP over every write
into it, cleared at every system reset (`unlock(true)` or `open()` takes it,
and `Rcc::lse_enable()` sets it too), and the RTC's own key over its
initialization and calibration registers, which the driver's verbs open and
close themselves; the backup registers, the backup SRAM, the alarms and the
wake-up timer are behind DBP alone. **The clock source is a one-way choice
until the domain is reset**, and the reset costs everything the domain holds
- and SRAM2 too, the 64 Kbytes at 0x2004_0000 (ES0565 2.2.14). On this
stratum's images SRAM2 holds something only when `.data` and `.bss` pass 256
Kbytes, and the stack sits at the top of SRAM3
(`stm32h5/ld/stm32h562rg.ld`), so an image under that size loses nothing; a
program that keeps data in SRAM2 resets the domain before it puts anything
there, as the erratum's workaround says, and `reset()` waits for the erase
to end. **A standing tamper flag holds every backup register at 0** - so
`Tamp::status()` is the question to ask before trusting one. And the
calendar keeps running through a system reset: a program that wants to keep
it tests `Rtc::calendar_set()` and does not call `init()` again (the
prescalers cannot be written without stopping the counter).

## Documents of record

RM0481 Rev 6: 6.3.1 table 43 and 6.3.2 (the backup SRAM), 10.11.7 to 10.11.9
(PWR_BDCR, PWR_DBPCR, PWR_BDSR), 11.4.6, 11.4.7, 11.4.10 and 11.4.13 (the
LSE, the LSI, the LSE's clock-security system, the RTC's clock), 11.8.5
(RTCPRE), 11.8.45 (RCC_BDCR), 18.3.2 table 157 and 18.7.27 (the EXTI lines),
52.4.9, 52.4.10 and table 569 (what a tamper erases), 66.12.4
(DBGMCU_APB3FZR); chapters 51 and 52 are the version's page's. DS14258 Rev 6
table 15 (PB2's AF0 is RTC_OUT2, PB15's RTC_REFIN). ES0565 Rev 9 2.2.1, 2.2.2,
2.2.14, 2.2.17, 2.2.20, 2.2.25, 2.13.1, 2.13.2 and 2.13.3 (below), and for the
STM32H523 ES0621 Rev 3 2.2.1, 2.2.6 (ES0565's 2.2.1 and 2.2.14), 2.12.2 and
2.12.3; for the STM32H543 and H553 ES0683 Rev 1 2.10.1 to 2.10.4.

Code: `stm32h5/rtc.hpp` (`RtcDomain`, `BackupSram`, the family's table of
facts and the names), the LSE's verbs in `stm32h5/clock.hpp` (`Rcc`,
`LseDrive`, `LseMode`), over `stm32h5/device_tables.hpp`, which reads what
each part has. Family fixture: `test/family_stm32h5/rtc.cpp` and the units
that must not compile, under `brio check stm32h5`. Test suites: the
version's, `test_st_rtc_v2`, which no STM32H5 has run
([../st/rtc_v2.md](../st/rtc_v2.md), "The suite"); `test_stm32h5_rtc` for the
domain, the LSE and the backup SRAM.

## What this chip decides

**One RTC and one TAMP on every STM32H5**, each with its own vector
(RTC_IRQn 2, TAMP_IRQn 4 on the STM32H562) and a direct EXTI line (17 and
19, table 157) that EXTI_IMR1's reset value 0xFFFE0000 already unmasks
(18.7.27): an RTC interrupt reaches the NVIC with no EXTI write. Every
header declares the same 32 backup registers and the same internal
tampers (ITAMP1..9, 11, 12, 13, 15); the backup SRAM is 4 Kbytes on the
H562/H563/H573 and H5Ex/H5Fx headers and 2 Kbytes on the others
(BKPSRAM_SIZE). The driver compiles against all twelve headers; its
sequences are RM0481's, a manual the H503 and the H5Ex/H5Fx classes are
not covered by (this page's last section). On the STM32H523, H533, H543 and
H553 the copies of the calendar are not to be trusted (ES0621 2.12.2, ES0683
2.10.2), and `rtc_shadow_read_sound` in `stm32h5/device_tables.hpp` says it to the driver,
which then keeps BYPSHAD set.

**The backup domain and its gate.** After a system reset every write into
the domain is ignored until PWR_DBPCR.DBP is set (10.11.8) - RCC_BDCR but
its bits 27:24 (the LSI and the LSCO, outside the domain), the RTC and TAMP
registers, the backup registers and the backup SRAM. 11.8.45's note exempts
bit 16, VSWRST, as well; the bench contradicts it: with DBP clear a VSWRST
store does nothing (bench findings). **On an STM32H543 or H553 a store that
clears a flag of the RTC or of the TAMP, or that asks for an erase, hangs the
chip until a system reset while DBP is clear** (ES0683 2.10.3): the program opens the domain before
`Rtc::clear_flags()`, `Tamp::clear_flags()`, `Tamp::erase()`, the verbs that
clear a flag on their way (`clear_alarm()`, `clear_wakeup()`) and the enabling
of a handler that calls `isr()`. The RTC's register bank also needs its
bus clock, RCC_APB3ENR.RTCAPBEN, which is not in the domain. The power
controller needs no clock of its own on this family.

**The RTC's clock** (11.4.13, 11.8.45): RTCSEL picks the LSE, the LSI or
the HSE divided by RTCPRE (2..63, the result under 1 MHz) - an RTC clock
lost in Stop and across a pin reset, RTCPRE being cleared by every
system reset (11.8.5) - and the choice is written once until VSWRST -
the backup domain's reset - clears it. RTCEN gates it. The LSE is the
domain's own oscillator and keeps running through a system reset (the
bench boards' crystal is on PC14/PC15); its drive (LSEDRV) and its mode
(crystal, or an external clock on OSC32_IN) are written only while it
is off. The LSE's clock-security system (LSECSSON) is one-way: it stops
the LSE's clock to the RTC on a failure and raises internal tamper 3. A
failure frees RTCSEL too, and the calendar can go on from the LSI (11.4.10):
`lse_css(false)`, `Rcc::lse_disable()`, `select(RtcClockSource::lsi)`.

**What a tamper erases here** (52.4.10, table 569). An event in the
CONFIRMED mode erases the backup registers, SRAM2, the instruction cache's
content, the CRC's registers and the cryptographic blocks' state, and the
backup SRAM when RPCFG0 is set. In the POTENTIAL mode it blocks the backup
registers and SRAM2 until its flag is cleared and leaves their erase to
software (BKERASE); the instruction cache's content and the cryptographic
state are erased even then. While an erase runs - SRAM2's takes one AHB clock
a word (6.3.4) - the backup registers are blocked too (table 569), by the
manual's words and not measured: `RtcDomain::sram2_erasing()` says when a word can be
stored again. RM0481 52.4.10 and table
570 put the backup SRAM under BKBLOCK too once RPCFG0 makes it a secret; on the STM32H562VGT6
(revision X) it stayed readable, in either order (bench findings), and this
page reports the measurement against the manual. TAMP_CR1 resets to zero on
this family: a domain nobody configured arms no tamper.

**The backup SRAM** (6.3.1, 10.11.7): plain memory at BKPSRAM_BASE once
RCC_AHB1ENR.BKPRAMEN is on, written under DBP, kept through a system
reset and Stop always and through Standby and VBAT only with the backup
regulator on (BREN, BRRDY announcing it ready), erased by a domain reset
and, when RPCFG0 makes it a secret, by a confirmed tamper. With the
BKPRAM_ECC option bit enabling its ECC, a byte or half-word write is a
read-modify-write of the word by the interface.

**The outputs** (table 560) are on RTC_OUT1 (PC13) or RTC_OUT2, which is PI8,
or PB2 through its AF0 with RTC_OR.OUT2_RMP. PI8 is bonded on neither bench
package, and `output2()` refuses it where the build's package lacks it.

The backup SRAM is taken whole, four Kbytes for the price of one clock bit
and the regulator's wait: cheaper than a flash journal for data that may die
with the battery. The wake from Stop and Standby needs the RTC's interrupt
enable and EXTI line 17, unmasked at reset; the wake-up timer and the binary
alarm end a Stop at every regulator scale and a Standby, and the binary
counter is the timed sleep site's witness ([pwr.md](pwr.md)).

ES0565, each with what it means here:

- **2.2.17** (the LSE's lowest drive does not work): `LseDrive` has no
  member for LSEDRV = 00, a negative fixture proves it, and
  `Rcc::lse_enable()` refuses a code outside 1..3 cast into the enum.
- **2.2.25** (the LSE's analog bypass may not work; the workaround is
  the digital bypass): `LseMode` has the crystal and the digital bypass
  only, and a negative proves the analog one does not compile. RM0481
  11.4.6 says the opposite for an RTC user ("the LSE bypass must not be
  configured in digital mode"), so the two documents leave a board with
  an external 32.768 kHz clock no bypass that both allow for the RTC.
  The driver offers the erratum's, the later document; the bench boards
  have a crystal, and whether the RTC runs from a digital bypass is not
  established ("Not covered yet").
- **2.2.14** (a domain reset with DBP set erases SRAM2): VSWRST takes
  effect only with DBP set (measured), so `RtcDomain::reset()` sets it
  for the pulse and SRAM2 is erased with the domain (measured). The
  erratum's workaround: reset the domain before anything is kept in
  SRAM2 (its step 2) and wait for the erase to end (its step 3) -
  `reset()` polls RAMCFG_M2ISR.SRAMBUSY, set while an SRAM erase runs
  (RM0481 6.3.4), and returns once it falls. Its step 1, no erase
  running when the image starts, is the startup code's and matters only
  where an erase can precede the boot (the option bytes' SRAM2 erase on
  reset, a tamper): brio's startup code does not check it ("Not covered
  yet").
- **2.2.20** (a domain reset missed after a VBAT dip): the workaround is
  the application's boot test, below, with `reset_raw()`, the erratum's
  literal sequence.
- **2.2.1** (on the LQFP packages a toggling PC13 disturbs the LSE): PC13
  is RTC_OUT1, RTC_TS and TAMP_IN1, and the bench boards' user key; the
  outputs can go to RTC_OUT2 instead.
- **2.2.2** (GPDMA1, GPDMA2 and TIM16's input wired to the wake-up
  timer's interrupt instead of its trigger): a peripheral triggered by
  the wake-up timer needs WUTIE set and WUTF cleared in the handler.
- **2.13.1** (an alarm with a sub-second comparison sets its flag again
  and again while the core is halted in a debugger, even with the RTC
  frozen): no workaround; a breakpoint near such an alarm leaves a flag
  that will not clear until the core runs.
- **2.13.3** (clearing TSE with the falling edge selected and no edge seen
  sets TSF): `timestamp_enable()` answers true when that stray flag is due,
  and the caller then clears TSF after 7 ms, the erratum's wait in polling
  mode, or as soon as it rises in its interrupt handler.
- **2.13.2** is revision A's alone.

### What it costs

- **The clock**: on the STM32H562VGT6 at 250 MHz a reading took 115 cycles
  through the copies and 174 live, `subsecond()` live 53, and the RTC's
  handler body 51 at its longest. The version's driver makes the same loads;
  the figures were taken on this family's own.
- **The domain reset** (`RtcDomain::reset()`): the pulse and the wait
  for SRAM2's erase, one AHB clock a word (6.3.4): 16526..16538 cycles
  at 250 MHz measured (66 us), 0.5 ms at the reset clock's 32 MHz.
- **Interrupts are masked over three loads**, those of `Rtc::read()` through
  the copies, and nowhere else. The wait for BRRDY polls with interrupts on,
  bounded, like the clock's own.

## Types and verbs

- `RtcDomain` - `apb_clock` (RTCAPBEN), `unlock`/`unlocked` (DBP, read
  back), `bdcr()`, `reset()` (VSWRST with DBP set for the pulse and put
  back after - it does nothing without it - so SRAM2 is erased too,
  ES0565 2.2.14; it waits for that erase and answers false if the wait
  ran out), `reset_raw()` (ES0565 2.2.20's literal sequence, the
  boot-time recovery of a missed domain reset: it also clears RCC_BDCR's
  bits 27:24, which a missed reset can leave set and `reset()` keeps),
  `sram2_erasing()` (SRAMBUSY, RAMCFG's bus clock opened for the look and put
  back), `lse_wait_ready`/`lsi_wait_ready`
  (bounded), `lse_css` (one-way, the chapter's preconditions enforced),
  `lse_css_failed`, `select`/`selected` (one-way, but after a failure of the
  LSE, when any other source is taken; the HSE refused before RTCPRE), `enable`/`enabled` (RTCEN), `lsco`, `open(source, wipe)` -
  11.4.13's sequence in one call; with `wipe` true it calls `reset()`
  itself when another source stands and cannot be left, so `open(lse, true)` replaces the
  smallest use's explicit reset. `RtcClockSource` {none, lse, lsi, hse}.
- In `stm32h5/clock.hpp`'s `Rcc`: `lse_enable(drive)`,
  `lse_enable_bypass()`, `lse_disable`, `lse_ready`, `lse_enabled`,
  `lse_mode`, `lse_drive_code`, `rtc_hse_divider` (RTCPRE), `lsi_enable`,
  `lsi_ready`; `LseDrive` {medium_low, medium_high, high}, `LseMode`
  {crystal, bypass_digital}. `rtc_hse_divider_for(hse_hz)` (rtc.hpp)
  finds an exact RTCPRE under 1 MHz.
- `Rtc`, `RtcFlag`, `Tamp`, `TampFlag`: the version's
  ([../st/rtc_v2.md](../st/rtc_v2.md), "Types and verbs"). Here `Rtc` has the
  binary and mixed modes and `Tamp` the potential mode, `block()`,
  `erase()`, `backup_sram_protected()` and the counter, and no input.
- `BackupSram` - `bytes`, `words`, `data()`, `clock` (BKPRAMEN),
  `retention`/`retained` (BREN, BRRDY), `word(i)`/`word(i, v)`.

## How to use it

**A calendar that outlives the reset.** The smallest use above sets the
calendar every boot. A program that keeps it asks first, and only waits
for the shadows again (a system reset clears them):

```cpp
if (brio::Rtc::calendar_set()) {
    (void)brio::Rtc::wait_sync();   // false only if the RTC is not counting: then read() fails too
} else {
    (void)brio::Rtc::init(brio::RtcSetup{}, first_time);   // first_time: the program's RtcDateTime
}
```

(an excerpt: the domain opened as above, `first_time` supplied by the
program; a false `init()` leaves the calendar unset, which the next
`read()` and `calendar_set()` report).

**A note in the backup registers, with ES0565 2.2.20's boot test.** The
erratum's workaround keeps a known value in a backup register and resets
the domain at a power-on that finds it changed, with no tamper flag
standing:

```cpp
constexpr uint32_t known = 0x5A5AA5A5u;                // 16 bits set, 16 clear
const uint32_t flags = brio::Reset::take_flags();      // stm32h5/reset.hpp
brio::RtcDomain::apb_clock(true);
bool domain_ok = true;
if (brio::Reset::power_on(flags) && brio::Tamp::backup(31) != known &&
    !brio::Tamp::flag(brio::TampFlag::all)) {
    domain_ok = brio::RtcDomain::reset_raw();           // a missed domain power-on reset, done now
}
brio::RtcDomain::unlock(true);
(void)brio::Tamp::backup(31, known);                    // a dropped write would show in the next readback
```

(an excerpt from the start of `main()`; `domain_ok` false means SRAM2's
erase did not end within its bound, and the program does not use the
domain. `reset_raw()` is the erratum's literal sequence: it also clears
RCC_BDCR's bits 27:24, outside the domain, which a missed reset may
leave set. The erratum adds that a CRC over the domain's registers kept
in that register makes the test stronger.)

**The backup SRAM.** Its clock and the domain's gate, then words:

```cpp
brio::BackupSram::clock(true);
if (!brio::BackupSram::retention(true)) {
    // BRRDY never came: the words survive a reset and Stop, not Standby
}
(void)brio::BackupSram::word(0, 0x12345678u);   // false only with DBP clear; a dropped write shows in word(0)
```

(an excerpt, DBP set; without `retention(true)` the words survive a
system reset and Stop, not Standby or a battery).

## Bench findings

On both WeAct boards (revision X) at 250 MHz from PLL1 on the 8 MHz crystal,
the RTC on the 32.768 kHz crystal, by sequences of the register accesses the
version's driver makes; that driver's own suite passes on the STM32H562RGT6. The
figures are the STM32H562VGT6's, the spread over 12 runs.

- **The two crystals differ by 64 ppm**: 32768 LSE periods are
  250015965..250015985 core cycles (+63.9 ppm, the core against the LSE,
  as docs/stm32h5/clock.md measured), and the calendar's 1 Hz edge,
  alarm A, the binary counter, SSCLR's period and the wake-up timer all
  show the same 64 ppm: one second is 250015967..250015998 cycles.
- **Initialization mode**: entering takes 14496..15046 cycles (1.9..2.0
  RTCCLK, the chapter's "around 2"); leaving and the first shadow copy (RSF)
  14539..22189 cycles (1.9 to 2.9 RTCCLK). Once in twenty runs of an
  `exit_init()` that left RSF to the hardware's clear in initialization
  mode, the reading taken right after it returned the calendar from before
  the initialization (12:02:35 where 23:59:58 had been written; RSF rose 2.9
  RTCCLK after the exit, and two seconds later the calendar read the new
  date, so the counters had taken it). The mechanism is not established.
  `exit_init()` clears RSF in the store that clears INIT, as the vendor's
  library clears it right after (HAL_RTC_WaitForSynchro in
  stm32h5xx_hal_rtc.c), so only a copy made after the exit ends its wait;
  with that store, ten runs on each board read the new calendar every time.
- **A reading costs** 115 cycles through the shadows (`read()`), 174
  bypassed (two triples and the compare), `subsecond()` bypassed 53.
  The RTC's interrupt body, `Rtc::isr()`, takes 51 cycles at its longest.
- **The binary mode**: the 32-bit counter reads 0xFFFFFFFF right after
  `init()` and counts 16384 ticks in 125008016..125008066 cycles; a
  binary alarm on MASKSS 12 fires every 4096 ticks (31251974..31252006
  cycles); SSCLR's alarm every 3277 ticks (25003109..25003134 cycles),
  the counter never below the floor 0xFFFFF333; a 1000-tick shift moves
  the counter by them, to two ticks; the mixed calendar counts one
  second per 2^15 ticks.
- **The BCD sub-seconds**: SUBFS 64 delays the position by exactly 64
  ticks of 256 Hz and ADD1S with SUBFS 192 advances it by 64; ADD1H and
  SUB1H move the hour.
- **The alarms**: A (MASKSS 8, SS 128) every second, B (MASKSS 6) every
  250 ms (62503985..62503997 cycles); A's handler finds SS at 128 every
  run; the seconds alarm flags as the unit turns, SS at 255.
- **ICSR bits 1:0 read set**: reserved in RM0481 51.6.4 and named
  ALRAWF/ALRBWF by the device header, they read 3 with both alarms off,
  as write flags would; nothing tested them behaving as write flags, and
  the driver follows the manual's sequence (clear, write, set).
- **The wake-up timer**: RTCCLK/16 with WUT 204 fires every
  25026007..25026018 cycles (3280 RTCCLK); the first flag came 205.56 to
  206.49 ck_wut after `set_wakeup()` over ten runs whose start fell at a
  random phase of ck_wut, WUTE being set within microseconds of the call
  - a band one ck_wut wide from WUT + 1.5, whose upper half lies past
    51.6.6's "between WUT and WUT + 2" by up to half a ck_wut (part of it
    RTC_CR's own synchronization, "around 2 RTCCLK" after the write,
    51.3.11's note: an eighth of a ck_wut at /16), so a program timing the
    first wake from WUTE allows WUT + 3; WUTWF 39659..123562 cycles after
    WUTE clears, under the chapter's bound of one ck_wut and one RTCCLK;
    with WUTOCLR 102 over WUT 204 the hardware cleared the flag 103 ck_wut
    after it rose (one tick to the reload, then 204 down to 102).
- **The smooth calibration is the formula's to 0.11 ppm**: over 32768
  ticks of 8192 Hz, CALP moved the rate by 488431..488566 ppb against
  51.3.16's 488519, CALM 256 by -244077..-244189 ppb against -244081.
- **The first 1 Hz output after a reset starts undriven** (RTC_OUT2 at PB2,
  the STM32H523 board, where nothing else is on the pad): from COSEL's
  write to the output's first rising edge, up to a second, the pad keeps
  the level a GPIO write gives it, and the GPIO's pull-up and pull-down have
  no effect; left alone it drifts through the threshold and reads as a burst
  of edges. From that rising edge on it is driven, and so is every later
  change to 1 Hz until the next reset. The 512 Hz output is driven from the
  start. A reader of the 1 Hz output discards its first second or loads the
  pad: the 10 kOhm on the STM32H562 boards' PB2 hides it. Not measured on
  RTC_OUT1 or on PI8.
- **The calibration output on RTC_OUT2 at PB2** reads back on the pad:
  512 Hz (64 periods in 31251969..31252016 cycles) and 1 Hz (two periods
  in 500031945 cycles); the first 1 Hz rising edge after COSEL is set can
  be more than a period away.
- **The timestamp on internal tamper 5** (the calendar's overflow at
  99-12-31 23:59:59, potential mode): TSF and ITAMP5F raised; the
  timestamp holds 12-31, weekday 5, 23:59:59 - RTC_TSDR keeps no year
  (51.6.14), so the reading's year is 0; while the flag stands the backup
  registers read 0 and ignore writes, the backup SRAM stays readable
  (RPCFG0 clear), the calendar is frozen at its maximum; after the clear
  the registers are back, unerased; the tamper interrupt ran once.
- **The write protection**: CALR ignores a store without the keys and
  takes one with them; the alarm and backup registers take stores with
  the key closed (51.3.11's lists); with DBP clear CALR, the backup
  registers, an alarm and RTCEN drop their writes.
- **A backup SRAM store with DBP clear is a BUS ERROR**, not a dropped
  write: a precise BusFault escalated to HardFault (CFSR 0x8200, BFAR the
  word's address), where the backup registers merely drop it.
  `BackupSram::word()` refuses the store when DBP is clear.
- **BKBLOCK blocks the backup registers, and on this chip not the
  backup SRAM**: the SRAM stays readable under BKBLOCK with RPCFG0 set
  before or after it, against RM0481 52.4.10 and table 570, which put an
  RPCFG0 backup SRAM under BKBLOCK.
  BKERASE erases the registers and leaves the backup SRAM with RPCFG0
  clear.
- **VSWRST takes effect only with DBP set**: with DBP clear the store
  leaves RCC_BDCR, the backup registers and the backup SRAM unchanged.
  With DBP set the domain resets (RCC_BDCR 0, the registers and the SRAM
  wiped) **and SRAM2 is erased** - ES0565 2.2.14, every run. The erase
  is RAMCFG's: SRAMBUSY reads set at the first poll after the pulse (68
  cycles) and clear 16340 cycles later, 6.3.4's one AHB clock per word of
  the 64 Kbytes, and SRAM2 reads zero while it runs, so a word written
  during the erase is lost. `reset()` waits for it: it lasts 16526..16538
  cycles, SRAMBUSY is clear when it returns and a store made right after
  it is kept. The LSE runs again 125 ms after its restart (a warm
  crystal).
- **The LSE's clock-security system armed** (ten runs on each board):
  `lse_css(true)` over the running crystal reads LSECSSON 1, 200 ms armed
  bring no detection with the LSE ready and the RTC counting,
  `lse_css(false)` is refused while armed (11.8.45), and the domain reset
  disarms it (LSECSSON 0).
- **The LSI as RTCCLK**: the timed site on the LSI takes the domain onto
  it after a domain reset and runs its wake-up timer there, ten runs on
  each board ([pwr.md](pwr.md), "The timed site on the LSI").
- **The backup registers and the backup SRAM survive a software reset**: at
  the boot after `Reset::software()` DBP is clear, the LSE ready with nobody
  starting it, RTCSEL and RTCEN kept, the calendar inside 12:34:56..58, two
  seconds from 12:34:56 before the reset, 30 patterned registers and 1024
  SRAM words intact.
- **The retention regulator** reports BRRDY 186491..186715 cycles (0.75
  ms) after BREN.

## Not covered yet

The drivers' own gaps are on the version's page
([../st/rtc_v2.md](../st/rtc_v2.md), "Not covered yet"). This family's:

Driver gaps:

- **The secure and privileged registers and the tamper pins**: TrustZone is
  off on the bench parts and every access is the non-secure privileged
  core's; the pins are declined with them. `Tamp::any_armed()` reports one
  another program armed. ES0565 2.2.2 concerns a trigger given to a DMA,
  which is born with the first transfer paced by one ([dma.md](dma.md)).
- **ES0565 2.2.14's step 1** (no SRAM erase running when the image
  starts): the startup code does not poll SRAMBUSY before it writes
  `.data` and `.bss`. Those sections start in SRAM1 and reach SRAM2 only
  past 256 Kbytes, and an erase before the boot needs the option bytes'
  SRAM2 erase on reset (an option byte this stratum never writes) or a
  tamper; born with a program that keeps data in SRAM2.
- **The H503 and the H5Ex/H5Fx classes**: the driver compiles against
  their headers' register names; their reference manuals (RM0492 and the
  H5Ex/H5Fx one) were not read, so its sequences are RM0481's there.

Implemented, not bench-verified:

- **The version's drivers in their present form**, on any STM32H5:
  `test_st_rtc_v2` has run on the blocks' models alone.
- **The LSE's digital bypass and the HSE as RTCCLK, LSCO**: the boards
  run a crystal; a board fed a clock on OSC32_IN, and a suite letter
  selecting the HSE after a domain reset, would measure them.
- **A detection by the LSE's clock-security system** (`lse_css_failed`):
  no software stops the crystal; a crystal taken off its pads would.
- **REFCKON's effect**: needs a 50 or 60 Hz source on PB15 (a timer's
  output wired there, or the pair's wires).
- **The timestamp on the RTC_TS pad and on VBAT**: the pad is PC13, the
  user key and ES0565 2.2.1's pin; the switch to VBAT needs the supply
  removed. ES0565 2.13.3 rides on the pad's falling edge with it.
- **TAMPALRM** and **RTC_OUT1**: PC13 again; TAMPALRM on RTC_OUT2 at PB2
  would be measurable the way CALIB is. One trial on PC13 (OSEL set to
  the wake-up flag, WUTF standing, the pad's GPIO an input) read the pad
  0: whether the output drove it, or the pad's input path does not see
  what the RTC drives there, was not established. Table 558 also makes
  PC13 a wake-up pin only while the RTC and TAMP drive nothing on it.
- **LPCAL's effect, the 16- and 32-second windows**: the 8-second window is
  the one measured.
- **SSR underflow** (SSRUF): 36 hours at 32768 Hz; an RTCCLK from the HSE
  through RTCPRE (up to 1 MHz: 2^32 ticks in 72 minutes) would bring it
  within a long letter.
- **The digital LSE bypass as the RTC's clock** (ES0565 2.2.25 against
  RM0481 11.4.6, above): no bench board has an external 32 kHz clock.
- **The internal tampers but ITAMP5**, the confirmed mode's erase on a
  real event, and the monotonic counter's overflow: their sources are
  conditions a suite does not create (a supply or temperature out of
  range, a clock failure, a debugger's attach, 2^32 writes).
