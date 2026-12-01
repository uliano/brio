# RTC, TAMP and the backup SRAM - the clock that outlives a reset (STM32H5)

This document is for a programmer who needs a calendar, an alarm, a
periodic wake or a free-running sub-second counter that keeps running
through a system reset and every sleep mode, or the 32 backup registers
and the 4 Kbytes of backup SRAM that survive with it. All of it lives in
the backup domain, a power domain of its own that a system reset does
not reach. `RtcDomain` is the domain's gate and the RTC's clock choice,
`Rtc` the clock itself, `Tamp` the tamper block that holds the backup
registers, `BackupSram` the backup SRAM; the LSE oscillator is the clock
chapter's `Rcc` ([clock.md](clock.md)).

The smallest use, the calendar on the board's 32.768 kHz crystal - an
excerpt from `main()` after `SysClock::init()`:

```cpp
brio::RtcDomain::unlock(true);       // DBP: the domain is write-protected after every reset
brio::RtcDomain::apb_clock(true);    // the register bank's clock
// RTCSEL is one-way: a domain left on another source is wiped first,
// which costs the calendar, the backup registers and the backup SRAM.
if (brio::RtcDomain::selected() != brio::RtcClockSource::lse &&
    brio::RtcDomain::selected() != brio::RtcClockSource::none) {
    brio::RtcDomain::reset();
}
const bool lse_on = brio::Rcc::lse_enable(brio::LseDrive::medium_high);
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

`RtcSetup{}` is the BCD calendar under the reset prescalers, 128 x 256,
one second from 32768 Hz. What decides correctness even there. **Two
locks guard the domain**: the power controller's DBP over every write
into it, cleared at every system reset (`unlock(true)` or `open()` takes
it, and `Rcc::lse_enable()` sets it too), and the RTC's own key over its
initialization and calibration registers, which the driver's verbs open
and close themselves; the backup registers, the backup SRAM, the alarms
and the wake-up timer are behind DBP alone. **The clock source is a
one-way choice until the domain is reset**, and the reset costs
everything the domain holds. **A standing tamper flag holds every backup
register at 0** - so `Tamp::status()` is the question to ask before
trusting one. And the calendar keeps running through a system reset: a
program that wants to keep it tests `Rtc::calendar_set()` and does not
call `init()` again (the prescalers cannot be written without stopping
the counter).

## Documents of record

RM0481 Rev 6 ch. 51 (RTC: 51.3.6 the prescalers and the three modes,
51.3.7 and 51.3.12 the shadows, 51.3.9 and 51.3.10 the alarms and the
wake-up timer, 51.3.11 the write protection and the sequences, 51.3.14
the shift, 51.3.16 the smooth calibration, 51.3.17 the timestamp,
51.3.18 and 51.3.19 the outputs, 51.6 the registers), ch. 52 (TAMP:
52.4.9 and 52.4.10 the tamper detection and the secrets' erase, table 569
the internal tampers, 52.7 the registers), 6.3.1 table 43 and 6.3.2 (the
backup SRAM), 10.11.7 to 10.11.9 (PWR_BDCR, PWR_DBPCR, PWR_BDSR), 11.4.6,
11.4.7, 11.4.10 and 11.4.13 (the LSE, the LSI, the LSE's clock-security
system, the RTC's clock), 11.8.5 (RTCPRE), 11.8.45 (RCC_BDCR), 18.3.2
table 157 and 18.7.27 (the EXTI lines), 66.12.4 (DBGMCU_APB3FZR); DS14258
Rev 6 table 15 (PB2's AF0 is RTC_OUT2, PB15's RTC_REFIN); ES0565 Rev 9
2.2.1, 2.2.2, 2.2.14, 2.2.17, 2.2.20, 2.2.25, 2.13.1, 2.13.2 and 2.13.3
(below). Driver: `stm32h5/rtc.hpp` (`RtcDomain`, `Rtc`, `Tamp`,
`BackupSram`), the LSE's verbs in `stm32h5/clock.hpp` (`Rcc`, `LseDrive`,
`LseMode`), over the reserve's `tamp_backup_registers`, `bkpsram_bytes`,
`tamp_internal_tampers` and `rtc_out2_remap_bit`
(`stm32h5/device_tables.hpp`). Family fixture:
`test/family_stm32h5/rtc.cpp` and eleven negatives under
`brio check stm32h5`. Bench suite: `test_stm32h5_rtc`.

## What the silicon does

**One RTC and one TAMP on every STM32H5**, each with its own vector
(RTC_IRQn 2, TAMP_IRQn 4 on the STM32H562) and a direct EXTI line (17 and
19, table 157) that EXTI_IMR1's reset value 0xFFFE0000 already unmasks
(18.7.27): an RTC interrupt reaches the NVIC with no EXTI write. Every
header declares the same 32 backup registers and the same internal
tampers (ITAMP1..9, 11, 12, 13, 15); the backup SRAM is 4 Kbytes on the
H562/H563/H573 and H5Ex/H5Fx headers and 2 Kbytes on the others
(BKPSRAM_SIZE). The driver compiles against all twelve headers; its
sequences are RM0481's, a manual the H503 and the H5Ex/H5Fx classes are
not covered by (this page's last section).

**The backup domain and its gate.** After a system reset every write
into the domain is ignored until PWR_DBPCR.DBP is set (10.11.8) - RCC_BDCR
but its bits 27:24 (the LSI and the LSCO, outside the domain) and bit 16
(VSWRST), the RTC and TAMP registers, the backup registers and the
backup SRAM. The RTC's register bank also needs its bus clock,
RCC_APB3ENR.RTCAPBEN, which is not in the domain. The power controller
needs no clock of its own on this family.

**The RTC's clock** (11.4.13, 11.8.45): RTCSEL picks the LSE, the LSI or
the HSE divided by RTCPRE (2..63, the result under 1 MHz; lost in Stop
and across a pin reset), and the choice is written once until VSWRST -
the backup domain's reset - clears it. RTCEN gates it. The LSE is the
domain's own oscillator and keeps running through a system reset (the
bench boards' crystal is on PC14/PC15); its drive (LSEDRV) and its mode
(crystal, or an external clock on OSC32_IN) are written only while it
is off. The LSE's clock-security system (LSECSSON) is one-way: it stops
the LSE's clock to the RTC on a failure and raises internal tamper 3.

**Three counting modes** (51.3.6, 51.3.11). In BCD mode the 7-bit
asynchronous prescaler makes ck_apre (RTCCLK / (PREDIV_A + 1)), the
15-bit synchronous prescaler counts it down from PREDIV_S in RTC_SSR,
and its reload is the calendar's second. In binary mode RTC_SSR is a
32-bit free-running down-counter of ck_apre, starting from 0xFFFFFFFF
when initialization ends, and the calendar registers are not functional.
In mixed mode both run: the calendar's second is every 2^(8 + BCDU)
ck_apre ticks of the 32-bit counter (BCDU 0..7). The calendar counts
seconds to years in BCD with a one-century leap rule (a year divisible
by four), and freezes at 99-12-31 23:59:59 instead of overflowing, which
raises internal tamper 5. The prescalers, the mode and the calendar are
written in initialization mode, which stops the counters: INIT set,
INITF "around 2 RTCCLK cycles" later, the counting restarting "after 4
RTCCLK clock cycles" once INIT is cleared (51.3.11).

**The shadows** (51.3.7, 51.3.12). RTC_SSR, RTC_TR and RTC_DR are read
through copies refreshed every RTCCLK cycle, RSF announcing each copy;
reading RTC_SSR or RTC_TR locks the higher-order copies until RTC_DR is
read, so a coherent reading is three reads ending in RTC_DR. The copies
need the APB clock at least seven times RTCCLK, are reset by a system
reset and are not refreshed while the APB clock is stopped (after a
Stop, RSF is cleared and awaited). With BYPSHAD set the counters are read
directly, at one extra APB cycle a read, and two readings are compared.

**The two locks, and how narrow the second is.** The RTC's key (0xCA,
0x53 into RTC_WPR) opens only the initialization registers (RTC_TR,
RTC_DR, RTC_PRER, INIT, BIN, BCDU, FMT) and the calibration ones (RTC_CALR,
RTC_SHIFTR, ADD1H, SUB1H, REFCKON) - 51.3.11's two lists. **Everything
else - the alarms, the wake-up timer, the timestamp, the outputs - is
behind DBP alone.** TAMP has no key (52.4.4). The driver keys exactly
those two groups, and its alarm and wake-up verbs read their registers
back and answer false when a store did not land.

**The alarms** (51.3.9, 51.6.16 to 51.6.19, 51.6.25): two, each comparing
the calendar fields its masks leave in and the low MASKSS bits (0..63) of
the sub-second counter - 15 bits of it in BCD mode, all 32 through
RTC_ALRxBINR in binary and mixed modes. SSCLR (binary mode) turns an
alarm into a programmable period: the counter runs from 0xFFFFFFFF down
to the alarm's value and reloads. ALRxFCLR clears the flag by itself one
ck_apre after the event, for an alarm used as another peripheral's
trigger. The registers may be written whenever ALRxE is clear; RM0481
gives the alarms no write flag (the device header's ALRAWF/ALRBWF read
set with both alarms off, bench findings), and a change of RTC_CR takes
effect about two RTCCLK cycles after the write.

**The wake-up timer** (51.3.10, 51.6.6): a 16-bit down-counter of
RTCCLK / 2, 4, 8 or 16, or of the one-second clock (17 bits with the
high code), reloaded at zero, WUTF set every WUT + 1 ticks and the first
time between WUT and WUT + 2 after WUTE by 51.6.6 (the bench saw it up to
WUT + 2.5: Bench findings); WUTOCLR makes the hardware clear
the flag when the counter reaches it. Its reload and clock are written
only with WUTE clear and WUTWF set.

**Smooth calibration** (51.3.16): CALM masks up to 511 RTCCLK pulses and
CALP inserts 512 in each 2^20 (32 s at 32768 Hz; 16 s and 8 s windows at
reduced resolution), -487.1 to +488.5 ppm in 0.954 ppm steps, by FCAL =
F x [1 + (512 CALP - CALM) / (2^20 + CALM - 512 CALP)]. CALP needs
PREDIV_A of 3 or more. LPCAL applies it to ck_apre instead, over a cycle
PREDIV_A + 1 times longer, for the lowest current.

**The shift** (51.3.14) adds SUBFS ck_apre ticks to the synchronous
counter (delaying the clock) and, with ADD1S, a whole second (advancing
it by the difference), in one operation that SHPF announces as pending.

**The timestamp** (51.3.17) copies the calendar into RTC_TSTR, TSDR and
TSSSR on an edge of RTC_TS (PC13), on any tamper event (TAMPTS), or on
the switch to VBAT (ITSE, ITSF telling it apart). With TAMPTS the flag
comes up to three ck_apre after the tamper flag, and is not set at all if
the tamper flag is cleared - or read - in those three periods (51.6.20).

**TAMP** (52.4.9, 52.4.10, table 569): eight tamper pins with edge,
filtered-level and active detection (out of this driver's scope, below),
thirteen internal tamper sources, the backup registers, a monotonic
counter that a write increments, and the secrets' protection. An event
in CONFIRMED mode erases the backup registers, SRAM2, the instruction
cache's content, the CRC's registers and the cryptographic blocks' state
(and the backup SRAM when RPCFG0 is set); in POTENTIAL mode it blocks
them until its flag is cleared and leaves the erase to software
(BKERASE). Either way, **while any tamper flag stands the backup
registers read 0 and ignore writes** (52.7.19). BKBLOCK blocks them by
software - the registers alone: the backup SRAM stays readable under
BKBLOCK with RPCFG0 set too (measured). TAMP_CR1 resets to zero on this family: a domain nobody
configured arms no tamper.

**The backup SRAM** (6.3.1, 10.11.7): plain memory at BKPSRAM_BASE once
RCC_AHB1ENR.BKPRAMEN is on, written under DBP, kept through a system
reset and Stop always and through Standby and VBAT only with the backup
regulator on (BREN, BRRDY announcing it ready), erased by a domain reset
and, when RPCFG0 makes it a secret, by a confirmed tamper. With the
BKPRAM_ECC option bit enabling its ECC, a byte or half-word write is a
read-modify-write of the word by the interface.

**The outputs** (51.3.3, 51.3.18, 51.3.19, table 560): CALIB, RTCCLK / 64
(512 Hz) or RTCCLK / (256 x (PREDIV_A + 1)) (1 Hz under the reset
prescalers), and TAMPALRM, the OR of a chosen alarm or wake-up flag and
the tamper flags, on RTC_OUT1 (PC13) or RTC_OUT2 (PI8, or PB2 through
its AF0 with RTC_OR.OUT2_RMP).

### The silicon's offer

| feature | | why |
|---|---|---|
| the BCD calendar, binary and mixed modes | used (`RtcSetup`) | every mode and BCDU; the setup helpers search exact prescalers for a stated RTCCLK |
| the shadows and BYPSHAD | used, both | `read()` and `subsecond()` follow each mode's reading discipline |
| the two alarms, MASKSS 0..63, RTC_ALRxBINR, SSCLR, ALRxFCLR | used | the binary alarm registers carry the 32-bit value; SSCLR is the binary mode's programmable period |
| the wake-up timer, the 17-bit high code, WUTOCLR | used | every clock code; WUTOCLR as `set_wakeup()`'s `auto_clear` |
| the smooth calibration, its three windows, LPCAL | used | the stuck bits of the short windows refused, CALP under PREDIV_A < 3 refused |
| the shift, ADD1H/SUB1H, BKP | used | the chapter's refusals per mode |
| REFCKON | offered | needs a 50 or 60 Hz source on PB15; not bench-verified (below) |
| the timestamp: the pad, a tamper, VBAT | offered | the tamper route has a suite letter (t); the pad and VBAT have none (below) |
| CALIB, TAMPALRM, RTC_OUT2 on PB2 or PI8 | offered | CALIB on PB2 has a suite letter (o); TAMPALRM has none |
| SSR underflow (SSRUF, SSRUIE) | offered | the 32-bit counter wraps after 36 hours at 32768 Hz: no suite letter |
| the internal tampers, confirmed and potential modes | used | ITAMP5, the calendar's overflow, is the one software can provoke, and a suite letter (t) does |
| BKBLOCK, BKERASE, RPCFG0 | used | the erase command erases SRAM2 too, which the header says |
| the monotonic counter | used | its overflow (internal tamper 8) needs 2^32 writes: not provoked |
| the backup SRAM, its regulator | used (`BackupSram`) | four Kbytes for the price of one clock bit and the regulator's wait; cheaper than a flash journal for data that may die with the battery |
| the tamper pins, active tampers, the filter (TAMP_FLTCR, ATCRx, ATOR, ATSEEDR, TAMP_OR) | declined | security, out of this stratum's scope |
| the secure and privileged protection (RTC_SECCFGR, RTC_PRIVCFGR, TAMP_SECCFGR, TAMP_PRIVCFGR, the backup register zones, the boot hardware key) | declined | TrustZone is off on the bench parts' option bytes and every access is the non-secure privileged core's; a secure image is not this stratum's |
| the 12-hour format (FMT) | declined | a representation the 24-hour reading converts to; `set_calendar()` pins FMT = 0 |
| the DMA and timer triggers from the alarms and the wake-up timer | declined for now | the GPDMA chapter and the timers' trigger inputs are other chapters' (ES0565 2.2.2 below) |
| the wake from Stop and Standby | used | the RTC's side is its interrupt enable and EXTI line 17, unmasked at reset; the wake-up timer and the binary alarm end a Stop at every regulator scale and a Standby, and the binary counter is the timed sleep site's witness ([pwr.md](pwr.md)) |

ES0565, each with what it means here. **2.2.17** (the LSE's lowest drive
does not work): `LseDrive` has no member for LSEDRV = 00, a negative
fixture proves it, and `Rcc::lse_enable()` refuses a code outside 1..3
cast into the enum. **2.2.25** (the LSE's analog bypass may not work):
`LseMode` has the crystal and the digital bypass only, a negative proves
the analog one does not compile; RM0481 11.4.6 says the opposite for an
RTC user ("the LSE bypass must not be configured in digital mode"), and
this driver follows the erratum, the later document - the bench boards
have a crystal, so neither bypass is measured. **2.2.14** (a domain reset
with DBP set erases SRAM2): VSWRST takes effect only with DBP set
(measured), so `RtcDomain::reset()` sets it for the pulse and SRAM2 is
erased with the domain (measured); a program that keeps data in SRAM2
(the image's RAM past 256 Kbytes) resets the domain before it puts it
there, the erratum's own workaround. `reset_raw()` is the erratum
sheet's 2.2.20 sequence, which erases SRAM2 the same way. **2.2.20** (a domain
reset missed after a VBAT dip): the workaround is the application's boot
test, below. **2.2.1** (on the LQFP packages a toggling PC13 disturbs the
LSE): PC13 is RTC_OUT1, RTC_TS and TAMP_IN1, and the bench boards' user
key; the outputs can go to RTC_OUT2 instead, and the suite measures them
there. **2.2.2** (GPDMA1, GPDMA2 and TIM16's input wired to the wake-up
timer's interrupt instead of its trigger): a peripheral triggered by the
wake-up timer needs WUTIE set and WUTF cleared in the handler. **2.13.1**
(an alarm with a sub-second comparison sets its flag again and again
while the core is halted in a debugger, even with the RTC frozen): no
workaround; a breakpoint near such an alarm leaves a flag that will not
clear until the core runs. **2.13.3** (clearing TSE with the falling
edge selected and no edge seen sets TSF): `timestamp_enable()` answers
true when it applies, and the caller clears TSF 7 ms later or in its
handler. **2.13.2** is revision A's alone.

### What it costs

- **A reading** (`read()`): with the shadows, one load of RTC_CR, one of
  RTC_ICSR (RSF) and the three of RTC_SSR, RTC_TR and RTC_DR, then the
  BCD decode (one outlined call in the suite's release build, once a
  reading) - no wait, no lock: 115 cycles at 250 MHz. Bypassed,
  six loads at least (two triples) and the compare: 174 cycles.
  `subsecond()` is two loads through the shadows (RTC_SSR, then RTC_DR
  to release the lock) and at least two bypassed (53 cycles). The
  release disassembly (`test_stm32h5_rtc.lst`) shows exactly those loads.
- **Initialization mode**: entering waits for INITF, "around 2 RTCCLK
  cycles" (61 us at 32768 Hz; two ck_apre with LPCAL); leaving restarts
  the counters after four RTCCLK cycles and `exit_init()` waits for the
  first copy (RSF) when the shadows are in use, so an `init()` costs
  about 200 us of RTCCLK at 32768 Hz - with interrupts on throughout.
- **The interrupt body** (`Rtc::isr()`): a load of RTC_MISR, a store to
  RTC_SCR and the loads of RTC_SR until the cleared flags read clear
  (51.6.20); `Tamp::isr()` one load and one store.
- **Nothing in the driver masks interrupts.** The waits (INITF, RSF,
  WUTWF, RECALPF, BRRDY) poll with interrupts on, bounded.

## Types and verbs

- `RtcDomain` - `apb_clock` (RTCAPBEN), `unlock`/`unlocked` (DBP, read
  back), `bdcr()`, `reset()` (VSWRST with DBP clear for the pulse, and
  what it costs), `reset_raw()` (the erratum sheet's sequence, for a
  suite), `lse_wait_ready`/`lsi_wait_ready` (bounded), `lse_css` (one-way,
  the chapter's preconditions enforced), `lse_css_failed`,
  `select`/`selected` (one-way; the HSE refused before RTCPRE), `enable`/
  `enabled` (RTCEN), `lsco`, `open(source, wipe)` - 11.4.13's sequence in
  one call. `RtcClockSource` {none, lse, lsi, hse}.
- In `stm32h5/clock.hpp`'s `Rcc`: `lse_enable(drive)`,
  `lse_enable_bypass()`, `lse_disable`, `lse_ready`, `lse_enabled`,
  `lse_mode`, `lse_drive_code`, `rtc_hse_divider` (RTCPRE), `lsi_enable`,
  `lsi_ready`; `LseDrive` {medium_low, medium_high, high}, `LseMode`
  {crystal, bypass_digital}. `rtc_hse_divider_for(hse_hz)` (rtc.hpp)
  finds an exact RTCPRE under 1 MHz.
- `RtcMode` {bcd, binary, mixed}, `RtcPrescalers` {async, sync} (the
  register fields), `RtcSetup` {mode, prescalers, bcdu} with
  `rtc_setup_valid`, `rtc_setup_exact`; `rtc_prescalers_for(hz)` (the
  calendar's BCD pair, the asynchronous factor high for power),
  `rtc_prescalers_for_resolution(hz)` (the finest sub-second),
  `rtc_binary_setup_for(hz, mode, resolution)` (a binary or mixed setup
  whose second is exact); `rtc_ck_apre_hz`, `rtc_ck_spre_hz`,
  `rtc_ticks_per_second`, `rtc_subsecond_ms`, `rtc_shadow_read_allowed`.
  An impossible rate comes back with `async` 0xFF.
- `RtcDateTime` in ordinary numbers (24-hour) with `rtc_datetime_valid`,
  `rtc_days_in_month`, `rtc_to_bcd`/`rtc_from_bcd`, `rtc_time_register`/
  `rtc_date_register`/`rtc_decode`; `RtcReading` = time + RTC_SSR whole.
- `RtcAlarm` (every calendar field masked by default: "every second";
  MASKSS 0..63, the 32-bit `subsecond`, `reload_counter` for SSCLR,
  `auto_clear` for ALRxFCLR) with `rtc_alarm_valid(a)` and
  `rtc_alarm_valid(a, mode)`, the register makers; `RtcAlarmId` {a, b}.
- `RtcWakeupClock` {div16, div8, div4, div2, ck_spre, ck_spre_high} with
  `rtc_wakeup_divider`, `rtc_wakeup_valid(c, reload, auto_clear)`,
  `rtc_wakeup_clock_hz(c, rtcclk, setup)`, `rtc_wakeup_period`.
- `RtcCalibration` {plus, minus, window, low_power} and
  `RtcCalibrationWindow` with `rtc_calibration_valid` (the stuck bits
  refused) and `rtc_calibration_ppb` (51.3.16's formula).
- `RtcAlarmOutput` {off, alarm_a, alarm_b, wakeup},
  `rtc_calibration_output_hz`.
- `RtcFlag` - one bit per event, the shape of RTC_SR, RTC_MISR and
  RTC_SCR.
- `Rtc` - `unlock`/`lock`, the raw readbacks, `calendar_set` (INITS),
  `in_init`, `synchronized`, `shift_pending`, `recalibration_pending`,
  `mode`, `bcdu`, `setup`; `enter_init` (refused while TAMPTS is set,
  51.6.7), `exit_init` (with the RSF wait), `wait_sync`, `set_prescalers`,
  `set_mode`, `set_calendar` (refused in binary mode), `init(setup,
  time)` and its compile-time forms `init<setup>(time)` and
  `init<setup, time>()`; `read`, `subsecond`, `bypass_shadow` both ways;
  `reference_clock` both ways (REFCKON, refused outside initialization
  mode, outside BCD mode and under any prescalers but the reset pair);
  `shift_hour`, `daylight_flag`, `shift(add1s, subfs)` (with each mode's
  refusals); `set_alarm`/`set_alarm<a>`, `clear_alarm`, `alarm_enabled`,
  `ssr_underflow_interrupt`; `set_wakeup`/`set_wakeup<c, reload,
  auto_clear>`, `clear_wakeup`, `wakeup_write_allowed`;
  `calibrate`/`calibrate<c>`, `calibration`, `calr_unprotected` (the one
  verb that deliberately does not key itself, so a suite can prove the
  lock); `timestamp_enable` (answering ES0565 2.13.3), `timestamp_interrupt`,
  `timestamp_on_tamper`, `timestamp_internal`, `timestamp`;
  `alarm_output`, `calibration_output`, `output2`; `flag`, `clear_flags`
  (ITSF cleared with TSF), `isr()`; `debug_freeze`. Publishes `irq()`
  and `exti_line` (17).
- `TampFlag` {external, internal, all} and `internal_tamper_flag(y)`.
- `Tamp` - `backup(n)`/`backup(n, v)` and `backup<n>()`/`backup<n>(v)`
  over the 32 words (`backup_count` read off the header's struct), the
  readbacks (`config1..3`, `interrupts`, `status`, `masked_status`),
  `any_armed`, `any_internal_armed`, `erase_source_armed`, `clear_flags`,
  `flag`, `internal_tamper(y, on, interrupt, potential)` and
  `internal_tamper<y>`, `internal_armed`, `block`/`blocked` (BKBLOCK),
  `erase()` (BKERASE), `backup_sram_protected` (RPCFG0), `counter`/
  `counter_increment`, `isr()`. Publishes `irq()` and `exti_line` (19).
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

**A free-running counter in 30.5 us ticks.** The binary mode with the
smallest asynchronous factor counts RTCCLK itself down from 0xFFFFFFFF
for 36 hours, through resets and sleeps:

```cpp
constexpr brio::RtcSetup stopwatch = brio::rtc_binary_setup_for(32768, brio::RtcMode::binary, true);
const bool counting = brio::Rtc::init<stopwatch>();
brio::Rtc::bypass_shadow(true);                  // read live, twice, compared
const uint32_t t0 = brio::Rtc::subsecond();
// ... later ...
const uint32_t ticks = t0 - brio::Rtc::subsecond();   // it counts down; 32768 ticks a second
```

(an excerpt, the domain open on the LSE; `counting` false means the
counter was not started). `RtcMode::mixed` keeps the calendar counting
beside it.

**An alarm with its interrupt.** Alarm A once a second at sub-second
128, its vector bound by the application:

```cpp
extern "C" void RTC_IRQHandler() {
    if ((brio::Rtc::isr() & brio::RtcFlag::alarm_a) != 0u) {
        alarm_count = alarm_count + 1u;   // alarm_count: a volatile uint32_t of the program
    }
}
// in setup:
constexpr brio::RtcAlarm every_second{.subsecond_mask = 8, .subsecond = 128};
const bool armed = brio::Rtc::set_alarm<every_second>(brio::RtcAlarmId::a);
brio::Nvic::enable(brio::Rtc::irq());
```

(an excerpt, the calendar initialized under the reset prescalers; an
active-object program posts an event from the vector instead of counting).
A calendar alarm unmasks fields: `{.hour = 7, .minute = 30, .mask_hours =
false, .mask_minutes = false, .mask_seconds = false}` with `.second = 0`
rings at 07:30:00 every day.

**A periodic wake.** One second from RTCCLK / 16, the flag cleared by
`isr()` in the same vector:

```cpp
const bool ticking = brio::Rtc::set_wakeup<brio::RtcWakeupClock::div16, 2047>();   // 2048 x 16 RTCCLK
```

(an excerpt; `false` means WUTWF never rose or the reload did not land).

**A note in the backup registers, with ES0565 2.2.20's boot test.** The
erratum's workaround keeps a known value in a backup register and resets
the domain at a power-on that finds it changed, with no tamper flag
standing:

```cpp
constexpr uint32_t known = 0x5A5AA5A5u;                // 16 bits set, 16 clear
const uint32_t flags = brio::Reset::take_flags();      // stm32h5/reset.hpp
brio::RtcDomain::apb_clock(true);
if (brio::Reset::power_on(flags) && brio::Tamp::backup(31) != known &&
    !brio::Tamp::flag(brio::TampFlag::all)) {
    brio::RtcDomain::reset();                           // a missed domain power-on reset, done now
}
brio::RtcDomain::unlock(true);
(void)brio::Tamp::backup(31, known);                    // a dropped write would show in the next readback
```

(an excerpt from the start of `main()`; the erratum adds that a CRC over
the domain's registers kept in that register makes the test stronger).

**Trimming the crystal.** A crystal measured 11.4 ppm slow is
corrected by CALP (+488.5 ppm) less 500 masked pulses:

```cpp
const bool trimmed = brio::Rtc::calibrate<brio::RtcCalibration{.plus = true, .minus = 500}>();
```

(an excerpt; refused under PREDIV_A < 3, and the value refused at compile
time where the window's stuck bits would round it).

**The backup SRAM.** Its clock and the domain's gate, then words:

```cpp
brio::BackupSram::clock(true);
const bool kept_in_standby = brio::BackupSram::retention(true);   // false: BRRDY never came
(void)brio::BackupSram::word(0, 0x12345678u);                      // a dropped write shows in word(0)
```

(an excerpt, DBP set; without `retention(true)` the words survive a
system reset and Stop, not Standby or a battery).

## Bench findings

`test_stm32h5_rtc`, on the WeAct STM32H562VGT6 board (revision X) at 250
MHz from PLL1 on the 8 MHz crystal, the RTC on the 32.768 kHz crystal:
`z` 12 runs of 12 (104 verdicts each), letter `v` (a real reset) 10 runs
of 10, letter `e` (BKERASE) once. The figures below are the spread over
the runs; each letter's bound is derived beside its verdict in the
suite.

- **The two crystals agree within 63 ppm**: 32768 LSE periods are
  250015965..250015985 core cycles (+63 ppm, the core against the LSE,
  as docs/stm32h5/clock.md measured), and the calendar's 1 Hz edge,
  alarm A, the binary counter, SSCLR's period and the wake-up timer all
  show the same 63 ppm: one second is 250015967..250015998 cycles.
- **Initialization mode**: entering takes 14496..14546 cycles (1.9
  RTCCLK, the chapter's "around 2"); leaving and the first shadow copy
  (RSF) 14539..22189 cycles (1.9 to 2.9 RTCCLK).
- **A reading costs** 115 cycles through the shadows (`read()`), 174
  bypassed (two triples and the compare), `subsecond()` bypassed 53.
  The RTC's interrupt body, `Rtc::isr()`, takes 51 cycles at its longest.
- **The binary mode**: the 32-bit counter reads 0xFFFFFFFF right after
  `init()` and counts 16384 ticks in 125008016..125008066 cycles; a
  binary alarm on MASKSS 12 fires every 4096 ticks (31251974..31252006
  cycles); SSCLR's alarm every 3277 ticks (25003109..25003134 cycles),
  the counter never below the floor 0xFFFFF333; a 1000-tick shift moves
  the counter within the suite's two ticks; the mixed calendar counts one
  second per 2^15 ticks.
- **The BCD sub-seconds**: SUBFS 64 delays the position by exactly 64
  ticks of 256 Hz and ADD1S with SUBFS 192 advances it by 64; ADD1H and
  SUB1H move the hour.
- **The alarms**: A (MASKSS 8, SS 128) every second, B (MASKSS 6) every
  250 ms (62503985..62503997 cycles); A's handler finds SS at 128 every
  run; the seconds alarm flags as the unit turns, SS at 255.
- **The write flags of the alarms exist**: ICSR bits 1:0, reserved in
  RM0481 51.6.4 and named ALRAWF/ALRBWF by the device header, read 3 with
  both alarms off - writable, as the header's names say.
- **The wake-up timer**: RTCCLK/16 with WUT 204 fires every
  25026007..25026018 cycles (3280 RTCCLK); the first flag comes later
  than 51.6.6's "between WUT and WUT + 2" allows: 205.56 to 206.49 ck_wut
  after `set_wakeup()` over ten runs whose start fell at a random phase of
  ck_wut, WUTE being set within microseconds of the call - a band one
  ck_wut wide beginning at WUT + 1.5, so a program timing the first wake
  from WUTE allows WUT + 3; WUTWF 39659..123562 cycles after WUTE clears,
  under the chapter's bound of one ck_wut and one RTCCLK; WUTOCLR clears
  the flag 103 ck_wut after it rose.
- **The smooth calibration is the formula's to 0.11 ppm**: over 32768
  ticks of 8192 Hz, CALP moved the rate by 488431..488566 ppb against
  51.3.16's 488519, CALM 256 by -244077..-244189 ppb against -244081.
- **The calibration output on RTC_OUT2 at PB2** reads back on the pad:
  512 Hz (64 periods in 31251969..31252016 cycles) and 1 Hz (two periods
  in 500031945 cycles); the first 1 Hz rising edge after COSEL is set can
  be more than a period away, so the letter times two periods from the
  first edge.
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
- **BKBLOCK blocks the backup registers, never the backup SRAM**: the
  SRAM stays readable under BKBLOCK with RPCFG0 set before or after it.
  BKERASE erases the registers and leaves the backup SRAM with RPCFG0
  clear (letter e).
- **VSWRST takes effect only with DBP set**: with DBP clear the store
  leaves RCC_BDCR, the backup registers and the backup SRAM unchanged.
  With DBP set the domain resets (RCC_BDCR 0, the registers and the SRAM
  wiped) **and SRAM2 is erased** - ES0565 2.2.14, every run, the erase
  over within 135 cycles of the reset's return. The LSE runs again 125 ms
  after its restart (a warm crystal).
- **The backup registers and the backup SRAM survive a software reset**
  (letter v): at the boot after `Reset::software()` DBP is clear, the LSE
  ready with nobody starting it, RTCSEL and RTCEN kept, the calendar at
  12:34:56..58, 30 patterned registers and 1024 SRAM words intact.
- **The retention regulator** reports BRRDY 186491..186715 cycles (0.75
  ms) after BREN.

## Not covered yet

Driver gaps:

- **The tamper pins and the active tampers** (TAMP_IN1..8, TAMP_OUT1..8,
  TAMP_FLTCR, TAMP_ATCR1/2, TAMP_ATSEEDR, TAMP_ATOR, TAMP_OR's remaps):
  declined - security, out of this stratum's scope. `Tamp::any_armed()`
  reports one another program armed.
- **The secure and privileged protection** (RTC_SECCFGR, RTC_PRIVCFGR,
  RTC_SMISR, TAMP_SECCFGR, TAMP_PRIVCFGR, TAMP_SMISR, the backup register
  zones, BHKLOCK): declined - TrustZone is off on the bench parts and
  every access is the non-secure privileged core's.
- **The DMA and timer triggers** of the alarms and the wake-up timer:
  born with the GPDMA chapter and the timers' trigger inputs, which carry
  ES0565 2.2.2.
- **The 12-hour format**: declined, a representation of the 24-hour
  reading.
- **The H503 and the H5Ex/H5Fx classes**: the driver compiles against
  their headers' register names; their reference manuals (RM0492 and the
  H5Ex/H5Fx one) were not read, so its sequences are RM0481's there.

Implemented, not bench-verified:

- **The LSE's digital bypass, the LSI and the HSE as RTCCLK, LSCO**: the
  boards run a crystal; a board fed a clock on OSC32_IN, and a suite
  letter selecting the LSI or the HSE after a domain reset, would measure
  them.
- **`RtcDomain::lse_css()` armed**: one-way until a failure or a domain
  reset, and a false detection would take the RTC's clock away for every
  letter after it; the disarm refusal is measured, the arming is not. A
  letter that arms it and ends with the domain reset would.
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
- **LPCAL's effect, the 16- and 32-second windows**: the 32-second window
  outlasts the DWT's 17 s at 250 MHz; a count against the kernel tick
  would measure it.
- **SSR underflow** (SSRUF): 36 hours at 32768 Hz; a mixed setup with a
  slow ck_apre and a shifted counter would bring it closer.
- **The internal tampers but ITAMP5**, the confirmed mode's erase on a
  real event, and the monotonic counter's overflow: their sources are
  conditions a suite does not create (a supply or temperature out of
  range, a clock failure, a debugger's attach, 2^32 writes).
- **The STM32H562RGT6**: the same suite on the 64-pin board.
