# RTC, TAMP and the RTC domain (STM32G4)

The STM32G4's real-time clock is version 3 of ST's block, the one the STM32G0
carries, and the tamper and backup block TAMP stands beside it. Their drivers
and their document are the version's: **read
[../st/rtc_v2.md](../st/rtc_v2.md) first**, for the calendar, the alarms, the
wake-up timer, the trims, the timestamp, the tampers, the verbs and the
examples. This page holds what the STM32G4 decides around them: `RtcDomain`,
the domain's gate and the clock's source; the three interrupt lines; the pads;
the backup registers each part has. The LSE oscillator is the clock chapter's
`Rcc` ([clock.md](clock.md)).

**Nothing of this page has run on silicon.** The drivers are compiled over
this family's table on every device header (`brio check stm32g4`); no
STM32G4 has counted a second under brio.

The smallest use, a calendar on the board's 32.768 kHz crystal, set once - an
excerpt from `main()` after the clock's `init()`:

```cpp
#include "stm32g4/rtc.hpp"

brio::RtcDomain::unlock(true);             // DBP: the LSE's bits are behind it
if (brio::RtcDomain::selected() != brio::RtcClockSource::lse &&
    brio::RtcDomain::selected() != brio::RtcClockSource::none) {
    brio::RtcDomain::reset();              // one-way: the way back wipes the domain
}
if (!brio::Rcc::lse_ready()) {
    brio::Rcc::lse_enable(brio::LseDrive::medium_high);
}
uint32_t polls = 80'000'000;               // seconds, at any rate of this family
while (!brio::Rcc::lse_ready() && --polls != 0) {}

if (brio::RtcDomain::open(brio::RtcClockSource::lse) && !brio::Rtc::calendar_set()) {
    (void)brio::Rtc::init(brio::rtc_prescalers_for(32'768),
                          {.hour = 12, .day = 1, .month = 6, .year = 27, .weekday = 2});
}
```

`open()` starts no oscillator: selected on a crystal that does not run, the
RTC does not count, and `init()` answers false within its bound.

## Documents of record

- RM0440 Rev 9: 6.1.3 and 6.4.1 (the domain's gate, PWR_CR1.DBP), 7.2.12 and
  7.4.27 (the RTC's clock, RCC_BDCR), 14.3 table 100 (the vectors), 15.3
  table 101 and 15.5 (the EXTI lines), 47.16.2 (DBGMCU_APB1FZR1); chapters 37
  and 38, the RTC and TAMP, are the version's page's. They are RM0444's
  chapters 30 and 31 section for section, so the drivers' comments, which cite
  30.n and 31.n, are read here as 37.n and 38.n.
- DS12288 Rev 6 (the STM32G474): table 12 (the pads of each package), table 13
  (the alternate functions).
- ES0430 Rev 10: 2.2.4, 2.2.5 and 2.2.8 (below). Its items on the RTC and on
  TAMP were not read ("Not covered yet").
- The device headers of `third_party/cmsis-device-g4/`: the backup registers
  and the inputs each part has.

Code: `brio/stm32g4/rtc.hpp` (`RtcDomain`, the family's table of facts and the
names), over `brio/st/rtc_v2.hpp` and `brio/st/tamp_g0.hpp`. Family fixture:
`test/family_stm32g4/rtc.cpp` and the units that must not compile
(`neg/rtc_backup_past_the_end.cpp`, `neg/rtc_tamper_isr_alone.cpp`). Test
suite: `test_st_rtc_v2`, the version's, which no STM32G4 has run.

## What this chip decides

**The domain and its gate.** The LSE, the RTC, TAMP and the backup registers
live in the RTC domain, which a system reset does not reach. PWR_CR1.DBP gates
every write into it and is clear after a system reset. The registers also want
a bus clock, RCC_APB1ENR1.RTCAPBEN, which is not RTCEN: the clock counts
without it, and nothing can read it. `RtcDomain::open()` does the four steps:
DBP, the bus clock, the source, RTCEN.

**The source is chosen once.** RTCSEL takes the LSE, the LSI or the HSE
divided by 32, and cannot be changed until a domain reset, or until a failure
of the LSE is detected (7.4.27), a detection that no verb arms here.
`select()` answers false when another source stands. `reset()` is the way
back, at the price of the calendar, the alarms, the backup registers and the
LSE, which starts again from nothing. On the LSE or the LSI the RTC runs on
under a system reset.

**Three vectors, and lines that latch** (tables 100 and 101):

| What | EXTI line | Vector | The body the handler calls |
|---|---|---|---|
| alarm A, alarm B | 17 | `RTC_Alarm_IRQHandler`, 41 | `Rtc::alarm_isr()` |
| the wake-up timer | 20 | `RTC_WKUP_IRQHandler`, 3 | `Rtc::wakeup_isr()` |
| the timestamp, the tampers, the LSE's clock-security system | 19 | `RTC_TAMP_LSECSS_IRQHandler`, 2 | `Tamp::tamper_stamp_isr()` |

These lines are configurable: the verbs that arm an interrupt open the line,
its rising edge and its mask, and the bodies clear its pending bit before they
look at the flags. Line 19 has two blocks behind it, so one body serves both,
and `Tamp::isr()` does not exist here. It answers the flags of the two apart:

```cpp
extern "C" void RTC_TAMP_LSECSS_IRQHandler() {
    const auto served = brio::Tamp::tamper_stamp_isr();
    if ((served.tamper & brio::TampFlag::input(1)) != 0u) { /* the pad on PC13 */ }
    if ((served.stamp & brio::RtcFlag::timestamp) != 0u) { /* a timestamp was taken */ }
}
```

**The pads.**

| Function | Pad |
|---|---|
| TAMP_IN1, RTC_TS, RTC_OUT1 | PC13 |
| TAMP_IN2 | PA0 |
| TAMP_IN3 | PE6, not bonded on the packages of 48 pins |
| RTC_OUT2 | PB2, AF0 |
| RTC_REFIN | PA1 or PB15, AF0 |

PC13 is the bench board's key, and its transitions disturb the LSE (ES0430
2.2.8): an output of the RTC's belongs on PB2, through `output2(true)`.

**The backup registers** are 32 on the STM32G414, G471, G473, G474, G483,
G484, G491 and G4A1 and 16 on the STM32G411, G431 and G441, as the headers
declare them; `backup<n>()` past the end does not compile.

**The internal tampers** are 3 to 6 (38.3.2): the LSE's monitor, the HSE's,
the calendar's end and ST's read-out. They come out of a domain reset armed,
and each erases the backup registers.

**The copies of the calendar are not trusted**: the driver keeps BYPSHAD set
and reads the running counters twice, which is right whether the copies are
sound or not. The errata sheet's items on the RTC would say which.

**ES0430 2.2.4**: the LSI can be unstable while it clocks the RTC or the LSE's
clock-security system. **ES0430 2.2.5**: a supply that stops between 100 and
700 mV on its way down can leave the domain without its reset and RCC_BDCR
unpredictable; the workaround is `RtcDomain::reset()` at a power-on boot,
which the program calls, because it also ends a calendar that was right.

## Types and verbs

- `RtcDomain` - `unlock(on)`, `unlocked()`; `apb_clock(on)` and its readback;
  `selected()`, `select(source)`, `enable(on)`, `enabled()`; `reset()`;
  `open(source, wipe = false)`; `bdcr()`. `RtcClockSource` is `none`, `lse`,
  `lsi` or `hse_div32`.
- `Rtc`, `RtcFlag`, `Tamp`, `TampFlag`: the version's
  ([../st/rtc_v2.md](../st/rtc_v2.md), "Types and verbs").
- `tamper_flag(index)`, `internal_tamper_flag(y)`: an event's bit by the
  manual's number, 0 for one this chip has not.

## Not covered yet

Driver gaps:

- **ES0430's items on the RTC and on TAMP**, not read. What they could change:
  `rtc_shadow_sound` in the table, and with it two loads fewer a reading.
- **The LSI as a source**: `RtcDomain` can select it and no verb of this
  stratum starts it.
- **The LSE's clock-security system, its bypass, and LSCO**
  ([clock.md](clock.md)): not offered; the vector they share is.
- **A wake from Stop or Standby**: this stratum has no sleep modes yet.

Implemented, not bench-verified: everything on this page. What would measure
it is `test_st_rtc_v2` on the bench board, whose crystal is on PC14 and PC15;
it needs no wire.
