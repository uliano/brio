# Power control and the sleep sites - the stopping half (STM32H5)

This document is for a programmer who wants an STM32H5 to sleep deeper
than the kernel's own idle, which is a plain WFI: a Stop at one of its
three regulator scales, or a Standby, with the kernel's time kept right
across the Stop. `brio/stm32h5/pwr.hpp`'s `Pwr` is RM0481 ch. 10 (the
modes, the Stop's prices, the flags that say what the chip came back
from, the wake-up pins, the I/O retention, the supply monitors, the VBAT
charger); `brio/stm32h5/sleep.hpp` holds the two sleep sites the power
manager of `util/power.hpp` drives ([../design/power.md](../design/power.md)
is the model, with its depth ladder and its votes): the plain site, and
the timed site that places the RTC's wake-up timer on the nearest
deadline and resynchronizes the SysTick tick from the RTC's binary
counter after the Stop.

The smallest use, the timed site under the manager, in outline - an
excerpt that assumes a clock task `SysClock`, the SysTick ticker bound
and started, and an active object `Blinker` that votes:

```cpp
#include "stm32h5/sleep.hpp"

using P = brio::Stm32h5Platform<>;
using Site = brio::Stm32h5TimedSleepSite<P, SysClock>;   // the LSE, by default
using Manager = brio::PowerManager<P, Site, brio::PowerConfig{}, Blinker>;

extern "C" void RTC_IRQHandler() { Site::isr(); }

int main() {
    // ... clock, ticker, console ...
    if (!Site::init()) {
        // no crystal or a refused RTC: the site works as the plain one,
        // and a Stop freezes kernel time
    }
    brio::Tenuto<P, Blinker, Manager>::run();
}
```

and, where the application decides it is idle,
`brio::post<Manager>(brio::SleepRequested{brio::SleepDepth::deep, reply})`.

What decides correctness even there:

- **The wake path speaks to the manager.** After any wake, an active
  object with nothing to say posts `SleepRequested{none}`: the manager's
  first event after the wake disarms the site, and the disarm is what
  puts the clock back. Without it the program runs on the 32 MHz wake
  clock with its dividers computed for 250 MHz, and on the SysTick
  timebase the tick stays paused.
- **What a Stop gives back.** The chip wakes on the HSI at the rate
  HSIDIV gave it (32 MHz under every clock task but an `hsi` one), at
  VOS3, with the three PLLs, the HSE, the CSI and the HSI48 off: the
  console's divisor and SysTick's reload are wrong, and a peripheral on a
  PLL output has no kernel clock, until the site's `disarm()` (or
  `resume_clock()`, which a wake handler may call first thing) puts the
  clock task's tree back. Putting the tree back takes the crystal's
  start, which grows with the time the crystal was off: 0.2 ms after a
  Stop of 5 ms, 0.4 after 20 ms, 1.0 to 1.3 ms after a second ("The
  clock a Stop gives back", below, with what each oscillator does and
  what the HSI48's users owe). Under a dynamic clock a `delay_us()`
  asked before the rate is back is refused, false at once: the site's
  `arm()` marks a deep rung's Stop (the clock's `stop_armed()`), and
  until the site's `disarm()` the rate reads unsettled whenever SYSCLK
  is off the source of the rate the clock has recorded - every wake
  under the arm, a handler's `restore()` between two of them
  notwithstanding.
- **A probe leaves the clocks on.** DBGMCU_CR's DBG_STOP and DBG_STANDBY
  keep the core clocked through a deep sleep, OpenOCD's target script sets
  them at every examine, and only a power-on reset clears them: `brio
  flash` clears them after programming ([README.md](README.md), "Flash
  and upload"), and a board inspected since is not measuring a Stop.
- **Standby is a reset.** Its wake returns through the reset vector with
  every SRAM lost, so it is off the ladder: a program enters it with
  `Pwr::enter(PwrMode::standby)` and its boot reads `Pwr::standby_flag()`
  and the backup registers.
- On the SysTick timebase the plain site leaves kernel time frozen for
  the whole Stop (armed events mature late by its length, measured
  below); the timed site lifts that. On the tickless timebase
  ([lptim.md](lptim.md)) kernel time counts through the Stop and only the
  plain site compiles.

## Documents of record

- RM0481 Rev 6: ch. 10 (PWR) - 10.5.2 and 10.5.3 (the regulator in Stop
  and Standby), 10.8 with tables 107 to 112 (the modes, what each
  peripheral can do in each, entry and exit), 10.8.6 and 10.11.18 (I/O
  retention), 10.11.1 to 10.11.4 and 10.11.15 to 10.11.17 (PMCR, PMSR,
  the wake-up pins), 10.6 and 10.11.12 to 10.11.14 (the monitors), 10.4.7
  and 10.11.7 to 10.11.9 (the backup domain); ch. 11's low-power side -
  11.4.9 with tables 119 and 120 (the clocks of a Stop), 11.6, 11.8.5
  (STOPWUCK, STOPKERWUCK); table 157 (the EXTI lines); 51.3.3 and table
  558 (what drives PC13); 49.4.4 with table 546 (the IWDG's refreshes).
- DS14258 Rev 6: table 39 (the wake-up times), table 47 (the LSI), the
  HSE's start-up time, the pinout (the wake-up pins' pads).
- ES0621 Rev 3 (the STM32H523, revision A): 2.2.17, 2.11.1, 2.10.1 and
  2.2.18 are ES0565's 2.2.32, 2.12.1, 2.11.1 and 2.2.33, word for word,
  met where those are; it carries neither 2.2.5 nor 2.2.7, and no item
  on VOS1 or VOS2 ([clock.md](clock.md), "Two voltage scales by default").
- ES0565 Rev 9, revision X (the bench chips): 2.12.1 (the IWDG's early
  interrupt does not wake from Stop - reproduced below), 2.11.1 and
  2.2.32 (acted on in stm32h5/lptim.hpp), 2.2.33 (the first flash erase
  or program after a Standby freezes the CPU about 120 us: this stratum
  neither erases nor programs the flash), 2.2.1 (a toggling PC13 disturbs
  the LSE on the LQFP packages: nothing here toggles PC13); 2.2.5 (no
  exit from Standby but a power-on) and 2.2.7 (40 uA on a floating PA11
  or PA12 in Stop and Standby) are revision A only.
- Drivers: `stm32h5/pwr.hpp` (`Pwr`, `StopConfig`, `PwrSram`),
  `stm32h5/sleep.hpp` (`Stm32h5SleepSite`, `Stm32h5TimedSleepSite`),
  `stm32h5/clock.hpp` (the four `Rcc` verbs of a Stop's clocks). Family
  fixture `test/family_stm32h5/pwr.cpp` and eight negatives under `brio
  check stm32h5` (the unread classes, the absent wake-up pins, the timed
  site on a tickless platform or the HSE, a tickless Stop below SVOS3,
  SVOS5 with the flash in normal mode). Bench suites
  `test_stm32h5_power` and `test_stm32h5_tickless`'s letters d and f (a
  letter is one command key of a suite's console and the group of
  verdicts it runs).

## What the silicon does

Three modes (10.8, table 107), and nothing between Sleep and Stop - no
low-power run, no low-power sleep:

| Mode | What stops | What survives | How it ends | Wake clock |
|---|---|---|---|---|
| Sleep | the CPU's clock | everything | any enabled interrupt | the one before |
| Stop | every clock of the core domain; PLL1..3, the HSE, the HSI48; the HSI and the CSI unless HSIKERON or CSIKERON | SRAM (unless shut off) and every register | an EXTI line in interrupt mode with its NVIC line enabled; table 108's wake columns | the HSI at its HSIDIV rate, or the CSI with STOPWUCK; VOS3 |
| Standby | the core domain's supply | the backup domain (RTC, TAMP, the 32 backup registers, the backup SRAM with BREN), PWR_BDCR, PWR_IORETR, RCC_RSR, RCC_BDCR | NRST, the IWDG's reset, a wake-up pin's edge, an RTC or TAMP event | the HSI at 32 MHz, through the reset vector |

The mode is two bits in two places: the core's SCR.SLEEPDEEP says "the
next WFI is a deep sleep", PWR_PMCR.LPMS says which (0 Stop, 1 Standby).
`Pwr` writes both, and nothing else in the stratum writes SLEEPDEEP, so
`Pwr::mode()` is one read with one answer; the platform's `idle()` takes
whatever is armed.

A Stop is one mode with three prices (10.11.1, table 110): the
regulator's Stop scale - SVOS3 (the reset value), SVOS4 or SVOS5, each
lower and slower to leave; the flash in normal or low-power mode (FLPS,
forced at SVOS5); and any SRAM block shut off, its content lost. On the
STM32H562 the blocks are SRAM1, SRAM2 (its 48 KB and 16 KB parts), SRAM3
and the Ethernet SRAM, which exists although the part has no Ethernet
controller. On the STM32H523 they are SRAM1, SRAM2 (its 48 KB part and two of
16 KB) and SRAM3, and no Ethernet SRAM (`PwrSram::ethernet` is 0 there,
the header declaring no such bit).

A Stop is entered only if nothing is pending (10.8.3; table 111's note:
every EXTI pending bit and every peripheral flag that raises a wake-up
interrupt must be clear), and one that is not entered is no error - the
WFI falls through. So a program reads what happened: PWR_PMSR.STOPF
("the system has been in Stop mode", cleared by any reset or by CSSF) and
SBF (the same for Standby, cleared only by a power-on reset or CSSF).

Standby's entry needs the wake-up pins' flags clear (table 112) and the
RTC's or TAMP's flag of the chosen wake source. Every SRAM is lost on
every class; the backup SRAM survives only with its regulator on
(PWR_BDCR.BREN, `BackupSram::retention()` in stm32h5/rtc.hpp). The pads
float unless IORETEN is set: then each pad but the wake-up pins and the
JTAG pads is sampled at the entry and held by its pull-up or pull-down,
through the Standby and after the wake until IORETEN is cleared - and
not at all with DBG_STANDBY set (10.11.18's note).

The wake-up pins: eight on every RM0481 class (five on the H503), on the
H562/H563 WKUP1 PA0, WKUP2 PA2, WKUP3 PI8, WKUP4 PC13, WKUP5 PB7, WKUP6
PC1, WKUP7 PD2 and WKUP8 PD3 (DS14258's pinout) - PI8 is on neither
bench package, PD3 not on the LQFP64. Each has an enable, an edge and a
pull applied while it is enabled (10.11.17). Table 157 gives them no EXTI
line. And table 558: PC13 is the wake-up pin only while the RTC and TAMP
drive nothing on it, so no peripheral of the chip can drive a wake-up
pin: a wake by a pin's edge needs a wire.

### The memories' clocks in Sleep

Sleep stops the CPU's clock alone. The flash interface, the SRAMs and
every enabled peripheral keep theirs, unless their bit in the RCC's
low-power enables is cleared (RCC_AHBxLPENR and RCC_APBxLPENR, RM0481
11.6 and 11.8.33 on): then the hardware stops the clock at each WFI and
starts it at each wake. brio leaves all of them set, and offers the
memories' share as one call, made once after the clock's `init()`:

```cpp
brio::Rcc::sleep_gate(brio::SleepGate::flash);   // the flash interface stops in Sleep
```

| Choice | Stops in Sleep | For a program that |
|---|---|---|
| `none` (reset) | nothing | does anything |
| `flash` | the flash interface | has no DMA reading the flash while it sleeps |
| `memories` | the flash interface and every SRAM | has no DMA in flight while it sleeps |

**WARNING: a DMA transfer that touches a stopped memory is corrupted in
silence.** The channel does not wait for the wake. It runs to its end
during the Sleep, reads stale data, loses what it writes, and reports a
complete transfer with no error flag (measured, "Bench findings"). Neither
the driver nor the DMA's checks for it. What reaches the flash by DMA is
easy to miss: a constant table, or a string literal handed to a transmit
engine. A serial receive ring on a DMA channel is in flight for as long
as the port is open, so it rules `memories` out. In doubt, leave `none`.

The peripherals' own bits are not touched: a peripheral disabled in Run
has no clock in Sleep either, and an enabled one is there to work.

### What wakes a Stop - the scale matters

Table 108 gives the RTC/TAMP, the IWDG and the EXTI a wake column at all
three Stop scales, the LPTIMs, the USARTs, the LPUART, the I2Cs and the
SPIs at SVOS3 only (10.8.5's note: "When wake-up from Stop with
peripherals is needed, SVOS3 must be selected"; footnote 1: the HSI or
CSI as a kernel clock is available only at SVOS3). Measured on the bench
chips (`test_stm32h5_power` letters c, e, f):

| Wake source | SVOS3 | SVOS4 | SVOS5 |
|---|---|---|---|
| RTC wake-up timer (EXTI 17, direct) | wakes | wakes | wakes |
| RTC binary alarm | wakes | wakes | wakes |
| LPTIM1's compare on the LSE | wakes | **wakes** | **wakes** |
| a pad's edge on an EXTI line (PB4, LPTIM1's PWM, line 4) | wakes | wakes | wakes |
| the IWDG's early interrupt | **does not** (ES0565 2.12.1) | - | - |
| the IWDG's reset | ends the Stop (a reset) | - | - |

The LPTIM row contradicts table 108: LPTIM1 clocked by the LSE ends a
Stop at its count at SVOS4 and SVOS5 too. The manual is the promise and
one lot is not, so the tickless site keeps both of its Stop prices at
SVOS3 (below). An LPTIM on the LSE asks for no HSI or CSI kernel clock,
which is what footnote 1 ties to SVOS3; whether that is the reason is not
established.

### The clock a Stop gives back

11.4.9 says a Stop clears PLL1ON..PLL3ON, HSEON and HSI48ON and keeps
every other RCC register. On both STM32H562 bench chips it clears CSION
too. The system restarts on the HSI at the rate HSIDIV gave it, or on the
CSI with RCC_CFGR1.STOPWUCK (`Rcc::stop_wake_on_csi()`), and STOPKERWUCK
starts the other one as a kernel clock (table 119); HSIKERON and CSIKERON
keep an oscillator running, gated, through the Stop (table 120,
`Rcc::hsi_on_in_stop()`, `Rcc::csi_on_in_stop()`). 10.5.2: the regulator
comes back at VOS3.

The clock task's `restore()`, which `resume_clock()` calls, is what puts
the tree back; a plain `C::init()` would too, and it is not the same thing:
it asks for every driver to be set up again, and turns off a CSI the type
does not use. Under a `DynamicClock`, `resume_clock()` is the clock's
`restore()`, at every `disarm()`: nothing written when the rate's source,
its scale and every kernel PLL are found as they were (a Sleep), the
switch's own sequence for the rate in force otherwise (a Stop) - a kernel
PLL that runs left alone, one the Stop stopped started again, no root a
crystal's failure killed waited for, no user told; at once and true while a
switch is in progress in thread mode, so a wake handler may call it
([clock.md](clock.md), "A dynamic clock"). The table reads "the type" as the
rate in force. Oscillator by oscillator, on the
bench chips:

| | at the wake | after `resume_clock()` | a program that wants more |
|---|---|---|---|
| the HSI | on, the system clock (off if the wake is on the CSI) | on, the type's | - |
| the HSE | off (HSEON 0) | on if the type uses it | one the program had started with `Rcc::hse_enable()` outside its type is not brought back: name it in the type |
| PLL1, PLL2, PLL3 | off | locked, as the type runs them | - |
| the CSI | off: CSION reads 0 (11.4.9 does not list it), CSIKERON set or not; on if STOPWUCK or STOPKERWUCK is set, which sets it (11.8.1) | on again, under every type, where the program had it on (`Rcc::csi_enable(true)`, or an I2C's `init()` on it), and where the wake had set it | under STOPWUCK or STOPKERWUCK it stays on until `Rcc::csi_enable(false)` |
| the HSI48 | off (HSI48ON 0) | off: it is its users', not the clock task's | the RNG: `Rng::init(clock)` again, or the HSI48 started and `Rng::clear_clock_error()` ([rng.md](rng.md)); the USB: the HSI48 started ([usb.md](usb.md)); the CRS keeps CEN and AUTOTRIMEN, and by RM0481 table 128 resumes at the TRIM it froze with once the HSI48 is back |

The cost of `resume_clock()`, the crystal's start in it (`test_stm32h5_pll`
letter g, timed on the HSI, twenty runs a board; a Stop at SVOS3 of the
length in the first column):

| Stop | STM32H562RGT6, the three PLLs / PLL1 alone | STM32H562VGT6, the three PLLs / PLL1 alone |
|---|---|---|
| 5 ms | 174..177 / 163..166 us | 174..177 / 162..164 us |
| 20 ms | 419..477 / 407..467 us | 384..445 / 370..435 us |
| 50 ms | 854..1159 / 839..1183 us | 789..892 / 775..889 us |
| 1 s | 1004..1260 / 1014..1234 us | 1030..1338 / 1001..1305 us |

The time grows with how long the crystal was off and levels at about a
second's; a crystal still ringing from before the Stop would explain the
short ones, and nothing here measured its amplitude. The second and third
PLLs cost some 10 us, locked together with the first. The change of scale
inside it masks interrupts for 35 us ([clock.md](clock.md)).

### The silicon's offer

| Feature | Used? | Why |
|---|---|---|
| Sleep (WFI, SLEEPDEEP clear) | yes | the kernel's idle on every timebase |
| The memories' clock enables in Sleep (LPENR) | offered | `Rcc::sleep_gate()`, off by default for what it does to a DMA transfer ("The memories' clocks in Sleep") |
| Stop at SVOS3, SVOS4, SVOS5 | yes | the two deep rungs' prices; SVOS5 the SysTick site's default deep rung, SVOS3 the tickless one's |
| FLPS (the flash in low-power mode) | yes | the deep rungs' default; with the instruction cache serving the wake its price is not seen at all (the latency table) |
| SRAM shut-off in Stop | offered | `StopConfig::sram_off`, refused at run time for a block the program lives in: SRAM1 (static data) and the block of the stack's top - SRAM3 on the H562 and H523 images - so SRAM2, and the Ethernet SRAM where the class has one (not the STM32H523), are what is left |
| STOPWUCK (wake on the CSI) | offered | 19 to 25 us slower than the HSI at 64 MHz at every scale (the latency table), and the clock task restarts from the HSI anyway; nothing defaults to it |
| STOPKERWUCK, HSIKERON, CSIKERON | offered | HSIKERON buys 2.2 us at SVOS3 on the 32 MHz HSI at its running current; for a peripheral's kernel clock in Stop, the USART's chapter decides |
| Standby | offered, off the ladder | its wake is a reset (the ladder) |
| Standby with the backup SRAM | yes | `BackupSram::retention()`, measured below |
| I/O retention (IORETEN, JTAGIORETEN) | offered | measured on PB0; JTAGIORETEN not run |
| The wake-up pins | offered | the edge detector and its flag measured with the pin's own pull; a wake by a pin needs a wire |
| SLEEPONEXIT, SEVONPEND, WFE entry | offered | the kernel's loop is what sleeps; `Pwr::enter(m, true)` takes a WFE |
| PVD, AVD, the VDDIO2 monitor | offered | read at the board's 3.3 V; their EXTI line 16 is the application's |
| The backup domain's VBAT and temperature monitors, VBAT charging | offered | monitors read; charging not run (no battery on the desk) |
| CSLEEP/CDSTOP output pins | declined | debug aids on alternate functions, no user here |
| PWR_SCCR (the supply configuration) | read only | written once after a power-on; the H562 runs its one LDO |
| PWR_USBSCR (the VDDUSB detector and isolation) | used by the USB device | `Pwr::usb_supply()`: USB33DEN, USB33RDY waited for, then USB33SV (10.4.6); [usb.md](usb.md) |
| UCPD_STBY | declined | born with the UCPD |
| BOOSTE, AVD_READY | declined | the analog switch booster for VDD under 2.7 V: born with an ADC at low supply |
| PWR_SECCFGR, PWR_PRIVCFGR | declined | TrustZone is off ([README.md](README.md)) |

## The ladder

| Rung | Mode | Default price, SysTick site | Default price, tickless site |
|---|---|---|---|
| `none` | Sleep | - | - |
| `light` | Sleep (nothing lies between) | - | - |
| `standby` | Stop | SVOS3, flash normal (`stop_fast`) | the same |
| `deep` | Stop | SVOS5, flash low-power (`stop_low_power`) | SVOS3, flash low-power (`stop_low_power_svos3`) |

The two deep rungs are one mode at two prices, the site's template
arguments; `armed()` reads PWR_PMCR back and answers `standby` for the
first price, `deep` for anything else - a Standby armed by hand included.
Every `arm()` writes LPMS through `Pwr::arm()`, so no rung reaches
Standby and an LPMS left by anything else falls at the next round. On the
SysTick timebase `arm()` pauses the tick for the deep rungs (a Stop stops
SysTick anyway, and a pending tick would otherwise keep the WFI from
sleeping), and `disarm()` resumes it.

## The timed site

On the SysTick timebase `Stm32h5TimedSleepSite` keeps kernel time honest
across a Stop with the RTC in both roles. The alarm is the wake-up timer,
placed on `TimeEvents<P>::ticks_to_next()` rounded up: RTCCLK / 16 while
the deadline fits its 16-bit reload (0.49 ms a count, 32 s), the
one-second clock beyond. The witness is the RTC's binary mode: RTC_SSR
is a 32-bit down-counter of ck_apre, which the site runs at RTCCLK
undivided (PREDIV_A 0, BCDU 7), 30.5 us a count on the LSE and a lap of
36 hours. The difference of two readings is how long the world moved -
no calendar, no shadow registers (BYPSHAD), one register read twice -
and subtracting what SysTick counted leaves the frozen span for
`Ticker::advance()`. Two readings may each be a count off, so the resync
converts one count less than it read; and the rate is stated not below
the true one (the LSE's 32768, or the LSI's table 47 ceiling, 33600),
so an error lands the alarm late and the resync short, never early.

Its interrupt body has four acts: the clock put back first (everything
after it runs at the rate the dividers assume), the wake-up flag
acknowledged and the timer stopped, the resync, and Sleep armed with the
tick resumed - the never-early bias leaves kernel time a shade short of
the deadline, and the residual ticks mature on SysTick. A foreign wake
does not run this body; its progress is its own event, and the resync
happens in `disarm()`. The site owns the RTC whole (the TAMP backup
registers and the backup SRAM stay the program's); its price is
ck_apre's current at the undivided rate (no meter on the desk).

## Under a tickless platform

`Stm32h5Platform<LptimTicker<>>` counts kernel time on LPTIM1 and the LSE
through a Stop and places the loop's next deadline in its compare from
`idle_until()`; the ticker lets a compare it stores with SLEEPDEEP set
land before it sleeps (stm32h5/lptim_ticker.hpp, rule 3). The plain site
is the only site such a program takes: it arms the depth, puts the clock
back on `disarm()`, pauses nothing, and keeps both Stop prices at SVOS3,
enforced at compile time - table 108 promises the LPTIM's wake there
alone.

## Types and verbs

The headers are the reference; in outline:

- `PwrMode` (`sleep`, `stop`, `standby`), `StopScale` (`svos3`, `svos4`,
  `svos5`), `StopConfig` (scale, flash low-power, SRAM shut-off bits),
  `PwrSram` (the shut-off bits this class has), `PvdLevel`, `AvdLevel`,
  `WakeupPull`, `stop_config_valid()`.
- `Pwr`: the Run scale (`set_scale()`, the clock task's), `arm(mode)`,
  `arm(stop, config)`, `stop_config()`, `shut_off_allowed()`, `mode()`,
  `enter(mode, use_wfe)`, `stop_flag()`, `standby_flag()`,
  `clear_mode_flags()`, `wakeup_pin(n, ...)` and its compile-time twin,
  `wakeup_flag()`, `wakeup_flags()`, `clear_wakeup_flags()`,
  `io_retention()`, `jtag_io_retention()`, `pvd()`, `pvd_below()`,
  `avd()`, `avd_below()`, `vddio2_ready()`, `usb_supply()`, `usb_supply_ready()`,
  `usb_supply_valid()`, `backup_monitors()`,
  `vbat_low()`, `vbat_high()`, `temperature_low()`,
  `temperature_high()`, `vbat_charging()`, `debug_in_stop()`,
  `debug_in_standby()`, `debug_low_power()`, the raw readbacks. On the
  H503 and the H5Ex/H5Fx only the Run scale and the readbacks compile.
- `Rcc::sleep_gate(SleepGate)` and its readback: the memories' clocks in
  Sleep.
- `Rcc::stop_wake_on_csi()`, `stop_kernel_wake_on_csi()`,
  `hsi_on_in_stop()`, `csi_on_in_stop()`.
- `Stm32h5SleepSite<Clock, Timebase, standby_price, deep_price,
  OnClockFault>`: `arm()`, `disarm()`, `armed()`, `resume_clock()`.
- `Stm32h5TimedSleepSite<Platform, Clock, TimedSleepConfig, ...,
  OnClockFault>`: the same, plus `init()`, `isr()`, `resync()`,
  `place_alarm()`, `witness()` and readbacks of the last alarm and advance.
- `SleepClockPanic<Platform, Reporter>`, the sites' default
  `OnClockFault`: when the tree does not come back after a Stop (the
  crystal does not start, a PLL does not lock, within their bounded
  waits), `disarm()` and the timed site's `isr()` panic - the breadcrumb
  `PanicCode::assert_failed` with `sleep_clock_fault_context` - rather than
  run on at the wake clock with every rate computed for the promised one;
  `resume_clock()` called by hand answers false and acts on nothing.

## How to use it

A program that ends in Standby and wakes on the RTC's wake-up timer 100
ms later - an excerpt that assumes the RTC already runs (the timed site's
`init()`, or stm32h5/rtc.md's setup) and its vector bound; the boot after
reads `Pwr::standby_flag()`:

```cpp
#include "stm32h5/pwr.hpp"
#include "stm32h5/rtc.hpp"

[[noreturn]] void sleep_until_rtc() {
    brio::BackupSram::clock(true);
    (void)brio::BackupSram::retention(true);       // keep the backup SRAM through it
    (void)brio::Rtc::set_wakeup(brio::RtcWakeupClock::div16, 205u, true);   // 206 x 16 / 32768 s
    __disable_irq();
    brio::Pwr::enter(brio::PwrMode::standby);      // clears the wake-up pins' flags first
    for (;;) {
    }                                              // an entry refused falls through
}
```

A Stop by hand, outside a kernel, with SRAM2 shut off and the clock put
back after - an excerpt; the wake source is armed beforehand with its
NVIC line enabled:

```cpp
using Site = brio::Stm32h5SleepSite<SysClock>;

void stop_once() {
    if (!brio::Pwr::arm(brio::PwrMode::stop,
                        brio::StopConfig{brio::StopScale::svos4, true, brio::PwrSram::sram2})) {
        return;                                    // SRAM2 holds part of this image
    }
    __disable_irq();
    __DSB();
    __WFI();                                       // a pending line ends it under PRIMASK
    (void)brio::Pwr::arm(brio::PwrMode::sleep);
    if (!Site::resume_clock()) {                   // 250 MHz again, 0.2 to 1.3 ms (the crystal's start)
        brio::SleepClockPanic<brio::Stm32h5Platform<>>::fault();   // the crystal or a PLL did not come back
    }
    __enable_irq();                                // the wake's handler runs now
}
```

## Bench findings

Both boards, STM32H562RGT6 and STM32H562VGT6, revision X, 250 MHz from
the 8 MHz crystal. `test_stm32h5_power`'s all-key set (73 verdicts, letter m's 13 not yet among them) ran
fifteen times on each board, its Standby letter s (15 verdicts, five
resets each) ten times on each, and `test_stm32h5_tickless` (40
verdicts) fifteen times on each, every run green; the figures are the
ranges over all of them.

The precondition held on every run: DBG_STOP and DBG_STANDBY read 0
after `brio flash`. PWR_PMCR reads 0x0C at boot (its reset value),
PWR_SCCR 0x100 (the LDO), and the PVD and the AVD report VDD and VDDA
above every threshold at the boards' 3.3 V; the backup domain's monitors
report VBAT (VDD, with VDD present) and the die inside their bands.

**A Stop is a Stop.** Woken by the RTC 40 periods of RTCCLK/16 out, at
every scale: STOPF set, the DWT advanced 21 to 26 cycles across 20 ms
(where a Sleep advances five million), the chip back on the HSI at
32 MHz at VOS3 with PLL1 and the HSE off - and `resume_clock()` put PLL1
at VOS0 back in 366 to 427 us after these Stops of 20 ms. A Stop at SVOS5
with no wake source at all
was recovered by `brio flash` in under 3 s (the probe connects with NRST
held).

**The memories' clocks stopped in Sleep** (letter m, on the STM32H562RG
alone): 16 KB copied by words, the copy started at the top of a tick's
period with the WFI right behind it. With every clock left on, a copy from
the flash and one inside SRAM2 are over at the wake and exact. With
`flash`, the copy from the flash is over too, complete and with no error
flag, and 4062 of its 4096 words are wrong, the first of
them the word one flash line (16 bytes) earlier. The copy inside SRAM2 is exact. With
`memories` both are over, no error flag, 4095 words of 4096 wrong: the
destination keeps what it held. The wake costs the same under the three
choices, 9 cycles from SysTick's wrap to the first load after the WFI, the
code in the instruction cache. A hundred ticks of the kernel's idle with
every memory stopped last 100 ms on the wall, a console line leaving
meanwhile.

**The wake latency** (letter d), from the RTC binary alarm's edge to the
first instruction after the WFI, calibrated by the same measurement in
Sleep (which read -7 ns on every run: the method's zero), the median of
five Stops per run; the alarm and the wake are both locked to the LSE's
edge, so most rows read the same to the nanosecond run after run, and a
row's spread is given where a run differed:

| Stop price | Wake clock | Cache | Measured | DS14258 table 39 typ / max |
|---|---|---|---|---|
| SVOS3, flash normal | HSI 64 MHz | on | 4.10 us | 4.0 / 4.8 |
| SVOS3, flash normal | HSI 64 MHz | off | 4.02 to 4.38 us | 4.0 / 4.8 |
| SVOS3, flash low-power | HSI 64 MHz | on | 4.10 us (one Stop in five 8.60: a cache miss) | 7.9 / 11.5 |
| SVOS3, flash low-power | HSI 64 MHz | off | 8.70 to 9.06 us | 7.9 / 11.5 |
| SVOS4, flash normal | HSI 64 MHz | on | 13.67 to 13.95 us | 13.8 / 16.0 |
| SVOS4, flash low-power | HSI 64 MHz | off | 18.40 us | 17.7 / 21.9 |
| SVOS5, flash low-power | HSI 64 MHz | on | 26.60 (VG) and 27.17 (RG) to 27.45 us | 31.4 / 36.8 |
| SVOS5, flash low-power | HSI 64 MHz | off | 31.67 (VG), 32.03 (RG) us | 31.4 / 36.8 |
| SVOS3, flash normal | HSI 32 MHz | on | 5.81 us | (64 MHz only) |
| SVOS5, flash low-power | HSI 32 MHz | on | 28.31 (VG) and 28.87 (RG) to 33.51 us | (64 MHz only) |
| SVOS3, flash normal, HSIKERON | HSI 32 MHz | on | 3.56 to 4.12 us | - |
| SVOS3, flash normal | CSI 4 MHz | on | 26.27 us | 25.5 / 31.0 |
| SVOS3, flash low-power | CSI 4 MHz | off | 28.04 to 33.79 us | 27.7 / 34.2 |
| SVOS4, flash normal | CSI 4 MHz | on | 34.29 us | 35.3 / 40.8 |
| SVOS4, flash low-power | CSI 4 MHz | off | 39.54 us | 37.5 / 44.0 |
| SVOS5, flash low-power | CSI 4 MHz | off | 51.04 (VG), 56.79 (RG) us | 51.2 / 58.9 |

Every row inside table 39's maximum. Three things the table does not
say: with the instruction cache on, the code after the WFI is served by
the cache and the flash's low-power price disappears (4.10 us with FLPS
and without); on the 32 MHz HSI the board clock leaves, the SVOS3 wake is
1.7 us slower than at 64 MHz - a part of the restart counted in clock
cycles - and HSIKERON buys back 2.2 us of it; and the two boards differ
at SVOS5 by up to 5.8 us (the CSI, flash low-power), each inside the
maximum. A build that moved the measuring code moved every row by 0.2 us
(an earlier image read 3.90 us for the first row): the method's own
resolution.

**The wake sources** (letters e, f, h): LPTIM1's compare 164 counts out
ended the Stop at 5126 to 5157 us (168 counts, the counter's first count
coming four periods after its start) at all three scales - the table 108
contradiction above; LPTIM1's PWM on PB4, read by EXTI line 4 through the
pad's own input path, ended it at the next rising edge (1983 to 2044 us
after the WFI) at all three scales; a wake-up pin's edge, made by
switching WKUP1's (PA0) own pull from down to up while the pin is
enabled, raised WUF1 in Run every time, and the flag cleared with the pad
held high stayed clear - an edge detector, not a level; a Stop with WKUP1
armed was entered and ended by the RTC on time.

**The RTC's wake-up timer comes late of 51.6.6.** The chapter puts the
first flag WUT to WUT + 2 ck_wut periods after the enable; measured with
WUT = 20 on RTCCLK/16 it came 21.6 to 22.5 periods after (10528 to 10986
us in Sleep), up to half a period past the chapter's upper end, and with
WUT = 40 at 41.6 to 42.6 periods (20294 to 20782 us, in Stop). The timed
site's alarm only ever lands later than asked, which the time contract
allows; the suite's bands carry the measured excess.

**SRAM2 shut off** (letter g): 4 KB written, a Stop with SRAM2_48SO and
SRAM2_16SO set, every one of the 1024 words changed, every run; the same
Stop without them, none.

**Standby** (letter s): woken by the RTC's binary alarm, the backup SRAM
with BREN set came back intact and the 32 backup registers with it; the
wake reached `main()` 732 to 742 us after the alarm's edge (tWUSTBY 506
us typical, 653.6 max, then the crt); with BREN clear all 256 words
written were lost; woken by the wake-up timer 100 ms out it came back
101.6 to 102.1 ms after the arm; a wake-up pin held at its active level
(WKUP1 with its pull-up) does NOT wake a Standby - an edge does, and the
RTC's alarm ended it at 1000.7 ms; PB0 driven high into Standby with
IORETEN read 1 after the wake with no pull of its own, and 0 with its
pull-down once IORETEN was cleared. The boot after a Standby reads SBF 1,
STOPF 0 and RCC_RSR 0 - a Standby leaves no reset flag.

**A wake-up pin's edge ends a Standby** (letter w, by name, the pair: the
far board's `twi_peer` holds SDA low on its PB7, wired to this board's
PB7, WKUP5, armed for a rising edge, and lets it go 300 ms after its
acknowledgement): WUF5 set and not alarm B's, `boot_cause()` a Standby's
exit, `main()` 299.8 to 300.8 ms after the hold's acknowledgement - the
release's edge, tWUSTBY and the crt -, the peer seeing no SCL edge under
its hold; ten runs with each board as the one in Standby.

**The IWDG and Stop** (letter s, leg 5; the bench option bytes read
IWDG_STOP 1, the counter running in Stop): the early flag came 148.7 ms
(RG) and 150.5 ms (VG) after the arm, awake; the early interrupt did not
end a Stop (ES0565 2.12.1), the RTC at 221.1 to 221.4 ms did, and EWIF
stood at the wake - the counter ran through it; the reset ended a Stop
entered right after a refresh 299.9 to 300.0 ms (RG) and 303.8 to 303.9
ms (VG) after that refresh - each board's LSI - so a refresh sent with
the bus clock about to stop still crosses. What `Iwdg::arm()`
waits for before its closing refresh is [../st/iwdg_v1.md](../st/iwdg_v1.md)'s.

**The plain site through a real kernel** (letter k): the vote, the lock,
the deadline guard and the first event after the wake as the model says;
a 500 ms event with the RTC waking the chip at 250 ms matured after 500
ms of kernel tick and 728 to 729 ms of wall - the plain site's
restriction.

**The timed site** (letter t): a 500 ms event through a Stop at SVOS5
matured after 501.86 to 502.04 ms of wall, the resync handing back 501
ticks; ten rounds of 150 ms matured in 152.16 to 152.65 ms of wall, none
early, and over the ten rounds kernel time trailed the wall by 2 ms. The
lateness is the wake-up timer's first-flag excess, the clock's restore
and the tick the resync rounds away.

**The timed site on the LSI** (`test_stm32h5_sleep_lsi`, ten runs on
each board, judged on a wall that LPTIM1 counts on the LSE): the site
states the LSI at table 47's ceiling, 33.6 kHz, and the LSI weighed 32361
to 32370 Hz on the STM32H562RGT6 and 31960 to 31967 Hz on the
STM32H562VGT6, so every deadline lands late by the stated-to-true ratio
and never early - the same 500 ms event matured after 520.8 to 521.3 ms
of wall on the first and 527.4 to 528.0 ms on the second, inside the
bound that ratio gives, the resync handing back 501 ticks; ten rounds of
150 ms matured inside the band, none early, kernel time behind the wall
over them; the LSI's rate at the end within 1 % below the start's.

**The tickless timebase through Stop** (test_stm32h5_tickless d, f):
naps of 3, 10, 100 and 1000 ticks at both of the tickless site's prices,
each one LPTIM compare (two when the nap crosses a lap), each a Stop on
the HSI, each waking in its deadline's tick at the deadline's first count
(0 counts past it), the store before each Stop let land first (one
declined turn a nap); a real kernel with events every 7, 30 and 250
ticks for three seconds with the deep rung armed: 438 / 102 / 12
firings, none early, none late, 536 LPTIM interrupts for 533 distinct
deadlines, and one `SleepRequested{none}` closing the round with the
clock back.

**What it costs.** The plain site's `arm()` and `disarm()` are register
writes plus, on the way out of a Stop, the clock task's `restore()` (0.2 to
1.3 ms by the Stop's length, interrupts masked for the 35 us of the scale
change inside it);
the timed site's `arm()` adds a counter read and the wake-up timer's
programming, which waits for WUTWF (one ck_wut, 0.49 ms, after the clear).
Its resync, read in the release disassembly, is one call reading RTC_SSR
until two reads agree, a 32 by 32 multiply and a shift (the LSE's 32768
is a power of two, so no division), and `advance()` inlined with its one
division by the tick rate - about thirty instructions and three APB
reads with interrupts masked, once per wake; its interrupt body is the
clock's restore (a call, the time above when a Stop happened, two register
loads when not - RCC_CFGR1 and PWR_VOSSR, a third under a type with a
kernel PLL - and the byte that says whether the program had the CSI on),
the RTC's acknowledge inlined, and four short calls
(the timer's stop, the resync, SLEEPDEEP down, the tick's resume). Every
current figure is owed: there is no meter on the desk.

## Not covered yet

Driver gaps:

- What `Rcc::sleep_gate()` saves is not measured: DS14258's table 38
  gives the flash interface 10.2 uA/MHz, 2.5 mA at 250 MHz; a meter.
- The consumption of every mode and price, the SRAM shut-offs', the
  monitors' and ck_apre's at the timed site's undivided rate: a meter.
- A USART or LPUART waking a Stop on a kernel clock request (the SVOS3
  rule's subject): born with the serial chapter's wake (the USART traits
  state no wake line yet, [usart.md](usart.md)). An I2C address match
  waking a Stop at SVOS3 is measured ([i2c.md](i2c.md), letter x).
- LPTIM wakes at SVOS4 and SVOS5 under the tickless site: refused by the
  site, which follows table 108; the bench parts do it.

Implemented, not bench-verified:

- JTAGIORETEN, VBAT charging (no battery on the desk), the PVD on PVD_IN
  and the monitors' EXTI line 16: a letter needs a battery, a supply that
  moves or a wire.
- What a USART, an SPI or an I2C transfer in flight at a Stop becomes, and
  a Stop with the ADC, the DAC or a timer running: every user of
  `test_stm32h5_pll` letter g is idle at the Stop.
- SLEEPONEXIT, SEVONPEND and `Pwr::enter()` with a WFE.
