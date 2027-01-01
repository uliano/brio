# CRS, version 1 of ST's block

This page is for a programmer who runs a USB device from the internal 48 MHz
oscillator, the HSI48, or who wants to know how a USB clock without a crystal
holds its rate. The clock recovery system is a loop in hardware that measures
the HSI48 against a reference - the start-of-frame packets a USB host sends
every millisecond, the LSE crystal, or a pulse on a pad - and moves the
oscillator's trim to cancel the error, with no work of the CPU at all. The
STM32G0B1 and G0C1, the STM32G4 and the STM32H5 carry it, and its driver is
`brio/st/crs_v1.hpp` ([README.md](README.md) says what a version is). What a
chip decides around the block is on its family's page:
[STM32G0](../stm32g0/crs.md), [STM32G4](../stm32g4/crs.md),
[STM32H5](../stm32h5/crs.md). Section numbers are RM0481's; the other two
manuals' chapters number theirs in the same order.

A program includes its family's `crs.hpp` and writes `Crs`, a monostate (a
class with only static members and no objects, standing for the one block).
The smallest use, an excerpt of the setup code in `main()`, after the clock
task's `init()`:

```cpp
brio::Rcc::hsi48_enable(true);                      // the oscillator the loop trims
if (brio::Rcc::hsi48_wait_ready() && brio::Crs::start({})) {   // {}: the USB's frames as the reference
    // the hardware trims from here; Crs::status() reads each period's verdict
}
```

Another reference is another configuration. The LSE crystal, over 32, so that
a period has as many ticks as a USB frame has (an excerpt, the LSE already
running, the HSI48 started as above):

```cpp
constexpr uint32_t sync_hz = 32'768u / 32u;                              // 1024 Hz
constexpr uint16_t reload = brio::crs_reload_for(sync_hz);               // 46874
constexpr uint8_t felim = brio::crs_felim_for(reload + 1u, brio::hsi48_trim_step_ppm);
if (brio::Crs::start({.sync = brio::CrsSync::lse, .divider_log2 = 5, .reload = reload, .felim = felim})) {
    // RELOAD and FELIM must be the source's (12.4.6)
}
```

What decides correctness: **the reference must be there.** With the USB's
frames as the source the loop trims only while a host sends them. Before the
first frame, and after a `start()`, the HSI48 runs at its factory trim, which
is outside full speed's +-0.25 %; while the bus is suspended no SYNC comes and
the trim stays where the loop left it, the oscillator then drifting with the
temperature. With the LSE or a pad, keeping that source running is the
program's.

## Documents of record

RM0481 Rev 5 chapter 12, RM0440 Rev 9 chapter 8, RM0444 Rev 6 chapter 6. The
trimming step is each part's data sheet's, on the family's page. Driver:
`brio/st/crs_v1.hpp`, over the register descriptions
`brio/st/regs/crs_v1.hpp` (TRIM of seven bits) and
`brio/st/regs/crs_v1t6.hpp` (six bits, the STM32H5's). Test suite:
`test/st/crs_v1_suite.hpp`.

## What the silicon does

A 16-bit counter clocked by the HSI48 is reloaded with RELOAD at every SYNC and
counts down to zero, then up. At the next SYNC its value and direction are
latched (FECAP, FEDIR): the period's error in ticks of the oscillator, FEDIR
set when it ran slow. The hardware compares it with the tolerance limit,
FELIM, and with AUTOTRIMEN set moves TRIM, whose higher values are faster
(12.4.5):

| The error | TRIM | Flag |
|---|---|---|
| under FELIM | stays | SYNCOK |
| from FELIM, under 3 x FELIM | one step | SYNCOK |
| from 3 x FELIM, under 128 x FELIM | two steps | SYNCWARN |
| 128 x FELIM or more | stays | SYNCERR when the SYNC came early, SYNCMISS when none came |

ESYNC says that the counter reached zero, where the SYNC was expected. A trim
that would pass an end of its range stops there and sets TRIMOVF. After a
SYNCMISS the counter stands until the next SYNC. CFGR - the source, its
divider and edge, FELIM, RELOAD - is write-protected while the counter runs,
and TRIM is read-only while the hardware moves it.

**The two numbers (12.4.6).** RELOAD is 48 MHz / f_sync - 1, for the counter's
period is RELOAD + 1 ticks: 47999 against the USB's 1 kHz, the register's reset
value; `crs_reload_for()` rounds a ratio that is not whole to the nearest.
FELIM, by the chapter's formula, is half a trimming step in ticks, rounded up:
`crs_felim_for()`. The chapter adds that the hysteresis "can be increased by
slightly increasing the FELIM value", and the default does: against a USB host a
SYNC's error swings by up to 28 ticks either side of a mean that is itself up
to half a step off (below), so the formula's limit lies inside what the loop
sees with nothing to correct, and it steps on noise. `crs_usb_felim` is half of
the data sheet's MAXIMUM step, which keeps the loop from going back and forth
between two trims on any part of that data sheet, plus 30 ticks for the swing.
Each family's table checks at compile time that it stays, with the host's own
error, under the 120 ticks that are full speed's 2500 ppm. The register's reset
FELIM, 34, is a step of 0.14 %, which is no chip's here: "the trimming step
size depends upon the product".

**Nothing protects a wrong pair.** RELOAD must exceed 128 x FELIM, and the
hardware does not check it (12.4.6's caution): `start()` does, and refuses.

**In Stop** the registers freeze and the loop stands until the HSI48 runs
again (12.5).

## Types and verbs

| Name | Meaning |
|---|---|
| `CrsSync` | the reference: `pad`, `lse`, `usb_sof` |
| `CrsConfig` | the reference, its divider (a power of two), its edge, RELOAD, FELIM, `autotrim`; the defaults are the USB's |
| `crs_reload_for(sync_hz)`, `crs_felim_for(ratio, step_ppm)` | 12.4.6's two formulas |
| `crs_usb_felim` | the limit against the USB's frames, the family's |
| `crs_config_ok(config)` | what `start()` accepts |
| `CrsStatus` | the last SYNC: `fecap`, `below`, and the seven flags |

| Purpose | Verbs of `Crs` |
|---|---|
| the loop | `start(config)`, `stop()`, `running()` |
| the trim | `trim()`, `set_trim(value)`, `autotrim(bool)`, `autotrim()`, `trim_max`, `trim_middle` |
| what a SYNC measured | `status()`, `clear()`, `error_ppm(ratio)` |
| a SYNC by software | `software_sync()` |

`start()` answers false, with nothing written, when the HSI48 is not running or
the configuration is not acceptable; it never starts the oscillator itself. It
resets the block, so the trim starts from its middle. `set_trim()` answers false
under `autotrim(true)` and past `trim_max`. Nothing here waits, and nothing
masks interrupts. `start()` and `stop()` move a clock gate in a register that
other drivers share, and the verbs that write CRS_CR are read-modify-writes:
all of them belong to one context, the main one.

**The first SYNC after `start()` says nothing**: it ends a period that began
when the counter was enabled and not at a SYNC. It may leave SYNCERR, and may
move the trim by a step or two, which the next ones bring back. A program that
judges the flags calls `clear()` after it.

## The block's offer, and what this driver takes

| The offer | Taken? | Why |
|---|---|---|
| Automatic trimming | yes, by default | the loop needs no CPU |
| The USB's frames as the reference | yes, by default | the USB device's own |
| The LSE, a pad, a SYNC by software | yes | `CrsConfig::sync`, `software_sync()`; the pad's alternate function is the program's to select |
| Trimming by hand | yes | `autotrim(false)` and `set_trim()` |
| The interrupts | no | the loop needs no CPU and every flag is readable; born with a program that must act on a lost lock |

## The suite

`test/st/crs_v1_suite.hpp`, no wire and no USB host: the reference is the
board's LSE crystal over 32. **It passes on the block's model and on an
STM32H562.** Letter `a` judges the registers, `start()`'s fields and its
refusals and the trim by hand; `b` the oscillator's error and its trimming step
against the data sheet; `c` each limit's flag and the steps the hardware makes
of it; `d` the loop, brought back from ten steps either way and then left at
rest; `e` the end of the trim's range; `f` a SYNC by software, an expected SYNC
and a missed one. The model (`brio/host/sim_crs_v1.hpp`) has an oscillator with
an error, a trimming step and a reference that wobbles; it reports CFGR written
while the counter runs, a RELOAD not above 128 x FELIM, and a TRIM written
where the write is ignored.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_crs_v1)
build-cmake/host/test_st_crs_v1
```

On a board it is the application `test_st_crs_v1` of `stm32h5/`, `stm32g4/` and
`stm32g0/` (the STM32G0B1).

## Bench findings

On an STM32H562RGT6 and an STM32H562VGT6, a USB host's frames the reference and
the limit at 90 ticks, from the USB's suite on a board with a host; the last
entry is the suite's above, against the crystal.

- **A hundred consecutive SYNCs are all SYNCOK under the hardware's
  trimming**, none missed, in every run: the error stayed within -35..+77
  ticks (-730..+1600 ppm) on the STM32H562RGT6, at trim 31 or 32, and within
  -75..+91 ticks (-1560..+1900 ppm) on the STM32H562VGT6, at trim 32 or 33 - a
  step is 82 to 90 ticks here - against the 120 that are 2500 ppm.
- **The swing.** A hundred SYNCs with the trim unmoved swing by 24 to 55 ticks
  peak to peak, so a SYNC is within 28 of the middle; over ten seconds, by 73
  to 97, the extremes of 10 000 SYNCs, the oscillator's drift and the noise not
  separated.
- **A limit too high corrects late**: at 110 ticks the STM32H562VGT6 rested
  near 101 and one SYNC read 111, 2312 ppm of the 2500 that full speed allows.
- **The limit, 42 against 90**: the formula's 42 ticks made the loop step 78
  times in ten seconds of traffic on the STM32H562RGT6, with a bus error in
  about one step in sixty-five; at 90 it made three steps in forty such runs
  and there was no error ([the USB page](../stm32h5/usb.md), BUS ERRORS). The
  STM32H562VGT6 made 27 steps in ten seconds at 42 and none in twenty runs at
  90.
- **The trimming step**, the trim held four steps above and below where the
  loop had put it, the error averaged over sixteen SYNCs: 1763 to 1825 ppm on
  the STM32H562RGT6, 1804 to 1864 on the STM32H562VGT6.
- **Given back to the hardware four steps high**, the error was under the limit
  first at the third or fourth SYNC in every run, and after twelve the trim
  stood where it had been found or one above. The USB port stayed configured
  through it.
- **Against the LSE crystal over 32**, a SYNC every 46875 ticks, on the
  STM32H562RGT6: the HSI48 at the middle trim stood 21 ticks low (-450 ppm),
  the SYNCs swung by 22 ticks, a step of the trim was 1833 ppm, and the loop
  made one step in 200 SYNCs at rest.

## Not covered yet

Driver gaps:

- **The interrupts**: no program needs to act on a lost lock yet.

Implemented but not bench-verified:

- **the pad as the reference**: a square wave of about 1 kHz on a CRS_SYNC pad
  would.
