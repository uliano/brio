# CRS - the HSI48 trimmed to a reference (STM32H5)

This page is for a programmer who runs the USB device from the internal
48 MHz oscillator, or who wants to know how a crystal-less USB clock
holds its rate. The clock recovery system is a digital loop in hardware
that measures the HSI48 against a reference - the start-of-frame packets
a USB host sends every millisecond, the LSE crystal, or a pulse on a
pad - and moves the oscillator's trim to cancel the error, with no CPU
action at all. The driver is `Crs` in `brio/stm32h5/crs.hpp`, a
monostate (a type of static members standing for the one block),
known on the STM32H562, the H563 and the H523 only (below). A program that runs the
USB on the HSI48 never calls it: `Usb::init()` ([usb.md](usb.md)) starts it
on the USB's frames, exactly as this excerpt does (setup code in `main()`
after the clock task's `init()`), and `Usb::release()` stops it. With the
USB on a PLL output the driver touches the CRS at neither end, and a
program may run it for another user of the HSI48 (the RNG, against the
LSE):

```cpp
brio::Rcc::hsi48_enable(true);                      // the oscillator the loop trims
if (brio::Rcc::hsi48_wait_ready() && brio::Crs::start({})) {   // {}: the USB's frames as the reference
    // the hardware trims from here; Crs::status() reads each period's verdict
}
```

A program that calls it itself gives another reference, the LSE crystal
here (an excerpt, the LSE already running, the HSI48 started as above):

```cpp
constexpr uint16_t reload = brio::crs_reload_for(32768u);        // 1464: a period of 1465 HSI48 ticks
constexpr uint8_t felim = brio::crs_felim_for(reload + 1u, brio::hsi48_trim_step_ppm);   // 2
if (brio::Crs::start({.sync = brio::CrsSync::lse, .reload = reload, .felim = felim})) {
    // the loop trims against the LSE; RELOAD and FELIM must be the source's (12.4.6)
}
```

The prerequisite that decides correctness: the reference must be there.
With the USB's frames as the source the loop trims only while a host is
sending them. Before the host's first frame the HSI48 runs at its factory
calibration (+-1 % at 30 C, DS14258 table 44), outside full speed's +-0.25
%; while the bus is suspended no SYNC comes and the trim stays where the
loop left it, the oscillator then drifting with temperature alone.
`Usb::init()` on the HSI48 restarts the loop at the reset trim, 32, so
every bring-up begins from the factory calibration (a USB on a PLL output
from the crystal starts neither the HSI48 nor the CRS, [usb.md](usb.md)).
The host resets the bus and sends frames before its first request, and the
loop corrects up to two steps a SYNC (12.4.5): from the +-1 % edge, some
six steps of 0.175 %, a few frames bring the error under the tolerance
limit. Both bench chips were enumerated from that state in every run, and
once the frames come the loop corrects an error of 90 ticks or more, one
or two steps a SYNC (letter d of the USB's reference suite, below). The
duty this leaves a program is none while it uses the USB's frames; with
the LSE or a pad it is to keep that source running.

## Documents of record

**RM0481** Rev 6 ch. 12 (12.4 the functional description, 12.4.5 the
error evaluation and the automatic trimming, 12.4.6 RELOAD and FELIM,
12.5 the low-power modes, 12.7 the registers), 11.4.4 (the HSI48);
**DS14258** Rev 6 table 44 (the HSI48: 47.5..48.5 MHz at 30 C, -4.5/+4 %
over temperature, a trimming step of 0.175 % typical and 0.250 % at
most, 32 steps covering 4.70 % at least); **DS14540** Rev 3 table 42 (the
STM32H523's HSI48: the same figures); **ES0565** Rev 9 and
**ES0621** Rev 3 (no CRS erratum in either). The driver:
[`brio/stm32h5/crs.hpp`](../../brio/stm32h5/crs.hpp). Its suite is the
USB's, `test_stm32h5_usb` letter d.

## What the silicon does

A 16-bit counter clocked by the HSI48 is reloaded with RELOAD at every
SYNC edge and counts down to zero, then up; at the next SYNC its value
and direction are latched (FECAP, FEDIR) as the period's error in
oscillator ticks. Against the tolerance limit FELIM the hardware then
moves TRIM (six bits, 0 to 63, 32 out of reset, higher is faster), by
the error's size:

- under FELIM: not at all; the period's flag is SYNCOK;
- from FELIM to under 3 x FELIM: by one step; still SYNCOK;
- from 3 x FELIM to under 128 x FELIM: by two steps; SYNCWARN;
- 128 x FELIM or more: not at all; SYNCERR, or SYNCMISS when no SYNC
  came.

The data sheet's coverage figure, 4.70 % at least, is for 32 of those
steps either way from the middle. CFGR - the source, its divider and
edge, FELIM, RELOAD - is write-protected while the counter runs. The
SYNC source is a pad (CRS_SYNC), the LSE or the USB's SOF (table 127); a
two-of-three filter at 48 MHz takes glitches out. In Stop the registers
freeze and the loop stops (table 128), and a Stop clears HSI48ON
(11.4.9).

The two numbers (12.4.6). RELOAD = 48 MHz / f_sync - 1, the counter's
period being RELOAD + 1 ticks: 47999 against the USB's 1 kHz (CFGR's
reset value), and for a source that does not divide 48 MHz
`crs_reload_for()` rounds the ratio to the nearest. FELIM is the
tolerance limit, and 12.4.6's formula is half a trimming step in ticks,
rounded up: ceil(48000 x 0.00175 / 2) = 42 with DS14258's typical step.
The chapter adds that the hysteresis "can be increased by slightly
increasing the FELIM value", and this driver does, because a SYNC's
error swings by up to 28 ticks either side around a mean that is itself
up to half a step off, so 42 is inside what the loop sees with nothing
to correct, and it steps on noise (below). `crs_usb_felim` is half the
data sheet's MAXIMUM step, 0.250 %, 60 ticks, which keeps the loop from
stepping back and forth between two trims on any part of that data
sheet, plus 30 ticks for the swing: 90, under the 120 ticks that are
full speed's 2500 ppm (a compile-time check). CFGR's reset FELIM, 34,
corresponds to a 0.14 % step (12.4.6, which adds that the step depends
on the product), so it is not this data sheet's. Because the step is a
data-sheet figure, the CRS is known only where a data sheet giving it
was read - the STM32H562 and H563 (DS14258) and the STM32H523 (DS14540,
whose step is the same) - and refused by name on every other part, the
H573 included, which shares the H563's peripheral set, and the H533,
which shares the H523's (`neg/crs_trim_step_unread.cpp`); the USB device, whose clock it
trims, with it.

## The silicon's offer, and what this driver takes

| The offer | Taken? | Why |
|---|---|---|
| Automatic trimming (AUTOTRIMEN) | yes, by default | the loop needs no CPU |
| The USB SOF as the SYNC | yes, by default | the USB's own reference |
| The LSE, a pad, a software SYNC | offered | `CrsConfig::sync`, `software_sync()`; the pad's alternate function is the caller's |
| Manual trimming | offered | `autotrim(false)` and `set_trim()`; letter d uses it to measure the step |
| The interrupts (ESYNC, SYNCOK, SYNCWARN, ERR) | no | the loop needs no CPU and every flag is readable; born with a program that must act on a lost lock |

## Types and verbs

- `CrsSync` (`pad`, `lse`, `usb_sof`), `CrsConfig` (the source, the
  divider, the edge, RELOAD, FELIM, autotrim), `crs_reload_for()`,
  `crs_felim_for()`, `crs_config_ok()` (12.4.6's caution: RELOAD above
  128 x FELIM), `CrsStatus`.
- `Crs::start(config)` (false with the HSI48 not running or a
  configuration `crs_config_ok()` refuses), `stop()`, `running()`,
  `trim()`, `set_trim()`, `autotrim(on)`, `status()`, `clear()`,
  `error_ppm()`, `software_sync()`.

## Bench findings

Letter d of `test_stm32h5_usb`, the host's frames the reference, on both
boards, the limit at 90 ticks, twenty runs each with a first form of the
letter and forty-five with the one that stands:

- A hundred consecutive SYNCs all SYNCOK under the hardware's trimming,
  none missed, in every run: the error stayed within -35..+77 ticks
  (-730..+1600 ppm) on the STM32H562RGT6, at trim 31 or 32, and within
  -75..+91 ticks (-1560..+1900 ppm) on the STM32H562VGT6, at trim 32 or
  33 - a step is 82 to 90 ticks here -, against the 120 ticks that are
  2500 ppm. A hundred SYNCs with the trim unmoved swing by 24 to 55
  ticks peak to peak, so a SYNC is within 28 of the middle of that
  swing; over ten seconds with the trim held, 73 to 97, from the
  extremes of 10 000 SYNCs, the oscillator's drift and the noise not
  separated. A limit too high corrects late: at 110 ticks, in a trial
  that was green too, the STM32H562VGT6 rested near 101 and one SYNC
  read 111, 2312 ppm of the 2500 that full speed allows.
- The trimming step measured, the trim held by hand four steps above and
  below where the loop had put it: 1763 to 1825 ppm a step on the
  STM32H562RGT6, 1804 to 1864 on the STM32H562VGT6, the error at each
  averaged over sixteen SYNCs. DS14258 gives the step at 0.250 % at most
  and a coverage of 4.70 % at least over 32 steps, so the mean step is
  at least 4.70 / 32 = 0.147 %: the bound the suite judges, 1469 to 2500
  ppm (the one a mean of 32 steps, the other a single step's most),
  widened by the swing of a SYNC to 1323..2646.
- Given back to the hardware four steps high, the error was under the
  limit first at the third or fourth SYNC in every run, and after twelve
  SYNCs the trim stood where it had been found or one above (12.4.5: two
  steps a SYNC while the error is 3 x FELIM, 270 ticks, or more).
- THE LIMIT, 42 AGAINST 90: the steps of the automatic loop in echoes of
  ten seconds and the USB's bus errors beside them, on the
  STM32H562RGT6, are in [usb.md](usb.md)'s BUS ERRORS: 78 steps an echo
  at 42 and a bus error in about one step in sixty-five, three steps in
  forty echoes at 90 and no error. The STM32H562VGT6 made 27 steps an
  echo at 42 and none in twenty echoes at 90.
- The USB port stayed configured through the excursion.

## Not covered yet

Driver gaps, each with its reason:

- The CRS's interrupts: no program needs to act on a lost lock yet.
- Every part but the STM32H562/H563 and the H523: the HSI48's trimming
  step is in data sheets not read (the H533's among them: DS14540 is the
  STM32H523's alone).

Implemented but not bench-verified, each with what would measure it:

- The LSE and the pad as the SYNC, and the software SYNC: compiled, not
  run; a letter trimming against the boards' LSE crystal would measure
  the first. By the arithmetic: RELOAD 1464, a period of 1465 HSI48 ticks
  an LSE period, aims at 1465 x 32768 Hz = 48.005 MHz, 0.011 % high;
  FELIM 2 (crs_felim_for(1465, 1750)) lets the loop rest anywhere within
  two ticks of it, one tick being 683 ppm, so the HSI48 settles within
  -0.13 % and +0.15 % of 48 MHz, inside full speed's 0.25 %.
