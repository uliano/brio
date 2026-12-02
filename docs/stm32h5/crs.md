# CRS - the HSI48 trimmed to a reference (STM32H5)

This page is for a programmer who runs the USB device from the internal
48 MHz oscillator, or who wants to know how a crystal-less USB clock
holds its rate. The clock recovery system is a digital loop in hardware
that measures the HSI48 against a reference - the start-of-frame packets
a USB host sends every millisecond, the LSE crystal, or a pulse on a
pad - and moves the oscillator's trim to cancel the error, with no CPU
action at all. The driver is `Crs` in `brio/stm32h5/crs.hpp`, a
monostate (a class of static members standing for the one block). A
program that runs the USB never calls it: `Usb::init()`
([usb.md](usb.md)) starts it.

The smallest use (an excerpt: setup code in `main()` after the clock
task's `init()`):

```cpp
brio::Rcc::hsi48_enable(true);                      // the oscillator the loop trims
if (brio::Rcc::hsi48_wait_ready() && brio::Crs::start({})) {   // the USB's frames as the reference
    // the hardware trims from here; Crs::status() reads each period's verdict
}
```

The prerequisite that decides correctness: the reference must be there.
With the USB's frames as the source the loop trims only while a host is
sending them; before the host's first frame, and while the bus is
suspended, the HSI48 runs at its factory calibration (+-1 % at 30 C,
DS14258 table 44), outside full speed's +-0.25 %. On both bench chips
the host enumerated the device from that state every time (the loop
starts at the reset trim, 32, when `Usb::init()` restarts it), and the
loop holds the error within a step once the frames come (letter d
below).

## Documents of record

**RM0481** Rev 6 ch. 12 (12.4 the functional description, 12.4.5 the
error evaluation and the automatic trimming, 12.4.6 RELOAD and FELIM,
12.5 the low-power modes, 12.7 the registers), 11.4.4 (the HSI48);
**DS14258** Rev 6 table 44 (the HSI48: 47.5..48.5 MHz at 30 C, -4.5/+4 %
over temperature, a trimming step of 0.175 % typical and 0.250 % at most,
32 steps covering 4.70 % at least); **ES0565** Rev 9 (no CRS erratum for
the STM32H562/H563). The driver: [`brio/stm32h5/crs.hpp`](../../brio/stm32h5/crs.hpp).
Its suite is the USB's, `test_stm32h5_usb` letter d.

## What the silicon does

A 16-bit counter clocked by the HSI48 is reloaded with RELOAD at every
SYNC edge and counts down to zero, then up; at the next SYNC its value
and direction are latched (FECAP, FEDIR) as the period's error in
oscillator ticks. Against the tolerance limit FELIM the hardware then
moves TRIM (six bits, 32 out of reset, higher is faster): not at all
below FELIM, by one step below 3 x FELIM (SYNCOK), by two below
128 x FELIM (SYNCWARN), and not at all beyond (SYNCERR, or SYNCMISS when
no SYNC came). CFGR - the source, its divider and edge, FELIM, RELOAD -
is write-protected while the counter runs. The SYNC source is a pad
(CRS_SYNC), the LSE or the USB's SOF (table 127); a two-of-three filter
at 48 MHz takes glitches out. In Stop the registers freeze and the loop
stops (table 128), and a Stop clears HSI48ON (11.4.9).

The two numbers are derived (12.4.6): RELOAD = 48 MHz / f_sync - 1,
47999 against the USB's 1 kHz (CFGR's reset value); FELIM = half a
trimming step in ticks, rounded up, ceil(48000 x 0.00175 / 2) = 42 with
DS14258's typical step. CFGR's reset FELIM, 34, is another product's
0.14 % step (12.4.6 says so). Because the step is a data-sheet figure,
the CRS is known only where that data sheet was read - the STM32H562 and
H563 - and refused by name on every other class
(`neg/crs_trim_step_unread.cpp`).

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
boards, ten runs each:

- A hundred consecutive SYNCs all SYNCOK under the hardware's trimming,
  none missed, in every run: the error stayed within -48..+47 ticks
  (+-1000 ppm) on the STM32H562RGT6, at trim 31 or 32, and within
  -64..+66 ticks (+-1375 ppm) on the STM32H562VGT6, at trim 32 or 33 -
  against the limit of 3 x FELIM, 126 ticks.
- The trimming step measured, the trim held by hand four steps above and
  below where the loop had put it: 1747 to 1825 ppm a step on the first
  chip, 1799 to 1861 on the second, inside DS14258's 0.147 to 0.250 %.
- Given back to the hardware four steps high, the loop is SYNCOK again at
  the second or third SYNC, at the trim it had found to within one (12.4.5:
  two steps a SYNC while the error is 3 x FELIM or more).
- The USB port stayed configured through the excursion.

## Not covered yet

Driver gaps, each with its reason:

- The CRS's interrupts: no program needs to act on a lost lock yet.
- Every class but the STM32H562/H563: the HSI48's trimming step is in
  data sheets not read.

Implemented but not bench-verified, each with what would measure it:

- The LSE and the pad as the SYNC, and the software SYNC: compiled, not
  run; a letter trimming against the boards' LSE crystal would measure
  the first (RELOAD 1463: the loop settles 0.01 % from 48 MHz, 1465 LSE
  periods being 48.005 MHz).
