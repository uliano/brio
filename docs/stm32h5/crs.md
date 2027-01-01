# CRS - the HSI48 trimmed to a reference (STM32H5)

This page is for a programmer who runs the STM32H5's USB device from the
internal 48 MHz oscillator. The clock recovery system trims that oscillator
against a reference, in hardware. The block is version 1 of ST's design, and
its driver and its document are the version's: **read
[../st/crs_v1.md](../st/crs_v1.md) first**, for the smallest use, the verbs,
what the block does and the bench findings, which are this family's. This page
holds what the STM32H5 decides around the block. `brio/stm32h5/crs.hpp` gives
the driver the name a program uses, `Crs`.

**A program that runs the USB on the HSI48 never calls it**: `Usb::init()`
([usb.md](usb.md)) starts it on the USB's frames, and `Usb::release()` stops
it. Each `init()` restarts the loop at the reset trim, so every bring-up begins
from the factory's calibration: the host resets the bus and sends frames before
its first request, and from the +-1 % edge, some six steps of 0.175 %, a few
frames bring the error under the limit. Both bench chips were enumerated from
that state in every run. With the USB on a PLL output the driver touches the CRS
at neither end, and a program may run it for another user of the HSI48 (the RNG,
against the LSE).

## Documents of record

| Document | Revision | Sections used |
|----------|----------|---------------|
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 5 | ch. 12 (the CRS), 11.4.4 (the HSI48), 11.4.9 (what a Stop turns off), 11.8.22, 11.8.29 (its reset, its gate) |
| DS14258, STM32H562xx data sheet | Rev 6 | table 44 (the HSI48) |
| DS14540, STM32H523xx data sheet | Rev 3 | table 42 (the same figures) |
| ES0565 and ES0621, errata | Rev 9, Rev 3 | no CRS erratum in either |

Family fixture: `test/family_stm32h5/crs.cpp`, with the negatives
`neg/crs_trim_step_unread.cpp` and `neg/usb_crs_unread.cpp`.

## What this family decides

| | |
|---|---|
| on which parts | all; `start()` and `stop()` compile where the oscillator's trimming step was read in a data sheet: the STM32H562 and H563 and the STM32H523. On the others, the H573 and the H533 among them, they are refused by name, and the USB on the HSI48 with them |
| TRIM | six bits, 0 to 63, 32 out of reset |
| the oscillator | 47.5..48.5 MHz at 30 C, -4.5/+4 % over temperature |
| a step of TRIM | 0.175 % typical, 0.250 % at most; 32 steps cover 4.70 % at least |
| `crs_usb_felim` | 90 ticks: half the largest step, 60, and 30 for the swing |
| clock gate and reset | RCC_APB1LENR.CRSEN, RCC_APB1LRSTR.CRSRST |
| the references | a CRS_SYNC pad, the LSE, the USB's frames (table 127) |

**After a Stop.** A Stop clears HSI48ON (11.4.9) and nothing puts it back: the
program starts the HSI48 again, and the loop goes on from the trim it froze
with.

The version's suite is the application `test_st_crs_v1` of `stm32h5/`, no wire,
the LSE the reference. It passes on the STM32H562RGT6.

## Not covered yet

Driver gaps of this family's own; the driver's are on
[the version's page](../st/crs_v1.md):

- **The parts whose data sheet was not read**, for the trimming step alone.

Implemented, not bench-verified, each with what would measure it:

- **The STM32H563 and the STM32H523**: compiled from their headers.
