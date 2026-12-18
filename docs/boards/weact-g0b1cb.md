# A WeAct STM32G0B1 core board

WeAct Studio's STM32G0B1 core board (V1.0) with an STM32G0B1CBT6
(LQFP48, 128 KB of single-bank flash, 144 KB of SRAM, the Cortex-M0+ at
up to 64 MHz): a bench board of the `stm32g0/` stratum
([../stm32g0/README.md](../stm32g0/README.md)), board type `g0b1cb`,
beside the Nucleo-G0B1RE ([nucleo-g0b1re.md](nucleo-g0b1re.md)), which
carries the same die in the LQFP64 with 512 KB. What it offers a brio
program is the chip on a small board with two crystals, a LED, a key and
a USB-C connector; it has no probe and no serial bridge of its own. Its
board file is `boards/g0b1cb/board.hpp`.

Every suite of the stratum but the two storage ones runs its
single-board letters on it ([../stm32g0/README.md](../stm32g0/README.md),
"The WeAct STM32G0B1CB"). The bench unit reads, over SWD,
DBG_IDCODE 0x10016467 (DEV_ID 0x467, REV_ID 0x1001: silicon
revision Z, ES0548's column for it), its flash size register, 128 KB,
and its FLASH_OPTR, 0xFEDFFEAA (the DUAL_BANK bit 21 clear, below). The
board's own facts are WeAct's V1.0 schematic (the
WeActStudio.STM32G0B1CoreBoard repository on GitHub) and, for the
pins, the data sheet DS13560 ([../stm32g0/vendor/README.md](../stm32g0/vendor/README.md)).

## The board

- **Package**: the LQFP48 bonds 44 of the chip's pads (DS13560 table 12,
  the general-purpose pinout): ports A and B whole, of port C only PC6,
  PC7 and PC13..PC15, of port D PD0..PD3, of port F PF0..PF2 (PF2 is
  NRST). The build names the package, and a `Pin` on any other pad does
  not compile ([../stm32g0/port.md](../stm32g0/port.md)).
- **Flash**: 128 KB, which RM0444 3.3.2 runs in single-bank mode always,
  so nothing of the flash is set aside as storage: `stm32g0/nvm_flash.hpp`
  does not compile for this part ([../stm32g0/nvm.md](../stm32g0/nvm.md)),
  and the two suites built on it, `test_stm32_nvm` and
  `test_stm32_journal`, are not built for the board.
- **Clock**: an 8 MHz crystal on PF0/PF1 (the HSE) and a 32.768 kHz
  crystal on PC14/PC15 (the LSE), so those four pads belong to the
  crystals. The stratum has no HSE root yet
  ([../stm32g0/clock.md](../stm32g0/clock.md), "Not covered yet"): the
  applications run HSI16 through the PLL at 64 MHz, the board file's
  `board::Clock`, and the 8 MHz crystal is unused.
- **Supply**: a 3.3 V regulator (an ME6231A33M3G) fed from the USB-C
  connector's VBUS through a Schottky diode, or from 5 V on the four-pin
  header P3 (two 5 V pins, two ground). The SWD header's 3.3 V pin is the
  3.3 V rail itself, so a probe that drives its 3.3 V pin feeds the board
  through it.
  VREF+ has a pin of its own on the LQFP48 (DS13560 table 12) and the
  board feeds it from the 3.3 V rail through a ferrite bead, so the
  reference buffer must not drive it. The board file says so
  (`board::vref_plus_pin_free` is false), and a program hands that fact
  to `Vref::enable()` as `.board_vref_pin_is_free`, which refuses,
  writing nothing, while it is false, its default
  ([../stm32g0/vref.md](../stm32g0/vref.md)).
- **LED**: blue, on PC6 through 5.1 kOhm to ground, lit by a high pad.
  `blink` blinks it; the other applications leave it dark unless told to
  light it.
- **Keys**: the user key on PC13, which ties the pad to 3.3 V through 330
  Ohm when pressed and leaves it floating when released, so a program
  reads it with the pad's pull-down (`board::key_pull`) and a press is a
  RISING edge - the opposite of the Nucleo-64's B1. A BOOT0 key on
  PA14-BOOT0, with a 10 kOhm pull-down, and a reset key on NRST. The
  BOOT0 pin counts only while FLASH_OPTR's nBOOT_SEL option bit (bit 24)
  is 0: then the key held at reset boots ST's boot loader (with nBOOT1,
  bit 25, at 1; at 0 it boots the SRAM). With nBOOT_SEL at 1, its
  factory value (RM0444 table 17), the pin is ignored and the nBOOT0
  option bit decides (RM0444 2.5, table 8, and 3.7.8).
- **Debug and console**: a four-pin SWD header (3.3 V, PA13 SWDIO and PA14
  SWCLK through 33 Ohm each, ground); NRST is not on it, but on pin 2 of
  the 20-pin side header beside PA0. The board is written through a
  standalone ST-LINK/V2-1 ([../probes/st-link.md](../probes/st-link.md)):
  SWD to that header, and the probe's NRST wired by hand to the board's
  NRST pin, so that the flash connects with the chip held in reset. The
  probe's virtual COM port, wired to PA2 (USART2's TX) and PA3 (its RX)
  at AF1, is the console at 115200, the same USART and pads as on the
  Nucleo-64s.
- **USB**: a USB-C connector on PA11/PA12 (the chip's full-speed USB),
  its CC lines pulled down by 5.1 kOhm each and not wired to the chip,
  with no driver in the stratum yet. PA11, PA12, PC14, PC15, PF0 and PF1
  reach neither of the two 20-pin side headers, and PA13 and PA14 only
  the SWD header.

## What a program meets on this board

- PA8 and PB15 (UCPD1) and PD0 and PD2 (UCPD2) come out of a power-on
  holding the Type-C dead-battery pull-down until SYSCFG's strobe
  releases it, which every pin verb that configures one of them does
  first ([../stm32g0/port.md](../stm32g0/port.md)).
- Where a suite's pad on the Nucleo-64s is not bonded on the LQFP48, or
  carries the board's LED, the suite takes another pad the data sheet
  gives the same signal, keyed on the package the build names, and where
  the LQFP48 offers none that part of the test prints a SKIP line with its
  reason: the SPI suite's client on PB14 and PB11, the LPUART legs on
  PB10/PB11 and PB6/PB7, LPTIM2 on PB1, PA5 and PA4, the FDCAN suite on
  PD0/PD1, the EXTI suite's port-D letter on PD1.
- The board's partner in the stratum's two-board letters is the
  STM32H523CE, over PA8 (MCO), PA9/PA10 (USART1), PA15/PB3/PB4/PB5 (SPI1)
  and PB8/PB9 (I2C1). A letter is one test of a suite, run by its key on
  the suite's console; a single-board letter that drives one of those pads
  runs with the far board dark, held in reset with its pads analog. The
  SPI, I2C, serial and Rubato two-board sets are judged against that
  partner ([../stm32g0/README.md](../stm32g0/README.md), "The WeAct
  STM32G0B1CB").

## Flashing

`brio flash <board> <app>` writes the board through OpenOCD and the
ST-LINK; the board type in the manifest is `g0b1cb`.

### The DUAL_BANK option bit, read before an image over 64 KB

The chip runs its 128 KB as one bank whatever its option bytes say
(RM0444 3.3.2, table 12, note 3), and brio follows the chip
(`Flash::bank_count()` is 1 on this part). OpenOCD does not: its
STM32G0B/G0C flash driver (`src/flash/nor/stm32l4x.c`, the same in the
0.12.0 release and in the git build) takes the device as two banks of 32
pages whenever FLASH_OPTR's DUAL_BANK bit (bit 21) is set, whatever the
size, and erases a page i of 32 or more as page i - 32 with FLASH_CR's
BKER set. BKER "has no effect on the single-bank devices" (RM0444 3.7.5),
so that erase lands on page i - 32 of the one bank: pages 0..31 are
erased twice and pages 32..63, the image's upper 64 KB, not at all. The
first image over 64 KB writes a blank upper half and verifies; the next
one over 64 KB is programmed over what the last left there and fails its
verify (or the write stops on a programming error). Several suites of
the stratum are over 64 KB on this part (the analog, I2C, serial and SPI
suites' images among them).

So, on any unit other than the bench unit, read FLASH_OPTR before
writing a second image over 64 KB: in OpenOCD, `stm32l4x option_read 0
0x20` (bit 21 is 0x00200000), or OpenOCD's own "flash mode" line when it
probes the bank. The bench unit reads 0xFEDFFEAA, bit 21 clear, so
OpenOCD sees one bank and erases what it writes. RM0444's table 17 gives
the bit's factory value as 1, so a unit may well arrive with it set.
Clearing it - `stm32l4x option_write 0 0x20 0 0x00200000`, then
`stm32l4x option_load 0` - changes nothing the chip does (the bit is
ineffective on a 128 KB part, 3.7.8) and makes OpenOCD erase the right
pages; it is a write to the option bytes, and whether to make it is the
reader's decision. brio's tools neither read nor write the bit.

## Documents

RM0444, DS13560 and ES0548 by revision are in
[../stm32g0/vendor/README.md](../stm32g0/vendor/README.md); the
target's page is [../stm32g0/README.md](../stm32g0/README.md).
