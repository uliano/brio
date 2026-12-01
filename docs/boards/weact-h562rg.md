# A WeAct STM32H5 64-pin core board

WeAct Studio's STM32H5 64-pin core board (V1.1) with an STM32H562RGT6
(LQFP64, 1 MB of flash in two banks, 640 KB of SRAM, the Cortex-M33
with its single-precision FPU at up to 250 MHz): a bench board of the
`stm32h5/` stratum ([../stm32h5/README.md](../stm32h5/README.md)),
board type `h562rg`, beside its 100-pin sibling
([weact-h562vg.md](weact-h562vg.md)), which carries the same die
in the other package. What it offers a brio program is the chip's full
clock tree on two crystals, a LED, a key, a microSD socket and a USB-C
connector, and a debug header whose probe also carries the console. Its
board file is `boards/h562rg/board.hpp`.

The documents of record are the STM32H562/H563 data sheet DS14258 for
the pins and RM0481 for the chip
([../stm32h5/vendor/README.md](../stm32h5/vendor/README.md)); the board's
own facts are WeAct's V1.1 schematic (`WeAct-STM32H5_64PIN-CoreBoard_V11 SchDoc.pdf` in the WeActStudio.STM32H5_64Pin_CoreBoard repository on GitHub), and what the suites measured on it. The silicon's
identity, read over the debug port: DBGMCU_IDCODE `0x10076484` (DEV_ID
0x484, the STM32H562/H563/H573; REV_ID 0x1007, revision X in ES0565),
the unique ID `0019004e-3133510b-30363936`, 1024 KB in the flash size register, package code
0, product state Open, TrustZone disabled in the option bytes (TZEN
0xC3) and FLASH_OPTSR2 `0xC300017C` - SRAM ECC off, no SRAM erase at a
system reset.

## The board

- **Package**: the LQFP64 bonds 49 of the chip's pads (DS14258 figure 5: ports A and C whole, port B without PB9 and PB11, PD2 alone, PH0 and PH1); the build names the package and
  refuses a pin on any other pad (`stm32h5/device_tables.hpp`).
- **Clock**: an 8 MHz crystal on PH0/PH1 (the HSE) and a 32.768 kHz
  crystal on PC14/PC15 (the LSE), so those four pads are not GPIOs. The
  apps run PLL1 from the 8 MHz crystal to 250 MHz, the board file's
  `board::Clock` ([../stm32h5/clock.md](../stm32h5/clock.md)); the
  platform suite counts every root against the LSE crystal.
- **Supply**: a 3.3 V regulator (an ME6231A33) from the board's VCC
  input, the chip's own LDO for the core (no SMPS on the STM32H562), two
  2.2 uF on VCAP. On the bench the probe's 3.3 V supplies the board and
  the USB-C stays unplugged.
- **Debug and console**: a 2x4 2.54 mm header (P5) with 3.3 V, ground,
  NRST, SWDIO (PA13), SWCLK (PA14), and USART1's pads PA9 (TX) and PA10
  (RX), on a WeAct MiniDebug
  ([../probes/weact-minidebug.md](../probes/weact-minidebug.md)), whose
  own virtual COM port is the console at 115200. NRST is wired, so the
  probe connects with the chip held in reset.
- **LED**: blue, on PB2 through 5.1 kOhm to ground, lit by a high pad;
  PB2 has a further 10 kOhm to ground. Every app but the teaching
  example `blink` leaves it dark.
- **Keys**: the user key on PC13, which ties the pad to 3.3 V through 330
  Ohm when pressed and leaves it floating when released, so a program
  reads it with the pad's pull-down (`board::key_pull`); and a BOOT0 key
  with a 10 kOhm pull-down, which starts ST's boot loader when held at
  reset. PC13 is one of the backup domain's weak pads, and on this
  package the LSE crystal may be disturbed while PC13 toggles (ES0565
  2.2.1): a measurement against the LSE is taken with the key untouched.
- **microSD**: a socket on SDMMC1, with no driver in the stratum yet.
- **USB**: a USB-C connector on PA11/PA12 (the chip's full-speed USB),
  with no driver in the stratum yet.
