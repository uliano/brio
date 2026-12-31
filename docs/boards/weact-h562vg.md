# A WeAct STM32H5 100-pin core board

WeAct Studio's STM32H5 100-pin core board (V1.1) with an STM32H562VGT6
(LQFP100, 1 MB of flash in two banks, 640 KB of SRAM, the Cortex-M33
with its single-precision FPU at up to 250 MHz): a bench board of the
`stm32h5/` stratum ([../stm32h5/README.md](../stm32h5/README.md)),
board type `h562vg` (`h562v` in a bench manifest, by the board names'
grammar of [README.md](README.md)), beside its 64-pin sibling
([weact-h562rg.md](weact-h562rg.md)), which carries the same die
in the other package. What it offers a brio program is the chip's full
clock tree on two crystals, a LED, a key, a microSD socket and a USB-C
connector, and a debug header whose probe also carries the console. Its
board file is `boards/h562vg/board.hpp`.

The documents of record are the STM32H562/H563 data sheet DS14258 for
the pins and RM0481 for the chip
([../stm32h5/vendor/README.md](../stm32h5/vendor/README.md)); the board's
own facts are WeAct's schematic (`WeAct-STM32H5xxVxTxCoreBoard_V10 SchDoc.pdf` in the WeActStudio.STM32H5_100Pin_CoreBoard repository on GitHub - the V1.0 drawing, the repository holding none of the V1.1 on the bench), and what the suites measured on it. What the bench can see (the crystals' rates, the LED and its polarity, the console's route) was checked on the board; the regulator's part, the VCAP capacitors, the resistors on PB2 and the BOOT0 pull-down come from the V1.0 drawing alone. The silicon's
identity, read over the debug port: DBGMCU_IDCODE `0x10076484` (DEV_ID
0x484, the STM32H562/H563/H573; REV_ID 0x1007, revision X in ES0565),
1024 KB in the flash size register, package code 2. The bench unit's
option bytes read product state Open, TrustZone disabled (TZEN 0xC3) and
FLASH_OPTSR2_CUR `0xC300017C` - SRAM ECC off, no SRAM erase at a system
reset. Option bytes are per chip, and the stratum assumes these
([../stm32h5/README.md](../stm32h5/README.md)): a reader's own unit is
checked over the debug port before it is trusted to be the same (an
`mdw 0x40022070` for FLASH_OPTSR2_CUR, RM0481 7.11.23).

## The board

- **Package**: the LQFP100 bonds 80 of the chip's pads (DS14258 figure 8: ports A, C, D and E whole but PE1, port B without PB11, PH0 and PH1); the build names the package and
  refuses a pin on any other pad (`stm32h5/device_tables.hpp`).
- **Clock**: an 8 MHz crystal on PH0/PH1 (the HSE) and a 32.768 kHz
  crystal on PC14/PC15 (the LSE), so those four pads belong to the
  crystals: nothing in the build refuses a `Pin` on them, and a program
  that drives one as a GPIO loses that oscillator. The
  apps run PLL1 from the 8 MHz crystal to 250 MHz, the board file's
  `board::Clock` ([../stm32h5/clock.md](../stm32h5/clock.md)); the
  platform suite counts every root against the LSE crystal.
- **Supply**: a 3.3 V regulator (an ME6231A33) from the board's VCC
  input, the chip's own LDO for the core (no SMPS on the STM32H562), two
  2.2 uF on VCAP. On the bench the probe's 3.3 V supplies the board and
  the USB-C stays unplugged.
- **VREF+**: fed from VDDA through 47 Ohm (the board's V+ pin, P1-6, is
  VREF+), so the converters' reference is the 3.3 V analog supply and
  VREFBUF must stay off: its buffer, or its pull-down, would fight the
  supply through the resistor. The board file states it,
  `board::vref_plus = VrefPlus::tied_to_vdda`, and the buffer's two
  modes (enable and hold) are refused at compile time on that word, its
  pull-down mode never offered ([../stm32h5/vref.md](../stm32h5/vref.md)).
  The resistor also carries what the converters draw from VREF+: the
  DAC's two channels enabled lower it by 20 mV
  ([../stm32h5/adc.md](../stm32h5/adc.md), "Bench findings").
- **Debug and console**: a 2x4 2.54 mm header, P5 on the V1.0 schematic:
  pin 8 3.3 V, 7 NRST, 6 SWDIO (PA13), 5 PA9 (USART1's TX), 4 SWCLK
  (PA14), 3 PA10 (USART1's RX), 2 and 1 ground. It takes a WeAct
  MiniDebug ([../probes/weact-minidebug.md](../probes/weact-minidebug.md),
  which has the wiring from the probe's connector), whose own virtual
  COM port is the console at 115200. NRST is wired, so the probe
  connects with the chip held in reset.
- **LED**: blue, on PB2 through 5.1 kOhm to ground, lit by a high pad;
  PB2 has a further 10 kOhm to ground. No app lights it by itself but
  the teaching example `blink`; the others leave it dark unless told
  to light it.
- **Keys**: the user key on PC13, which ties the pad to 3.3 V through 330
  Ohm when pressed and leaves it floating when released, so a program
  reads it with the pad's pull-down (`board::key_pull`); and a BOOT0 key
  with a 10 kOhm pull-down, which starts ST's boot loader when held at
  reset. PC13 is one of the backup domain's weak pads, and on this
  package the LSE crystal may be disturbed while PC13 toggles (ES0565
  2.2.1): a measurement against the LSE is taken with the key untouched.
- **microSD**: a socket on SDMMC1, with no driver in the stratum yet.
  PA8 goes through 10 kOhm to the socket's card-detect contacts; on the
  bench boards they hold it to ground, stronger than the pad's own
  pull-up, so PA8 serves as a pushed-pulled output or an input driven
  hard (the pair's SPI ready line) and not as I2C3's SCL.
- **USB**: a USB-C connector on PA11/PA12 (the chip's full-speed USB),
  with no driver in the stratum yet. Its CC lines end in 5.1 kOhm to
  ground on the connector side (the V1.0 drawing); the chip's UCPD pads,
  PB13 and PB14, are not wired to it.
