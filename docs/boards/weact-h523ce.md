# A WeAct STM32H5 48-pin core board

WeAct Studio's STM32H5x3Cx core board (V1.0) with an STM32H523CET6
(LQFP48, 512 KB of flash in two banks, 272 KB of SRAM, the Cortex-M33
with its single-precision FPU at up to 250 MHz): a bench board of the
`stm32h5/` stratum ([../stm32h5/README.md](../stm32h5/README.md)),
board type `h523ce` (the example bench manifest names it `h523`,
[README.md](README.md)). What it offers a brio program is the chip's
clock tree on two crystals, a LED, a key, a USB-C connector and a
four-pin debug header; the console is USART1 on two pads of the side
header. Its board file is `boards/h523ce/board.hpp`. The board is in
bring-up ([../../README.md](../../README.md)'s target table): every
application of the project builds for it, every suite's single-board
letters run on it, the USB suites' among them, and so do the SPI and
I2C letters against an STM32G0B1CB, with either board the host.

The documents of record are the STM32H523 data sheet DS14540 for
the pins, RM0481 for the chip and ES0621 for its errata
([../stm32h5/vendor/README.md](../stm32h5/vendor/README.md)); the
board's own facts are WeAct's V1.0 schematic
(`WeAct-STM32H523CxTx_CoreBoard_V10 SchDoc.pdf` in the
WeActStudio.STM32H523CoreBoard repository on GitHub). The silicon's
identity, read over the debug port: DEV_ID 0x478 (the STM32H523/H533)
and REV_ID 0x1000, revision A, the one ES0621 lists. The bench unit's
option bytes read TrustZone disabled (TZEN 0xC3) and FLASH_OPTSR2_CUR
`0xC300015C` - the same settings as the STM32H562 bench chips' (SRAM2
and backup SRAM ECC off, no SRAM erase at a system reset, the CC1
dead-battery pull-down off), bit 5 reading 0 because this part's SRAM3
has no ECC and the bit is reserved (RM0481 6.3.2). Option bytes are per
chip: a reader's own unit is checked over the debug port before it is
trusted to be the same (an `mdw 0x40022070`, RM0481 7.11.23).

## The board

- **Package**: the LQFP48 bonds 35 of the chip's GPIO pads (DS14540
  4.1 and table 13: port A whole, port B without PB9 and PB11, PC13 to
  PC15, PH0 and PH1); the build names the package and refuses a pin on
  any other pad (`stm32h5/device_tables.hpp`). The instances the part
  lacks against the STM32H562 - SPI5 and SPI6, I2C4, LPTIM3 to LPTIM6,
  TIM13, TIM14, TIM16 and TIM17, among others - are absent from its
  device header, and a driver naming one is a compile error.
- **Clock**: an 8 MHz crystal on PH0/PH1 (the HSE) and a 32.768 kHz
  crystal on PC14/PC15 (the LSE), so those four pads belong to the
  crystals. The board file's `board::Clock` runs PLL1 from the 8 MHz
  crystal to 250 MHz ([../stm32h5/clock.md](../stm32h5/clock.md)).
  WeAct's factory program leaves the LSE
  running at the medium-low drive, and the backup domain keeps it so
  through every reset and reflash: `Rcc::lse_enable()` at another drive
  then answers false with the crystal running, which the drivers accept
  and the suites report as a crystal that did not start. A reset of the
  backup domain (`RtcDomain::reset()`), once, puts the board in order.
- **Supply**: a 3.3 V regulator (an ME6231A33M3G) from the USB-C's
  VBUS through a Schottky diode, or from the 5 V pins of the side
  headers; the chip's own LDO for the core, two 2.2 uF on VCAP; VBAT
  from the 3.3 V rail through a BAT54C. The debug header's 3.3 V pin is
  the 3.3 V rail itself, so a probe that drives its 3.3 V pin feeds the
  board through it; the USB suites need the USB-C cable plugged in any
  case.
- **VREF+**: the LQFP48 bonds VREF+ to VDDA (pin 9, VDDA/VREF+), fed
  from the 3.3 V rail through a ferrite bead, so the converters'
  reference is the 3.3 V supply and VREFBUF is not available. The board
  file states it (`board::vref_plus = VrefPlus::tied_to_vdda`), and the
  buffer's enable and hold are refused at compile time, on that word and
  on the package ([../stm32h5/vref.md](../stm32h5/vref.md)).
- **Debug**: a four-pin header, P3 on the schematic: 3.3 V, SWDIO
  (PA13), SWCLK (PA14), ground. NRST is not on it: it is pin 16 of the
  side header P1, and the reset key pulls it to ground. The flash path
  connects with the chip held in reset (`connect_assert_srst`,
  [../stm32h5/README.md](../stm32h5/README.md), "Upload"), which only a
  probe whose NRST reaches that pin can do: on the bench a wire, added by
  hand, takes the probe's NRST to P1's pin 16, marked R. Without that
  wire the probe attaches to a running core, and an image that left the
  core in Stop or Standby needs the reset key held while the probe
  connects.
- **Console**: USART1 on PA9 (TX) and PA10 (RX), AF7 (DS14540 table
  14), pins 6 and 7 of the side header P2, which the bench wires to the
  probe's virtual COM port at 115200. The example manifest's probe is an
  ST-LINK V3, driven by the OpenOCD build that knows the STM32H5 with
  `interface/stlink.cfg`.
- **LED**: blue, on PC13, its anode on 3.3 V through 5.1 kOhm, so it
  lights when the pad is LOW (`board::led_active_high = false`): PC13 is a
  backup-domain pad that may sink only a limited current and must never
  source one (DS14540 table 13, note 2). A red LED shows the supply. No
  app lights the blue one by itself but the teaching example `blink`. On
  this package the LSE may be disturbed while PC13 toggles (ES0621 2.2.1):
  a measurement against the LSE is taken with the LED still.
- **Keys**: the user key on PA0, which ties the pad to ground through
  330 Ohm when pressed and leaves it floating when released, so a
  program reads it with the pad's pull-up (`board::key_pull`); PA0 is
  also WKUP1, SPI4's SCK and TIM2's channel 1, and the timer suite
  drives it with the key untouched. A BOOT0 key to 3.3 V with a 10 kOhm
  pull-down starts ST's boot loader when held at reset; a reset key
  pulls NRST down.
- **SPI flash footprint**: an unfitted W25Qxx footprint on PA4 (the
  select), PA5 (SCK), PA6 (MISO) and PA7 (MOSI), SPI1's pads; nothing is
  fitted, so the pads are free for the pair's SPI wires.
- **USB**: a USB-C connector on PA11/PA12, the chip's full-speed USB,
  with the CC lines' 5.1 kOhm to ground on the connector side (the
  chip's UCPD pads, PB13 and PB14, are not wired to it). The stratum's
  USB device runs here from the HSI48 trimmed by the CRS, from PLL1 and
  from PLL3 ([../stm32h5/usb.md](../stm32h5/usb.md)).

## In a pair

The board joins a pair on the pads the STM32H562 boards use for theirs:
PA2/PA3 for the serial link (USART2, AF7), PA4 to PA8 for the SPI link
(SPI1 at AF5, PA8 its ready line or a GPIO), PB6/PB7 for the I2C link
(I2C1 at AF4, with 1.5 kOhm pull-ups on the bus, the board file's
`board::i2c_pair_pullup_ohm`, from which the I2C suite derives its rate
bounds). The peer programs `spi_peer`,
`twi_peer` and `usart_peer` build for it and serve on those pads; a
request for what the part lacks (SPI6, I2C4) is answered with a report
that says the leg did not run (`report_cfg_failed` from `spi_peer`, no
`report_ran` from `twi_peer`), and the peer's boot line names the
instance it lacks. PB3 and PB5 carry FDCAN2 at AF9 and
are kept free of the pair's wires. The partner is a board fact: the
board file's `pair_peer_kind` names the peer the far board runs (0x03,
the STM32G0B1CB on the desk), and the SPI and I2C suites compile their
peer letters, and the peers their additions, for that partner alone.

## Not covered yet

- The serial letters against a far board have not run. The SPI and I2C
  letters that only an STM32H5 partner serves wait for one: RDY and the
  client's underrun (SPI `r`, `u`), the automatic clears and the CSI
  (I2C `u`, `e`). Every single-board letter runs, the USB suites' with a
  PC as the host among them, and the rest of the SPI and I2C sets run
  against the STM32G0B1CB partner (the board file's `pair_peer_kind`).
- The STM32H523's 16-bit SPI class, SPI4, reaches no pad the suites may
  take here (PA0 is the key, PB7 and PA8 are the pair's wires): the SPI
  suite reads its registers and runs none of its transfers.
