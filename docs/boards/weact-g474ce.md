# A WeAct STM32G474 core board

WeAct Studio's "STM32G4xx Core Board Long" (V1.0) with an STM32G474CEU6
(UFQFPN48, 512 KB of flash, 128 KB of SRAM of which 32 KB are CCM SRAM,
the Cortex-M4 with its single-precision FPU at up to 170 MHz): the bench
board of the `stm32g4/` stratum ([../stm32g4/README.md](../stm32g4/README.md)),
board type `g474ce` (the example bench manifest,
`cli/bench/bench_boards.py`, names it `g474`; [README.md](README.md)). What it offers a brio program is the chip's
clock tree on two crystals, a LED, a key, a reset key, a BOOT0 key, a
USB-C connector and a four-pin debug header; the console is USART2 on
two pads of the side header. Its board file is
`boards/g474ce/board.hpp`.

The documents of record are the STM32G474 data sheet DS12288 for the
pins, RM0440 for the chip and ES0430 for its errata
([../stm32g4/vendor/README.md](../stm32g4/vendor/README.md)); the
board's own facts are WeAct's V1.0 schematic (the repository
WeActStudio.STM32G474CoreBoard on GitHub). The silicon's identity, read
over the debug port: DBGMCU_IDCODE 0x20036469, DEV_ID 0x469 (category 3)
and REV_ID 0x2003, revision X. The bench unit's FLASH_OPTR reads
`0xFFEFF8AA`: read protection off, DBANK set (the flash in two banks of
64-bit lines), SRAM parity off, the CCM SRAM kept through a system
reset, BOOT0 taken from the PB8 pad, PG10 the reset pad (input and
output). Option bytes are per
chip: a reader's own unit is checked over the debug port before it is
trusted to be the same (an `mdw 0x40022020`, RM0440 3.7.8).

## The board

- **Package**: the UFQFPN48 bonds 42 of the chip's GPIO pads (DS12288
  table 12: ports A and B whole, PC4, PC6, PC10, PC11, PC13 to PC15, PF0,
  PF1, PG10); the build names the package and refuses a pin on any other
  pad (`stm32g4/device_tables.hpp`). The LQFP48 of the same part bonds
  four fewer, PC6 among them: the pin count alone does not name the
  package.
- **Clock**: an 8 MHz crystal on PF0/PF1 (the HSE; an XTAL3225, +-10 ppm,
  10 pF) and a 32.768 kHz crystal on PC14/PC15 (the LSE; an NX3215SA, its
  tolerance not given), so those four pads belong to the crystals. The
  board file's `board::Clock` runs the PLL from the 8 MHz crystal to
  170 MHz in range 1 boost ([../stm32g4/clock.md](../stm32g4/clock.md)).
- **LED**: blue, on PC6 through 5.1 kOhm to ground: lit HIGH
  (`board::Led`, `board::led_active_high`). A red power LED is on the
  3.3 V rail.
- **Key**: PC13 to 3.3 V through 330 Ohm: pressed HIGH, so the pad needs
  its pull-down (`board::key_pull`). ES0430 2.2.8: on this package
  transitions on PC13 disturb the LSE, so a program that measures against
  the LSE asks for no key press while it measures, and no tool that
  drives pads drives PC13 then.
- **BOOT0**: a key from PB8 to 3.3 V through 330 Ohm, with 10 kOhm to
  ground: held at reset, it boots the system memory
  (`board::has_boot0_key`).
- **Reset**: a key on NRST with 10 kOhm up and 100 nF to ground; NRST is
  also on the side header, where the probe drives it.
- **Supply**: a 3.3 V LDO (an ME6231A33M3G) from the USB-C's VBUS through
  a Schottky diode and a P-channel switch, or from the side header's
  5 V; VBAT from the 3.3 V rail through a BAT54C. VREF+ is tied to VDDA
  through a 0 Ohm link, VDDA filtered from 3.3 V by a ferrite bead
  (`board::vref_plus_tied_to_vdda`). On the bench the board is fed by its
  own USB-C.
- **USB-C**: D+ and D- on PA12 and PA11; CC1 and CC2 carry the 5.1 kOhm
  sink pull-downs to ground and reach test points only, not the chip's
  UCPD pads (PB4, PB6), so the UCPD is not wired.
- **Debug**: a four-pin header (3.3 V, SWDIO, SWCLK, ground) with 33 Ohm
  in series on PA13 and PA14. On the bench a WeAct MiniDebug
  ([../probes/weact-minidebug.md](../probes/weact-minidebug.md)) drives
  it, NRST wired from the side header, and its own virtual COM port is
  the console on PA2 (the board's TX) and PA3 (RX).

## In a pair

The board shares a breadboard with an STM32F411CE black pill
([blackpill-f411ce.md](blackpill-f411ce.md)), nine wires between them:
PA9 and PA10 (USART1), PA4 to PA7 (SPI1), PA15 and PB7 (I2C1, with
1.5 kOhm pull-ups, a fact of the pair: no program reads it yet), PA8.
PA9 and PA10 are also UCPD1_DBCC1 and UCPD1_DBCC2: a high level there -
the far board's idle UART line - arms the dead-battery pull-down on PB6
and PB4, which every pin verb that configures one of them releases
([../stm32g4/port.md](../stm32g4/port.md)); `test_stm32g4_port`'s
letter `t` drives PA9 high itself, so the far board's PA3 is left an
input while it runs. No two-board test (a test
of a bench suite that needs a peer board on the wires) runs on this
stratum yet.

The pair's wires come off before the jumpers of the board's table of wires
(`test/st/nets_stm32g4.hpp`) go in.

## Not covered yet

Driver gaps:

- **The two-board tests**: the stratum has no peer program yet; the pair's
  wires wait for one.
- **The USB-C as a device port**: no USB driver on this stratum yet.

Implemented but not bench-verified:

- **The key's input with its pull-down**: the bench has no hand to press
  it, and a wire from another pad to PC13 would disturb the LSE the
  platform suite measures against (ES0430 2.2.8).
