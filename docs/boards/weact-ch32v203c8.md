# A WeAct CH32V203C8T6 core board

WeAct Studio's core board for the CH32V203C8T6 (LQFP48, 64 KB of code
flash and 20 KB of SRAM, the QingKe V4B core, RV32IMAC): a blue board in
the black-pill shape, not WCH's own evaluation board, and the CH32V203
part of the `ch32vx03/` stratum, whose device class is the reference
manual's CH32V20x_D6 ([../ch32vx03/README.md](../ch32vx03/README.md)).
What the board offers a brio program is a 144 MHz RISC-V core with two
crystals, a USB device controller on its own connector, a LED, a button,
and a two-wire debug port whose probe also carries the console. It is
one half of a two-board pair with either CH32V303 board - WeAct's
CH32V303CBT6 board or WCH's evaluation board - and the wires to each are
listed here. Its board file is `boards/v203c8/board.hpp`.

The documents of record are the CH32V203 datasheet V2.8 and the
CH32F/V20x_V30x_V31x reference manual V2.3
([../ch32vx03/vendor/README.md](../ch32vx03/vendor/README.md)); the
board's own facts below are the vendor's page and what the suites
measured on it. Two boards of this model were measured, every suite
giving the same totals on both. The silicon's identity: the chip
identifier at 0x1FFFF704 reads `0x20310500` on both, and the unique
identifier's two factory words are `0x865DABCD` `0xEF0CBCE2` on one, a
chip marked with the lot 31171TE11, and `0xABE2ABCD` `0x1678BEC9` on the
other, marked 31171TG07; on the former the third reads the array's erased
pattern ([../ch32vx03/nvm.md](../ch32vx03/nvm.md)).

## The board

- **Clock**: HSI 8 MHz and a PLL to 144 MHz, which is what most apps
  run. An 8 MHz crystal on PD0/PD1 (the LQFP48's oscillator pins) and a
  32.768 kHz crystal on PC14/PC15; the clock suite and `twi_peer` run
  the PLL from the 8 MHz one ([../ch32vx03/clock.md](../ch32vx03/clock.md)).
- **Supply**: the board's own USB-C, through its regulator to 3.3 V.
  The probe's 3V3 is not wired: its supply pins and the USB-C would meet
  on the rail.
- **Debug**: the two-wire port, PA13 = SWDIO and PA14 = SWCLK, with
  GND, on a WCH-LinkE ([../probes/wch-link.md](../probes/wch-link.md)).
- **Console**: USART1 on PA9 (TX) / PA10 (RX), the instance's default
  pads, wired to the probe's own serial: one cable carries the debug
  port and the console, at 115200.
- **USB**: the USB-C's data pair is PA11/PA12, the device controller of
  RM ch. 21 (the host's pull-downs measured on those two pads; PB6/PB7,
  the host/device controller's, are free). The USB console runs on it
  ([../ch32vx03/usb.md](../ch32vx03/usb.md)).
- **LED and KEY**: a blue LED on PB2, driven active high, every app's
  LED; a KEY button on PA0 that ties the pad to 3.3 V when pressed, with
  no external resistor, so a program reads it with the pad's pull-down
  (measured: PA0 under its pull-down read high through every press and
  low between them, and under its pull-up never moved). PB2 is BOOT1 as
  well.

## The wires to the WeAct CH32V303CBT6 board

The same printed circuit board with the other part
([weact-ch32v303cb.md](weact-ch32v303cb.md)), every wire between pads
of the same name: SPI2 on PB12..PB15, I2C1 on PB6/PB7 pulled up to this
board's 3.3 V by 2.2 kOhm each, and USART3 on PB10/PB11 crossed. That
page has the table and the SPI cable: the same flat with SCK's 33 Ohm
at both ends, MISO's 56 Ohm at this board's PB14 and MOSI's at the other
board's PB15.

## The wires to the CH32V303 evaluation board

The two boards ([ch32v303-evt.md](ch32v303-evt.md)) are each other's
peers: eight signal wires and their grounds, the two I2C lines pulled up
to this board's 3.3 V by 2.2 kOhm each.

| this board | the CH32V303 | carries |
|---|---|---|
| PB12 | PA4 | SPI2's NSS to SPI3's NSS on its second column, both hardware NSS |
| PB13 | PC10 | SCK |
| PB14 | PC11 | MISO |
| PB15 | PC12 | MOSI |
| PB6 | PB6 | I2C1's SCL to I2C1's SCL |
| PB7 | PB7 | I2C1's SDA to I2C1's SDA |
| PB10 | PB1 | USART3's TX into UART4's RX on its second column |
| PB11 | PB0 | UART4's TX on its second column into USART3's RX |

The four SPI wires are a cable of their own, a flat about 20 cm long
opened in a fan at each end: SCK with 33 Ohm in series at each end and
two grounds of its own, MISO with 56 Ohm at this board's PB14, MOSI with
56 Ohm at the other board's PC12, the select on its own wire. Through it
every slew class of either end's pads carries every mode exact, and each
board's client answers in all four modes; over loose wires of the same
length this board's client, its own MISO edge reaching its SCK input,
lost frames in modes 1 and 2 even at the slow class. The pair runs its
pads at the medium class; 36 MHz is heard by either client and read back
one bit late by either host, the client's answer timing
([../ch32vx03/spi.md](../ch32vx03/spi.md), the pair's section).

**The CH32V303's PA4 is not 5 V tolerant** (the CH32V303 datasheet's
pin table) and this board's SPI2 select idles high, so this board does
not run an SPI2 image while the other board is unpowered.

The two serial wires carry 4.5 Mbaud both ways with this board's
transmit pad at every class measured, fast, medium and slow, every rung
of the two-board ladder exact
([../ch32vx03/usart.md](../ch32vx03/usart.md), the pair's section).

## The jumpers on the board itself

Each is kept because a letter no peer can judge rides it: USART2 crossed
with UART4 on their default pads (PA2 to PB1, PB0 to PA3: the fourth port
and DMA1's eighth channel), and SPI1's loopback node, PA8 to PA6 and PA8
to PA7 (SPI1 above any peer's client ceiling, TIM1 into TIM3's capture,
TIM1 into OPA2's input). The node is also the one wire of
`test_wch_spi_v1`, which leaves PA8 and PB1 alone and drives PA0: KEY is
not pressed while it runs. A wiring check finds exactly these and the eight
wires above, with no stray.

## Flashing

`brio flash <board> <app>` writes the board through WCH's OpenOCD fork
and the WCH-LinkE; the board type in the manifest is `v203c8`, the
project `ch32vx03/` and the preset `ch32v203c8-release`
([../ch32vx03/README.md](../ch32vx03/README.md)). The fork's `reset run`
does not start a program on this family; the flash verb ends with
`reset halt` and `resume`, which does.
