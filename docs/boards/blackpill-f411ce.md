# A WeAct STM32F411CE "black pill"

A WeAct Studio black pill with an STM32F411CE (UFQFPN48, 512 KB of
flash, 128 KB of SRAM), the small part of the `stm32f4/` stratum
([../stm32f4/README.md](../stm32f4/README.md)): the 100 MHz ladder with
no over-drive, one ADC, no DAC and no CAN, ports A, B, C and H alone.
There is no probe on board; it is driven through a standalone STLINK-V3
on its four-pin SWD header, whose UART bridge is the console. What the
board offers a brio program is the family's small part with its own USB
connector, which the USB device stack and the USB console were measured
on.

## The board

- **Clock**: the part boots on HSI at 16 MHz; the kernel apps run the
  board's 25 MHz crystal on HSE through the PLL to 100 MHz (M 16, N
  128, P 2, a 1.5625 MHz PLL input), PCLK1 50 MHz, PCLK2 100 MHz. A
  32.768 kHz crystal is fitted on the LSE pads.
- **Supply**: 3.3 V from the probe's target pin or the USB-C connector
  (the target rail reads about 3.27 V).
- **LED** on PC13, which lights when low: the LED hangs from 3.3 V and
  the pin sinks it. **KEY** button on PA0; a BOOT0 button that pulls the
  pin high while pressed (the ROM bootloader's DFU over USB).
- **Console**: none on board. The STLINK-V3's own UART bridge, two
  wires to USART1: the board's PA9 (TX, AF7) to the bridge's RX, PA10
  (RX) to its TX. The V3's connector labels for the pair proved
  ambiguous on the desk: with no banner at boot, swap them (two 3.3 V
  UART pins, nothing to break). 115200 8N1, addressed by
  `/dev/serial/by-id`, the V3 carrying a real USB serial.
- **Probe**: the STLINK-V3 (firmware V3J16M9B5S1) on SWDIO, SWCLK, GND
  and 3V3, attached with no NRST wire. The part is reached by SWD alone
  as long as the firmware leaves PA13/PA14 to the debug port and does
  not sleep with debug off; a program that does either needs the NRST
  wire and a connect under reset
  ([../probes/st-link.md](../probes/st-link.md)).
- **USB**: the USB-C connector is the F411's OTG FS port, cabled to the
  host on the bench; the kernel console runs over it as a CDC ACM device
  ([../stm32f4/usb.md](../stm32f4/usb.md)).
- **Identity**: DBGMCU_IDCODE 0x10006431 (DEV_ID 0x431 = STM32F411,
  REV_ID 0x1000 = silicon markings A, 1 and 2 in ES0287's table 2); the
  flash size register reads 512 KB.

## In a pair

The board shares a breadboard with an STM32G474CE core board over nine
wires ([weact-g474ce.md](weact-g474ce.md), "In a pair", lists them). No
two-board letter runs on them yet: the STM32G4 stratum has no SPI and no
I2C driver and no peer program, and this stratum's two-board sets build
for the Nucleo-F446RE alone.

The pair's wires come off before the jumpers of the board's table of wires
(`test/st/nets_stm32f4.hpp`) go in.

## Flashing

`brio flash <board> <app>` writes the board through OpenOCD and the
STLINK-V3; the board type in the manifest is `f411ce`.

## Documents

RM0383, DS10314 and ES0287 by revision are in
[../stm32f4/vendor/README.md](../stm32f4/vendor/README.md); the target's
page is [../stm32f4/README.md](../stm32f4/README.md).
