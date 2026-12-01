# WeAct MiniDebug

WeAct Studio's small probe (the MiniDebugger V1.0): an STM32F103CBT6 on
a thumb-sized board with a USB-C connector on one side and a ten-pin
1.0 mm connector on the other, sold with either ST-LINK or DAPLink
firmware. The ones here run DAPLink (a CMSIS-DAP v1 and v2 probe, USB
VID:PID 0d28:0204, firmware 2.1.0), which makes the probe and the
target's console one USB device with a real serial: OpenOCD addresses
the probe as `adapter serial <serial>`, and its virtual COM port appears
as `/dev/serial/by-id/usb-Arm_DAPLink_CMSIS-DAP_<serial>-if00`. It is the
probe of the WeAct STM32H5 core boards
([../boards/weact-h562rg.md](../boards/weact-h562rg.md),
[../boards/weact-h562vg.md](../boards/weact-h562vg.md)); this page says
how it is wired, how `bin/brio` drives it and the one trap it carries,
the OpenOCD build the STM32H5 needs.

The documents of record are WeAct's: the schematic
`WeAct-MiniDebugger_V10_SchDoc.pdf` and the firmware images in the
WeActStudio.MiniDebugger repository on GitHub.

## Wiring

- **The ten-pin connector** (a 1.0 mm SH wafer, J2 on the schematic)
  carries 5 V and 3.3 V, ground, SWDIO, SWCLK, SWO, NRST and the UART's
  two lines. The WeAct STM32H5 core boards have a 2x4 2.54 mm debug
  header (P5 on their V1.1 schematic) with 3.3 V, ground, NRST, SWDIO,
  SWCLK and the chip's USART1 pads, PA9 (the board's TX) and PA10 (RX):
  the probe's cable brings SWD, the reset and the console with one plug.
- **It powers the target.** The probe's 3.3 V comes from its own
  regulator (an ME6216A33 on the USB supply) and reaches the board's
  3.3 V rail through the header; on the bench the core boards' own USB-C
  sockets stay unplugged and the probe is their only supply.
- **NRST is wired**, which the STM32H5 path relies on: OpenOCD connects
  with the target held in reset.

## How brio drives it

`brio flash <board> <app>` runs the OpenOCD the manifest entry names with
`interface/cmsis-dap.cfg`, `cmsis_dap_backend usb_bulk` (the CMSIS-DAP v2
interface; the entry says `"backend": "usb_bulk"`), the probe's serial,
the board type's target script and the sequence the target needs - for
the STM32H5 a connection under reset, `program <app>.elf verify`, the
debug-in-low-power bits cleared with the core halted at its reset
vector, the core resumed and DHCSR cleared (cli/bench/flash.py says why
for each step; [../stm32h5/README.md](../stm32h5/README.md) has the
chip's side). Measured on the two STM32H562 boards: an image of 36 KB
is erased, written and verified in 1.4 s at the target script's 3.3 MHz
SWD clock.

**The console** is the probe's own CDC port, bridged to the target's
UART at the rate the host opens it with; the STM32H5 apps run it at
115200. The connector's SWO line is read by nothing in brio, and the
ST-LINK firmware the same board can carry was not tried.

**One OpenOCD for the STM32H5.** The OpenOCD release on this machine
does not know the STM32H5's flash; the STM32H5 boards are written by a
build of their own, `/sw/openocd-h5-0967bbd-nocache/bin/openocd`,
carrying ST's target support for the family and one change that keeps
the debug port's memory accesses non-cacheable - with the chip's
instruction cache on, a cacheable debug read of the flash's read-only
area fails, and the flash driver's size probe with it
([../stm32h5/README.md](../stm32h5/README.md), "Upload"). The probe
itself is a plain CMSIS-DAP device to any OpenOCD.
