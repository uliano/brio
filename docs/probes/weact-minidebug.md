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
  header (P5 on the 64-pin board's V1.1 schematic and on the 100-pin
  board's V1.0 one, the same eight pins on both) with 3.3 V, NRST,
  SWDIO, SWCLK, the chip's USART1 pads PA9 (the board's TX) and PA10
  (RX), and two grounds. One cable brings SWD, the reset and the console
  with one plug; which cable WeAct ships with the probe, if any, its
  documents do not say, so the wiring is this table - the probe's J2
  against the board's P5, from the two schematics:

  | J2 pin | probe signal | P5 pin | board signal |
  |---|---|---|---|
  | 1 | 5 V | - | not connected |
  | 2 | ground | 1 or 2 | ground |
  | 3 | UART_RX (the probe's receive line, into its STM32F103's PA3) | 5 | PA9, USART1_TX |
  | 4 | UART_TX (the probe's transmit line, from its PA2) | 3 | PA10, USART1_RX |
  | 5 | NRST | 7 | NRST |
  | 6 | SWO | - | not connected (P5 carries no SWO; brio reads none) |
  | 7 | ground | 1 or 2 | ground |
  | 8 | SWCLK | 4 | PA14, SWCLK |
  | 9 | SWDIO | 6 | PA13, SWDIO |
  | 10 | 3.3 V | 8 | 3.3 V |

  The UART crosses: the probe's receive line meets the chip's transmit
  pad. This map is read from the drawings; on the bench the boards were
  flashed and their consoles read through a cable that joins these
  signals, which checks every row but the 5 V and SWO ones.
- **It powers the target.** The probe's 3.3 V comes from its own
  regulator (an ME6216A33 on the USB supply) and reaches the board's
  3.3 V rail through the header; on the bench the core boards' own USB-C
  sockets stay unplugged and the probe is their only supply. A board's
  USB-C feeds the board's own regulator onto the same 3.3 V rail, so
  plugging both puts two regulators on one rail; neither schematic says
  that is safe, and the bench never does it.
- **NRST is wired**, which the STM32H5 path relies on: OpenOCD connects
  with the target held in reset.

## How brio drives it

`brio flash <board> <app>` runs the OpenOCD that the board's entry in
the bench manifest (the file that pairs each board with its probe and
console, [../boards/README.md](../boards/README.md)) names, with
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

**What survives a flash.** `target/st/stm32h5x.cfg` runs OpenOCD's loader
in 32 KB at 0x20000000, where every STM32H5 image keeps its `.noinit`
(the linker script places it at the bottom of SRAM1, after an eight-byte
landing), with no copy of it; `brio flash`
and the `-upload` target turn the work area's backup on, so the RAM is
as the last boot left it after the flash (configured, not measured:
[README.md](README.md), "What survives a flash").

**The console** is the probe's own CDC port, bridged to the target's
UART at the rate the host opens it with; the STM32H5 apps run it at
115200. The connector's SWO line is read by nothing in brio, and the
ST-LINK firmware the same board can carry was not tried.

**One OpenOCD for the STM32H5.** The OpenOCD release does not know the
STM32H5's flash; the STM32H5 boards are written by a build of their
own: upstream OpenOCD at commit `bedefa23`, the chain of changes under
review that adds the family (Gerrit change 10153, patchset 4), and one
local change that keeps the debug port's memory accesses non-cacheable
- with the chip's instruction cache on, a cacheable debug read of the
flash's read-only area fails, and the flash driver's size probe with it.
[../stm32h5/README.md](../stm32h5/README.md), "Upload", says how to make
it. The probe itself is a plain CMSIS-DAP device to any OpenOCD.
