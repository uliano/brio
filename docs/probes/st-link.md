# ST-LINK

The ST-LINK/V2.1 every Nucleo and the 32F469IDISCOVERY carry on board,
the V2-B of the STM32F429I-DISC1, and the standalone ST-LINK/V2-1 and
STLINK-V3 (whose own UART bridges are consoles): probe and console in
one USB device with a real serial, so the bench manifest addresses both
by it, the console as `/dev/serial/by-id/...<serial>-if02` (`-if01` on
the standalone ST-LINK/V2-1) and the probe as `adapter serial
<serial>`. This page says how `bin/brio` drives it, what a flash leaves
behind on an STM32G0, the two reads a debugger gets wrong, and the two
ways back in when the debug port goes silent.

## How brio drives it

`brio flash <board> <app>` runs OpenOCD (`/sw/openocd/bin/openocd`,
the 0.12.0 release) with `interface/stlink.cfg` plus the family's target
script, `target/stm32g0x.cfg` (the stm32l4x flash driver underneath,
which serves the G0) or `target/stm32f4x.cfg` (the stm32f2x driver,
which identifies the part and its flash size itself), then `program
<app>.elf verify` and the reset that leaves the chip running; on the
STM32F4 a write of DHCSR that clears C_DEBUGEN ends the session, so
that a `panic()`'s breakpoint faults instead of halting the core
([../stm32f4/README.md](../stm32f4/README.md), "Upload").

**What survives a flash.** Both target scripts run OpenOCD's loader at
the bottom of SRAM - 4 KB on the STM32G0, 32 KB on the STM32F4 - over
the `.noinit` most images keep there, with no copy of it; `brio flash`
and the `-upload` targets turn the work area's backup on, so the RAM is
as the last boot left it after the flash (configured, not measured).
The mass-storage flasher is the probe firmware's own, and what it does
to the RAM is not established ([README.md](README.md), "What survives a
flash").

**OpenOCD's `stm32g0x.cfg` writes DBGMCU_CR.DBG_STOP at every
examination** (`stm32f4x.cfg` DBG_SLEEP, DBG_STOP and DBG_STANDBY), which
keeps HCLK and SysTick running inside a Stop and survives every reset
but a power-on, so a board that was ever examined does not really stop.
`brio flash` and the `-upload` targets therefore end every G0, F4 and H5
flash (`cmake/end_legs.tcl`, `brio_start_image`) with a reset-halt, a
clear of DBGMCU_CR's Stop bits (on the F4 DBG_SLEEP stays set, or the
idle WFI stops HCLK and a probe with no NRST cannot examine the core
again) and a resume, and
`Pwr::debug_in_stop()` reads the bit for a suite that judges the state
it finds ([../stm32g0/pwr.md](../stm32g0/pwr.md)).

## What a debugger reads wrong

**SWD memory reads through the HLA transport are unreliable while the
core sleeps in WFI** (HLA is the high-level adapter interface the
ST-LINK speaks): registers that cannot be zero read zero. Halt first,
read, then resume.

## When the debug port goes silent

**Only unplugging the board's USB cable brings it back.** The symptom is
the probe's own status 5, "no device connected", against a target that
is provably alive (its firmware sees the probe's SWCLK/SWDIO edges
arrive), through USB resets and hub-port power cycles that reset the
part. The state lives in the ST-LINK half of the board, which a hub
port's switch does not power down; a replug restores it at once. **The
rule: a probe reporting "no device connected" against a live target is
replugged as a whole before any other diagnosis.**

**The mass-storage flasher is the fallback** (`stlink_msd` in the
manifest, with the drive's volume label, `NODE_G031K8` for instance):
the `.bin` dropped on the drive is programmed in a few seconds, a bad
file draws a `FAIL.TXT`, a good image leaves none and its banner is the
proof it runs. Under it nothing can be halted, read over SWD or reset
from the host, and DBGMCU_CR is never written.

## The virtual COM port

Its ceiling is 921600 baud (measured; a CH340 carries 3 Mbaud), which
`brio stress` knows.

## The STLINK-V3 as a standalone probe

Firmware V3J16M9B5S1, on the black pill's four-pin SWD header: the same
`interface/stlink.cfg`, and an attach without NRST works on a firmware
that leaves the debug pads alone. Its UART bridge is a second CDC port
under the same serial and serves as the board's console, its RX to the
target's TX. The connector's TX/RX labels proved ambiguous on the desk:
no banner at boot means swap the two wires.

## The ST-LINK/V2-1 as a standalone probe

A probe for a board that has none of its own, the STM32G0B1CB and
STM32H523CE core boards among them: SWD to the board's four-pin header, through the same
`interface/stlink.cfg` (on the STM32H523 with the STM32H5 OpenOCD build
and `target/st/stm32h5x.cfg`, [../stm32h5/README.md](../stm32h5/README.md),
"Upload"). Neither board brings NRST to its SWD header, so the flash's
connection under reset needs the probe's NRST pin wired by hand to the
board's NRST pin ([../boards/weact-g0b1cb.md](../boards/weact-g0b1cb.md),
[../boards/weact-h523ce.md](../boards/weact-h523ce.md)). Its virtual COM
port enumerates as the device's interface 01, not 02 as on a Nucleo, and
its TX and RX pins wired to the board's console USART make it the
console.

## Debugging

cortex-debug over OpenOCD, the launch entries in `.vscode/launch.json`
([../stm32g0/README.md](../stm32g0/README.md), "Debugging";
[../stm32f4/README.md](../stm32f4/README.md), "Debugging").
