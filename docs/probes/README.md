# Probes

The probes brio flashes and debugs through, one page each, for a
programmer who has one on the desk or is choosing one for a board. A
probe page says what the probe is and which targets it reaches, how
`bin/brio` drives it, and the traps found on the way: a transport that
desynchronizes, a firmware that does not know a part, a register a
debugger leaves set. This page is the index of those pages and the
table of the flash mechanisms the tool knows, which is the `"type"` of
a board's `programmer` entry in the bench manifest
([../boards/README.md](../boards/README.md), "How a board joins the
bench").

| Programmer kind | Probe | Wire | Boards |
|-----------------|-------|------|--------|
| `atmelice_updi`, `pickit4_updi` | an EDBG-class probe, driven by avrdude | UPDI | the AVR DA, DB and EA boards |
| `pickit5_updi` | an MPLAB PICkit 5, driven by avrdude | UPDI | the AVR DA, DB and EA boards |
| `serialupdi` | a USB-serial adapter, driven by avrdude | UPDI | the AVR DA, DB and EA boards |
| `openocd_cmsisdap` | an [Atmel-ICE](atmel-ice.md) (the HID backend), a [Raspberry Pi Debug Probe](raspberry-pi-debug-probe.md) or a [WeAct MiniDebug](weact-minidebug.md) (both on the USB bulk backend, with a UART bridge on board), driven by OpenOCD | SWD, multidrop on the RP2040 | the SAM C21 board; the RP2040 boards; the RP2350 board; the STM32H562 boards, through the OpenOCD build that knows them |
| `openocd_stlink` | an [ST-LINK](st-link.md), a Nucleo's or a Discovery's own or a standalone one (an ST-LINK/V2-1 or an STLINK-V3), driven by OpenOCD | SWD | the STM32G0 Nucleos and the STM32G0B1CB board, the STM32F4 boards, the STM32H523 board (through the STM32H5 OpenOCD build the entry names) |
| `stlink_msd` | the ST-LINK's mass-storage flasher | a USB drive | the STM32G0 Nucleos, when the debug port does not answer |
| `openocd_jlink` | a SEGGER J-Link, driven by OpenOCD | SWD | the SAM C21 board, the STM32G0 Nucleos, the STM32F4 boards |
| `bmp` | a Black Magic Probe, driven by the toolchain's gdb through the probe's own gdb server (the manifest's `ARM_GDB`) | SWD | the boards OpenOCD writes over SWD, the RP2350 board excepted |
| `wch_link` | a [WCH-Link](wch-link.md), driven by WCH's OpenOCD fork | SDI, one wire on the CH32V00x, two wires on the CH32V203, CH32V303 and CH32X035 | the CH32V00x, CH32V203, CH32V303 and CH32X035 boards |

On the RP2350 the board type, not the programmer kind, selects the
flash mechanism (`rp2350_openocd` in `cli/bench/common.py`'s
`BOARD_TYPES`): the same `openocd_cmsisdap` entry as an RP2040's, run
by Raspberry Pi's OpenOCD fork (SWD, ADIv6) as two sessions, a rescue over the debug
port alone and then the programming
([raspberry-pi-debug-probe.md](raspberry-pi-debug-probe.md)).

`brio flash` drives every UPDI probe but the SerialUPDI adapter at one
UPDI clock, 500 kHz (avrdude's `-B`): the Atmel-ICE's own default, five
times the PICkit 4's (`UPDI_CLOCK` in `cli/bench/flash.py`). An
`-upload` target gives the same clock: `-B 500kHz` to every probe on
USB but the Atmel-ICE, whose own it is.

## Rules that hold for every probe

- **A probe serves one client at a time.** Close the debug session
  before flashing.
- **A probe is addressed by its own USB serial**, and needs it only
  when two of a kind are attached.
- **Every OpenOCD flash ends with `** Verified OK **` or it did not
  happen.** A failed program leaves a partly erased image that may
  still print another app's banner, or nothing.

## What survives a flash

Three records live in RAM the startup code neither loads nor zeroes,
the NOLOAD `.noinit` every linker script brio builds with places after
`.data` and `.bss` (first in the region on the STM32H5): the panic
record (`kernel/panic.hpp`), the bench's letter record, which names the
letter a board hung in (`util/testbench.hpp`, "The breadcrumb"), and a
suite's tally banked across a reset of its own; on the STM32H5 the boot
cause's mark too. A reflash keeps them only when the programmer writes
no RAM over them and the reset it ends with keeps the RAM, and the
flashing session then ends a declared leg and clears the panic record
on purpose (below). OpenOCD's
`program` runs its loader and its verify checksum in a work area the
target script places, and on four targets the script places it at the
bottom of SRAM without a backup; `brio flash` and every `-upload`
target that runs OpenOCD on those targets turn the backup on
(`-work-area-backup 1`), so OpenOCD reads the area before its loader
runs and writes it back after, at the cost of one read and one write of
the area over the probe. Each row is configured, not measured on a
board: no letter yet flashes a board and reads its record back.

| Target | Flasher | RAM the flasher uses | After a flash |
|--------|---------|----------------------|---------------|
| AVR DA, DB, EA | avrdude over UPDI | none: the probe writes the flash through the NVM controller | the RAM is not written; whether the reset that ends the session keeps it is not measured |
| SAM C21 | OpenOCD, `target/at91samdXX.cfg` | 2 KB at 0x20000000, where `.noinit` lies in a small image | kept: the backup |
| STM32G0 | OpenOCD, `target/stm32g0x.cfg` | 4 KB at 0x20000000, over `.noinit` in most images | kept: the backup |
| STM32G0 | the ST-LINK's mass-storage flasher (`stlink_msd`) | the probe firmware's own choice, not documented | not established |
| STM32F4 | OpenOCD, `target/stm32f4x.cfg` | 32 KB at 0x20000000, over `.noinit` in most images | kept: the backup |
| STM32H5 | the STM32H5 OpenOCD build, `target/st/stm32h5x.cfg` | 32 KB at 0x20000000, over `.noinit` in every image | kept: the backup |
| RP2040, RP2350 | OpenOCD, `target/rp2040.cfg` and `target/rp2350.cfg` | 64 KB at 0x20010000, backed up by the scripts themselves | the work area is kept; whether the rescue reset before the programming keeps the RAM is not measured |
| CH32V00x, CH32V203, CH32V303, CH32X035 | WCH's OpenOCD fork, `wch-riscv.cfg` | OpenOCD's own area at 0x20000000, backed up by the script; what the WCH-Link's firmware itself writes while it programs is not documented | not established |
| any SWD target | a Black Magic Probe, through gdb's `load` | the probe firmware's flash driver, not documented here | not established |

A record a flash overwrote checks only by chance (its magic half is
sixteen bits wide), so the next boot then almost always reports nothing
rather than something false.

On the ST-LINK the backup needs one more step. `program`'s verify leaves
the core halted on its checksum loader's breakpoint inside the work area,
and the backup then writes the previous program's RAM over that loader.
OpenOCD's reset through the ST-LINK (the `hla_target` target type) writes
DHCSR with C_HALT clear first, which restarts the core, and asks for the
reset one transfer later, so for that moment the core runs the restored
RAM as code with the loader's registers. On the STM32F411CE that RAM took
a bus fault, the new image's fault handler recorded it, and the image's
first boot reported a panic it never had, after every flash that kept the
RAM of a run of the same image (twelve flashes of twelve). So before the
reset the session steps the halted core onto the image's own
`Default_Handler`, a branch to itself (`brio_park_core` in
`cmake/end_legs.tcl`, the address read from the image's symbols by
`brio flash` and by the `-upload` targets' command file), and the restart
spins there until the reset lands: six flashes of six then booted clean.
A session through a CMSIS-DAP or J-Link probe needs no park (its reset
never clears C_HALT on a core with debug enabled), nor one that holds NRST
across the DHCSR write, as the STM32G0 and STM32H5 sessions of
`brio flash` do.

A flash clears the new image's panic record. The record lives at the
address the new image gives it, and what the RAM holds there is an
earlier image's - its own record never taken, a word of its `.bss` that
happens to carry the magic, a taken record's copy - which the sixteen-bit
magic cannot tell from the new image's own. So every OpenOCD session
that programs an image reads the four bytes of each panic record the
image keeps (one per platform type: one, or one per core on the RP2040
and the RP2350), then writes zero over its magic, after `program` and
before the reset that starts the image, at the addresses the image's
symbols give, in the same step that ends a declared leg (below,
`cmake/end_legs.tcl`). A record the read finds valid is said first,
`brio: a panic record was pending at <address> (code <c>, context <x>):
cleared by the flash` - the case of a board a panic stopped, flashed again
with the same image: the cause reaches the flash's console rather than
vanishing. A Black Magic Probe does the same through gdb, `brio flash` by
the addresses it reads from the image and an `-upload` target through a
command file a build step writes from the image (`cmake/probe.cmake`),
printing the four bytes rather than a sentence. A write that fails never
fails the flash: the session prints `brio: the panic record at <address>
could not be cleared (<error>): the new image may report a record an
earlier image left` and goes on. Two paths cannot, avrdude and the
ST-LINK's drive, for the reason the next paragraph gives for the letter
record: a panic record from before the flash then reaches the new image's
first `take_panic_record()`. Configured, not measured on a board: the Tcl
was run with its memory commands played by procedures, reading a pending
record, writing and failing, and the gdb command file was read by gdb
without a target.

A flash ends every leg a letter declared. A letter that resets the board
on purpose marks the letter record deliberate, and the next boot resumes
the letter's leg on that mark
([../boards/README.md](../boards/README.md), "A leg resumes only after
the reset it asked for"); kept through a flash, the mark would let the
new image resume a leg nobody asked for. So every OpenOCD session that
programs an image - `brio flash` on each target above and each family's
`-upload` target - sources `cmake/end_legs.tcl` and, after `program` and
before the reset that starts the image, with the core halted, reads the
record's two magic bytes at the address the image's symbol gives
(`cli/bench/flash.py` reads it from the ELF, an `-upload` target through
`cmake/end_legs.cmake`): the deliberate magic is cleared, a running
record - a letter that hung - is left for the next letter run to report.
A read or a write that fails there never fails the flash, which has
programmed and verified the image by then: the session prints one line,
`brio: the letter record at <address> could not be read (<error>): a leg
it declared, if any, is not ended by this flash`, or, for the write,
`... held a declared leg and could not be cleared (<error>): the new
image may resume that leg`, and goes on to the reset that starts the
image. The gdb session of a Black Magic Probe does the same in one expression
before its `kill`. Two paths cannot: avrdude reads nothing before the
reset that closes its session, so the AVR suites resume a leg only on
the reset cause it asked for, a software or a watchdog reset, which the
UPDI reset never raises (it sets UPDIRF, DS40002247B 14.5.1); and the
ST-LINK's drive reads nothing at all, so a leg of an STM32G0 board
flashed through it survives the flash - a declared gap. Configured, not
measured on a board: the Tcl was run in each of the five OpenOCD builds
with its two memory commands played by procedures, answering and
failing, and no letter yet
flashes a board between a declaration and its reset.

## Which OpenOCD

Which OpenOCD build drives a board is a property of the target, not of
the probe. The bench has four under `/sw`, each named by absolute path
in the manifest or the project's cache variable: the 0.12.0 release
(`/sw/openocd`, built from the release tarball with CMSIS-DAP on hidapi
and ST-LINK support) for every SWD path of the SAM C21 and STM32 targets
and for the Pico; a build from git at a pinned commit
(`/sw/openocd-git-bedefa2`) for the RP2040 boards whose flash chip the
release does not identify; Raspberry Pi's fork (`/sw/openocd-rpi-acff23f`)
for the RP2350, the only one of the builds that can reach that chip at
all - the release does not know it and the git build cannot debug
Hazard3, its RISC-V driver taking no DAP - and the one that examines all
four cores and flashes from either side
([../rp2350/README.md](../rp2350/README.md) says why); and the STM32H5
build (`/sw/openocd-h5-0967bbd-nocache`, the project's `STM32H5_OPENOCD`),
the only one that knows that chip's flash and that keeps the debug
port's accesses non-cacheable, without which a debug read of the flash's
read-only area fails while the chip's instruction cache is on
([../stm32h5/README.md](../stm32h5/README.md) says how it is made).
`cli/bench/flash.py` is where each is chosen. WCH's fork, a fifth
build, is the WCH-Link's alone. Every `/sw` build is made by a script
under `/sw/src`, never taken from a system package.

## The probe of an -upload target

A build directory's `<app>-upload` target programs through the probe
its configure names. `cmake/probe.cmake` reads the same four cache
variables in every family and writes the probe's half of the command;
the family's recipe writes the rest (the part, the target script, the
resets):

- `BRIO_PROBE`, the probe's kind, from the first table below; empty
  means the family's own probe.
- `BRIO_PROBE_SERIAL`, the probe's USB serial, which picks one probe
  when several of the kind are attached; empty means the only one.
- `BRIO_PROBE_PORT`, the serial port of a probe that is one
  (`serialupdi`, `bmp`). It names the probe, so those two kinds require
  it and refuse a USB serial, and every other kind refuses a port.
- `BRIO_PROBE_BAUD`, the SerialUPDI adapter's rate, 230400 when empty;
  every other kind refuses it.

A kind the family does not drive stops the configure with the list of
the kinds it does, and so does a probe serial under a family's own
name such as `AVR_PROBE_SERIAL`, which nothing reads.

| `BRIO_PROBE` | Probe | Driven by | Manifest type for `brio flash` |
|---|---|---|---|
| `atmelice` | Atmel-ICE | avrdude `-c atmelice_updi` on the AVRs; OpenOCD with `interface/cmsis-dap.cfg` on the Cortex-M families | `atmelice_updi`; `openocd_cmsisdap` |
| `pickit4` | MPLAB PICkit 4 | avrdude `-c pickit4_updi -B 500kHz` | `pickit4_updi` |
| `pickit5` | MPLAB PICkit 5 | avrdude `-c pickit5_updi -B 500kHz` | `pickit5_updi` |
| `snap` | MPLAB Snap | avrdude `-c snap_updi -B 500kHz` | `snap_updi` |
| `nedbg` | the nEDBG of a Curiosity Nano | avrdude `-c pkobn_updi -B 500kHz` | `pkobn_updi` |
| `serialupdi` | a USB-serial adapter wired for UPDI | avrdude `-c serialupdi`, on `BRIO_PROBE_PORT` at `BRIO_PROBE_BAUD` | `serialupdi` |
| `stlink` | ST-LINK | OpenOCD with `interface/stlink.cfg` | `openocd_stlink` |
| `cmsis-dap` | any CMSIS-DAP probe | OpenOCD with `interface/cmsis-dap.cfg` | `openocd_cmsisdap` |
| `debugprobe` | Raspberry Pi Debug Probe | OpenOCD with `interface/cmsis-dap.cfg` on the USB bulk backend | `openocd_cmsisdap` with `"backend": "usb_bulk"` |
| `jlink` | SEGGER J-Link | OpenOCD with `interface/jlink.cfg`, the transport set to SWD | `openocd_jlink` |
| `bmp` | Black Magic Probe | the toolchain's gdb on `BRIO_PROBE_PORT`, no OpenOCD | `bmp` |
| `wchlink` | WCH-Link | WCH's OpenOCD fork | `wch_link` |

The manifest's UPDI types are avrdude's own programmer names: `brio
flash` passes the type to avrdude's `-c` as it is.

| Family | Its own probe (`BRIO_PROBE` empty) | Other kinds it drives |
|---|---|---|
| AVR DA, DB, EA (`avrxt`) | `atmelice` | `pickit4`, `pickit5`, `snap`, `nedbg`, `serialupdi` |
| SAM C21 | `atmelice` | `cmsis-dap`, `jlink`, `bmp` |
| STM32G0, STM32F4 | `stlink` | `cmsis-dap`, `atmelice`, `jlink`, `bmp` |
| RP2040 | `debugprobe` | `cmsis-dap`, `atmelice`, `bmp` |
| RP2350 | `debugprobe` | `cmsis-dap` |
| CH32V00x, CH32V203/CH32V303, CH32X035 | `wchlink` | none |

A family's own probe gives the command its target page describes, with
what was verified there. The PICkit 4 is measured on the bench through
`brio flash` (`UPDI_CLOCK` in `cli/bench/flash.py`) and was run through
an `-upload` target on an AVR128DB48, from an application outside the
tree: named by kind alone and with its serial, the image written and
read back. Every other kind - `pickit5`, `snap`, `nedbg`, `serialupdi`,
`cmsis-dap`, `atmelice` on an STM32 or an RP2040, `jlink`, `bmp` - and
a serial for `wchlink` through the `-upload` target is configured, not
run: its command was read in a build directory's `build.ninja`, and no
board was programmed with it.

A Black Magic Probe runs a gdb server of its own, so its `-upload`
target is not an OpenOCD session: none of the family's OpenOCD steps
runs (no target script, no reset sequence, no write that turns halting
debug off). gdb attaches, loads the image, compares every section with
the target's memory and prints each as `matched` or `MIS-MATCHED`.
gdb's exit status reports its last command only (measured with gdb
17.2 and no probe attached): it is not 0 when the closing `kill` finds
nothing attached - no probe on the port, no target, a refused attach -
and it is 0 after a section that did not match. `brio flash` reads the
lines and counts a board as flashed only when every section compared
is `matched`; an `-upload` target has gdb's status alone, so there the
lines are the verdict.

## The J-Link and the Black Magic Probe

Both have a command and no bench run: the manifest types
`openocd_jlink` and `bmp` and the `-upload` kinds `jlink` and `bmp`
are configured, not run. The J-Link reaches an RP2040 only through an
OpenOCD built from git, the release's J-Link driver lacking the
multidrop select, and the RP2040's `-upload` target does not offer
it. Each probe gets a page when it has a bench run.
