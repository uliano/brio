# Target: STM32H5 (`stm32h5/`)

The operational page of brio's STM32H5 target, for a programmer who has
one of the three WeAct STM32H5 core boards on the desk and wants to build,
flash and debug a brio program on it, and then find the document of the
peripheral the program needs. It says what the stratum is, which parts
it is proven on, how the build, the upload, the debugger and the console
work and where each has a trap, which chapters of the chip are left out
or left for later and why, and it ends with the map of the stratum's own
documents, where the state of the driver work is read.

A stratum is a directory of `brio/` holding one architectural layer;
`brio/stm32h5/` holds everything that includes ST's device header
`stm32h5xx.h`. The STM32H5 is ST's Cortex-M33 family (ARMv8-M Mainline
with the single-precision FPU and TrustZone, up to 250 MHz), and the
stratum includes the `cortexm/` core stratum - the stratum of what the
Arm core itself provides, shared by every Cortex-M family - unchanged
([../cortexm/README.md](../cortexm/README.md)): the NVIC with its
PRIMASK guard, the SysTick timebase, `delay_us`, the DWT cycle counter.
Its USART is the STM32G0's, register for register, so the engine lives
in the `st_usart/` IP stratum the two families share
([../st_usart/README.md](../st_usart/README.md)) and this stratum
supplies the chip's facts. The kernel (`kernel/`) and the services
(`util/`) run here as written. The bench parts are an STM32H562RGT6 and
an STM32H562VGT6, the same die in two packages, on WeAct's 64-pin and
100-pin core boards, and an STM32H523CET6, the smaller class's die in
the LQFP48, on WeAct's 48-pin core board; the rest of the family is
covered by a compile check over every device header ST ships ("Family
coverage" below). The maintained example `blink` builds for every
board.

**TrustZone is off on these parts, and the stratum is written for that.**
The option bytes of every bench chip read TZEN = 0xC3 (TrustZone
disabled) and the product state Open; the core runs in the Non-secure
state (DSCSR.CDS, the core's current-security bit, reads 0), boots
from 0x0800_0000 (RM0481 table 25),
and every image is built for the Non-secure peripheral aliases the
device header selects by default, with no `-mcmse`. Nothing checks the
option bytes at boot: a part with TrustZone enabled is not refused, and
what an image does on one has not been seen ([platform.md](platform.md),
"Not covered yet"); a reader's own part is checked over the debug port
(an `mdw 0x40022070`, FLASH_OPTSR2_CUR, RM0481 7.11.23) before it is
trusted to be the bench's. The documents of
record (the reference manual, the data sheet, the errata, the core's
manuals, by revision) are in [vendor/README.md](vendor/README.md).

## The boards

Three boards, two dies, three packages; the part selects the board in
the build (below), and each board has a page of its own with its
circuits and its probe.

| Board | Part | Clock | Console | LED |
|---|---|---|---|---|
| [WeAct STM32H5 64-pin core board V1.1](../boards/weact-h562rg.md) | STM32H562RGT6, LQFP64 (49 pads) | an 8 MHz crystal on HSE, PLL1 to 250 MHz; a 32.768 kHz crystal on LSE | USART1 PA9/PA10 through the probe's own virtual COM port | blue, PB2, lit high |
| [WeAct STM32H5 100-pin core board V1.1](../boards/weact-h562vg.md) | STM32H562VGT6, LQFP100 (80 pads) | the same | the same | the same |
| [WeAct STM32H5x3Cx core board V1.0](../boards/weact-h523ce.md) | STM32H523CET6, LQFP48 (35 pads) | the same | USART1 PA9/PA10 wired to the probe's virtual COM port | blue, PC13, lit low |

Both chips read DBGMCU_IDCODE 0x10076484: DEV_ID 0x484 (the
STM32H562/H563/H573 class) and REV_ID 0x1007, silicon revision X in
ES0565's table 2. Both have 1 MB of flash in two 512 KB banks and 640 KB
of SRAM, and both of their boards have a board file
(`boards/h562rg/board.hpp`, `boards/h562vg/board.hpp`), which the build
puts on every app's include path: the clock, the LED, the key and its
pull, the crystals and the console's pads come from it.

The STM32H523CET6 reads DEV_ID 0x478 (the STM32H523/H533 class) and
REV_ID 0x1000, revision A, the one revision ES0621 lists. It has 512 KB
of flash in two 256 KB banks and 272 KB of SRAM, and the peripheral set
of its class (DS14540): SPI1 to SPI4, I2C1 to I2C3, LPTIM1 and LPTIM2,
no TIM13, TIM14, TIM16 or TIM17; its board file is
`boards/h523ce/board.hpp`. Every suite's single-board letters run on it,
the USB suites' among them, and the SPI, I2C and serial letters against
its partner, an STM32G0B1CB ([spi.md](spi.md) and [i2c.md](i2c.md),
"The STM32H523CE against an STM32G0B1CB", and [usart.md](usart.md)).

THE PAIR for the letters that need a peer (a second board running
`spi_peer`, `twi_peer` or `usart_peer`) is the STM32H523CE board and the
WeAct STM32G0B1CB
([../boards/weact-h523ce.md](../boards/weact-h523ce.md), "In a pair"): on
the H523, PA4..PA8 carry SPI1, PB6/PB7 I2C1 with 1.5 kOhm pull-ups (the
I2C letters derive their rate bounds from that value), PA2/PA3 USART2
crossed, and the grounds are joined. The figures these pages give for an
STM32H562 against another were measured between the two STM32H562 boards,
wired pad to pad on the same numbers. The letters that only a partner of
this family can serve - SPI's `r` and `u`, I2C's `u` and `e` - have none
in the pair, and are in the gap lists of [spi.md](spi.md) and
[i2c.md](i2c.md).
The DAC and
ADC letters that read PA4 and PA5 ([dac.md](dac.md), [adc.md](adc.md))
derive their bounds for those pads free; with the pair's wires in place
the far board's pads sit on them, a load those bounds were not measured
with. A suite letter that needs an instance or a pad its
part has not got is compiled out on its build with a printed line, and
a peer asked for one (SPI6, I2C4) answers with a report that says the
leg did not run (`report_cfg_failed` from `spi_peer`, no `report_ran`
from `twi_peer`), and its boot line names the instance it lacks.

A board of your own that resets in a loop when powered from its Type-C
port, and runs from the probe or a bench supply, may have its CC line on
PB13 or PB14, tied to the pad's arming pad (PA9 or PC9):
[port.md](port.md), "A board powered from its Type-C port resets in a
loop".

## Toolchain

The compiler is the self-built arm-none-eabi-gcc 16.2 at
`/sw/arm-none-eabi`, with this family's core flags: `-mcpu=cortex-m33
-mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard` - the H5's FPU is single
precision (PM0264 4.6), and floats are passed in its registers (the
hard-float ABI), so the crt - the startup code, `src/glue/startup_*.cpp`,
which runs before `main()` - enables the coprocessor before the first
C++ instruction. The link
takes brio's runtime and libgcc and no C library
([../design/runtime.md](../design/runtime.md)).

The device headers are vendored: `third_party/cmsis-device-h5/` holds
ST's cmsis-device-h5 v1.7.0 (every H5 part) and the shared
`third_party/cmsis-core/` the CMSIS-Core headers (with `core_cm33.h`).
The device is selected by a plain `-DSTM32H562xx` define the umbrella
header dispatches on, and the package by `-DBRIO_STM32H5_PACKAGE_PINS`,
which the project derives from the part number.

## Build

`stm32h5/` is its own CMake project, a sibling and peer of the other
cross projects and of `test/`; every CMake command runs from
`stm32h5/`:

```bash
(cd stm32h5 && cmake --preset stm32h562rg-release)                 # the 64-pin board; configure once, or after adding an app
(cd stm32h5 && cmake --preset stm32h562vg-release)                 # the 100-pin board
(cd stm32h5 && cmake --preset stm32h523ce-release)                 # the 48-pin board
(cd stm32h5 && cmake --build --preset stm32h562rg-release --target <app>)
(cd stm32h5 && cmake --build --preset stm32h562rg-release --target <app>-upload)
brio check stm32h5 [name]                                     # the family fixtures, no hardware ("Family coverage")
```

One configure targets one part. The cache variable `STM32H5_MCU` holds
the part number down to its flash size, in lower case (`stm32h562rg`,
`stm32h562vg`, `stm32h523ce`: the package's temperature and packing
letters, `T6`, do not matter to the build), and the part table
(`cmake/stm32h5-parts.cmake`) derives from it the device define, the crt
`src/glue/startup_<header>.cpp` (the vector table's names and length
follow the header's IRQn list: 16 core entries and 131 lines on the
STM32H562, 133 on the STM32H523), the board type - the name the build and `bin/brio` know a
board's assembly by, whose board file goes on every app's include path
- (the value's last six characters: `h562rg`, `h562vg`, `h523ce`) and the package (its pin-count letter: c the LQFP48, r the LQFP64, v the
LQFP100), which the build hands the compiler as
`BRIO_STM32H5_PACKAGE_PINS=48`, `=64` or `=100`, and the flash size (its
size letter: e 512 Kbytes, g 1024), handed over as
`BRIO_STM32H5_FLASH_KB` for a suite to judge the flash size register
against - the values an application kept
outside the tree gets the same way, from the `BRIO_MCU` it names
([../learn/own-application.md](../learn/own-application.md)); the linker
script is `ld/<part>.ld`. The three parts have CMake presets (the named
configurations of `CMakePresets.json`), a release and a debug one each. A release build is `-Os`, the one to flash for a
measurement; a debug build is `-Og -g3 -ggdb3 -fno-inline`.

Applications are discovered at every configure from
`stm32h5/src/apps/*.cpp`, plus `experiments/*/stm32h5/*.cpp`, by the
`// build:` lines in each file's header comment; an app with no `boards`
line builds for every board. Build outputs land in
`build-cmake/<preset>/` at the repository root: `<app>.elf`, `.bin`,
`.hex`, `firmware-<app>.map` and `<app>.lst`. The project's app roster,
`build-cmake/apps_stm32h5.json`, is what `bin/brio` reads. `bin/brio`
names a board by its entry in the bench manifest (the file that says
which board sits behind which probe and serial port), and the example
manifest names the 64-pin board `h562r` (the grammar is
[../boards/README.md](../boards/README.md)'s): `brio flash h562r
<app>` builds an app and flashes it in one step, and `brio run h562r z`
drives a suite and judges it. A suite is a test program driven over the
console: each of its tests is named by a single letter typed on the
console, `z` runs them all, and the program ends with a line of passes
and failures that `brio run` reads.

The image uses the three SRAMs (256, 64 and 320 KB, contiguous) as one
640 KB region, `.noinit` at the bottom of SRAM1 - after an eight-byte
landing that holds no object, a precaution the linker script explains -
where no tamper event and no backup-domain reset clears it (ES0565 2.2.14 erases
SRAM2 on the latter) and where the bench chips' option bytes keep it
across a system reset; `stm32h5/ld/stm32h562rg.ld` says why the three
need not be split. The STM32H523's three (128, 80 and 64 KB) are one
272 KB region the same way, `stm32h5/ld/stm32h523ce.ld` (ES0621 2.2.6 is
the same erasure of SRAM2); both scripts take the section layout from
`stm32h5/ld/sections.ld`.

## Upload (OpenOCD, the WeAct MiniDebug or an ST-LINK)

Flashing goes through OpenOCD over a CMSIS-DAP probe, the WeAct
MiniDebug ([../probes/weact-minidebug.md](../probes/weact-minidebug.md)),
or an ST-LINK (`interface/stlink.cfg`: the manifest entry's programmer
type `openocd_stlink`, or `-DBRIO_PROBE=stlink` at the configure for an
`<app>-upload` target, `cmake/probe.cmake`), with ST's target script
`target/st/stm32h5x.cfg`. **The OpenOCD release
does not know the STM32H5's flash**, and neither does upstream OpenOCD
without the changes still under review: the boards are flashed with a
build of its own, made from three pieces.

1. Upstream OpenOCD at commit `bedefa23`
   (`https://github.com/openocd-org/openocd`).
2. The chain of changes under review on the project's Gerrit,
   `review.openocd.org`, that adds the STM32H5 (the `stm32l4x` flash
   driver's support for the family and `tcl/target/st/stm32h5x.cfg`), up
   to change 10153, patchset 4: commit `0967bbd870`, fetched as
   `git fetch https://review.openocd.org/openocd refs/changes/53/10153/4`
   and checked out over the clone of step 1 (the chain's base is exactly
   `bedefa23`).
3. One local change, in `tcl/target/st/stm32h5x.cfg`: the `apcsw` value
   of the procs `stm32h5x_ahb_ap_non_secure_access` and
   `stm32h5x_ahb_ap_secure_access` becomes `0x43000000` and `0x03000000`
   (the mask stays `0x4F000000`), which clears HPROT[3] - the bus
   attribute that marks an access cacheable - and so makes the
   debugger's memory accesses non-cacheable.

Then the usual OpenOCD build (`./bootstrap`, `configure
--enable-cmsis-dap --enable-cmsis-dap-v2`, `make install`). The project's
`STM32H5_OPENOCD` cache variable names the binary an `<app>-upload`
target runs (configuration: point it at the install).

Why the local change: with the chip's instruction cache on - `init()`
of the clock task leaves it on unless the program passes
`IcacheMode::off` ([clock.md](clock.md)) - a cacheable debug read of
the flash's read-only area fails: measured on both STM32H562 boards, a read of
0x08FFF80C carrying HPROT[3] fails with the cache on and succeeds with
it off. The flash driver's size probe reads exactly there, falls back
to the class's 2 MB, and places bank 2 at the wrong address on a 1 MB
part. `program` after a reset escapes it, since the probe then runs with
the cache off; a probe made while an application runs (a `flash info`,
a debugger attached without a reset) does not, and that is the case the
change covers.

**ES0565 2.2.22**: an STM32H562xG or H563xG with a date code before week
35 of 2023 is configured as a 2 MB part. The erratum touches an erase or
a protection of bank 2 alone; the stratum programs no flash, and an
image under 512 KB lives in bank 1, but an upload of a larger image
erases bank 2 sectors, which the erratum says may misbehave. The byte
at 0x0BF9FAFE tells (0xE4 affected, 0xE5 not); the bench chips' was not
read. ES0621 has no such item for the STM32H523/H533.

The sequence, the same in `brio flash` (cli/bench/flash.py) and in an
`<app>-upload` target:

- **connect under reset** (`reset_config srst_only srst_nogate
  connect_assert_srst`): NRST is wired on the two STM32H562 boards, so
  the debug port is opened with the core held in reset, whatever the
  last image did; the 48-pin board's debug header has no NRST, which a
  probe reaches on the side header
  ([../boards/weact-h523ce.md](../boards/weact-h523ce.md));
- `program <app>.elf verify` (36 KB in 1.4 s);
- **the debug-in-low-power bits taken back down**. The target script runs
  a hook when it has examined the chip (its `examine-end` event), and
  again after every reset OpenOCD issues; the hook sets DBGMCU_CR's
  DBG_STOP and DBG_STANDBY and the IWDG and WWDG freeze bits of
  DBGMCU_APB1LFZR, registers only a power-on reset clears (RM0481
  66.12.4), writing them through the debug access port it calls `ap0` at
  0xE0044004 and 0xE0044008 (RM0481 66.12.4 gives the debugger's view of
  DBGMCU at 0xE00E4000; the script's addresses are the ones that work,
  read back on both STM32H562 boards). So the sequence resets the core and
  halts it at its reset vector, writes both registers 0 (read back 0 on
  both STM32H562 boards), and only then resumes it -
  `cmake/end_legs.tcl`'s `brio_start_image`, which `brio flash` calls too;
- DHCSR written with its key and every control bit zero, so that a BKPT
  (every `panic()` ends in one) faults instead of halting a core nobody
  debugs.

A session that only reads (`init`, then `mdw`) re-runs the examine-end
hook and leaves DBG_STOP and DBG_STANDBY set again: a board that will
measure a Stop is flashed last, not inspected last.

## Debugging (cortex-debug + OpenOCD)

`.vscode/launch.json` has "Debug STM32H562 (OpenOCD, WeAct core board,
MiniDebug)": cortex-debug launches the H5 OpenOCD build with
`interface/cmsis-dap.cfg` and `target/st/stm32h5x.cfg`, puts
`arm-none-eabi-gdb` in front of it and hands `stm32h5/svd/STM32H562.svd`
to the Peripheral Viewer. CMake Tools' Active Folder (the project of
the workspace it configures) must be `stm32h5/`, its configure preset
the part's `-debug` one, its launch target the app;
with two probes attached, name one by adding `adapter serial <serial>`
to the entry's `openOCDPreConfigLaunchCommands`. The 48-pin board has
"Debug STM32H523CE (OpenOCD, WeAct core board, ST-LINK)", the same with
`interface/stlink.cfg` and no SVD, since none of the STM32H523 is
vendored. Both entries are configured, not run: no debug session was
opened from VS Code on these boards. From a shell, the same OpenOCD line with `gdb port` left enabled
serves `arm-none-eabi-gdb` on port 3333, which was used to read the
running clock tree (halt first: the core sleeps in WFI between events).

## Serial console

The probe's own virtual COM port is the console, bridged to USART1 on
PA9/PA10 at 115200 8N1, addressed by `/dev/serial/by-id` (the probe has
a real USB serial). Every program of the project that speaks on the
probe's UART, the suites included, runs it at 115200.

## Family coverage

The stratum is written for the whole STM32H5 family: twelve device
headers, the H503, H523, H533, H543, H553, H562, H563, H573, H5E4, H5E5,
H5F4 and H5F5, and `brio check stm32h5` compiles the family fixtures
(`test/family_stm32h5/*.cpp`, files that name every driver's types and
verbs and must compile, no hardware involved) on every one of them, and
the H562's and H563's once more for each package whose pads were read;
it also requires its negatives (`neg/*.cpp`, files that must fail to
compile) to fail. The classes, in the order of their peripheral sets, are
the H503, the H523/H533, the H543/H553, the H562/H563/H573 and the
H5E4/H5E5/H5F4/H5F5, and for the ports and the serial instances each
holds what the one before it has. What differs is read off the device
header where the header can say it (`brio/stm32h5/device_tables.hpp`,
the reserve): which GPIO ports exist (A to D and H everywhere, E to G
from the H523/H533 on, I on the last two classes), which serial
instances (USART1 to USART3 and LPUART1 everywhere, UART4, UART5 and
USART6 from the H523/H533 on, UART7 and UART8 from the H543/H553 on,
USART10, USART11, UART9 and UART12 on the last two classes). The
package is the build's: the
header serves every package of a class, so a build names its package
and the reserve states the bonded pads of the packages read, the
LQFP64 and the LQFP100 of DS14258 and the LQFP48 of DS14540; a pin on a
pad the package has not got is a compile error, and so is a 48-pin
package named for an STM32H562 or H563, which come in none
(`neg/package_48_on_h562.cpp`). The two data sheets' alternate-function
tables differ (a pad and a function the STM32H523 offers may be absent
on the STM32H562, and the reverse): each part's SPI and I2C pads are
checked against its own sheet (`neg/spi_pad_h523_cell_on_h562.cpp`,
`neg/spi_pad_h562_cell_on_h523.cpp`, `neg/i2c_pad_h523_cell_on_h562.cpp`).

The frequency ladder and the flash's wait states are the reference
manual's, one table for every class RM0481 covers (the H523/533, H543/553,
H562 and H563/573); on the H503 (RM0492) and the H5Ex/H5Fx, whose manuals
were not read, only the reset state - the HSI at 32 MHz - compiles, and
any other `Clock` is refused by name, proven by
`neg/clock_ladder_unknown.cpp`; the GPDMA's channel classes and request
map are RM0481's too, so a GPDMA channel is refused there the same way
(`neg/dma_manual_unread.cpp`), and so are the ADCs, the DAC, the SPI and
the I2C (`neg/adc_manual_unread.cpp`, `neg/dac_manual_unread.cpp`,
`neg/spi_manual_unread.cpp`, `neg/i2c_manual_unread.cpp`), and the USB
device (`neg/usb_manual_unread.cpp`; the block is absent on the
H5Ex/H5Fx). The CRS, whose tolerance limit is derived from the data
sheet's HSI48 trimming step, is known only for the STM32H562, the H563
and the H523 (DS14258 table 44 and DS14540 table 42, the same step;
`neg/crs_trim_step_unread.cpp`), and so is the USB device on the HSI48,
whose 48 MHz the CRS trims: that path is refused on the H533, the
H543/H553 and the H573 by a message of its own (`neg/usb_crs_unread.cpp`),
while the USB on a PLL from the crystal compiles on every RM0481 class
(run on the H562 and the H523, its pads read for the H562/H563 and the
H523).
The PLL windows and the kernel-clock ceilings every RM0481 class is held
to are DS14258's, the H562's and H563's, which DS14540 repeats figure for
figure for the H523; the H533's and the H543/H553's data sheets were not read
([clock.md](clock.md), "Not covered yet"). The kernel PLLs are
RM0481's too (a PLL output on the H503 or the H5Ex/H5Fx is refused,
`neg/clock_pll_on_unread_class.cpp`), and PLL3 is missing on the H543/H553
(11.4.5): a PLL3 output is refused there (`neg/clock_pll3_absent.cpp`),
and the I2C's and the USB's PLL code names the PLL2 output the field gives
in its place. The bench proves the STM32H562 in two packages and the STM32H523 in
one; for the other ten headers the sweep is the only check there is.

## What is not in this stratum, and why

The chapters ruled out:

- **TrustZone and every security feature** - GTZC, the SAU, SBS's
  security registers, the product states, the OBK area, debug
  authentication, HDP: TrustZone is disabled on these parts and no brio
  program needs it.
- **The cryptographic blocks** (HASH, PKA, CCB, AES/SAES/OTFDEC where a
  part has them).
- **Ethernet and the comparators**: absent on the STM32H562.
- **RAMCFG**: the SRAMs run at their reset configuration.

Born with their first user: SDMMC (the boards' microSD sockets), OCTOSPI
with its delay block, the FMC (an external SRAM, a NOR or an 8080-bus
display; no board here carries one) and the DCACHE with them (it caches
only the FMC and the OCTOSPI), flash programming and erasing (after the
NV stack's review), I3C, UCPD, CORDIC and FMAC, the temperature sensor
(DTS), SAI, DCMI/PSSI, CEC, and the programmable logic of the H543/H553
(RM0481 ch. 22, the same manual, the same stratum).

## The documents

One document per peripheral driver, in the shape
[../README.md](../README.md) prescribes. The line beside each names what
the document is about and the findings most worth knowing before using
the driver; the findings, with their figures and conditions, are in the
document.

| Document | Content |
|----------|---------|
| [platform.md](platform.md) | What the kernel stands on: `Stm32h5Platform<TB>`, PRIMASK the one mask on a core that has BASEPRI and does not use it, a WFI idle that takes the Sleep or the Stop armed, the vector table from the device header (16 + 131 entries on the STM32H562, 16 + 133 on the STM32H523) with the FPU enabled before a line of C++, SysTick at 1000 Hz or the tickless LPTIM timebase with `idle_until()` (through Stop too), `delay_us`, the panic record at the bottom of SRAM1; measured on both STM32H562 boards: a critical section 3 cycles, the tick's body 20, an `idle()` returned at once 56; the cooperative kernel, Tenuto, only |
| [clock.md](clock.md) | RCC, the PLLs, the regulator's scale, the flash latency and the instruction cache: `init()` from any state, every bus at the core's rate, VOS3 to 100 MHz and VOS0 above (ES0565 2.2.18, kept on the H523, whose ES0621 has no such item), VOS2 and VOS1 between them for a `FourScaleClock`; every root counted against the LSE crystal; the PLLs' other outputs named as rates (`PllOutputs`), searched at compile time and offered to seven drivers, each measured through a peripheral but PLL1's R (nothing here takes it); the tree put back after a Stop; the output right from its ready flag; a `DynamicClock` whose switch never stops PLL2 and PLL3, the pack held to that at compile time, a kernel PLL found stopped started again, each measured over the four rates of its suite; the crystal's failure followed, compiled alone |
| [port.md](port.md) | GPIO: this family's facts for version 2 of ST's block ([../st/gpio_v2.md](../st/gpio_v2.md)): the port clocks on AHB2 off at reset, analog the reset state but for the debug pads; the package a build axis, a pad the LQFP48, the LQFP64 or the LQFP100 does not bond refused at compile time; the compensation cell declined with its reason, the dead-battery pull-downs on PB13/PB14 released by every verb that configures either, and the register written by none once released (`test_stm32h5_exti` letter `t`, the register judged and its writes watched, 20 runs of 20 on the STM32H523CET6; the pads cannot be staged on the bench chips) |
| [usart.md](usart.md) | USART, UART, LPUART: ST's block, the STM32G0's register for register, its engine in the `st_usart/` IP stratum and this family's facts in `Stm32h5Usart` (twelve instances and LPUART1, a basic UART lacking only the synchronous and smartcard modes, eight-deep FIFOs everywhere, six kernel clocks per instance, the HSI's and the PLL outputs' rates the clock type's); the console measured at 115200: one interrupt per eight bytes, 20 cycles a byte in the interrupt; the GPDMA engines offered in both slots, no wake from Stop |
| [dma.md](dma.md) | GPDMA: sixteen channels, an 8- or 32-byte FIFO each, any request on any channel; a transmit block four stores, the receive ring a one-word linked list with no CPU between laps and the player (a DAC's waveform) the same item turned round, the copy in half-FIFO bursts on ports the addresses choose; measured: USART3 at 10 Mbaud under thirteen copies, every byte; copies at 1.99 bytes a cycle within one SRAM, 2.89 between two; behind a closed gate a USART holds a transmit request no channel has served and loses a served one until UE is cleared and set again, as `init()` does |
| [adc.md](adc.md) | The ADCs: two converters (three on the H543/H553) and their common block, the regular and injected groups, the oversampler, the offsets, three watchdogs, differential inputs, the dual mode, the internal sources with the factory's words, the clock's two roads; DS14258's pad map read for the H562/H563, DS14540's (the same) for the H523; a stream into a GPDMA ring at two interrupts a lap; measured with no wire, the DAC read back through PA4/PA5 within 3 LSB buffered and 5 unbuffered, every sample of a 500 ksps stream in order under fourteen copy engines, the calibration some 130 ADC cycles where the data sheet prints 1335 with no unit, the DAC's draw lowering VREF+ by 20 mV where the board feeds it through 47 Ohm |
| [dac.md](dac.md) | The DAC: two channels on PA4 and PA5 and no on-chip route on the H562/H563, the triggers, the waves, sample and hold, the user trimming, HFSEL from the clock, the double-data mode; a waveform played for ever by the GPDMA's loop engine at one interrupt a lap; ES0565 2.2.31 enforced from both sides of the kernel clock field it shares with the ADCs (HCLK or SYSCLK while a channel runs) |
| [vref.md](vref.md) | VREF+ and VREFBUF: `Ref` and `ref_mv()`; the buffer's enable and hold refused at compile time on a board that ties VREF+ to VDDA (every bench board) and on the LQFP64 and the LQFP48, its pull-down never offered; the factory trims 29/28/27 on the LQFP100, all 63 on the LQFP64 |
| [reset.md](reset.md) | The reset flags (a history, PINRSTF beside every source), the boot cause, the fault switches and the breadcrumb across a reset, a panic's reset coming from the HardFault handler; and this family's facts for the two watchdogs, whose drivers and documents are [../st/iwdg_v1.md](../st/iwdg_v1.md) (version 3) and [../st/wwdg_v1.md](../st/wwdg_v1.md) (version 2) |
| [exti.md](exti.md) | EXTI: sixteen GPIO lines with a vector each, the peripheral lines of table 157 read off each header, rising and falling pending apart, a pending bit only for an unmasked line, the event mask that ends a `WFE`, on configurable lines only; measured: 27 cycles from the store that raises a pad to the handler's first timed instruction, IMR2 out of reset 0x03DBBFFF where the manual prints 0x07DBBFFF |
| [tim.md](tim.md) | Version 2 of ST's block, whose driver and document are [../st/timer_v1.md](../st/timer_v1.md): the fourteen timers of ch. 43..47 in five kinds, the reserve keyed by chapter and refused where the manual was not read; dithering, the encoder's index, the asymmetric dead time, TISEL and the five-bit triggers; measured with no wire: the LSE through TISEL twice (+63..+69 ppm), dithering's sixteenths exact over 1600 periods, dead times of 500 and 1504 cycles exact, the index acting on encoder transitions only, a timer reading another timer's pad but never a GPIO output |
| [lptim.md](lptim.md) | The six LPTIMs and the tickless kernel timebase on LPTIM1 and the LSE: ENABLE never cleared (ES0565 2.11.1), the write handshakes (DIEROK twice as slow as the others), a DIER write clearing its flag (2.11.3, reproduced), captures of the LSE, the LSI and the HSI with no pad, a PWM exact to the count, the two counter resets kept apart; `idle_until()` in Sleep and Stop: one compare interrupt per distinct deadline, nothing early, SysTick silent, 1024 ticks a second |
| [fdcan.md](fdcan.md) | FDCAN: this family's facts for version 1 of ST's block, whose driver and document are [../st/fdcan_v1.md](../st/fdcan_v1.md): one module on the STM32H562, two on the other parts of RM0481, the kernel clock the HSE or a PLL's Q output and never the APB's, the vectors, the pads at AF9; compiled on every header, NOT RUN ON SILICON |
| [crc.md](crc.md) | The CRC unit: programmable polynomial and size, the reversals, the H543/H553's swaps refused elsewhere; a byte under REV_IN half-word or word feeds zeros (not the STM32G0's behaviour), so the narrow feeds refuse there; the byte feed's word loads aligned, so it runs under the unaligned-access trap; 1.44 cycles a byte through the word feed at 250 MHz against the 1.28 of back-to-back stores |
| [rng.md](rng.md) | The RNG of chapter 36 (refused on the H543/553, H503, H5Ex/H5Fx): the vendor's NIST configuration from the device header, 750 000 words a second (B: 4.85 million), the clock and seed errors provoked and recovered; table 360's HTCR 0x0000 for B is a seed error, B takes 0xAAC7 |
| [rtc.md](rtc.md) | RTC and TAMP: the calendar in BCD, binary and mixed modes, both alarms with sub-second masks, the wake-up timer, smooth calibration, the timestamp, 32 backup registers and 4 Kbytes of backup SRAM; measured: CALP and CALM within 0.11 ppm of 51.3.16's formula, VSWRST takes effect only with DBP set and so erases SRAM2 (ES0565 2.2.14) for 16384 cycles, which the domain reset waits out, a backup SRAM store without DBP is a bus error (the driver refuses it), BKBLOCK does not block the backup SRAM on this chip (against RM0481 52.4.10) |
| [pwr.md](pwr.md) | Power control and the sleep sites: Sleep, Stop at three regulator scales with the flash and SRAM prices, Standby, the wake-up pins, the monitors; the plain site and the RTC-backed timed site; what a Stop turns off and what comes back, oscillator by oscillator; measured: every wake latency inside DS14258 table 39, the clock back 0.2 to 1.3 ms after a wake (the crystal's start), LPTIM1 waking a Stop at SVOS4 and SVOS5 against table 108, CSION cleared by a Stop against 11.4.9 |
| [spi.md](spi.md) | SPI1..SPI6 in two classes (4..32-bit frames over 16-byte FIFOs, 4..16 over 8), the run counted by TSIZE, AFCNTR holding a disabled host's SCK, the select a GPIO; the kernel clock the HSI, a PLL output, or on SPI4..6 the CSI, the HSE or the bus clock; the host polled or on the GPDMA, the client with RDY; measured across the pair: every frame both ways in both roles, the polled loop at the wire's pace up to 32 MHz |
| [i2c.md](i2c.md) | I2C1..I2C4, the STM32G0's register file plus STOPFACLR, ADDRACLR and FMP, two NVIC lines an instance, the HSI as kernel clock or PLL3's R output (`init()` refuses the 250 MHz PCLK unless told the bus's edges: Sm, a request's default speed, does not fit the standard's worst rise), the pad map checked at compile time on the H562/H563 and the H523, each against its own data sheet, the 20 mA Fm+ drive never set on the H523's five I2C pads that are not FT_f (PB3, PB4, PB12, PD6, PD7); the host on the interrupt (one entry a byte, the first preloaded, the last read at the STOP) or on the GPDMA (one interrupt a half), the target polled with both automatic clears; measured across the pair: every byte both ways on I2C1 and I2C4 at Sm, Fm and Fm+, the engines cheaper than the pump from two bytes written (the shortest write they carry) and two read at every speed, a 10-bit header nobody answers ending at one NACK (53.4.9 says it loops), a target on the GPDMA alone under ADDRACLR, ES0565 2.14.1 not reproduced at 94 ns of setup |
| [usb.md](usb.md) | The USB full-speed block in device mode under the stack's CDC port, its 48 MHz the HSI48 trimmed by the CRS (the STM32H562/H563 and the H523) or a PLL's Q output from the crystal (compiled on every RM0481 part, run on the H562 and the H523); a bulk OUT with its number to itself double-buffered; ES0565 2.20.1's 800 ns waited on the cycle counter; measured on the two STM32H562 boards: 965..1081 KB/s in and 949..969 out, every echo byte-exact, both enumerated at once |
| [crs.md](crs.md) | The clock recovery system trimming the HSI48 to the USB host's frames, its tolerance limit 90 ticks, half DS14258's 0.250 % step plus the swing of a SYNC, DS14540's the same (refused where neither data sheet speaks); measured: every SYNC of a hundred SYNCOK, the error within -75..+91 ticks, a step of 1763..1864 ppm, under the limit again within a few SYNCs from four steps off |
| [vendor/README.md](vendor/README.md) | The reference manual, the data sheet, the errata and the core manuals by revision, the vendored cmsis-device-h5 headers and the SVD |
