# Target: STM32H5 (`stm32h5/`)

The operational page of brio's STM32H5 target, for a programmer who has
one of the two WeAct STM32H5 core boards on the desk and wants to build,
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
stratum includes the `cortexm/` core stratum unchanged for what is
ARM's ([../cortexm/README.md](../cortexm/README.md)): the NVIC with its
PRIMASK guard, the SysTick timebase, `delay_us`, the DWT cycle counter.
Its USART is the STM32G0's, register for register, so the engine lives
in the `st_usart/` IP stratum the two families share
([../st_usart/README.md](../st_usart/README.md)) and this stratum
supplies the chip's facts. The kernel (`kernel/`) and the services
(`util/`) run here as written. The bench parts are an STM32H562RGT6 and
an STM32H562VGT6, the same die in two packages, on WeAct's 64-pin and
100-pin core boards; the rest of the family is covered by a compile
check over every device header ST ships ("Family coverage" below). The
maintained example `blink` builds for both boards.

**TrustZone is off on these parts, and the stratum is written for that.**
The option bytes of both bench chips read TZEN = 0xC3 (TrustZone
disabled) and the product state Open; the core runs in the Non-secure
state (DSCSR.CDS reads 0), boots from 0x0800_0000 (RM0481 table 25),
and every image is built for the Non-secure peripheral aliases the
device header selects by default, with no `-mcmse`. The documents of
record (the reference manual, the data sheet, the errata, the core's
manuals, by revision) are in [vendor/README.md](vendor/README.md).

## The boards

Two boards, one die, two packages; the part selects the board in the
build (below), and each board has a page of its own with its circuits
and its probe.

| Board | Part | Clock | Console | LED |
|---|---|---|---|---|
| [WeAct STM32H5 64-pin core board V1.1](../boards/weact-h562rg.md) | STM32H562RGT6, LQFP64 (49 pads) | an 8 MHz crystal on HSE, PLL1 to 250 MHz; a 32.768 kHz crystal on LSE | USART1 PA9/PA10 through the probe's own virtual COM port | blue, PB2, lit high |
| [WeAct STM32H5 100-pin core board V1.1](../boards/weact-h562vg.md) | STM32H562VGT6, LQFP100 (80 pads) | the same | the same | the same |

Both chips read DBGMCU_IDCODE 0x10076484: DEV_ID 0x484 (the
STM32H562/H563/H573 class) and REV_ID 0x1007, silicon revision X in
ES0565's table 2. Both have 1 MB of flash in two 512 KB banks and 640 KB
of SRAM, and both boards have their board file
(`boards/h562rg/board.hpp`, `boards/h562vg/board.hpp`), which the build
puts on every app's include path: the clock, the LED, the key and its
pull, the crystals and the console's pads come from it.

## Toolchain

The compiler is the self-built arm-none-eabi-gcc 16.2 at
`/sw/arm-none-eabi`, with this family's core flags: `-mcpu=cortex-m33
-mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard` - the H5's FPU is single
precision (PM0264 4.6), and the hard-float ABI is used, not carried: the
crt enables the coprocessor before the first C++ instruction. The link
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
(cd stm32h5 && cmake --build --preset stm32h562rg-release --target <app>)
(cd stm32h5 && cmake --build --preset stm32h562rg-release --target <app>-upload)
brio check stm32h5 [name]                                     # family smoke, no hardware
```

One configure targets one part. The cache variable `STM32H5_MCU` holds
the full part number, and the part table (`cmake/stm32h5-parts.cmake`)
derives from it the device define, the crt `src/glue/startup_<header>.cpp`
(the vector table's names and length follow the header's IRQn list: 16
core entries and 131 lines on the STM32H562), the board type (the part's
last six characters: `h562rg`, `h562vg`) and the package (the part
number's pin-count letter: R the LQFP64, V the LQFP100); the linker
script is `ld/<part>.ld`. The two parts have presets, a release and a
debug one each. A release build is `-Os`, the one to flash for a
measurement; a debug build is `-Og -g3 -ggdb3 -fno-inline`.

Applications are discovered at every configure from
`stm32h5/src/apps/*.cpp`, plus `experiments/*/stm32h5/*.cpp`, by the
`// build:` lines in each file's header comment; an app with no `boards`
line builds for both boards. Build outputs land in
`build-cmake/<preset>/` at the repository root: `<app>.elf`, `.bin`,
`.hex`, `firmware-<app>.map` and `<app>.lst`. The project's app roster,
`build-cmake/apps_stm32h5.json`, is what `bin/brio` reads: `brio flash
h562r console` builds and flashes in one step, and `brio run h562r z`
runs a suite's whole set and judges it
([../boards/README.md](../boards/README.md)).

The image uses the three SRAMs (256, 64 and 320 KB, contiguous) as one
640 KB region, `.noinit` placed first, at the bottom of SRAM1, where no
tamper event and no backup-domain reset clears it (ES0565 2.2.14 erases
SRAM2 on the latter) and where the bench chips' option bytes keep it
across a system reset; `stm32h5/ld/stm32h562rg.ld` says why the three
need not be split.

## Upload (OpenOCD, the WeAct MiniDebug)

Flashing goes through OpenOCD over a CMSIS-DAP probe, the WeAct
MiniDebug ([../probes/weact-minidebug.md](../probes/weact-minidebug.md)),
with ST's target script `target/st/stm32h5x.cfg`. **Only one OpenOCD on
this machine knows the STM32H5's flash**: a build of its own at
`/sw/openocd-h5-0967bbd-nocache/bin/openocd` (the project's
`STM32H5_OPENOCD` cache variable and the boards' manifest entries name
it), carrying ST's support for the family and one change: the debug
port's memory accesses are non-cacheable. With the chip's instruction
cache on (every brio image turns it on), a cacheable debug read of the
flash's read-only area fails - measured: a read of 0x08FFF80C carrying
HPROT[3] fails with the cache on and succeeds with it off - and the
flash driver's size probe reads exactly there, so an unpatched build
mistakes the flash size and places bank 2 wrongly.

The sequence, the same in `brio flash` (cli/bench/flash.py) and in an
`<app>-upload` target:

- **connect under reset** (`reset_config srst_only srst_nogate
  connect_assert_srst`): NRST is wired on both boards, so the debug port
  is opened with the core held in reset, whatever the last image did;
- `program <app>.elf verify` (36 KB in 1.4 s);
- **the debug-in-low-power bits taken back down**: the target script's
  examine-end hook sets DBGMCU_CR's DBG_STOP and DBG_STANDBY and the
  IWDG and WWDG freeze bits of DBGMCU_APB1LFZR, through the access port
  it calls `ap0` at 0xE0044004 and 0xE0044008 - registers only a
  power-on resets (RM0481 66.12.4) - and it runs again after every reset
  OpenOCD issues; so the core is reset and halted at its reset vector,
  both registers written 0 (read back 0 on both boards), and only then
  resumed;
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
to the Peripheral Viewer. The Active Folder must be `stm32h5/`, the
configure preset the part's `-debug` one, the launch target the app;
with two probes attached, name one with `adapter serial`. This entry is
configured, not run: no debug session was opened from VS Code on these
boards. From a shell, the same OpenOCD line with `gdb port` left enabled
serves `arm-none-eabi-gdb` on port 3333, which was used to read the
running clock tree (halt first: the core sleeps in WFI between events).

## Serial console

The probe's own virtual COM port is the console, bridged to USART1 on
PA9/PA10 at 115200 8N1, addressed by `/dev/serial/by-id` (the probe has
a real USB serial). The console app, the suites and `family_probe` run
it at 115200.

## Family coverage

The stratum is written for the whole STM32H5 family: twelve device
headers, the H503, H523, H533, H543, H553, H562, H563, H573, H5E4, H5E5,
H5F4 and H5F5, and `brio check stm32h5` compiles the smoke TUs on every
one of them, and the H562's and H563's once more for each package whose
pads were read. What differs is read off the device header where the
header can say it (`brio/stm32h5/device_tables.hpp`, the reserve): which
GPIO ports exist (A to D and H everywhere, E to G from the H523 class, I
on the H56x/H57x and the H5Ex/H5Fx), which serial instances (USART1 to
USART3 and LPUART1 everywhere, UART4, UART5 and USART6 from the H523
class, UART7 and UART8 from the H543 class, USART10, USART11, UART9 and
UART12 on the H56x/H57x and above). The package is the build's: the
header serves every package of a class, so a build names its package
and the reserve states the bonded pads of the two packages read, the
LQFP64 and the LQFP100 of DS14258; a pin on a pad the package has not
got is a compile error.

The frequency ladder and the flash's wait states are the reference
manual's, one table for every class RM0481 covers (the H523/533,
H543/553, H562 and H563/573); on the H503 (RM0492) and the H5Ex/H5Fx,
whose manuals were not read, only the reset state - the HSI at 32 MHz -
compiles, and any other `Clock` is refused by name, proven by
`neg/clock_ladder_unknown.cpp`. The bench proves the STM32H562 in two
packages; for the other eleven headers the sweep is the only check
there is.

## What is not in this stratum, and why

The chapters ruled out:

- **TrustZone and every security feature** - GTZC, the SAU, SBS's
  security registers, the product states, the OBK area, debug
  authentication, HDP: TrustZone is disabled on these parts and no brio
  program needs it.
- **The cryptographic blocks** (HASH, PKA, CCB, AES/SAES/OTFDEC where a
  part has them).
- **Ethernet and the comparators**: absent on the STM32H562.
- **FMC and the DCACHE**: no SDRAM on these packages, and the DCACHE
  serves only the FMC and the OCTOSPI.
- **RAMCFG**: the SRAMs run at their reset configuration.
- **FDCAN**: CAN waits for a catch-up across every family.

Born with their first user: SDMMC (the boards' microSD sockets), OCTOSPI
with its delay block, flash programming and erasing (after the NV
stack's review), I3C, UCPD, CORDIC and FMAC, the temperature sensor
(DTS), SAI, DCMI/PSSI, CEC, and the programmable logic of the H543/H553
(RM0481 ch. 22, the same manual, the same stratum).

The next chapters, in order: EXTI, the timers, LPTIM, RTC/TAMP, the
watchdogs, CRC, RNG and the power modes; then the GPDMA, SPI and I2C
(not the STM32G0's: the H5's I2C_CR1 adds ADDRACLR, STOPFACLR and FMP),
the ADC, the DAC, VREFBUF and the USB device.

## The documents

One document per peripheral driver, in the shape
[../README.md](../README.md) prescribes. The line beside each names what
the document is about and the findings most worth knowing before using
the driver; the findings, with their figures and conditions, are in the
document.

| Document | Content |
|----------|---------|
| [platform.md](platform.md) | What the kernel stands on: `Stm32h5Platform<TB>`, PRIMASK the one mask on a core that has BASEPRI and does not use it, WFI idle in Sleep, the 16 + 131-entry vector table from the device header with the FPU enabled before a line of C++, SysTick at 1000 Hz, `delay_us`, the panic record at the bottom of SRAM1; measured on both boards: a critical section 3 cycles, the tick's body 20, an `idle()` returned at once 56; Tenuto only |
| [clock.md](clock.md) | RCC, the regulator's scale, the flash latency and the instruction cache: every bus at the core's rate, `init()` from any state through a park on the HSI, VOS3 to 100 MHz and VOS0 above (ES0565 2.2.18 taken on every revision, the change run from SRAM, 35 us masked), PLL1's ratio searched at compile time, the reset state measured at 32 MHz (not 7.3.4's 64); every root counted against the LSE crystal on both boards (the crystal roots +60..+66 ppm, the HSI within 0.3 %); the cache, after an MPU region without which a cached read of the unique ID bus-faults, runs a loop 1.6 times faster than the prefetched flash at 250 MHz |
| [port.md](port.md) | GPIO: the STM32G0's block (BSRR/BRR), the port clocks on AHB2 off at reset, analog the reset state but for the debug pads; the package a build axis, a pad the LQFP64 or the LQFP100 does not bond refused at compile time; the compensation cell declined with its reason, the dead-battery pull-downs on PB13/PB14 released by one verb |
| [usart.md](usart.md) | USART, UART, LPUART: ST's block, the STM32G0's register for register, its engine in the `st_usart/` IP stratum and this family's facts in `Stm32h5Usart` (twelve instances and LPUART1, a basic UART lacking only the synchronous and smartcard modes, eight-deep FIFOs everywhere, six kernel clocks per instance, PLL2/PLL3 refused); the console measured at 115200: one interrupt per eight bytes, 20 cycles a byte in the interrupt; no DMA and no wake from Stop yet |
| [vendor/README.md](vendor/README.md) | The reference manual, the data sheet, the errata and the core manuals by revision, the vendored cmsis-device-h5 headers and the SVD |
