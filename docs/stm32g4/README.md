# Target: STM32G4 (`stm32g4/`)

The operational page of brio's STM32G4 target, for a programmer who has
the WeAct STM32G474 core board on the desk and wants to build, flash and
debug a brio program on it, and then find the document of the
peripheral the program needs. It says what the stratum is, which part it
is proven on, how the build, the upload, the debugger and the console
work and where each has a trap, what the stratum leaves out and why, and
it ends with the map of the stratum's own documents, where the state of
the driver work is read.

A stratum is a directory of `brio/` holding one architectural layer;
`brio/stm32g4/` holds everything that includes ST's device header
`stm32g4xx.h`. The STM32G4 is ST's Cortex-M4 family with the
single-precision FPU, up to 170 MHz, and the stratum includes the
`cortexm/` core stratum unchanged
([../cortexm/README.md](../cortexm/README.md)): the NVIC with its
PRIMASK guard, the SysTick timebase, `delay_us`, the DWT cycle counter.
Its USART is version 4 of ST's block, driven by `brio/st/usart_v4.hpp`
([../st/usart_v4.md](../st/usart_v4.md)), and its SPI version 3
of ST's block, driven by `brio/st/spi_v3.hpp`
([../st/spi_v3.md](../st/spi_v3.md)); this stratum supplies the chip's
facts to both. The kernel (`kernel/`) and the services
(`util/`) run here as written. The bench part is an STM32G474CEU6 on
WeAct's 48-pin core board; the rest of the family is covered by a compile
check over every device header ST ships ("Family coverage" below). The
maintained example `blink` builds for the board. The documents of
record, by revision, are in [vendor/README.md](vendor/README.md).

## The board

| Board | Part | Clock | Console | LED |
|---|---|---|---|---|
| [WeAct STM32G4xx Core Board Long V1.0](../boards/weact-g474ce.md) | STM32G474CEU6, UFQFPN48 (42 pads) | an 8 MHz crystal on HSE, the PLL to 170 MHz in range 1 boost; a 32.768 kHz crystal on LSE | USART2 PA2/PA3 through the probe's own virtual COM port | blue, PC6, lit high |

The chip reads DBGMCU_IDCODE 0x20036469: DEV_ID 0x469 (category 3, the
G471/G473/G474/G483/G484) and REV_ID 0x2003, revision X in ES0430. It
has 512 KB of flash, in two banks of 64-bit lines as its option bytes
set (FLASH_OPTR 0xFFEFF8AA, DBANK = 1), 96 KB of SRAM and 32 KB of CCM
SRAM. Its board file, `boards/g474ce/board.hpp`, which the build puts on
every app's include path, states the clock, the LED, the key and its
pull, the crystals and the console's pads.

A board of your own that resets in a loop when powered from its Type-C
port, and runs from the probe or a bench supply, may have its CC line on
PB4 or PB6, tied to the pad's arming pad (PA10 or PA9): [port.md](port.md),
"A board powered from its Type-C port resets in a loop".

## Toolchain

The compiler is the self-built arm-none-eabi-gcc 16.2 at
`/sw/arm-none-eabi`, with this family's core flags: `-mcpu=cortex-m4
-mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard` - floats are passed in the
FPU's registers, so the crt (`src/glue/startup_stm32g474.cpp`, the code
that runs before `main()`) enables the coprocessor before the first C++
instruction. The link takes brio's runtime and libgcc and no C library
([../design/runtime.md](../design/runtime.md)).

The device headers are vendored: `third_party/cmsis-device-g4/` holds
ST's cmsis-device-g4 v1.2.6 (every G4 part) and the shared
`third_party/cmsis-core/` the CMSIS-Core headers. The device is selected
by a plain `-DSTM32G474xx` define, the package by
`-DBRIO_STM32G4_PACKAGE_PINS` (and, for 48 pins, which of the two
pinouts: `-DBRIO_STM32G4_PACKAGE_UFQFPN`), the flash size by
`-DBRIO_STM32G4_FLASH_KB`.

## Build

`stm32g4/` is its own CMake project, a sibling and peer of the other
cross projects and of `test/`; every CMake command runs from
`stm32g4/`:

```bash
(cd stm32g4 && cmake --preset stm32g474ce-release)                 # configure once, or after adding an app
(cd stm32g4 && cmake --build --preset stm32g474ce-release --target <app>)
(cd stm32g4 && cmake --build --preset stm32g474ce-release --target <app>-upload)
brio check stm32g4 [name]                                          # the family fixtures, no hardware ("Family coverage")
```

One configure targets one part. The cache variable `STM32G4_MCU` holds
the part number down to its flash size, in lower case (`stm32g474ce`),
and the part table (`cmake/stm32g4-parts.cmake`) derives from it the
device define, the crt, the board type (`g474ce`), the pin count (the
code `c`: 48) and the flash size (the code `e`: 512 KB). The pin count
does not name the package - the UFQFPN48 and the LQFP48 bond different
pads - so a 48-pin part also needs the cache variable `STM32G4_PACKAGE`
(`ufqfpn48` or `lqfp48`), which the preset sets; a configure without it
stops. The linker script is `ld/stm32g474ce.ld`. A release build is
`-Os`, the one to flash for a measurement; a debug build is `-Og -g3
-ggdb3 -fno-inline`.

Applications are discovered at every configure from
`stm32g4/src/apps/*.cpp` by the `// build:` lines in each file's header
comment. Build outputs land in `build-cmake/<preset>/` at the repository
root: `<app>.elf`, `.bin`, `.hex`, `firmware-<app>.map` and `<app>.lst`.
After each link the vector needs guard reads the image
(`cli/vector_needs.py`) and refuses one that leaves at the crt's default
handler a line a driver states: the SPI host's with DMA engines, the I2C
host's two. `bin/brio` names a board by its entry in the
bench manifest (`cli/bench/bench_boards.py` is the example a desk copies
and fills with its probes' serials), and the example names this one
`g474`: `brio flash g474 <app>` builds and flashes in one step, and `brio
run g474 z` drives a suite (`z`: every letter, each letter one test of
the suite's console menu) and judges it.

The image uses SRAM1 and SRAM2 (80 and 16 KB, contiguous) as one 96 KB
region, `.noinit` in the top 256 bytes of SRAM2 and the stack below it
(`stm32g4/ld/stm32g474ce.ld` says why: the parity of SRAM1's first 32 KB
when it is enabled, the CCM SRAM's erase on reset when its option bit
asks for it). The CCM SRAM is not used.

## Upload (OpenOCD, the WeAct MiniDebug)

Flashing goes through OpenOCD's release build at `/sw/openocd` over a
CMSIS-DAP probe, the WeAct MiniDebug
([../probes/weact-minidebug.md](../probes/weact-minidebug.md)), with
OpenOCD's own `target/stm32g4x.cfg`; an ST-LINK, a J-Link or a Black
Magic Probe is configured (`cmake/probe.cmake`), not run. `brio flash`
(`cli/bench/flash.py`), the path every image on the bench went through,
does the following; the `<app>-upload` target is configured to do the
same and was not run:

1. **Connect under reset** (`reset_config srst_only srst_nogate
   connect_assert_srst`): the probe drives NRST, so the port opens with
   no program running, whatever the last image left.
2. Program and verify, with the target script's 16 KB work area at the
   bottom of SRAM1 backed up and written back.
3. **The last reset** (`brio_start_image stm32g4`, `cmake/end_legs.tcl`):
   OpenOCD's target script sets DBG_STOP, DBG_STANDBY and DBG_SLEEP in
   DBGMCU_CR and freezes the watchdogs in DBGMCU_APB1FZR1 at every
   attach; the ending writes DBGMCU_CR to DBG_SLEEP alone and clears the
   freeze register (RM0440 47.16: reset by a power-on only), then lets
   the image run. DHCSR is cleared last, so a `BKPT` in a panic
   escalates to the HardFault handler instead of halting in silence.

The bench chip's option bytes are as WeAct ships them; the upload writes
none.

## Debug

`.vscode/launch.json` has "Debug STM32G474 (OpenOCD, WeAct core board,
MiniDebug)": cortex-debug over `/sw/openocd` with
`interface/cmsis-dap.cfg` and `target/stm32g4x.cfg`, and
`stm32g4/svd/STM32G474.svd` for the Peripheral Viewer. It is configured,
not run: no session was opened from VS Code on this board.

**Read a sleeping image halted.** While an image sleeps in its idle
WFI, a debugger's read over the system bus came back wrong on the bench
chip - flash, GPIO and RCC alike (0x00030303, then zeros, where the
halted core reads 0xFFFFDFFF for GPIOC_MODER), with DBGMCU_CR reading 7,
DBG_SLEEP set; reads of the private peripheral bus (DBGMCU_IDCODE) were
right, and every read was right under an image that polls instead of
sleeping. With the core halted every read is right. RM0440 47.16.3 says
DBG_SLEEP keeps HCLK running in Sleep, so the cause is not that bit's
documented effect; it is not explained. A tool that samples a running
image halts it for each read (`halt`, `mdw`, `resume`).

## Serial console

The probe's own virtual COM port is the console, bridged to USART2 on
PA2 (the board's TX) and PA3 (RX), AF7, at 115200 8N1, addressed by
`/dev/serial/by-id` (the probe has a real USB serial). Every program of
the project that has a console runs it at 115200.

## Family coverage

The stratum is written for the whole STM32G4 family: thirteen device
headers, the G411xB, G411xC, G414, G431, G441, G471, G473, G474, G483,
G484, G491, G4A1 and GBK1CB, and `brio check stm32g4` compiles the
family fixtures (`test/family_stm32g4/*.cpp`, files that name every
driver's types and verbs and must compile, no hardware involved) on
every one of them, and the G474's once more for each of its eight
packages (the UFQFPN48, LQFP48, LQFP64, LQFP80, WLCSP81, LQFP100 and
TFBGA100, UFBGA121, LQFP128); it also requires its negatives
(`neg/*.cpp`, files that must fail to compile, each with the message it
must fail with) to fail. What differs between the headers is read off
the header where it can say it (`brio/stm32g4/device_tables.hpp`, the
RESERVE: the one file that reads the device header's macros and states
what each part and package has, as constants the drivers ask): the GPIO
ports (A to G everywhere), the serial instances
(USART1, USART2, UART4 and LPUART1 everywhere; USART3 not on the G411
and G414; UART5 not on the G411, G431, G441 and GBK1CB; UART4 not on the
GBK1CB), the SPI instances (SPI1 and SPI2 everywhere, SPI3 not on the
G411, SPI4 on category 3 alone), the dead-battery bit (absent on the G411 and G414). The package
is the build's: the pads of the STM32G474's packages are DS12288's, and
a package named for another part is refused
(`neg/package_on_unread_header.cpp`).

The frequency ladder and the flash's wait states are RM0440's, the
manual of categories 2, 3 and 4; on the G411, G414 and GBK1CB, whose
manuals were not read, only the reset state - the HSI16 in range 1 -
compiles, and any other `Clock` is refused by name
(`neg/clock_ladder_unknown.cpp`). The HSE's range and the PLL's windows
are DS12288's, the STM32G474's data sheet; on every other part an HSE
root or the PLL is refused by name and the HSI16 runs alone, in every
range (`neg/clock_datasheet_unread.cpp`,
`neg/clock_hse_datasheet_unread.cpp`). The bench proves the STM32G474 in
the UFQFPN48; for the other twelve headers the sweep is the only check
there is.

## What is not in this stratum, and why

This stratum holds the platform, the clock, the pins and, for each
peripheral with a document below, this chip's table; every other chapter
of RM0440 is born with its first user - EXTI, the HRTIM, the op-amps,
USB, UCPD, the CORDIC and FMAC, the flash's write and erase, the
sleep modes, the tickless timebase. The order they come in is a decision
for the project's plan, not this page.

## Not covered yet

Driver gaps:

- **Every chapter without a document below**: "What is not in this
  stratum, and why" above.

Implemented but not bench-verified:

- **The SPI**: compiled on every header, run on no board
  ([spi.md](spi.md)).
- **The Quad-SPI interface**: compiled on every header that has it, run on
  no board ([quadspi.md](quadspi.md)).
- **The ADC**: compiled on every header RM0440 covers, run on no board
  ([adc.md](adc.md)).
- **The I2C**: compiled on every header, run on no board
  ([i2c.md](i2c.md)).
- **The DAC and the comparators**: compiled on every header RM0440 covers,
  run on no board ([dac.md](dac.md), [comp.md](comp.md)).
- **The DMA and its request multiplexer**: compiled on every header, run on
  no board ([dma.md](dma.md)).
- **The FDCAN**: compiled on every header, run on no board
  ([fdcan.md](fdcan.md)).
- **The timers**: compiled on every header, run on no board
  ([tim.md](tim.md)).
- **The low-power timer**: compiled on every header, run on no board
  ([lptim.md](lptim.md)).
- **The CRC unit, the random number generator, the clock recovery system and
  the voltage reference buffer**: compiled on every header, run on no board
  ([crc.md](crc.md), [rng.md](rng.md), [crs.md](crs.md), [vref.md](vref.md)).
- **The RTC, its TAMP and the backup domain**: compiled on every header, run
  on no board ([rtc.md](rtc.md)).
- **The two watchdogs**: compiled on every header, run on no board
  ([reset.md](reset.md)).
- **The `<app>-upload` target**, and the ST-LINK, J-Link and Black Magic
  Probe kinds of `cmake/probe.cmake`: configured; every image on the
  bench went through `brio flash`.
- **The VS Code debug entry**: configured; no session was opened from
  the editor.
- **Every package but the UFQFPN48, every part but the STM32G474**:
  compiled by `brio check stm32g4`, not run.

## The documents

One document per peripheral driver, in the shape
[../README.md](../README.md) prescribes. The line beside each names what
the document is about and the findings most worth knowing before using
the driver.

| Document | Content |
|----------|---------|
| [platform.md](platform.md) | What the kernel stands on: `Stm32g4Platform<TB>`, PRIMASK the one mask, a WFI idle followed by the ISB of ES0430 2.2.7, the 16 + 102-entry vector table from the device header with the FPU enabled and ES0430 2.2.6's SRAM workaround before a line of C++, SysTick at 1000 Hz, `delay_us`, the DWT's cycle counter, the panic record at the top of SRAM2; ES0430's core and system items inventoried, 2.1.3 not worked around (a decision pending); measured at 170 MHz, each against a bound derived from the release disassembly: a critical section 5 cycles, the tick's body 21, an `idle()` with SysTick pending 67, the tick it lets in included; the cooperative kernel, Tenuto, only |
| [clock.md](clock.md) | RCC, the PLL, the core voltage range, the flash latency and the fetch aids: `Clock<src, hz, regime, hse_hz>` folded at compile time, every refusal a negative (above 170/150/26 MHz, no exact PLL ratio, an HSE without a rate or out of range, an unread manual or data sheet); RM0440 7.4.4's PLLM up to 16 where 7.2.4's prose says 8; each rate's sequence from any state through the HSI16, the AHB at /2 around a switch on 7.2.7's rule (above 80 MHz) and on 6.1.5's (into boost, at any rate), the decision proven at compile time; every rung (each rate the suite sets) counted against the LSE through TIM16's capture: the crystal's within +13..+33 ppm against a bound of 61 derived from the schematic and NDK's NX3215SA page (21 ppm of it assumed: three named unknowns), the HSI16's within -43..+924 against DS12288's figures at the bench's temperature, a boost rate at 64 MHz entered and left; the fetch at 170 MHz in the dual-bank layout: 203 cycles a 256-byte pass uncached, 170 with the prefetch (the flash's limit 160), 68 from the I-cache, loads 197 against 100 from the D-cache; a `DynamicClock` over a pack of such rates, its switch each rate's own sequence, the HSI16 never turned off, the wait states never under the HSI16's, every wait bounded from the data sheet's time for its flag, `restore()` after a Stop and the crystal's failure on the NMI; its suite `test_stm32g4_clock` run on the bench: every move between six rates, the users at each, each switch's cost (50 to 171 us, nothing masked) beside its derivation, the PLL's lock, VOSF and the crystal's start timed; a real Stop and a real crystal failure not run |
| [port.md](port.md) | GPIO: this family's facts for version 2 of ST's block ([../st/gpio_v2.md](../st/gpio_v2.md)): the port clocks on AHB2 off at reset; the package a build axis, the two 48-pin pinouts told apart, a pad the named package does not bond refused at compile time; the pads that are not plain out of reset (the debug port, PB4/PB6's dead-battery pull-downs armed by PA10/PA9 and released by every verb that configures either and written by none once released, `test_stm32g4_port`'s letter `t` staging and judging both twenty runs of twenty, PB8-BOOT0, PG10-NRST, the crystals' pads, PC13 against the LSE); PC6 driven by `blink` and read back halted |
| [usart.md](usart.md) | USART, UART, LPUART: this family's facts for version 4 of ST's blocks, whose drivers and documents are [../st/usart_v4.md](../st/usart_v4.md) and [../st/lpuart_v4.md](../st/lpuart_v4.md) (USART1..3 full, UART4/5 basic, LPUART1, eight-deep FIFOs, four kernel clocks per instance in RCC_CCIPR, ES0430 2.16.x and 2.17.1); the console measured at 115200: 34 interrupts for 256 bytes, 23 cycles a byte in the interrupt, the wire never waiting; engines optional, no wake from Stop |
| [spi.md](spi.md) | SPI and I2S: this family's facts for version 3 of ST's block, whose driver and document are [../st/spi_v3.md](../st/spi_v3.md): SPI1 to SPI4 and which part has which, their clock gates, vectors and DMAMUX requests, the I2S in SPI2 and SPI3 on one shared clock selector, the pads the UFQFPN48 gives each instance, the data sheet's 75 MHz that /2 passes at 170 MHz; the host polled or on two DMA engines; compiled on every header, NOT RUN ON SILICON |
| [quadspi.md](quadspi.md) | Quad-SPI memory interface: this family's facts for version 1 of ST's block, whose driver and document are [../st/quadspi_v1.md](../st/quadspi_v1.md): which parts carry it, the window, the pads the UFQFPN48 gives it; compiled on every header that has the block, NOT RUN ON SILICON |
| [i2c.md](i2c.md) | I2C: this family's facts for version 2 of ST's block, whose driver and document are [../st/i2c_v2.md](../st/i2c_v2.md): I2C1 to I2C4 and which part has which, their clock gates, two vectors each and DMAMUX requests, the kernel clock PCLK1, SYSCLK or the HSI16, the 20 mA drive in SYSCFG; the host on its interrupt or on two DMA engines; compiled on every header, NOT RUN ON SILICON |
| [adc.md](adc.md) | The converters: this family's facts for version 3 of ST's block, whose driver and document are [../st/adc_v3.md](../st/adc_v3.md): ADC1 to ADC5 in two common blocks and which part has which, their clock gates, vectors (ADC1 and ADC2 share one) and DMAMUX requests, 0.14 to 60 MHz in range 1, one regular result waiting unread, DS12288's pad map with a channel per converter, the internal sources with the factory's words taken at 3.0 V; no amplifier output; compiled on every header RM0440 covers, NOT RUN ON SILICON |
| [dac.md](dac.md) | DAC: this family's facts for version 7 of ST's block, whose driver and document are [../st/dac_v2.md](../st/dac_v2.md): two or four converters by the part, which of them reach a pad, each one's triggers and its sawtooth's, the DMAMUX requests; compiled on every header, NOT RUN ON SILICON |
| [comp.md](comp.md) | The comparators: this family's facts for version 2 of ST's block, whose driver and document are [../st/comp_v1.md](../st/comp_v1.md): four or seven by the part, each one's pads, two DAC channels, EXTI line and seven blanking signals; compiled on every header, NOT RUN ON SILICON |
| [dma.md](dma.md) | DMA and DMAMUX: this family's facts for version 1 of ST's basic DMA and of its request multiplexer, whose drivers and documents are [../st/bdma_v1.md](../st/bdma_v1.md) and [../st/dmamux_v1.md](../st/dmamux_v1.md): six or eight channels a controller, a line a channel, the multiplexer's own clock gate; compiled on every header, NOT RUN ON SILICON |
| [tim.md](tim.md) | The timers: this family's facts for version 2 of ST's block, whose driver and document are [../st/timer_v1.md](../st/timer_v1.md): which part has TIM5 and TIM20, the three vectors TIM1 shares with TIM15, TIM16 and TIM17, what is behind the internal triggers and the input codes, the DMAMUX requests; compiled on every header, NOT RUN ON SILICON |
| [lptim.md](lptim.md) | The low-power timer: this family's facts for version 1b of ST's block, whose driver and document are [../st/lptim_v1b.md](../st/lptim_v1b.md): the one instance, its four kernel clocks, thirteen triggers, the inputs' sources in the option register, the wake line, the pads; compiled on every header, NOT RUN ON SILICON |
| [rtc.md](rtc.md) | The RTC and TAMP: the domain and this family's facts for version 3 of ST's block and its TAMP, whose drivers and document are [../st/rtc_v2.md](../st/rtc_v2.md): DBP, RTCSEL one-way, three vectors behind latched EXTI lines with one body for the timestamp and the tampers, 32 or 16 backup registers, the pads; ES0430's items on the RTC not read; compiled on every header, NOT RUN ON SILICON |
| [fdcan.md](fdcan.md) | FDCAN: this family's facts for version 1 of ST's block, whose driver and document are [../st/fdcan_v1.md](../st/fdcan_v1.md): one, two or three modules by the part, one enable, reset and kernel clock selector for all, which a reset leaves on the HSE, the vectors, the pads of the UFQFPN48; compiled on every header, NOT RUN ON SILICON |
| [crc.md](crc.md) | The CRC unit: this family's facts for version 3 of ST's block, whose driver and document are [../st/crc_v3.md](../st/crc_v3.md); compiled on every header, NOT RUN ON SILICON |
| [rng.md](rng.md) | The random number generator on the HSI48: this family's facts for version 1 of ST's block, whose driver and document are [../st/rng_v1.md](../st/rng_v1.md); compiled on every header, NOT RUN ON SILICON |
| [crs.md](crs.md) | The clock recovery system: this family's facts for version 1 of ST's block, whose driver and document are [../st/crs_v1.md](../st/crs_v1.md); compiled on every header, NOT RUN ON SILICON |
| [vref.md](vref.md) | VREF+: `Ref`, `ref_mv()` and this family's facts for version 2b of ST's reference buffer, whose driver and document are [../st/vrefbuf_v1.md](../st/vrefbuf_v1.md); compiled on every header, NOT RUN ON SILICON |
| [reset.md](reset.md) | The two watchdogs: this family's facts for version 2 of ST's IWDG and WWDG, whose drivers and documents are [../st/iwdg_v1.md](../st/iwdg_v1.md) and [../st/wwdg_v1.md](../st/wwdg_v1.md); no driver of the reset flags, of the faults or of a reporter; compiled on every header, NOT RUN ON SILICON |
| [vendor/README.md](vendor/README.md) | The reference manual, the data sheet, the errata and the core manuals by revision, the vendored cmsis-device-g4 headers and the SVD |
