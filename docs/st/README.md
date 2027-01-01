# ST's peripherals by version (`brio/st/`)

This page is for whoever adds, changes or tests a driver of an ST
peripheral, and for a programmer who wants to know why the STM32G0's SPI
and the STM32G4's are one driver. A program never names anything of this
directory: it includes its own family's header and writes the names that
header gives.

```cpp
#include "stm32g4/spi.hpp"   // on an STM32G0 "stm32g0/spi.hpp", and the pads' own function numbers

constexpr brio::SpiPins pins{.sck = {'B', 3, brio::PinFunction::af5},   // SPI1, DS12288 table 13
                             .miso = {'B', 4, brio::PinFunction::af5},
                             .mosi = {'B', 5, brio::PinFunction::af5},
                             .nss = {}};
using Bus = brio::SpiHost<1, pins>;
```

## What a version is

ST does not design an SPI for each chip. It designs an SPI, improves it a
few times in twenty years, and puts the design of the day in each new
family. Two families of the same age carry the same block: the same
registers at the same offsets, the same bits, the same chapter in the
manual, word for word. A **version** is one such design. What a family
adds is around it: at which address an instance sits, which bit opens its
clock, which interrupt line and which DMA request are its own, which pads
it reaches.

So a driver here belongs to a version and not to a chip, and everything
around the block is a **table** each family writes, a few dozen lines of
facts. A driver written once is also tested once, against the
description of its block, instead of once for each chip.

ST prints no version number for most of its blocks. The names here are
those of the open `stm32-data` project, which sorts every STM32 the same
way, so that a reader can look the same block up there; a suffix it adds
(`spi_v3_i2s`) is left out where no two versions need it. Only the names
come from it: brio's descriptions are written from the reference manuals.

## The versions

Which version of each block the four families carry, for the blocks brio
drives on at least one of them. In bold, the versions with a driver in
this directory. The others are driven from the family's own directory,
where the family has a driver for them (its `README.md` says).

| Peripheral | STM32F4 | STM32G0 | STM32G4 | STM32H5 |
|---|---|---|---|---|
| ADC | **[v1](adc_v1.md)** | **[v2](adc_v2.md)** | **[v3](adc_v3.md)** | **[v3](adc_v3.md)** |
| CAN | **[bxCAN](bxcan.md)** | **[FDCAN v1](fdcan_v1.md)** | **[FDCAN v1](fdcan_v1.md)** | **[FDCAN v1](fdcan_v1.md)** |
| comparator | - | **[v1](comp_v1.md)** | **[v2](comp_v1.md)** | - |
| CRC | **[v1](crc_v1.md)** | **[v3](crc_v3.md)** | **[v3](crc_v3.md)** | **[v3](crc_v3.md)** |
| CRS | - | **[v1](crs_v1.md)** | **[v1](crs_v1.md)** | **[v1](crs_v1.md)** |
| DAC | **[v2](dac_v2.md)** | **[v4](dac_v2.md)** | **[v7](dac_v2.md)** | **[v6](dac_v2.md)** |
| DMA | **[v2](dma_v2.md)** | **[BDMA v1](bdma_v1.md)**, **[DMAMUX v1](dmamux_v1.md)** | **[BDMA v1](bdma_v1.md)**, **[DMAMUX v1](dmamux_v1.md)** | **[GPDMA v1](gpdma_v1.md)** |
| DMA2D | **[v1](dma2d_v1.md)** | - | - | - |
| DSI Host | **[v1](dsi_v1.md)** | - | - | - |
| FMC | **[v1, v2](fmc_v1.md)** | - | - | - |
| GPIO | **[v2](gpio_v2.md)** | **[v2](gpio_v2.md)** | **[v2](gpio_v2.md)** | **[v2](gpio_v2.md)** |
| I2C | **[v1](i2c_v1.md)**; the FMPI2C is **[v2](i2c_v2.md)** | **[v2](i2c_v2.md)** | **[v2](i2c_v2.md)** | **[v3](i2c_v2.md)** |
| IWDG | **[v1](iwdg_v1.md)** | **[v2](iwdg_v1.md)** | **[v2](iwdg_v1.md)** | **[v3](iwdg_v1.md)** |
| LPTIM | - | **[v1b](lptim_v1b.md)** | **[v1b_g4](lptim_v1b.md)** | **[v2a](lptim_v2a.md)** |
| LPUART | - | **[v4](lpuart_v4.md)** | **[v4](lpuart_v4.md)** | **[v4](lpuart_v4.md)** |
| LTDC | **[v1](ltdc_v1.md)** | - | - | - |
| QUADSPI | **[v1](quadspi_v1.md)** | - | **[v1](quadspi_v1.md)** | - |
| RNG | **[v1](rng_v1.md)** | **[v1](rng_v1.md)**, on the G041, G061, G081 and G0C1 | **[v1](rng_v1.md)** | **[v3](rng_v3.md)** |
| RTC | **[v2](rtc_v2.md)** | **[v3_g0](rtc_v2.md)** | **[v3_g0](rtc_v2.md)** | **[v3_h5](rtc_v2.md)** |
| SPI / I2S | **[v2](spi_v2.md)** | **[v3](spi_v3.md)** | **[v3](spi_v3.md)** | **[v5](spi_v5.md)** |
| TAMP | in the RTC | **[g0](rtc_v2.md)** | **[g4](rtc_v2.md)** | **[h5](rtc_v2.md)** |
| timers | **[v1](timer_v1.md)** | **[v3](timer_v1.md)** | **[v2](timer_v1.md)** | **[v2](timer_v1.md)** |
| USART | **[v2](usart_v2.md)** | **[v4](usart_v4.md)** | **[v4](usart_v4.md)** | **[v4](usart_v4.md)** |
| USB | **[OTG v1](otg_v1.md)** | **[v4](usb_v4.md)** | v3 | **[v4](usb_v4.md)** |
| VREFBUF | - | **[v1](vrefbuf_v1.md)** | **[v2b](vrefbuf_v1.md)** | **[v2a2](vrefbuf_v1.md)** |
| WWDG | **[v1](wwdg_v1.md)** | **[v2](wwdg_v1.md)** | **[v2](wwdg_v1.md)** | **[v2](wwdg_v1.md)** |

The STM32F427/F437 and STM32F429/F439 carry version 1 of the FMC, the
STM32F446 and the STM32F469/F479 version 2.

Where a version only adds to the one before it - a register, a field, an
interrupt, nothing moved and nothing changed in meaning - the two are one
line, and a line has ONE driver, named for the oldest version it drives:
`iwdg_v1.hpp` is the driver of the IWDG v1, v2 and v3. Each version keeps
a description of its own, the chip's table says which version it carries,
and what a version does not have is refused at compile time.

WCH's CH32 carry some of these blocks too, and the same drivers serve them
over tables in `brio/ch32v00x/`, `brio/ch32vx03/` and `brio/ch32x035/`:

| Block | Which CH32 | What WCH's build does differently |
|---|---|---|
| BDMA v1 | all | [bdma_v1.md](bdma_v1.md), "On a CH32" |
| CRC v1 | CH32V203, CH32V303 | [crc_v1.md](crc_v1.md) |
| IWDG v1 | all | [iwdg_v1.md](iwdg_v1.md) |
| RNG v1 | CH32V303RC, CH32V303VC | [rng_v1.md](rng_v1.md) |
| timer v1 | all, but for TIM3 of the CH32V006 and of the CH32X035 | [timer_v1.md](timer_v1.md), "On a CH32" |
| WWDG v1 | all | [wwdg_v1.md](wwdg_v1.md) |

The versions that WCH's parts alone carry have their own drivers and their own
table: [../wch/README.md](../wch/README.md). The I2C is among them, although its
registers are those of ST's v1: behind a DMA channel and behind a repeated START
its BTF behaves otherwise ([../wch/i2c_v1.md](../wch/i2c_v1.md)).

RCC, PWR, FLASH, SYSCFG, DBGMCU and EXTI are not in the table: they
describe the chip itself, hardly two families have them alike, and each
family drives its own.

## The parts of a version

For the version `<name>`, `spi_v3` for example:

| Part | File | What it holds |
|---|---|---|
| the description | `brio/st/regs/<name>.hpp` | every register and field, its reset value, what software may do to it and when, written from the manual in the words of `util/register.hpp` |
| the driver | `brio/st/<name>.hpp` | the resource, the tasks above it, and the concept that says what it asks of a chip |
| a chip's table | `brio/<family>/<peripheral>.hpp`, over `brio/<family>/chip.hpp` | the instances and what is around them, and the names a program uses |
| the model | `brio/host/sim_<name>.hpp` | the block made of RAM, written from the manual, that a PC runs the driver against |
| the suite | `test/st/<name>_suite.hpp`, over `test/st/suite_tools.hpp` | one set of tests for every chip and for the model |
| the desk | `test/test_st_<name>/main.cpp` and `<family>/src/apps/test_st_<name>.cpp`, over `test/st/desk_<family>.hpp` | what the suite runs on: the model on a PC, or a board with its clock, its console, the block's pads and its vectors |
| the wires | `test/st/nets_<family>.hpp`, over `test/st/harness.hpp` | which pads of each STM32 board are on which of the ten nets, which are kept free, and which the board has taken; the desk of an STM32 names a net and not a pad |
| the page | `docs/st/<name>.md` | how it is used, what the silicon does, what it costs, what is missing |

The chip's table has two layers. `brio/<family>/chip.hpp` is the same for
every peripheral of the family: the word a register is reached through,
the interrupt controller, the pads, the DMA's words. The concept `StChip`
in `brio/st/chip.hpp` lists its members and why a driver needs each. The
second layer is one peripheral's: a type that derives from the first and
adds, for each instance, the address, the clock gate, the reset, the
interrupt line and the DMA requests. A family's special case stays in its
table: the STM32G0B1's SPI2 and SPI3 share an interrupt line and the
STM32G4's do not, and the driver does not know.

The GPIO's table stands apart, in the family's `pin.hpp`, with a small
concept of its own (`GpioV2Chip`): the chip's table takes the pads' types
from there, so the pads cannot ask anything of it.

A file of `brio/st/` includes `kernel/`, `util/` and `brio/st/`, and never
a family's header. The model proves it: the same driver compiles for a
PC, where there is no family.

## How a version is tested

A test asks whether the driver does what the block's description says. It
does not ask which processor runs it. Four things follow, each run once
for the version and not once for each chip.

**The description against ST's own files.** `ctest -R st_registers`
compares every description, field by field, with the device header of
every part of the families that carry the version and with their SVD
files: name, position, width, access, reset value. ST's files have
mistakes of their own, so a difference is allowed when the version's own
file, `test/st_registers/versions/<name>.py`, lists it with the manual's
section that settles it; any other difference fails, and so does a listed
one that is no longer there. `ctest -R wch_registers` does the same with WCH's
device headers for the versions the CH32 carry. Those headers may be used with
WCH's chips only and are not in the tree: `BRIO_WCH_HEADERS` names the
directory that holds them, and without it the test is skipped.

**The driver on the model.** `ctest -R test_st_` runs the suite on a PC.
The model (`brio/host/sim_bus.hpp` is where to start reading) has a bus
that counts time in the block's clock, an interrupt controller, pads
joined by jumpers and DMA channels. It is stricter than the silicon: it
reports as a breach whatever the manual forbids and a chip forgives, a
data register written when the flag says it is full, a field changed
under its enable bit. The suite runs at several core speeds, from a core
that reads a register in a cycle to one that takes two hundred. A driver
that is right at one speed only fails there.

**The letters of the harness.** A suite may have letters for the harness's
partner ([../boards/harness.md](../boards/harness.md)), an RP2350B at the other
end of the wires, asked through `test/st/partner_link.hpp`. Where nobody
answers they skip; where the partner answers `@no` to the first question they
fail.

**The suite on silicon.** The same letters, the same text, on one chip
that carries the block: the app `test_st_<name>` of the family's project,
which holds nothing but the desk. A chip answers what a model cannot:
whether the manual tells the truth.

**The chip's table.** `brio check <family>` compiles the driver over the
table for every part of the family, and refuses what the part has not
got. The addresses, the gates and the interrupt lines come from the
device header by name; the pads, their function numbers and the DMA
requests are copied from the data sheet, and are the lines to read twice.

**The table's pads and requests against ST's data.** `ctest -R st_tables`
holds those copied lines against a digest of what ST publishes, kept in
`third_party/st-pin-data/`: the pads and function numbers of STM32CubeMX and
the request numbers of ST's HAL headers. The STM32F4's requests are in
neither, so `test/st_tables/stm32f4_requests.txt` copies them from the
reference manuals. The tables are compiled for every device header and every
package and read out of the object file, so the test needs the ARM compiler
and is skipped without it. A cell brio has and ST has not fails, and so does
one brio leaves out, unless `test/st_tables/known.py` lists it with its
reason. It does not prove:

- a data sheet newer than the data;
- a table brio has not read for a part: the test counts those and does not
  judge them;
- which input code of a comparator, or which internal connection, goes with
  a pad, and the pad's electrical kind;
- a function number that a program writes itself.

A verdict is on bytes, bits, order, flags, and on times counted in the
block's own clock. What an operation costs the core is measured and
printed, and it fails nothing.

### What a change asks for

| What changed | What is run again |
|---|---|
| the driver, the description, the model or the suite of a version | that version: on the PC, and once on one chip that carries it |
| a chip's table | that table: `brio check` of its family, and `ctest -R st_tables`. The suite runs on that chip the next time its board is connected; no board is fetched for it |
| anything else: another driver, a program, the place the linker gave the code | nothing |

An image whose bytes moved is not a reason to run anything. Relocating
code is the linker's work: a driver tested once is good in every program
it is put in.

One board at a time is enough. A suite's link has two instances of the
same chip at its two ends, joined by short jumpers, so no suite asks for a
second board, and a board is connected for the versions that no other
board has proven yet.

## The wires of a board

Every suite that needs a wire on an STM32 board finds it among ten nets with the
same names on every board, those of the harness
([../boards/harness.md](../boards/harness.md), "The ten nets"). Which pads a net
joins is the board's table, `test/st/nets_<family>.hpp`; the compiler refuses a
table in which two lines of one suite are one wire, or a net is on a pad the
table says the board uses itself. Where a suite cannot do with the nets, the
table names a jumper for that suite alone.

**Run `test_st_harness` first.** It walks every wire from each of its pads and
names, by the board's pads, a jumper that is missing, two wires that touch and a
pad that something holds. No other suite is worth running before it passes.

A chain of pads is one wire: n pads, n - 1 jumpers. A dash is a net the board has
no use for.

| Net | STM32H562 | STM32H523CE | STM32G0B1 | STM32G071RB | STM32G474CE | STM32F446RE | STM32F411CE | STM32F469 |
|---|---|---|---|---|---|---|---|---|
| `sck` | PB3-PB13 | PB3-PB13 | PB3-PB13 | PB3-PB13 | PC10-PB13 | PB3-PB13 | PB3-PB13 | - |
| `miso` | PB4-PB14 | PB4-PB14 | PB4-PB14-PC7 | PB4-PB14 | PC11-PA10 | PB4-PB14 | PB4-PB14-PA5 | - |
| `mosi` | PB5-PB15 | PB5-PB15 | PB5-PB15 | PB5-PB15 | PB5-PB15-PA1 | PB5-PB15 | PB5-PB15-PA8-PA1 | - |
| `nss` | PA15-PB12 | PA15-PB12 | PA4-PB12-PA1 | PA4-PB12-PA1 | PA4-PB12 | PA15-PB9 | PA4-PB12 | - |
| `rdy` | PA8-PC0 | - | - | - | - | - | - | - |
| `scl` | PB6-PB10 | PB6-PB10 | PB8-PA9 | PB8-PB10 | PA15-PC4 | PB6-PB10-PC6 | PB6-PB10 | PB8-PA8 |
| `sda` | PB7-PB12 | PB7-PB12 | PB9-PA10 | PB9-PB11 | PB9-PA8 | PB7-PC12-PC7 | PB7-PB9 | PB9-PC9 |
| `tx_rx` | PA2-PC7 | - | PB10-PB7-PA7-PA8 | - | PB10-PB7-PB4-PA0 | PA9-PC11 | PA2 | - |
| `rx_tx` | PA3-PC6 | - | PB11-PB6 | - | PB11-PB6 | PA10-PC10 | PA3 | - |
| `cts_rts` | PA0-PA1 | - | PA6-PD2-PA0 | - | PB13-PB14 | PA11-PA12 | PB1-PA7-PA6-PA15 | - |
| beside them | - | - | - | - | PA6-PA5, the timers | PA4-PC0, the ADC | - | - |
| jumpers in place | 10 | 6 | 14 | 7 | 13 | 12 | 12 | 2 |

Some rows share a pad and are one wire: `nss` and `sda` on the STM32H562 and the
STM32H523CE, by PB12, and `sck` and `cts_rts` on the STM32G474CE, by PB13.

These jumpers are for one suite alone. They join two nets, or take a pad the
board uses itself, so they go in for that suite and come out after it:

| Board | Suite | Jumpers |
|---|---|---|
| STM32G474CE | the ADC; last in a session | PA4-PA0, PA5-PA1 |
| STM32G474CE | the comparator's letter `w`; last in a session | PA4-PA1 |
| STM32F411CE | the USART, with the USB cable out | PA2-PA12, PA3-PA11, PA0-PA1 |
| STM32F411CE, STM32F446RE | the SMBus alert of the I2C's letter `n` | PB5-PB12 |
| STM32F446RE | the two nodes of the bxCAN | PB8-PB9-PB12-PB13 |
| STM32F429I-DISC1 | the I2C | PB8-PB10, PB9-PB11 |
| STM32F429I-DISC1 | the USART | PD5-PG9, PD6-PG14, PD3-PD4 |

On the STM32F429I-DISC1 none of the ten nets stands.

## What has run on a chip

A suite that has passed on one chip that carries the version is not run again for
another chip: the table of that chip is checked on a PC.

| Version | Passed on | Left out there |
|---|---|---|
| ADC v3 | STM32H562RG | - |
| CRC v3 | STM32H562RG | the swaps, which the part has not |
| CRS v1 | STM32H562RG | - |
| DAC v6 | STM32H562RG | the sawtooth, which is version 7's |
| FDCAN v1 | STM32H562RG, in loop-back | a second node |
| GPIO v2 | STM32H562RG | - |
| GPDMA v1 | STM32H562RG | - |
| I2C v3 | STM32H562RG, I2C1 with I2C2 at 100 kHz | the faster speeds, the SMBus alert line, a second chip |
| IWDG v3 | STM32H562RG | - |
| LPTIM v2a | STM32H562RG | - |
| RNG v3 | STM32H562RG | a fault of the noise source |
| RTC v3, TAMP of the STM32H5 | STM32H562RG | the tamper inputs |
| SPI v5 | STM32H562RG, SPI1 and SPI6 the host, SPI2 the client | the smaller class at both ends |
| timers v2 | STM32H562RG | two timers on one interrupt line, which the part has not |
| USART v4 | STM32H562RG, USART2 with USART6 | the low-power UART |
| USB v4 | STM32H562RG, its 48 MHz from the HSI48, PLL1 and PLL3 | the host's suspend |
| VREFBUF v2a2 | STM32H562RG | the buffer on: the board ties VREF+ |
| WWDG v2 | STM32H562RG | - |

## Adding a chip to a version

1. Compare the family's registers with the description: add the family to
   the version's file in `test/st_registers/versions/` and run
   `ctest -R st_registers`. If the registers differ in more than names,
   it is another version.
2. Read the block's chapter in the family's manual beside the one the
   description was written from. Same text, same block; what differs is
   the table of instances.
3. Write the table, `brio/<family>/<peripheral>.hpp`, from the family's
   manual, data sheet and device headers. `brio/stm32g4/spi.hpp` is the
   model to copy.
4. Compile it for every part: a unit in `test/family_<family>/`, and one
   in its `neg/` for each thing that must be refused.
5. Write the desk of the suite, `<family>/src/apps/test_st_<name>.cpp`,
   over `test/st/desk_<family>.hpp`. It runs when the chip's board is next
   connected.

## Adding a version

The order is the order of the table of parts. The description first,
compared with ST's files before any line of driver uses it. Then the
driver, over a table and not over a chip. Then the model, from the manual
and not from the driver, or it would agree with the driver's mistakes.
Then the suite; and it is not finished until it has been seen to fail, by
changing the driver on purpose in the places a person gets wrong.

## Not covered yet

- **Most versions of this directory have not run on silicon in this form**: their
  suites pass on the models. Those whose suite has also passed on a chip are the
  table of "What has run on a chip".
- The model of a DMA channel the other suites use (`brio/host/sim_dma.hpp`)
  is a generic one: it proves that a driver asks its engines the right
  thing, not that a family's DMA driver does it. The basic DMA and the
  GPDMA have models of their own (`brio/host/sim_bdma_v1.hpp`,
  `brio/host/sim_gpdma_v1.hpp`): `test_st_bdma_v1`, `test_wch_dma_one` and
  `test_wch_dma_two` run on the first, `test_st_gpdma_v1` on the second.
