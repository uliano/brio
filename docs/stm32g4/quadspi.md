# Quad-SPI memory interface (STM32G4)

The STM32G4's Quad-SPI interface is version 1 of ST's block, and its driver
and its document are the version's: **read
[../st/quadspi_v1.md](../st/quadspi_v1.md) first**, for what the silicon
does, the types and verbs, the examples and the errata. This page holds
what the STM32G4 decides around the block.

A program includes `stm32g4/quadspi.hpp` and writes `Quadspi`.

## Documents of record

RM0440 Rev 9 chapter 20, and the memory map for the window. The STM32G4's
errata sheet, ES0430, was not read for this block: the measures the driver
takes are those the STM32F4's two sheets ask for, taken on every chip.

Code: `stm32g4/quadspi.hpp`, the family's table and the name, over
`stm32g4/device_tables.hpp`. Family fixture:
`test/family_stm32g4/quadspi.cpp` and the two units that must not compile,
under `brio check stm32g4`. Test suite: the version's, built as
`test_st_quadspi_v1` for the STM32G474CEU6 board.

## What a part has

Whether a part carries the block is read off its device header; on one that
does not, `Quadspi` does not compile. Where it is, it has a FIFO of **16
bytes** - half the STM32F4's, so a threshold above 16 is refused - a window
of 256 MB at 0x9000 0000, a place of its own on the AHB3 bus with a clock
gate and a reset line, and a vector of its own, `QUADSPI_IRQHandler`. It is
clocked by HCLK: at 170 MHz a flash good for 133 MHz runs at 85.

The facts are functions of `stm32g4/device_tables.hpp`:
`quadspi_present()`, `quadspi_base()`, `quadspi_clock_mask()`,
`quadspi_reset_mask()`, `quadspi_irq()` and `quadspi_window()`.

## The pads of the bench board

The STM32G474CEU6 board (UFQFPN48) carries no serial flash. The suite's pads,
all at AF10: CLK PB10, NCS PB11, IO0 PB1, IO1 PB0, IO2 PA7, IO3 PA6. The same
block also reaches CLK PA3 and NCS PA2, which are the board's console.

**The six must have nothing on them, and in a pair two do**: PA6 and PA7 are
two of the four SPI1 wires to the other board
([../boards/weact-g474ce.md](../boards/weact-g474ce.md), "In a pair"), and the
suite drives both. Take the two wires off, or hold the other board in reset,
which leaves its pads inputs, for as long as the suite runs.

## Not covered yet

- Nothing has run on an STM32G4: not the driver, not the suite.
- No board here carries a flash for it, so the letters that need one have
  no STM32G4 to run on.
- The DMA request is not in the family's table: the driver has no DMA.
- The driver gaps, which are the version's:
  [../st/quadspi_v1.md](../st/quadspi_v1.md).
