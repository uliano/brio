# Quad-SPI memory interface (STM32F4)

The STM32F4's Quad-SPI interface is version 1 of ST's block, and its driver
and its document are the version's: **read
[../st/quadspi_v1.md](../st/quadspi_v1.md) first**, for what the silicon
does, the types and verbs, the examples, the errata, the costs and what was
measured against a real flash. This page holds what the STM32F4 decides
around the block.

A program includes `stm32f4/quadspi.hpp` and writes `Quadspi`.

## Documents of record

RM0386 Rev 6 chapter 13 (STM32F469/F479) and RM0390 Rev 6 chapter 12
(STM32F446), with the window's address and the DMA request, which the
device header does not carry. Errata: ES0321 Rev 14 and ES0298 Rev 8, 2.4.1
to 2.4.5 in each; the driver's answer to all five is on the version's page.

Code: `stm32f4/quadspi.hpp`, the family's table and the name, over
`stm32f4/device_tables.hpp`. Family fixture:
`test/family_stm32f4/quadspi.cpp` and the two units that must not compile,
under `brio check stm32f4`. Test suite: the version's, built as
`test_st_quadspi_v1` for the 32F469IDISCOVERY.

## What a part has

| Parts | Block | Window | DMA request |
|---|---|---|---|
| STM32F446, STM32F469/F479 | yes, FIFO of 32 bytes | 0x9000 0000, 256 MB | DMA2 stream 7 channel 3 |
| STM32F412, STM32F413/F423 | yes, FIFO of 32 bytes | not known here: `map()` refuses | not known here |
| the others | none: `Quadspi` does not compile | | |

The F412's and the F413's manuals (RM0402, RM0430) were not read, which is
why their window and request are refused and not guessed. The block sits on
the AHB3 bus, behind its own clock gate and reset line, and is clocked by
HCLK. Its interrupt has a vector of its own, `QUADSPI_IRQHandler`.

The facts are functions of `stm32f4/device_tables.hpp`:
`quadspi_present()`, `quadspi_base()`, `quadspi_clock_mask()`,
`quadspi_reset_mask()`, `quadspi_irq()`, `quadspi_window()`,
`quadspi_dma_placements()` and `quadspi_dma_placement_valid()`.

## The pads of the bench board

The 32F469IDISCOVERY carries a 16 MB Micron MT25QL128ABA on CLK PF10 (AF9),
NCS PB6 (AF10, with a 10 kOhm pull-up on the board), IO0 PF8 (AF10), IO1 PF9
(AF10), IO2 PF7 (AF9) and IO3 PF6 (AF9). The suite uses its last 4 KB.

## Not covered yet

- The STM32F446's block has run nothing: the Nucleo-F446RE carries no
  serial flash.
- The window and the request of the F412 and the F413/F423.
- The driver gaps, which are the version's:
  [../st/quadspi_v1.md](../st/quadspi_v1.md).
