# DMA2D, the Chrom-Art accelerator (STM32F4)

The STM32F4's DMA2D is version 1 of ST's block, and its driver and its
document are the version's: **read [../st/dma2d_v1.md](../st/dma2d_v1.md)
first**, for what the silicon does, the types and verbs, the examples, the
costs and the bench findings. This page holds what the STM32F4 decides around
the block: which parts have it, its clock gate and interrupt line, and which
memories it reaches.

A program includes `stm32f4/dma2d.hpp` and writes `Dma2d`, `Dma2dSource`,
`Dma2dOutput` and `Dma2dArea`. One fact of this page decides whether it works:
a buffer handed to the engine is not in the core-coupled memory, and nothing
in the code checks that.

## Documents of record

RM0090 Rev 22: the bus matrix (2.1), the register boundary addresses (2.3),
the AHB1 reset and enable (6.3.5, 6.3.10), the vector table (12.1.3), the block
itself (chapter 11). RM0386 has the same block as its chapter 10. RM0390 and
RM0383, the STM32F446's and the STM32F411's manuals, have no such chapter:
those parts have no such block. Errata: ES0206 Rev 24 and ES0321 have no item
on it.

Code: `stm32f4/dma2d.hpp`, the family's table of facts and the name, over
`stm32f4/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32f4/dma2d.cpp` and two units that must
not compile, under `brio check stm32f4`. Test suite: the version's,
`test_st_dma2d_v1`, which no STM32F4 has run ([../st/dma2d_v1.md](../st/dma2d_v1.md),
"The suite").

## The block

| | |
|---|---|
| on which parts | STM32F427, F437, F429, F439, F469, F479 |
| with a display controller beside it | all but the STM32F427 and the STM32F437 |
| base address | 0x4002 B000, on AHB1 |
| clock | HCLK, up to 180 MHz |
| clock gate and reset | RCC_AHB1ENR, RCC_AHB1RSTR bit 23 |
| interrupt | `DMA2D_IRQn` (90), its own; the vector is `DMA2D_IRQHandler` |

`Dma2d` does not compile on a part without the block; `dma2d_present()` is
what a program asks. The words of a description compile everywhere.

## The memories

**The core-coupled memory at 0x1000 0000 is out of reach.** The CPU has it on
a bus of its own, and the bus matrix, the engine's only way to memory, has
nothing there (2.1): a buffer in it ends the transfer with the error flag. It
is where a program with its stack or its data placed in the CCM finds its
buffers by accident.

**In an external memory the engine is the one that may read.** ES0206 2.3.5: a
CPU read of data the FMC holds may be corrupted by an interrupt that comes
during it, and reads by another bus master are not affected. A picture in the
SDRAM is therefore converted, copied and blended by this engine or by a DMA
stream, and the CPU only writes it. The errata sheet is the STM32F42x's and
F43x's. The memory is brought up before any address in it reaches the engine
([fmc.md](fmc.md)).

**Beside the display controller** the two masters share the memory a frame
buffer is in; what is left for this one on the STM32F429I-DISC1's SDRAM, and
what `dead_time()` changes, is measured on the version's page.

## Not covered yet

The driver's own gaps are on the version's page
([../st/dma2d_v1.md](../st/dma2d_v1.md), "Not covered yet"). This family's:

**Driver gaps:**

- **no check that a buffer is where the engine reaches.** An address in the
  core-coupled memory is accepted, and the silicon answers with
  `transfer_error`.

**Implemented but not bench-verified:**

- **the version's suite, on any STM32F4.** It has run on the block's model
  alone. It wants no wire and no display, and is built for the STM32F429ZI and
  the STM32F469NI.
- **the parts that are on no bench board.** The family fixture compiles the
  driver on each of them.
