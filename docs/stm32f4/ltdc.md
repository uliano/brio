# LTDC, the LCD-TFT display controller (STM32F4)

The STM32F4's LTDC is version 1 of ST's block, and its driver and its
document are the version's: **read [../st/ltdc_v1.md](../st/ltdc_v1.md)
first**, for what the silicon does, the types and verbs, the examples, the
costs and the bench findings. This page holds what the STM32F4 decides around
the block: which parts have it, its clock gate and interrupt lines, the pixel
clock and the PLL that makes it, the pads, and where a frame buffer goes.

A program includes `stm32f4/ltdc.hpp` and writes `Ltdc`, `LtdcLayer<1>` and
`LtdcLayer<2>`. The one verb this family adds is `Ltdc::pixel_clock()`, and it
comes before every other: most of the block's registers hold nothing without a
pixel clock.

```cpp
constexpr auto pll = brio::lcd_clock_config_for(8'000'000u, 6'000'000u, SysClock::pll.m);
static_assert(pll.pll.n != 0, "this root cannot make that pixel clock exactly");

(void)brio::Ltdc::pixel_clock(pll);
```

`pll` is the pixel clock's PLL solved at compile time: 6 MHz from the 8 MHz
crystal, through the main PLL's input divider (`SysClock` is the clock task,
[clock.md](clock.md)). The `static_assert` turns "no exact setting exists"
into a compile error.

## Documents of record

RM0090 Rev 22: the register boundary addresses (2.3), the APB2 reset and
enable (6.3.9, 6.3.14), the pixel clock's PLL (6.3.24, RCC_PLLSAICFGR; 6.3.25,
RCC_DCKCFGR's PLLSAIDIVR), the vector table (12.1.3), the block itself (chapter
16). RM0386 has the same block as its chapter 17. RM0390 and RM0383, the
STM32F446's and the STM32F411's manuals, have no such chapter: those parts have
no such block. Data sheet DS10693: the alternate functions (table 12) and the
pixel clock's ceiling, 83 MHz (table 107). Errata: ES0206 Rev 24 and ES0321
have no item on the block.

Code: `stm32f4/ltdc.hpp`, the family's table of facts, the pixel clock and the
names, over `stm32f4/device_tables.hpp`, which reads what each part has off its
device header, and the PLL's verbs in `stm32f4/clock.hpp`. Family fixture:
`test/family_stm32f4/ltdc.cpp` and the units that must not compile, under `brio
check stm32f4`. Test suite: the version's, `test_st_ltdc_v1`, which no STM32F4
has run ([../st/ltdc_v1.md](../st/ltdc_v1.md), "The suite").

## The block

| | |
|---|---|
| on which parts | STM32F429, F439, F469, F479 |
| base address | 0x4001 6800, on APB2 |
| clock gate and reset | RCC_APB2ENR, RCC_APB2RSTR bit 26 |
| interrupts | `LTDC_IRQn` (88): the line, the reload; `LTDC_ER_IRQn` (89): the underrun, the transfer error |

`Ltdc` and `LtdcLayer` do not compile on a part without the block;
`ltdc_present()` is what a program asks. The timings, the layer's description
and the pixel packers compile everywhere. The accelerator beside it
([dma2d.md](dma2d.md)) is on two parts more, the STM32F427 and the STM32F437.

## The pixel clock

LCD_CLK comes off PLLSAI's R output through RCC_DCKCFGR's PLLSAIDIVR (6.3.24,
6.3.25): a third PLL beside the main one and the audio one, on the same root
(PLLCFGR.PLLSRC) and **with no input divider of its own**. PLLSAI divides by
the MAIN PLL's PLLM, so the VCO input is whatever the system clock already
fixed, and a pixel clock is an exact triple (N, R, the LCD divider) or it is
nothing. `lcd_clock_config_for()` solves that triple at compile time and
answers an empty configuration where no exact one exists.

`Ltdc::pixel_clock` has three faces: from a root's rate and a pixel rate, solved
and applied; from a triple solved when the program is compiled; and the rate the
registers now make, 0 with the PLL off. The two that set it stop the PLL,
program it, start it and wait for its lock, each wait `Rcc::ready_spins` polls
at most (a million). They answer false, the PLL left off, when the rate is not
exactly reachable, and false when the PLL does not lock.

On `Rcc` (`stm32f4/clock.hpp`): `pllsai_enable`, `pllsai_ready`, `pllsai_wait`,
`pllsai_configure`, `pllsai_config` and `lcd_clock_divider` both ways, with
`PllSaiConfig`, `LcdClockDivider`, `pllsai_r_hz`, `lcd_clock_hz`,
`LcdClockConfig` and `lcd_clock_config_for` beside them.

Measured on the STM32F429I-DISC1: from the 8 MHz crystal over the main PLL's M
of 4, a 2 MHz VCO input, the triple is N 60, R 5 and the LCD divider 4: a 120
MHz VCO, 24 MHz on the R output and **6.000 MHz** of LCD_CLK. 128 frames of 91840
pixel clocks took 1959 ms, which makes it 6001 kHz.

## The pads

The program hands them over ([port.md](port.md)). The STM32F429I-DISC1 wires
its panel to eighteen data lines, HSYNC, VSYNC, DE and the pixel clock: AF14 on
every pad but PB0, PB1, PG10 and PG12, which carry their signal on AF9 (DS10693
table 12). The 32F469IDISCOVERY wires none: there the controller's output goes
to the DSI host inside the chip ([dsi.md](dsi.md)).

## The frame buffer's memory

A frame of 240 x 320 pixels of 16 bits is 150 KB, so it lives in an external
memory, and [fmc.md](fmc.md)'s `initialize()` comes before any layer is
enabled over it: a read of an SDRAM bank that has not run its sequence hangs the
machine (ES0206 2.3.3).

**The CPU writes it and does not read it back.** ES0206 2.3.5: a CPU read of
data the FMC holds may be corrupted by an interrupt that comes during it, and
reads by another bus master are not affected. `LtdcFramebuffer` only writes; the
readers are the display controller and the accelerator.

What a picture takes of the DISC1's SDRAM and what it leaves the accelerator
is on the version's page ("Bench findings").

## Not covered yet

The driver's own gaps are on the version's page
([../st/ltdc_v1.md](../st/ltdc_v1.md), "Not covered yet"). This family's:

**Driver gaps:**

- **LCD_CLK is not committed by a clock change.** PLLSAI divides by the main
  PLL's M, so a dynamic clock that changes M changes the pixel clock and every
  timing under it, and solving the triple again means stopping the panel. A
  program that rescales its core clock states the pixel clock once, at the
  rate it has chosen to stay at.
- **A linker region over the external memory**: a frame buffer is reached
  through a pointer and not through named objects. The three things placing
  data there needs are in [fmc.md](fmc.md)'s own gap list.
- **The ceiling of 83 MHz** is stated here and not enforced.

**Implemented but not bench-verified:**

- **the version's suite, on any STM32F4.** It has run on the block's model
  alone. It wants no wire, and is built for the STM32F429ZI and the
  STM32F469NI.
- **the RGB pads of the STM32F469 and F479**, which would need a board that
  wires them.
