# DSI Host (STM32F4)

The STM32F4's DSI Host is version 1 of ST's block, and its driver and its
document are the version's: **read [../st/dsi_v1.md](../st/dsi_v1.md) first**,
for what the silicon does, the types and verbs, the examples, the costs and
the bench findings. This page holds what the STM32F4 decides around the block:
which parts have it, its clock gate and interrupt line, the clocks it runs
from, and what the 32F469IDISCOVERY wires around its panel.

A program includes `stm32f4/dsi.hpp` and writes `Dsi`. The one verb this
family adds is `Dsi::byte_clock_from_pllr()`, which says where the lane byte
clock comes from.

```cpp
constexpr brio::DsiConfig link = brio::dsi_config_for(8'000'000u, 496'000'000u);
static_assert(link.pll.ndiv != 0, "this crystal cannot make that bit rate exactly");

const bool up = brio::Dsi::init<link, 8'000'000u>();
```

`link` is the whole configuration of a 496 Mbit/s lane off the board's 8 MHz
crystal, solved at compile time; `init()` opens the gate, starts the block's
regulator and its PLL and writes the timings. `up` is false when the regulator
or the lock does not come, which is what a crystal that is not running looks
like.

## Documents of record

RM0386 Rev 6: the block itself (chapter 18), the APB2 reset and enable and
RCC_DCKCFGR in its RCC chapter with the clock tree (figure 17), the vector
table (table 43). No other manual of the family has the chapter: RM0090,
RM0390 and RM0383 describe parts with no such block. Data sheet DS11189 Rev 8:
the alternate functions (table 12) and the D-PHY's, the PLL's and the
regulator's ranges (tables 45 .. 48). Errata: ES0321 Rev 14 2.8.1 .. 2.8.3, on
the version's page. UM1932 Rev 5 4.14: what the 32F469IDISCOVERY wires around
its panel.

Code: `stm32f4/dsi.hpp`, the family's table of facts and the name, over
`stm32f4/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32f4/dsi.cpp` and the units that must
not compile - the type on a part without the block, a PLL triple outside its
ranges - under `brio check stm32f4`. Test suite: the version's,
`test_st_dsi_v1`, which no STM32F4 has run
([../st/dsi_v1.md](../st/dsi_v1.md), "The suite").

## The block

| | |
|---|---|
| on which parts | STM32F469, F479 |
| base address | 0x4001 6C00, on APB2 |
| clock gate and reset | RCC_APB2ENR, RCC_APB2RSTR bit 27 |
| interrupt | `DSI_IRQn` (92): the wrapper's five flags and the host's errors |

`Dsi` does not compile on a part without the block; `dsi_present()` is what a
program asks. The configuration types and their arithmetic compile everywhere.

## The clocks

The block's PLL runs from HSE and nothing else, so the clock task has the
crystal running before `init()`. The lane byte clock, an eighth of a lane's
bit rate, comes from that PLL; RCC_DCKCFGR's DSISEL can take it from the main
PLL's R output instead, for the times the D-PHY is off. **No verb selects it**:
the clock task keeps PLLR at 2, whose output is above the 62.5 MHz the host
takes at every rate it runs. `byte_clock_from_pllr()` reads the selector. For
the same reason the clock lane's ultra-low-power state is out of reach here.

The pixels come from the LTDC inside the chip ([ltdc.md](ltdc.md)), at its own
pixel clock: 26.4 MHz for an 800 x 480 panel at 60 frames a second, which is
PLLSAI at N 132 and R 5 with the divider 2 over a main PLL's M of 4.

## The 32F469IDISCOVERY's panel

An 800 x 480 module on the two data lanes, with a controller that takes
commands and keeps the frame (Novatek's NT35510 on the board measured; the
module is also made with Orise's OTM8009A, which answers other identity
bytes).

| Signal | Pad | |
|---|---|---|
| panel reset | PH7 | shared with the touch controller |
| tearing effect | PJ2 | AF13 to the wrapper, EXTI line 2 to a program |
| backlight | - | the panel's own output: WRCTRLD's BL bit is the switch |

The lanes have pads of their own and no alternate function. The frame buffer
goes in the board's SDRAM, which [fmc.md](fmc.md)'s `initialize()` brings up
before any layer points at it.

## Not covered yet

The driver's own gaps are on the version's page
([../st/dsi_v1.md](../st/dsi_v1.md), "Not covered yet"). This family's:

**Driver gaps:**

- **DSISEL written**, above.

**Implemented but not bench-verified:**

- **the version's suite, on any STM32F4.** It has run on the block's model
  alone. It is built for the STM32F469NI and wants the 32F469IDISCOVERY's own
  panel and no wire.
