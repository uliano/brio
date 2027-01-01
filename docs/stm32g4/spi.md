# SPI and I2S (STM32G4)

This page is for a programmer who needs an SPI bus, or the I2S the same
block becomes, on an STM32G4. The block is version 3 of ST's SPI, the one
the STM32G0 carries too, and its driver is one for both families,
`brio/st/spi_v3.hpp`: how to use it, what it promises and what the block
does are in [../st/spi_v3.md](../st/spi_v3.md). This page states what the
STM32G4 decides around the block - which instances a part has, their
clocks, interrupt lines, DMA requests and pads - and
`brio/stm32g4/spi.hpp` gives the driver's types the names a program uses:
`Spi<n>` the instance, `SpiHost<n, pins>` the host, `SpiClient<n, pins>`
the client, `SpiPins` the pads.

**Nothing of this page has run on silicon.** The driver is compiled over
this family's table on every device header (`brio check stm32g4`); no
frame has been clocked by an STM32G4 under brio.

A host on SPI1, on the pads the bench board wires to its neighbour:

```cpp
#include "board.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/spi.hpp"

constexpr board::Clock clock;
constexpr brio::SpiPins bus_pins{
    .sck = {'A', 5, brio::PinFunction::af5},    // SPI1_SCK (DS12288 table 13)
    .miso = {'A', 6, brio::PinFunction::af5},   // SPI1_MISO
    .mosi = {'A', 7, brio::PinFunction::af5},   // SPI1_MOSI
    .nss = {},                                  // the select is a GPIO
};
using Bus = brio::SpiHost<1, bus_pins>;

bool bus_up() { return Bus::init(clock, 10'000'000); }   // a 10 MHz ceiling, after the clock's init()
```

This host has no engines: a request names `SpiEngine::polled` and runs
inside `start()`, which blocks its caller for the whole transfer, and one
that names `SpiEngine::dma` is refused (`spi_rejected`, nothing on the
wire). It takes no interrupt line. A host whose requests ride the DMA names
two engines of `stm32g4/dma.hpp` after its pads, `brio::SpiHost<1, bus_pins,
brio::DmaTxEngine<1, 1>, brio::DmaRxEngine<1, 2>>`, and the program binds
`DMA1_Channel1_IRQHandler` and `DMA1_Channel2_IRQHandler` to its `dma_isr()`
and `SPI1_IRQHandler` to its `error_isr()`; the build refuses an image that
leaves the last unbound ([dma.md](dma.md) has the channels). A `SpiClient` does take its instance's line in `init()`, so the
program binds the vector.

## Documents of record

- RM0440 Rev 9: chapter 42 (SPI/I2S; 42.4 and table 390 the instances'
  features, 42.7.4 the I2S clock, 42.9 the registers); 7.4.17 and 7.4.19
  (the clock gates), 7.4.11 and 7.4.13 (the resets), 7.4.26 (RCC_CCIPR, the
  I2S clock); 13.3.2 and table 93 (the DMAMUX requests); 14.3 (the
  vectors). Chapter 42 is RM0444's chapter 35 section for section, so the
  driver's comments, which cite 35.n, are read here as 42.n.
- DS12288 Rev 6 (the STM32G474): table 12 (the pads of each package),
  table 13 (the alternate functions), table 56 (the output speeds), table
  89 (the SPI's timings).
- The device headers of `third_party/cmsis-device-g4/`: which part has
  which instance, and the lines.

## The instances

| | SPI1 | SPI2 | SPI3 | SPI4 |
|---|---|---|---|---|
| On which parts | all | all | all but the G411 | category 3: G471, G473, G474, G483, G484 |
| Clock gate | RCC_APB2ENR | RCC_APB1ENR1 | RCC_APB1ENR1 | RCC_APB2ENR |
| Vector | `SPI1_IRQHandler`, line 35 | `SPI2_IRQHandler`, 36 | `SPI3_IRQHandler`, 51 | `SPI4_IRQHandler`, 84 |
| DMAMUX request, receive / transmit | 10 / 11 | 12 / 13 | 14 / 15 | 106 / 107 |
| I2S | no | yes | yes | no |

- An instance the device header does not declare does not compile
  (`neg/spi4_absent.cpp`).
- Each instance has a vector of its own, shared with nothing.
- **The rate.** Both APBs run at HCLK under this stratum's clock
  ([clock.md](clock.md)), so an instance's PCLK is the core's rate and
  SCK is that divided by 2 to 256.
- **The data sheet's ceiling.** Table 89 allows a master 75 MHz (2.7 to
  3.6 V, voltage range 1) or 50 MHz (down to 1.71 V), and gives 13 MHz
  in range 2. At 170 MHz `SpiClock::div2` is 85 MHz, above it. The driver
  does not know the figure: a program at that clock gives `init()` a
  ceiling, and a request above it runs at the fastest rate under it.
- The request numbers are RM0440's. No device header declares them, and
  the G411, the G414 and the GBK1CB are not in RM0440, so there they are
  unchecked.

## The I2S

SPI2 and SPI3 can each be an I2S (table 390), SPI2 alone on the G411.
`Spi<n>::has_i2s_mode` says it at compile time, and the I2S verbs of an
instance without it refuse.

The two share one kernel clock, chosen by one field, I2S23SEL in
RCC_CCIPR (7.4.26). `Spi<2>::i2s_kernel_clock(c)` therefore moves SPI3's
clock too, and the other way round. The codes are this family's
`I2sClock`, and they are not the STM32G0's:

| `I2sClock` | Code | Source |
|---|---|---|
| `sysclk` | 0 | the system clock |
| `pllq` | 1 | the PLL's Q output, which this stratum's clock leaves off |
| `ckin` | 2 | the I2S_CKIN pad: PA12 (AF5), or PC9 (AF5) where it is bonded |
| `hsi16` | 3 | the HSI16 |

The kernel clock must be no slower than the instance's APB clock, or the
block "does not work properly" (42.7.4's warning). Under this stratum's
clock that leaves `hsi16` to a system clock of 16 MHz at most. The driver
does not check it.

The G414's header gives SPI2 and SPI3 the I2S and declares no such field,
and its manual was not read: `i2s_kernel_clock(c)` answers false there and
writes nothing. On the G411 and the GBK1CB, whose headers declare the field, the
codes are RM0440's and unchecked.

## The pads of the bench chip

The STM32G474CEU6's package, the UFQFPN48, bonds these (DS12288 tables 12
and 13). SPI1 and SPI2 are on AF5, SPI3 on AF6.

| Signal | SPI1 (AF5) | SPI2 (AF5) | SPI3 (AF6) |
|---|---|---|---|
| SCK | PA5, PB3 | PB13, PF1 | PB3, PC10 |
| MISO | PA6, PB4 | PB14, PA10 | PB4, PC11 |
| MOSI | PA7, PB5 | PB15, PA11 | PB5 |
| NSS | PA4, PA15 | PB12, PF0 | PA4, PA15 |
| I2S master clock | - | PA8; PC6 on AF6 | PA9 on AF5 |

- The I2S signals sit on the same pads: CK on SCK, WS on NSS, SD on MOSI.
- **SPI4 has no pad on this package**: its signals are on port E alone.
- On the WeAct board PF0 and PF1 are the crystal's, PC6 drives the LED,
  PA11 is the USB connector's ([../boards/weact-g474ce.md](../boards/weact-g474ce.md)).
- PB3, PB4 and PA15 are debug port pads out of reset, and PB4 carries a
  USB-C dead-battery pull-down, which every verb that configures the pad
  releases ([port.md](port.md)).
- A pad the build's package does not bond does not compile
  (`neg/spi_pad_unbonded.cpp`). That an alternate function number carries
  the signal on that pad is the data sheet's word: nothing checks it.
- **The slew class.** The driver's default, `PinSpeed::medium`, is
  OSPEEDR = 01, which table 56 rates here at 25 MHz at 50 pF and 50 MHz at
  10 pF (2.7 to 3.6 V). Table 89's timings are taken at OSPEEDR = 11 and
  30 pF: a bus that needs them names `very_high`.

## Errata

ES0430 2.18.1 (BSY may stay high when the SPI is disabled) and 2.18.2
(BSY may stay high at the end of a slave transfer) are the STM32G0's ES0548
2.12.1 and 2.12.2; the driver's disable procedure and its client are
written around both ([../st/spi_v3.md](../st/spi_v3.md)).

## Not covered yet

Driver gaps:

- **The hot path in SRAM**: this family's platform places no code there,
  so a host's placement is `InFlash` and `InRam` does not compile.
- **The data sheet's SCK ceiling and the I2S kernel clock's floor**: stated
  above, checked by nothing.

Implemented but not bench-verified:

- **Everything**: every verb is compiled on the thirteen device headers
  and the STM32G474's eight packages
  (`test/family_stm32g4/spi.cpp`), and none has run. The version's suite,
  `test_st_spi_v3`, would judge it on one board: it wants SPI3 wired to SPI2,
  signal to signal, and a pad left free ([../st/spi_v3.md](../st/spi_v3.md),
  "The suite"): the nets `sck`, `miso`, `mosi` and `nss` of the board's table
  (`test/st/nets_stm32g4.hpp`). The bench board's wires to the STM32F411CE reach
  some of those pads and come off first.
