# DMA and DMAMUX (STM32G4)

The STM32G4's DMA controllers are version 1 of ST's basic DMA, and the request
multiplexer in front of them version 1 of its DMAMUX, the blocks the STM32G0
carries too. Their drivers and their documents are the versions': **read
[../st/bdma_v1.md](../st/bdma_v1.md) first**, for the engines, the examples and
the rules of calling, and [../st/dmamux_v1.md](../st/dmamux_v1.md) for the
synchronization, the events and the request generators. This page holds what
the STM32G4 decides around the blocks: how many channels a part has, their
interrupt lines, the clock and the reset, and what the requests and the inputs
are wired to.

**Nothing of this page has run on silicon.** The drivers are compiled over this
family's table on every device header (`brio check stm32g4`); no channel of an
STM32G4 has moved an item under brio.

A program includes `stm32g4/dma.hpp` and writes `Dma<n>`,
`DmaChannel<n, ch>`, the five engines, `DmaMux` and `DmaMuxGenerator<x>`. A
console whose bytes the DMA moves, on the bench board's pads:

```cpp
#include "stm32g4/clock.hpp"
#include "stm32g4/dma.hpp"
#include "stm32g4/usart.hpp"

constexpr brio::UartPins pins{.tx = {'A', 2, brio::PinFunction::af7},    // USART2_TX (DS12288 table 13)
                              .rx = {'A', 3, brio::PinFunction::af7}};   // USART2_RX
using Serial = brio::Uart<2, pins, 64, 256, brio::DmaTxEngine<1, 1>, brio::DmaRxEngine<1, 2>>;

extern "C" void DMA1_Channel1_IRQHandler() { (void)Serial::dma_isr(); }
extern "C" void DMA1_Channel2_IRQHandler() { (void)Serial::dma_isr(); }
extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }
```

An excerpt: `Serial::init()` follows the clock's, and a program that sleeps until
bytes come posts an event where a body answers true
([usart.md](usart.md)). What decides correctness: a channel has one owner in
the whole image, and its handler is bound as well as the USART's.

## Documents of record

RM0440 Rev 9: the DMA's implementation (12.3.1, table 87), the DMAMUX's
instantiation and mapping (13.3.1, 13.3.2, tables 92 to 95) and its registers'
numbering (13.6.1), the AHB1 resets and enables (7.4.8, 7.4.14), the vectors
(table 100). The device headers of `third_party/cmsis-device-g4/`: which part
has which channel. The errata sheet, ES0430, has not been read for the DMA and
the DMAMUX: the STM32G0's items are on the versions' pages, and whether they
are this family's too is not known here.

Code: `stm32g4/dma.hpp`, the family's table of facts and the names, over
`stm32g4/device_tables.hpp`; `stm32g4/dma_engine.hpp`, the words a driver with
engine slots needs without the controller. Family fixture:
`test/family_stm32g4/dma.cpp` and the units that must not compile
(`neg/dma*.cpp`), under `brio check stm32g4`. Test suites: the versions',
`test_st_bdma_v1` and `test_st_dmamux_v1`, built for the STM32G474CE.

## The controllers

| | category 2: STM32G431, G441, G411xB, GBK1CB | every other part |
|---|---|---|
| DMA1, DMA2 | 6 channels each | 8 each |
| multiplexer channels | 0 to 5 DMA1's, 6 to 11 DMA2's | 0 to 7 DMA1's, 8 to 15 DMA2's |
| their registers, x of CxCR | 0 to 5 and 8 to 13 | the channel's number |

- A channel the part has not does not compile.
- **A line a channel.** `DMA1_Channel1_IRQn` to `DMA2_Channel8_IRQn`, and
  `DMAMUX_OVR_IRQn` for the multiplexer's overruns, shared with nothing.
- **On category 2 the multiplexer's registers have a hole** (13.6.1, its
  footnote): `DmaMux` takes the channel's number and finds the register. The
  overrun flags are read at the register's number, x, as 13.6.2 numbers them;
  the manual does not say it of these parts apart.
- **The clock.** DMA1EN, DMA2EN and DMAMUX1EN are in RCC_AHB1ENR (7.4.14). An
  engine's `arm()` and `Dma<n>::bus_clock(true)` open the controller's gate and
  the multiplexer's; `bus_clock(false)` closes the multiplexer's with the last
  controller's.
- **The reset.** `Dma<n>::reset()` resets one controller and leaves the
  multiplexer and the other controller alone (7.4.8).

## The requests and the inputs

Any request reaches any channel of either controller: the multiplexer routes by
number (table 93). No device header declares the numbers, so each peripheral's
driver publishes its own: `Usart<n>`, `Lpuart<n>` and `Spi<n>` do. For
another peripheral a program gives `arm()` the number of table 93; one above
127 is refused, and `arm()` does not say so
([../st/dmamux_v1.md](../st/dmamux_v1.md), "Types and verbs").

The trigger and the synchronization inputs are the same list (tables 94 and
95): 0 to 15 the EXTI's lines, 16 to 19 the multiplexer's own events, 20 the
LPTIM1's output. This stratum has no EXTI driver, and its LPTIM's starts no
request, so today a generator's edges are the multiplexer's events.

## Not covered yet

Driver gaps:

- **The drivers whose requests the engines could serve**: the serial port and
  the SPI alone are on this stratum.

Implemented but not bench-verified:

- **Everything.** The two versions' suites, `test_st_bdma_v1` and
  `test_st_dmamux_v1`, would judge the blocks on one board with no wire, their
  USART being USART3 on PB10 (AF7); letter `g` of the second skips itself, for
  want of a level on a trigger input, and its letters `d`, `e` and `f`
  synchronize a channel on an event, which was never measured on any chip
  ([../st/dmamux_v1.md](../st/dmamux_v1.md), "The suite"). The version 3 SPI's suite,
  `test_st_spi_v3`, runs its engines on DMA1's channels 1 to 4.
- **The STM32G414, the STM32G411 and the GBK1CB** are not in RM0440: their
  channels are their headers', their request numbers unchecked.
- **The category 2 parts' overrun flags** (above): a synchronized channel of
  DMA2 made to overrun on an STM32G431 would tell which bit is raised.
