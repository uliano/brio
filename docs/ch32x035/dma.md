# DMA (CH32X035)

The DMA controller of the CH32X035 and the CH32X033 is version 1 of ST's basic
DMA, under WCH's register names. Its driver and its document are the version's:
**read [../st/bdma_v1.md](../st/bdma_v1.md) first**, its section "On a CH32"
above all, for the engines, the examples, the rules of calling and what a block
costs. This page holds what this series decides around the block: which request
is wired to which channel, who may own a channel, what the platform does about
Sleep, and what the bench chip showed.

A program includes `ch32x035/dma.hpp` and writes `DmaTxEngine<ch>`,
`DmaRxEngine<ch>`, `DmaCopyEngine<ch>` and `DmaChannel<ch>`: there is one
controller, so no name carries its number. Most programs name two engines in a
transport's template and do no more. The console on both, USART2 transmitting on
channel 7 and receiving on 6:

```cpp
using Serial = brio::Uart<2, P, 64, 128, brio::UartFormat{}, brio::DmaTxEngine<7>, brio::DmaRxEngine<6>>;

BRIO_CH32_VECTOR(usart2_handler) {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
BRIO_CH32_VECTOR(dma1_channel6_handler) {
    if (Serial::dma_isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
BRIO_CH32_VECTOR(dma1_channel7_handler) { (void)Serial::dma_isr(); }
```

A channel may be named by its request rather than by its number:

```cpp
using Rx = brio::DmaRequestOf<brio::DmaRequest::usart4_rx>;   // channel 8
using Link = brio::Uart<4, P, 512, 256, brio::UartFormat{}, brio::DmaTxEngine<1>,
                        brio::DmaRxEngine<Rx::channel>>;
BRIO_CH32_VECTOR(dma1_channel8_handler) { (void)Link::dma_isr(); }   // entry 44
```

Three facts of this page decide whether that works:

- **The channel is the request.** Each peripheral's request reaches one channel,
  and a transport refuses, while the program compiles, an engine on any other.
- **Each channel's vector is the program's to bind.** An unbound one is the
  startup code's spin loop at the channel's first interrupt.
- **A program with a channel at work never sleeps.** Sleep stops the controller,
  so the platform's idle stays awake, and a receive ring works for ever.

## Documents of record

The CH32X035 reference manual V1.8: 9.1 for what the controller has, 9.2.1 for
the arbiter, a channel's three steps and its three outcomes, 9.2.2 for the
widths, 9.2.3 with figure 9-1 and the table under it for the request map, 9.3
for the registers; 2.3.2 for the Sleep; table 7-1 for the vectors; 3.4.5 and
3.4.9 for the gate and the reset lines.

Code: `ch32x035/dma.hpp`, the family's table of facts and the names, over
`st/bdma_v1.hpp` and `wch/dma_engines.hpp`; `ch32x035/dma_engine.hpp`, the words
a driver with engine parameters needs without the controller, and the request
table; `ch32x035/dma_working.hpp`, the platform's question. Family fixture:
`test/family_ch32x035/dma.cpp` and the units that must not compile, under `brio
check ch32x035`. Test suite: the version's with the CH32's letters,
`test_st_bdma_v1`, which no CH32X035 has run; it wants one wire, PA7 to PA6.

## The controller

| | every part of the series |
|---|---|
| channels | 8 |
| interrupt lines | one a channel: channels 1 to 7 at entries 22 to 28 of table 7-1, channel 8 at entry 44 |
| clock | DMA1EN in RCC_AHBPCENR, closed at reset; every engine's `arm()` and every verb that programs a channel opens it |
| reset | none in RCC (3.4.9): `Dma::reset()` writes every register back |
| Sleep | stops it (below) |

`Dma` has `open()`, `is_open()`, `flags()` and `any_working()`: whether a
channel is enabled and circular or with items left. The player and the
two-buffer source of the version are not bound on this family. The USB
controller and the USB PD controller have DMA of their own (9.1) and touch none
of the eight channels.

## The requests

There is no multiplexer (figure 9-1). The rows of one channel are an OR:
whichever of its peripherals has its DMA bit set drives the channel. TIM3 raises
no request.

| channel | requests |
|---|---|
| 1 | the ADC; USART4's transmit; TIM2's channel 3 |
| 2 | SPI1's receive; USART3's transmit; TIM1's channel 1; TIM2's update |
| 3 | SPI1's transmit; USART3's receive; TIM1's channel 2 |
| 4 | USART1's transmit; TIM1's channel 4, trigger and commutation |
| 5 | USART1's receive; TIM1's update; TIM2's channel 1 |
| 6 | I2C1's transmit; USART2's receive; TIM1's channel 3 |
| 7 | I2C1's receive; USART2's transmit; TIM2's channels 2 and 4 |
| 8 | USART4's receive; TIM2's trigger and commutation |

`dma_engine.hpp` holds the table by part: a USART the part does not offer has no
channel, and `DmaRequestOf<r>` of it does not compile. Every TIM1 and TIM2 row
is measured ([tim.md](tim.md)).

A bus host takes both its engines or neither. So the SPI host on DMA leaves
USART3 no engine, the I2C host leaves USART2 none, and a converter's stream
forbids USART4's transmit engine. On the 20-pin parts, which offer no USART1,
the console's instance decides: on USART2 with both engines it leaves the I2C
host without DMA, on USART3 the SPI host, on USART4 (the CH32X035F8U6 alone) it
takes the converter's channel.

What cannot all be on DMA at once, whatever the choice, of a console and a
second serial port each with both engines, an SPI host, an I2C host and a
converter's stream (which brio does not drive on this series yet):

| part | groups no placement serves at once |
|---|---|
| CH32X035F7P6 (USART2 and USART3) | console, SPI host, I2C host; console, SPI host, second port; console, second port, I2C host; SPI host, second port, I2C host |
| CH32X035F8U6 (and USART4) | console, SPI host, converter, I2C host; console, SPI host, converter, second port; console, SPI host, second port, I2C host; console, converter, second port, I2C host |
| CH32X035C8, CH32X035G8R, CH32X035G8U, CH32X035R8, CH32X033F8 (all four USARTs) | console, SPI host, converter, second port, I2C host |

## One owner a channel

A channel has one owner for the whole image
([../design/dma.md](../design/dma.md), "The ownership rule"), its slot
`DmaSlotId<1, ch>`, and on this family the claim is made by whatever programs
the channel:

- **an engine's `arm()`**, for the owner it is given as a template argument. A
  transport gives its request; a program that arms an engine itself names the
  request it serves, and one that names none claims `DmaTxOwner<ch>` or
  `DmaRxOwner<ch>`;
- **`DmaCopyEngine<ch>`**, for `DmaCopyOwner<1, ch>`;
- **the verbs of `DmaChannel<ch, Owner>` that program the channel**, for
  `Owner`, `DmaHandOwner<ch>` by default. The verbs that read claim nothing, so
  a program may look at a channel an engine owns.

Two owners on one channel do not compile. A default tag does not say which
request an engine serves, so one engine type armed for two requests of its
channel compiles: a program that wants the check names them. A block a
peripheral paces, USART3's transmitter on channel 2:

```cpp
using Paced = brio::DmaTxEngine<2>;
(void)Paced::arm<brio::DmaOwner<brio::DmaPeriph::usart, 3, brio::DmaSignal::tx>>(&brio::Usart<3>::regs().DATAR);
(void)Paced::start(std::span<const uint8_t>(table, 256));
brio::Usart<3>::dma_transmit(true);
```

## Sleep

**In Sleep the controller moves nothing.** RM 2.3.2 says that the peripherals
run, and they do: USART3's transmitter kept raising its request, and no item
moved until the core woke. The platform's `idle()` therefore returns at once
while `Dma::any_working()` answers true ([platform.md](platform.md)). Measured
on the CH32X035F8U6, the platform's sleep entered without that question and with
it:

| | sleeping over the channel | through `idle()` |
|---|---|---|
| a 4096-byte copy | 3862 to 4037 items left at the next interrupt, 17 000 to 47 000 cycles later | ended by its own interrupt in 25 256 to 25 656 cycles, the controller's rate |
| 256 bytes paced by USART3 at 1 Mbaud | 49 to 50 times their pace | 998 to 1000 thousandths of it |

With a console's receive ring running, twenty ticks took 2766 to 3189 turns of
`idle()`: the program is awake.

## On the bench boards

Measured on the CH32X035F8U6 at 48 MHz, with a driver of the family's own; the
version's has not run on it.

- **Six HCLK cycles an item at every width**: 64 bytes in 408 to 420 cycles as
  bytes, 216 to 224 as half-words, 120 to 128 as words, from the enable to TCIF.
  To the completion's interrupt, 4096 bytes copied as words take 6721 to 6729
  cycles and a fill 6632 to 6640; from the flash, with its two wait states, 12
  749, which is 11.6 cycles an item. A block's fixed cost is about 890 cycles
  with the instrument inside.
- **EN stays set after a completed block**, CNTR at zero, and a store into an
  enabled channel is dropped, PADDR's among them: a copy whose source was
  written before the disable read the block before's source.
- **The arbiter is strict.** Two blocks of 512 words: channel 1 at low, first,
  moved nothing more once channel 8 at very_high came; at one level channel 8
  gave way to channel 1 in the middle of its block, and channel 1, first, kept
  the bus to its end. A core that polls INTFR in a tight loop lets the outranked
  channel through four to eight items in 512.
- **The eight vectors**: a block on each of channels 1 to 5 and 8 ended in its
  own handler, the eighth at entry 44; 6 and 7 are a console's in every run.
- **Unequal widths land as table 9-1 spells them**, the nine pairs, every target
  byte compared.
- **A half-word block on an odd address moves the even address's half-words**
  and completes (9.3.5, 9.3.6). The engines and `DmaChannel::prepare()` refuse
  one.
- **A block to or from a hole of the map ends as a block like any other.** Reads
  from and writes to 0x3000 0000, 0x4003 0000, 0x5000 0000, 0x6000 0000 and
  0xA000 0000 completed, TEIF down; 0x3000 0000 answered a byte that changed
  between sessions and held within one. 9.2.1 promises TEIF for a reserved
  address.
- **So does a write into the flash**, locked, and open with no operation armed:
  the word was unchanged and STATR showed no WRPRTERR.
- **TEIF comes from the address just past a memory's end**, the flash's (0x0000
  F800) or the SRAM's. The store past the SRAM moved nothing in the SRAM's first
  64 bytes ([spi.md](spi.md), letter f).
- **A circular block of four bytes** from the flash into USART3's DATAR at 1
  Mbaud ran twelve laps with a half and a full mark each and no CPU in the path.
- **The console's transmit engine**: 272 bytes at 115200 in 1001 thousandths of
  their wire time. 1024 bytes paced by USART3 at 1 Mbaud: at the pace.

### What a block costs

The version's five stores to the controller and no load, six for a copy, and in
the vector one load of the flags and one store to clear them
([../st/bdma_v1.md](../st/bdma_v1.md), "Two moments"). A USART's transmit block
takes one interrupt and its receive ring two a burst and two a lap. The whole of
the USART's completion vector, a block closed and the next one started, was
measured at 285 to 289 cycles from the flash and 129 to 132 from SRAM, with the
family's own driver ([usart.md](usart.md), letter s).

### A released requester

**A request a timer or a USART raised outlives everything but the block's reset
line.** Measured with USART3's transmit request, raised on channel 2 with no
channel enabled, then let go one way, then a four-byte block that the request
paces enabled on the channel and its count read 300 us later:

| let go by | the block moved |
|---|---|
| nothing ever raised (the control) | 0 |
| DMAT cleared, the block clocked and enabled | 1 |
| UE, TE and DMAT cleared, the clock on | 1 |
| the gate closed with DMAT set | 1 |
| the reset line, then the gate | 0 |

The other requesters, by the same block (`test_x035_i2c` letter p,
`test_x035_spi` letter f):

| requester (the channel) | left live | the gate closed | the enable cleared, then the gate | the clean way out |
|---|---|---|---|---|
| TIM1's channels 1 and 3, TIM2's channel 2 compare, raised by a match (2, 6, 7) | - | 1 | - | the reset line, then the gate: none, the next block whole |
| SPI1's TXE under TXDMAEN, SPE up as a host (3) | 4 | 1 | 0 (SPE) | `release()`, which clears SPE and closes the gate with no reset: 0 |
| I2C1's RxNE under DMAEN, a read stalled (7) | 4 | 0 | 0 (PE) | `release()`, which clears PE and closes the gate with no reset: 0 |

After its one stray item a timer's or a USART's channel serves nothing. The
software compare event (SWEVGR's CCxG) raised no request.

So every transport's `init()` starts from the block's reset line, the gate just
opened and no channel armed, and its `release()` stops the engines, closes the
gate and gives the pads back with no reset
([../design/dma.md](../design/dma.md), the release contract). With one owner a
channel only that owner can meet its own request again. Staged on the transport
(`test_x035_usart` letter i): a frame driven into USART4 with DMAR set and
channel 8 stopped, then `release()`. The port initialized again holds no byte
before a frame comes, and the next burst of eight arrives whole. The same
without the reset, channel 8 armed by hand, moves one item with nothing driven,
every time.

## Not covered yet

The driver's own gaps are on [the version's page](../st/bdma_v1.md). This
family's:

Driver gaps:

- **The player and the two-buffer source** are not bound: their first user would
  be the ADC, which has no driver on this series.

Implemented but not bench-verified:

- **the driver in this form and its suite.** One run of `test_st_bdma_v1` on the
  CH32X035F8U6, PA7 joined to PA6, would measure them.
- **the parts other than the CH32X035F8U6**: the request table's rows by part
  compile for all seven (`brio check ch32x035`); a board of each package would
  measure USART1's, which the QFN20 does not offer.

Measured, and repeated by no test: a write into the flash, locked and open; a
half-word block at an odd address; the way out of a USART's held request (the
first table above); the time of a copy, a fill and a paced block.
