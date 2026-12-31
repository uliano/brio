# DMA (CH32V00x)

The DMA controller of the CH32V003 and the CH32V006 is version 1 of ST's basic
DMA, under WCH's register names. Its driver and its document are the version's:
**read [../st/bdma_v1.md](../st/bdma_v1.md) first**, its section "On a CH32"
above all, for the engines, the examples, the rules of calling and what a block
costs. This page holds what these two parts decide around the block: which
request is wired to which channel, who may own a channel, what the platform does
about Sleep, and what each bench chip showed.

A program includes `ch32v00x/dma.hpp` and writes `DmaTxEngine<ch>`,
`DmaRxEngine<ch>`, `DmaCopyEngine<ch>` and `DmaChannel<ch>`: there is one
controller, so no name carries its number. Most programs name two engines in a
transport's template and do no more. The console on both, USART1 transmitting on
channel 4 and receiving on 5 (table 8-2):

```cpp
using Serial = brio::Uart<1, P, 64, 128, brio::DmaTxEngine<4>, brio::DmaRxEngine<5>>;

// The receive edge from the vectors: the USART's (an idle line, a
// burst's first frame) and the receive channel's (the lap's marks).
BRIO_CH32_VECTOR(usart1_handler) {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
BRIO_CH32_VECTOR(dma1_channel5_handler) {
    if (Serial::dma_isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
BRIO_CH32_VECTOR(dma1_channel4_handler) { (void)Serial::dma_isr(); }
```

`Serial::init(clock, baud)` arms both engines, once: the receive engine runs the
whole receive ring as one circular block, the transmit engine sends the transmit
ring one run a block ([usart.md](usart.md)). Three facts of this page decide
whether that works:

- **The channel is the request.** Each peripheral's request reaches one channel,
  and a transport refuses, while the program compiles, an engine on any other.
- **Each channel's vector is the program's to bind.** An unbound one is the
  startup code's spin loop at the channel's first interrupt.
- **On the CH32V003 a program with a receive ring never sleeps**: Sleep stops
  the controller there, so the platform's idle stays awake while a channel
  works.

## Documents of record

The CH32V00X reference manual V1.5, chapter 8, and the CH32V003 reference manual
V1.9, chapter 8: 8.2.1 for the channel, its three outcomes and the arbiter,
8.2.2 for the widths, table 8-2 for the request map, 8.3 for the registers. The
two tables differ in TIM3's and USART2's rows, which the CH32V003 has not. The
QingKe V2 manual V1.3, 3.5, for the vector table the seven lines sit in.

Code: `ch32v00x/dma.hpp`, the family's table of facts and the names, over
`st/bdma_v1.hpp` and `wch/dma_engines.hpp`; `ch32v00x/dma_engine.hpp`, the words
a driver with engine parameters needs without the controller;
`ch32v00x/dma_working.hpp`, the platform's question. Family fixture:
`test/family_ch32v00x/dma.cpp`, `dma_owner.cpp` and the units that must not
compile, under `brio check ch32v00x`. Test suite: the version's with the CH32's
letters, `test_st_bdma_v1`, which no CH32V00x has run; it wants one wire, PC6 to
PC7. The costs in time are `bench_ch32`'s letters `d` and `s`.

## The controller

| | CH32V003, CH32V006 |
|---|---|
| channels | 7 |
| interrupt lines | one a channel, `Irq::dma1_channel1` to `dma1_channel7`, consecutive |
| clock | DMA1EN in RCC_HBPCENR, closed at reset; every engine's `arm()` and every verb that programs a channel opens it |
| reset | none in RCC: `Dma::reset()` writes every register back |
| Sleep | the CH32V003's stops it, the CH32V006's does not (below) |

`Dma` has `open()`, `is_open()`, `flags()` and `any_working()`: whether a
channel is enabled and circular or with items left. The player and the
two-buffer source of the version are not bound on this family.

## The requests

There is no multiplexer (table 8-2). The rows of one channel are an OR:
whichever of its peripherals has its DMA bit set drives the channel.

| channel | requests |
|---|---|
| 1 | the ADC; TIM2's channel 3; TIM3's channel 3 |
| 2 | SPI1's receive; TIM1's channel 1; TIM2's update |
| 3 | SPI1's transmit; TIM1's channel 2 |
| 4 | USART1's transmit; TIM1's channel 4, trigger and commutation; TIM3's channel 4 |
| 5 | USART1's receive; TIM1's update; TIM2's channel 1 |
| 6 | I2C1's transmit; USART2's transmit; TIM1's channel 3 |
| 7 | I2C1's receive; USART2's receive; TIM2's channels 2 and 4 |

TIM3's and USART2's are the CH32V006's.

So an I2C host on DMA, which takes channels 6 and 7 together, leaves USART2 no
engine, and a serial port with both engines beside it is USART1. A timer that
paces a block needs an event whose channel nothing else takes: TIM1's update
shares channel 5 with the console's receive, TIM2's channel 2 compare on channel
7 does not when no I2C and no USART2 receive engine runs.

What cannot all be on DMA at once, whatever the choice:

- on both parts: a console with both engines, an SPI host, an I2C host, an ADC
  stream and a timer-paced block - eight requests for seven channels;
- on the CH32V006 also: a console with both engines, a second serial port with
  both and an I2C host (USART2's channels are I2C1's); and a console with both,
  an SPI host, an ADC stream, a timer-paced block and a second serial port with
  both.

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
channel compiles: a program that wants the check names them. A block a timer
paces, TIM1's update on channel 5:

```cpp
using Paced = brio::DmaTxEngine<5, uint32_t>;
using T = brio::Tim<1>;

(void)Paced::arm<brio::DmaOwner<brio::DmaPeriph::tim, 1, brio::DmaSignal::update>>(&target);
(void)Paced::start(std::span<const uint32_t>(table, 256));
T::init();
(void)T::configure({.prescaler = 0, .period = 4799});   // 10 kHz at 48 MHz
T::interrupts(T::update_dma, true);
T::enable(true);
// dma1_channel5_handler: Paced::service(), then Paced::complete() and T::enable(false)
```

## Sleep

**In the CH32V003's Sleep the controller moves nothing.** Its `idle()` therefore
does not sleep while `Dma::any_working()` answers true: one load with the gate
closed, one or two a channel with it open. The CH32V006's `idle()` sleeps over a
working channel. Measured through `idle()` until the completion's interrupt, on
the CH32V003F4P6 with and without that question asked:

| CH32V003F4P6 | sleeping over the channel | staying awake |
|---|---|---|
| a 512-byte copy | 24535 cycles | 2160 |
| a 256-byte fill | 37810 cycles | 1786 to 1788 |
| a block paced at 10 kHz | 7.7 times slower than its pace | at its pace |

Asleep, the controller served requests only while the core was awake, and behind
the SPI host's engines a receive overran and never completed. The CH32V006K8U6,
sleeping, copies 2048 bytes in 3484 cycles, six an item, and holds the pace
([platform.md](platform.md), "On the CH32V003F4P6").

## On the bench boards

Measured at 48 MHz on the CH32V006K8U6 and the CH32V003F4P6, on both unless a
line names one, with a driver of the family's own; the version's has run on
neither.

- **About six HCLK cycles an item at every width.** 64 bytes took 723 cycles as
  bytes, 543 as half-words and 435 as words with the core polling, a slope of
  six cycles an item over an overhead of some 340. Interrupt to interrupt on the
  CH32V006K8U6, a copy takes 6.0 cycles an item of four bytes, a copy from the
  flash and a fill 8.0, and a block's fixed cost is 498 to 509.
- **EN stays set after a completed block**, CNTR at zero, and a store into an
  enabled channel is dropped.
- **The arbiter is strict.** Two memory copies of 1024 words, started a store
  apart: channel 1 at low, enabled first, stood at 1022 left through four
  windows while channel 7 at very_high fell 963, 901, 838, 776, and moved again
  only once channel 7 was done. At one level channel 1 held channel 7 the same
  way.
- **Unequal widths land as table 8-1 spells them**, the nine pairs, every target
  byte compared.
- **A block to or from a hole of the map ends as a block like any other.** Reads
  from and writes to 0x3000 0000, 0x4003 0000, 0x5000 0000, 0x6000 0000 and
  0xF000 0000 completed, TEIF down. Four read as zeros; 0x3000 0000 read one
  byte that held through an image's runs, 0x7C on the CH32V006K8U6 and 0xFC on
  the CH32V003F4P6. 8.2.1 promises TEIF for a reserved address.
- **So does a write into the flash**, locked, and open with no operation armed:
  the word was unchanged and STATR showed no WRPRTERR.
- **TEIF comes from the address just past a memory's end**, the flash's (0x0000
  F800 on the CH32V006K8U6, 0x0000 4000 on the CH32V003F4P6) or the SRAM's
  (0x2000 2000, 0x2000 0800). **The store past the SRAM still lands**, wrapped
  onto the SRAM's first bytes: one byte on the CH32V006K8U6, four on the
  CH32V003F4P6. A receive buffer that runs off the end costs what is there as
  well as the error ([spi.md](spi.md), letter h).
- **The address's low bits are ignored for a wide access** (8.3.5, 8.3.6), so a
  half-word block at an odd address would move the wrong bytes and complete. The
  engines and `DmaChannel::prepare()` refuse one.
- **The console's transmit engine**: 272 frames at 115200 in 1001 thousandths of
  their wire time.
- **A block paced at 10 kHz by TIM2's channel 2 compare** (the CH32V006K8U6): at
  its pace, the intervals 4794 to 4815 cycles for 4800 as a polling core sees
  them.
- **The SPI host's engined write** (the CH32V006K8U6): 32.0 to 32.2 cycles a
  byte at HCLK/4 and 128.0 at HCLK/16 in both widths, and 913 cycles a
  transaction above the wire in 8-bit frames, 931 in 16-bit ones, the instrument
  inside ([spi.md](spi.md)).

### What a block costs

Read in the release listings of the CH32V006's and the CH32V003's images; none
of these figures was timed on a chip with this driver.

| path | what it takes |
|---|---|
| a block's start | five stores to the controller and no load from it; 24 to 27 instructions for the transmit engine, 20 to 22 for the receive one, by the beat (the CH32V006's SPI host) |
| a block's end | the flags' load and their clear in the vector; the engine's own part touches no register |
| a copy's start | six stores, the source's address the sixth |
| the transmit's mask | around `claim()` alone, a byte in RAM |

No engine opens the gate, reads the configuration back or checks its binding on
the way: those are `arm()`'s, once. An SPI transaction and a USART block take one
interrupt each.

### A released requester

**A request a timer or USART2 raised outlives everything but the block's reset
line.** Measured on the CH32V006K8U6: raised with no channel enabled and then
let go, it stays on the channel, and the channel's next enable takes one stray
item and stalls behind it. So it is for TIM1's channel 3 compare and TIM2's
channel 2 compare, on channels 6 and 7 ([i2c.md](i2c.md), letter p), and for
USART2's transmit and receive requests on the same two, after the request bit,
UE, TE and RE or the gate alone is let go ([usart.md](usart.md), letter m).
I2C1's own, raised by a stalled read, falls with its gate.

So every transport's `init()` starts from the block's reset line, the gate just
opened and no channel armed, and its `release()` stops the engines, closes the
gate and gives the pads back with no reset
([../design/dma.md](../design/dma.md), the release contract). Staged on the
transports themselves:

- **USART2's receive** (`test_ch32_serial` letter l, the CH32V006K8U6): a frame
  received with DMAR set and channel 7 stopped, then `release()`. The port
  initialized again holds no byte before a frame comes, and the next burst of
  eight arrives whole. The same without the reset, channel 7 armed by hand,
  moves one item with nothing on the wire, every time.
- **SPI1's receive** (`test_ch32_spi` letter l, both parts): a frame received
  with RXDMAEN set and channel 2 stopped, then `release()`. The host initialized
  again reads eight on the engines to `spi_ok` with one interrupt and nothing
  left over. The same without the reset moves one item with nothing clocked,
  every time.

## Not covered yet

The driver's own gaps are on [the version's page](../st/bdma_v1.md). This
family's:

Driver gaps:

- **The player and the two-buffer source** are not bound: their first user would
  be a source the ADC's stall makes worth measuring first ([adc.md](adc.md)).

Implemented but not bench-verified:

- **the driver in this form and its suite, on either part.** One run of
  `test_st_bdma_v1` on each, PC6 joined to PC7, would measure them.
- **a USART on its engines on the CH32V003F4P6**: no suite that runs there puts
  a `Uart` on the DMA. On the CH32V006K8U6 `test_ch32_serial` judges USART2's.
- **the I2C host's engines on the CH32V003F4P6**: `test_ch32_i2c` letter g
  against a peer. On the CH32V006K8U6 they are measured ([i2c.md](i2c.md)).

Measured, and repeated by no test: a write into the flash, locked and open.
