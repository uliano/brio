# DMA (CH32V00x)

This document is for a programmer who wants a peripheral's data moved
without the CPU: a serial port's receive stream or transmit runs, an SPI
or I2C transaction, a memory copy or fill, a table paced out by a timer.
It covers the one DMA controller of RM ch. 8 - seven channels, each
answering a fixed handful of peripheral requests, an arbiter over four
software priorities, three flags a channel - and brio's engines over
it. An engine is the driver of one channel bound to one peripheral
register, configured once by its `arm()` and then handed one run at a
time (a run is a contiguous stretch of elements, the unit every brio
transfer takes; the element's width is the beat the channel moves). A
program rarely calls an engine itself: it names one as an engine
parameter, a template argument of a transport (the USART's, the SPI
host's, the I2C host's), and the transport drives it, or it uses the copy
engine for memory to memory.

The smallest use is the console on both engines, from "How to use it"
below - USART1 transmits on channel 4 and receives on 5 (table 8-2):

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

Line by line: `Serial` is the console's transport ([usart.md](usart.md))
with a receive ring of 64 bytes, a transmit ring of 128, and two engine
parameters, each engine named by its channel; the receive engine runs the whole
receive ring as one circular block the channel writes lap after lap, and
the transmit engine sends the transmit ring's contents one run a block;
`Serial::init(clock, baud)` arms both, once, as it opens the port. The
three handlers are bound by the program under the startup code's names:
the USART's own vector reports a burst's edge, the receive channel's
reports the lap's half and full marks, and the transmit channel's
vector starts the next block when one ends; the first two post
`RxActivity` to the active object that assembles lines (`SerialLines`,
a `LineReader` of `util/line_reader.hpp`; an active object is a
component of a brio program with its own event queue, served one event
at a time by the kernel, [docs/learn/introduction.md](../learn/introduction.md)).

What decides correctness even there. The channel is the request: there
is no multiplexer, each peripheral's request reaches one fixed channel
(table 8-2), and each transport (the USART's, the SPI host's, the I2C
host's) refuses at compile time an engine on any other channel, or two
engines on one. A channel has one owner for the whole image, the
peripheral request it serves or a tag; the compiler checks that for every
channel programmed in a request's name, and a bare engine under its default
tag is the program's duty ("One owner a channel", below). Every channel a
program engines has its vector bound, as above; an unbound one lands in the startup
code's spin at its channel's first interrupt. A run handed to an engine stays
the caller's until its end is reported, and a run off its beat's
boundary is refused (the controller ignores an address's low bits for a
wide access, 8.3.5). And on the CH32V003 the platform's idle hook does
not sleep while a channel works, since that core's Sleep stops the
controller ([platform.md](platform.md)): a receive ring is a channel
always at work, so a program with one there never sleeps.

The page is long because the costs are on it. In order: the documents
of record; what the silicon does, with the offer item by item; the
types and verbs and what a block costs in the release listings; how to
use it, the SPI host's engines, a copy, a timer-paced block and the
one-shot verbs among the examples; the bench findings; and what is not
covered.

## Documents of record

The CH32V00X reference manual V1.5 (8.2.1
for the channel and its three outcomes, 8.2.2 for the widths, table 8-2
for the request map, 8.3 for the registers), the CH32V003 reference
manual V1.9 (its chapter 8 is the same controller, table 8-2 the same
rows but TIM3's and USART2's), the QingKe V2 manual V1.3 (3.5 for the vector table
the seven lines sit in). Driver: [brio/ch32v00x/dma.hpp](../../brio/ch32v00x/dma.hpp)
and [brio/ch32v00x/dma_engine.hpp](../../brio/ch32v00x/dma_engine.hpp);
reference suite `test_ch32_dma`; the costs in `bench_ch32`'s letters d
(the controller) and s (the SPI host's engines) - a suite's letter is
one command key of its console and the group of verdicts it runs, `z`
the key that runs the image's set of letters.

## What the silicon does

- **The channel is the request.** There is no request multiplexer:
  table 8-2 wires each peripheral event to one channel and an engine
  is named by channel number with that table in hand - the ADC on 1,
  SPI1 receives on 2 and transmits on 3, USART1 transmits on 4 and
  receives on 5, I2C1 transmits on 6 and receives on 7, USART2 on 6
  and 7 as well, TIM1's update on 5 and TIM2's on 2, and the three
  timers' other events spread over all of them (TIM3's two events
  reach channels 1 and 4 alone on the CH32V006/007, the table's own
  footnote). The rows of one channel are an OR: whichever of its
  peripherals has its DMA bit set drives the channel's transfer. On the
  CH32V203 and the CH32V303 - this controller's lineage - a request once
  raised is moreover held until the channel acknowledges it or the
  peripheral's reset line is pulsed, its DMA bit, its enable and a gated
  clock notwithstanding, and the channel's next enable takes one stray
  item and stalls behind it ([../ch32vx03/dma.md](../ch32vx03/dma.md),
  "A released requester"). This die holds a timer's: after TIM1's channel 3
  or TIM2's channel 2 compare request, raised by a match with no channel
  enabled and its gate closed with no reset, channel 6 or 7 takes one stray
  item at its next enable and serves nothing after it - the dead channel
  the I2C host's guards and the USART's receive vector answer
  ([i2c.md](i2c.md), letter p; [usart.md](usart.md), letter m). The I2C's
  own request, raised under DMAEN by a stalled read, falls with its gate.
  USART2's both requests are held: its transmit request on channel 6 and
  its receive request on channel 7, each raised with no channel enabled,
  give the channel's next enable one stray item after the request bit, UE,
  TE and RE or the gate alone is let go, and none after the reset line
  ([usart.md](usart.md), letter m). So every transport with an
  engine starts its `init()` from the block's reset line - the gate just
  opened, no register written, no channel armed - and its `release()`
  stops the engines, closes the gate and gives the pads back with no
  reset ([../design/dma.md](../design/dma.md), the release contract;
  "A released requester" below measures it).
- **A channel is the STM32F1's**: CFGR (direction, circular,
  memory-to-memory, the two increments, the two widths, the priority,
  three interrupt enables, EN), CNTR counting down as items move,
  PADDR and MADDR - where DIR says which side is the source and in
  memory-to-memory mode both are memory. 8.2.1's note makes PADDR,
  MADDR, CNTR and CFGR's DIR, CIRC, PINC and MINC writable only while
  EN is clear, a store into an enabled channel dropped in silence.
- **Circular mode is not for memory-to-memory** (8.2.1): the one
  configuration the chapter forbids.
- **Seven vectors, one per channel** (Irq::dma1_channel1..7,
  consecutive), and **one flag register for all seven**: GIF, TCIF,
  HTIF, TEIF at 4 x (channel - 1) in INTFR, read-only, cleared by
  writing one to the same position in INTFCR. Each enable in CFGR sits
  at its flag's position (TCIE bit 1, HTIE 2, TEIE 3).
- **EN stays set after a completed block** (measured): CNTR at zero,
  TCIF and GIF up, the channel enabled and idle. 8.3.4's note: a
  channel whose count is zero moves nothing, enabled or not. Only
  software clears EN, and until it does every configuring store is
  dropped.
- **The address's low bits are ignored for a wide access** (8.3.5,
  8.3.6): with a 16-bit width the module drops bit 0, with a 32-bit
  one bits 1:0 - a half-word block pointed at an odd address moves the
  wrong bytes and completes.
- **A read from or a write into a hole in the map, and a write into
  the flash, complete as normal blocks** (measured, five holes each way
  and the flash locked and open): TCIF rose, EN stood. 8.2.1 promises TEIF
  for a reserved address, and it is the address just past a memory that gives
  it: the end of the SRAM or of the flash, read or written ([spi.md](spi.md),
  letter h). A store past the SRAM raises TEIF and still lands, wrapped onto the
  SRAM's first bytes (measured: one byte at offset 0 on the CH32V006K8U6, four on
  the CH32V003F4P6), so a receive buffer running off the SRAM's end costs what is
  there as well as the error.
- **About six HCLK cycles an item at every width** (measured): the
  controller is a master of the same bus matrix as the core, at HCLK,
  and a memory-to-memory item is a read, a write and the arbitration.
- **The block's gate, DMA1EN in RCC_HBPCENR, is closed at reset**
  (the register's reset value opens the SRAM alone).

### The offer, item by item

What the chapter gives that bears on what a block costs, and what the
engines do with each:

| item | used | how, or why not |
|---|---|---|
| the register file (CFGR, CNTR, PADDR, MADDR) | yes | PADDR and the configuration word at `arm()`, once; a block is five stores - CFGR with EN clear, CNTR, MADDR, INTFCR, CFGR with EN - and no load. The word is kept in the engine, because the enable store needs it and a read-modify-write would read it back from the bus |
| the write protection of 8.2.1 | yes | the block's first store is the word with EN clear: the disable the note asks for before CNTR and MADDR, which EN standing from the last block makes necessary, and the store that changes the beat or the increment in the same access |
| the two width fields | yes | the beat: PSIZE and MSIZE both follow the element of the run a block is handed (8, 16 or 32 bits), so one channel moves bytes for one block and half-words for the next; unequal widths (table 8-1's packing and truncation, measured as the table spells it) declined - no transport's register and buffer differ in width; the one-shot channel takes them |
| the address alignment of 8.3.5/8.3.6 | yes | a run off its beat's boundary is refused: the engine answers false, and the SPI host answers such a request `spi_rejected` before it touches anything |
| the increments | yes | MINC per block (a run, or one fixed cell a bus write clocks out or a discard cell a bus read fills); PINC for the copy |
| memory to memory | yes | `DmaCopyEngine`: no request, the channel runs from its enable |
| circular mode | the receive engine's circular shape (`arm_ring()`) | a byte transport's receive ring: the channel writes the whole storage lap after lap, its count the producer index of util/ring.hpp's `HardwareRing`, the half and full marks counted as laps by `count_marks()` (the transport's vector; util/ring.hpp's `ring_laps_of_marks()`, so a handler held past half a lap skips rather than hands out a lap it missed); a transfer engine's block has an end, and a circular player waits for its first block-stream user |
| the half-transfer flag | no | no engine acts on a midpoint before a stream does |
| the completion interrupt | per binding | `arm()` names the flags whose interrupt the binding wants: a transport whose completion another event proves arms the errors alone - the SPI host's transmit block (the receive block's end proves it); the I2C host arms both of its blocks for completion, the transmit block's handing its half back to the event vector ([i2c.md](i2c.md)) |
| one flag register for seven channels | yes | a transport serving two channels in one handler body reads INTFR once |
| the priorities | yes | an argument of `arm()`, and the level is the peripheral's ([../design/dma.md](../design/dma.md)): a memory-to-memory channel asks for the bus on every cycle of its block, so a channel it outranks moves nothing until it ends - by default the receive engine at very_high, the transmit engine at high, the copy at low; the USART's ring at very_high (`UartOptions::rx_priority` the knob) and its transmit at high, the SPI host's receive at very_high (OVR, 16.2.7) and transmit at high, the I2C host's two at high (the bus stretches, 15.3); strict - the level, then the lower channel number (8.2.1, measured) |
| the software trigger | yes | MEM2MEM is the only one (figure 8-1): there is no trigger register beside it |
| the gate | yes | opened once, by `arm()` |
| the transfer error | yes | armed on every engine; it clears EN by itself (8.2.1) and an engine's `abandon()` halts the channel and counts the fault |

The controller has no FIFO, no burst, no double buffer and no chaining
of one channel to another: there is nothing more to use or decline.

## Types and verbs

[brio/ch32v00x/dma.hpp](../../brio/ch32v00x/dma.hpp):

- `Dma` is the block: `open()` the gate, `flags()` the whole INTFR.
- `DmaChannel<ch>` is one channel, 1..7, with its whole register
  surface as one-shot verbs for a suite or a rare user:
  `configure(DmaChannelConfig)`, `set_count()`, `set_peripheral()` /
  `set_memory()`, `prepare()` and `load()` over a `DmaTransfer` (both
  ends, a count, a config - checked by `dma_transfer_valid()`, and
  both ends' alignment against their widths), `enable()`, `count()`
  live, the flags (`flags()`, `flag(mask)`, `clear(mask)` with
  `DmaFlag`'s four bits), `arm(mask, on)` for the three interrupt
  enables, `isr()` - the ISR body that reads only the armed flags that
  are up, clears exactly those and hands them back, deciding nothing;
  never CGIF, which clears TEIF, HTIF and TCIF together (8.3.2) and would
  wipe a mark rising between the read and the clear -, `progress()` and `stop()`. Every configuring verb refuses
  while the channel is enabled and for the one config the chapter
  forbids, and opens the gate first.
- `DmaTxEngine<ch, Elem>` and `DmaRxEngine<ch, Elem>` are the
  transfer engines, in two moments. `arm(data, interrupts, priority)`
  binds the channel to its peripheral register: the gate opened, the
  channel stopped, PADDR written, the configuration word (direction,
  priority - high for the transmit engine and very_high for the receive
  one unless named -, the interrupt enables the binding wants -
  `flag_complete` and/or `flag_error`, both by default and with
  `arm(data, priority)`)
  computed and kept, the PFIC line enabled. A block takes a span of
  uint8_t, uint16_t or uint32_t - the beat is the element, `Elem` the
  widest the binding allows (the register's width; a wider span does
  not compile) - and writes its five stores; it is refused for an
  empty run, one over 65535 elements or one off its beat's boundary.
  The transmit engine is busy from its `claim()` to `complete()`, which
  hands back how many elements the block carried and touches no
  register (EN stands; the next block's first store clears it). Taking
  the engine and programming it are two verbs: `claim()`, at run time, is
  that flag's test-and-set and nothing else, the one step a transport whose
  completion handler starts the next block takes under its mask;
  `launch(run)` programs an engine `claim()` took, outside the mask (a
  refused run gives it back), or the engine of an owner with no use for a
  run-time claim, whose blocks `busy()` then does not see (the I2C host, one
  tenure at a time); `unclaim()` gives it back unused;
  `start(run)` is the two together, for a caller with no handler to
  race, false on a busy engine; `start_fixed(cell, n)` takes the engine
  and sends `n` copies of one element, what a full-duplex bus clocks a
  read with. The receive engine's `start(run)` fills a run and
  `start_discard(cell, n)` pours `n` elements into one cell (the
  receive side of a bus write); it answers `take()` (how many arrived
  since last asked: one CNTR read, nothing suspended), `full()`,
  `capacity()`, `idle()` (EN clear: stopped, or halted by a transfer
  error). Its circular shape, `arm_ring(data, storage, priority)`, binds
  the channel to a caller's whole ring storage and starts it for good -
  CIRC, MINC, the beat, the half lap, the lap's completion and the error,
  the half mark on every ring because the count is wrong without it - and
  makes the engine
  util/ring.hpp's `RingCounter`: `remaining()` is CNTR (8.2.1's order:
  the store before the decrement, so the count never counts an element
  not yet in memory), `laps()` the marks `count_marks()` counted in the
  channel's handler, lagging the count by a handler's latency and leading
  it only by the lap it counts for both marks at one entry, which the view
  reads as an overrun ([ring.md](../design/ring.md), "A handler held past
  half a lap"). Both publish `present`, `channel`, `width`, `element`, the
  flag names, `service()` - the channel's ISR body over its armed
  flags - with an overload taking an INTFR the caller read once for
  two channels, and `block_flags()` to read it; `abandon()` halts the
  channel and counts the fault, `faults()`, `stop()`. A transport
  reaches its engines only through these names, so a driver named with
  no engine never includes this file.
- `DmaCopyEngine<ch, Elem>` is memory to memory on any channel (the
  number says where it sits in the arbitration and which vector
  reports it): `arm(priority, interrupt)` once, low unless named;
  `copy(dst, src, n)` -
  the source the PADDR side, both increments - and `fill(dst, cell, n)`
  - the source one cell in memory, the caller's, PINC clear - with `n`
  in elements of the beat the pointers' type names, each refused while
  a block runs and for an `n` of zero or over CNTR's 65535 or an end
  off its beat's boundary; `busy()`, which while a block runs reads the
  flags and, at the completion or the error it finds, takes them and
  frees the engine - armed with the interrupt or not, interrupts masked
  or not, so a poll always ends; the look and the take are one masked
  decision shared with `isr()`, so whichever finds the end first counts
  it and the other answers nothing;
  `abandon()`, which stops a running block where it stands (EN
  cleared, CNTR holding what was left) and frees the engine - its test,
  the halt and the free one masked decision shared with `isr()` too, so
  exactly one of the two ends a block and `abandon()` answers true only
  for one it ended; `isr()`,
  the ISR body that frees it from the vector; `faults()`. Elem
  defaults to uint32_t.
- [brio/ch32v00x/dma_engine.hpp](../../brio/ch32v00x/dma_engine.hpp)
  is the `NoDmaEngine` tag of an empty slot, `dma_engine_channel()`,
  the one rule that two engines of one transport must not name the
  same channel, and the owner tags below.

### One owner a channel

A channel has one owner for the whole image
([../design/dma.md](../design/dma.md), "The ownership rule"), and the
compiler checks it within one source file, which a brio application is
([brio/util/dma_owner.hpp](../../brio/util/dma_owner.hpp)).
On this family a slot is a channel of the one controller, the manual's
DMA1: its key is `DmaSlotId<1, ch>`, ch from 1 to 7. The claim is made by
whatever programs the channel, when it does:

- an engine's `arm()` (and the receive engine's `arm_ring()`) claims its
  channel for the owner it is handed as a template argument. A transport
  hands its request: the `Uart` on USART2 arms its transmit engine for
  `DmaOwner<DmaPeriph::usart, 2, DmaSignal::tx>`, the SPI host for
  SPI1's two requests, the I2C host for I2C1's two;
- an engine a program arms itself claims its channel for that engine
  kind's tag unless the program names the request it serves:
  `DmaTxOwner<ch>` or `DmaRxOwner<ch>` by default, so a block paced by
  TIM2's channel 2 compare is armed as
  `Paced::arm<brio::DmaOwner<brio::DmaPeriph::tim, 2, brio::DmaSignal::compare2>>(&cell)`;
  the copy engine claims `DmaCopyOwner<ch>`. The check reaches named requests:
  a default tag does not say which request a bare engine serves, so one
  engine type armed for two requests of its channel compiles, the program's
  own duty; a program that wants the check names them. Engines of two kinds
  on one channel are two tags, and do not compile;
- the `DmaChannel<ch, Owner>` verbs that program a channel - `enable()`,
  `configure()`, the count, the two addresses, `prepare()`, `load()`,
  `arm()`, `stop()` - claim it for `Owner`, by default the hand tag
  `DmaHandOwner<ch>`. The verbs that read a channel, clear its flags or
  serve its vector claim nothing. A program that programs by hand a
  channel its own transport binds names the transport's request as
  `Owner`.

Two owners on one channel do not compile, the error naming
`DmaSlotId<1, ch>` and both owners: the console's transmit engine and a
copy engine on channel 4, USART2's transmit engine and the I2C host's
on channel 6, a channel a receive ring runs on programmed by hand. The
claim's other half, one channel a request, refuses only a program that
names one request on two channels by hand: table 8-2 wires each request to
one channel, and every transport refuses an engine on any other. A claim
emits nothing and costs no cycle.

What the request map forces. Each channel ORs a fixed handful of
requests (table 8-2 of both manuals), so giving one request its channel
takes it from every other request of that row:

| a request on its channel | takes the channel from |
|---|---|
| I2C1's transmit (6) | USART2's transmit, TIM1's channel 3 |
| I2C1's receive (7) | USART2's receive, TIM2's channels 2 and 4 |
| SPI1's receive (2) | TIM1's channel 1, TIM2's update |
| SPI1's transmit (3) | TIM1's channel 2 |
| USART1's transmit (4) | TIM1's channel 4, trigger and commutation, TIM3's channel 4 |
| USART1's receive (5) | TIM1's update, TIM2's channel 1 |
| the ADC (1) | TIM2's channel 3, TIM3's channel 3 |

So on the CH32V006 an I2C host on DMA, which takes channels 6 and 7
together (its two engines or neither), leaves USART2 no engine, and a
serial port with both engines next to it is USART1. A timer that paces a block needs an event whose
channel nothing else of the image takes: TIM1's update shares channel 5
with the console's receive, TIM2's channel 2 compare on channel 7 does
not when no I2C or USART2 receive engine runs. (TIM3's two rows are the
CH32V006's and CH32V007's, table 8-2's note 2; the CH32V003 has no TIM3
and no USART2.)

What no choice of instance separates. On both parts, by count alone: a
console with both engines, an SPI host on DMA, an I2C host on DMA, an ADC
stream and a timer-paced block are eight requests for seven channels. On
the CH32V006, two more: a console with both engines, a second serial port
with both engines and an I2C host on DMA - USART2 takes channels 6 and 7, the
only ones I2C1 reaches; and, by count, a console with both engines, an SPI
host on DMA, an ADC stream, a timer-paced block and a second serial port with
both engines.

What a block costs, counted in the release listings of the CH32V006
images - the instructions on the path and the bus accesses - beside
the WCH examples' restart of a channel: the disable and the enable as
read-modify-writes of CFGR around CNTR, MADDR and the flag's clear,
six or seven accesses through as many library calls, the LCD port of
the WUI example writing the configuration word whole with EN clear
between them - which is this engine's first store:

| path | instructions | accesses to the controller | interrupts |
|---|---|---|---|
| the USART's block start (`pump_tx`, a run in the ring) | 39, no call | 5 stores, no load | - |
| the USART's mask around it | 6, between the csrrci and the csrsi: `claim()`, a byte in RAM | none | - |
| the USART's completion vector (a block done) | 20 to the next start | one INTFR load, the INTFCR store | one a block |
| the SPI host's launch (both channels) | 59, no call | 10 stores, no load (and SPI1's two DMA-request read-modify-writes) | - |
| the SPI host's completion | about 60 (the vector, `finish_dma()`, the select) | one INTFR load, the INTFCR store | ONE a transaction, the receive channel's |
| a memory-to-memory block (`DmaCopyEngine::copy()`) | about 25 | 6 stores (PADDR the sixth) | one a block, or none polled |

No engine opens the gate, reads CFGR or validates its binding on the
way: those are `arm()`'s, once.

## How to use it

The console on both engines - USART1 transmits on channel 4 and
receives on 5 (table 8-2):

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

The SPI host with engines at DATAR's width, so that 16-bit frames ride
them in half-word beats (a request whose buffer sits on an odd address,
which no half-word beat can move, runs polled inside `start()`):

```cpp
using Bus = brio::SpiHost<1, brio::spi1_default_pins,
                          brio::DmaTxEngine<3, uint16_t>, brio::DmaRxEngine<2, uint16_t>>;
using Spi = brio::SpiBus<Bus, P, 4>;                  // the arbiter AO

BRIO_CH32_VECTOR(dma1_channel2_handler) {
    if (Bus::dma_isr()) { brio::post<Spi>(brio::TransferDone{Bus::status()}); }
}
BRIO_CH32_VECTOR(dma1_channel3_handler) {
    if (Bus::dma_isr()) { brio::post<Spi>(brio::TransferDone{Bus::status()}); }
}
BRIO_CH32_VECTOR(spi1_handler) {                      // the host's own line: a frame the engines lost
    if (Bus::error_isr()) { brio::post<Spi>(brio::TransferDone{Bus::status()}); }
}
```

A host with engines enables SPI1's own line and raises the block's error
interrupt with its DMA requests, so the program binds that vector to
`error_isr()` beside the two channels'; left unbound, the crt's
`default_handler`, a spin loop, runs at the first frame a starved receive
channel loses, and `brio check` judges every image for the binding
([spi.md](spi.md)).

A copy and a fill, the completion from the channel's vector:

```cpp
using Copy = brio::DmaCopyEngine<1>;                  // word beats at most
Copy::arm(brio::DmaPriority::high);                  // interrupt on: the line enabled

(void)Copy::copy(frame, tile, 1024);                  // 1024 words, uint32_t* both
// ... later, once the vector said so:
static const uint32_t black = 0;                      // the cell the controller reads
(void)Copy::fill(frame, &black, 1024);

BRIO_CH32_VECTOR(dma1_channel1_handler) {
    if (Copy::isr() != 0u) { /* the block ended (busy() is false) */ }
}
```

Armed with `interrupt` false, the program polls `busy()` instead.

A block paced by a timer: a transmit engine bound to a register - here
a word in RAM - on the channel table 8-2 gives TIM1's update, the timer
asking for an item at every update:

```cpp
using Paced = brio::DmaTxEngine<5, uint32_t>;        // TIM1_UP is channel 5
using T = brio::Tim<1>;

Paced::arm<brio::DmaOwner<brio::DmaPeriph::tim, 1, brio::DmaSignal::update>>(&target);
(void)Paced::start(std::span<const uint32_t>(table, 256));
T::init();
(void)T::configure({.prescaler = 0, .period = 4799}); // 10 kHz at 48 MHz
T::interrupts(T::update_dma, true);
T::enable(true);
// dma1_channel5_handler: Paced::service(), then Paced::complete() and T::enable(false)
```

A memory-to-memory block on an idle channel with the one-shot verbs,
polled:

```cpp
using Copier = brio::DmaChannel<1>;   // the ADC's channel, idle here

Copier::stop();                       // EN off, flags clear - it stays set after a block
(void)Copier::load(brio::DmaTransfer{
    .peripheral = src, .memory = dst, .count = 64,
    .config = {.memory_to_memory = true, .peripheral_increment = true,
               .peripheral_width = brio::DmaWidth::word, .memory_width = brio::DmaWidth::word}});
while (!Copier::flag(brio::DmaFlag::complete)) { }
```

## Bench findings

The reference suite is `test_ch32_dma` on the CH32V006K8U6 (38 verdicts
in `z`) and on the CH32V003F4P6 (two group images there, 32 and 6 verdicts,
letters d, h and i in the second), both at 48 MHz, ITS OWN CONSOLE ON THE
TWO ENGINES. Its letters a to d, h and i drive the channel's one-shot
verbs, on both parts:

- **Memory to memory, three widths, exact**: 64 bytes, 32 half-words
  and 16 words copied and compared, CNTR down to zero, TCIF with GIF
  beside it, the write-one clear taking every flag down; a fixed
  source (PINC clear) filling a run with one word.
- **About six HCLK cycles per item at every width**, the core
  polling beside the transfer: 64 bytes take 723 cycles as bytes, 543
  as half-words, 435 as words from `load()` to TCIF, which is a slope
  of six cycles an item over an overhead of some 340 (the load and
  the poll's own latency). The width is the rate: 8, 16 and 32 MB/s.
- **Five blocks in a row counted by their own handler**, the ISR
  body clearing the flags it armed as it went, no error; the half-transfer
  flag it did not arm left standing with GIF (INTFR's channel field 0x5 after
  the five).
- **The engines on every path that names one**, on both parts unless
  named: the console's two (letter e: 272 bytes in nine blocks with no
  fault, and every command typed through the receive ring), USART2's
  on the CH32V006K8U6 (`test_ch32_serial` letter i), the SPI host's on
  the PC6-PC7 jumper (`test_ch32_spi` letter d: 16-bit frames in
  half-word beats with no SPI interrupt, an odd buffer's 16-bit request
  refused with nothing on the wire, and ONE DMA interrupt a transaction, the transmit
  channel armed for its errors alone) and the I2C host's against the
  CH32X035 peer on the CH32V006K8U6 (`test_ch32_i2c` letters g and n:
  one completion interrupt a block, the write's handing its half back to
  the event vector, and none at all for a request that names the
  interrupt).
- **The console's transmit engine at the rate asked** (letter e, timed
  on the ticker's cycle count from the first byte handed over to
  `tx_idle()`): 272 frames at 115200 in 1001 thousandths of their wire
  time on both parts ([usart.md](usart.md)).
- **The costs in time** (`bench_ch32` letters d and s on the
  CH32V006K8U6, each line from the launch to the completion interrupt):
  a copy 6.0 cycles an item of four bytes, a copy from the flash and a
  fill 8.0, the controller's own rate; a block's fixed cost 498 to 509
  cycles in that image; a block of 256 words paced by TIM2's channel 2 compare at 10 kHz
  1.00 of its pace, the intervals 4794 to 4815 cycles against 4800 as a
  polling core sees them. The SPI host's engined write at the wire,
  32.0 to 32.2 and 128.0 cycles a byte at HCLK/4 and HCLK/16 in both
  widths, 913 cycles a transaction above it in 8-bit frames and 931 in
  16-bit ones, the bench's own instrument inside ([spi.md](spi.md), "The
  host above the wire" and "Which engine to name").
- **`DmaCopyEngine`** (letter g, both parts): copy and fill at the
  three beats, polled and by its own interrupt, exact; a half-word run
  off its boundary, a count of zero or over CNTR's and a block on a
  busy engine refused; `abandon()` stopping a 64-byte fill with 62 left
  in CNTR on the CH32V003F4P6.
- **A store into an enabled channel is refused**, the hardware
  dropping nothing on its own: the letter reconfigures under a
  running copy and gets false back.
- **EN stays set after a completed block** (the finding the engines'
  first store rests on), and **no hole raises TEIF** (letter d): reads
  from 0x3000 0000, 0x4003 0000, 0x5000 0000, 0x6000 0000 and 0xF000
  0000 each completed as a four-byte block, EN still set - zeros from
  four of them, from 0x3000 0000 one byte that held through an image's runs
  (0x7C on the CH32V006K8U6, 0xFC on the CH32V003F4P6) -, and writes into
  the same five completed the same way. **Nor does a write into the
  flash**, a destination 8.2.1 lists: one word of zero written onto a
  word of the image that reads zero completed with TCIF and EN standing,
  the program/erase controller locked; and with its lock open and no
  operation armed, through the array's own address and through the 0x0800
  0000 alias the chapter's programming sequence writes, the same, STATR
  showing no WRPRTERR and the word still zero (ten runs). The error path
  is armed on every engine, and a block past the end of a memory reaches it
  ([spi.md](spi.md), letter h).
- **Unequal widths land as table 8-1 spells them** (letter h, ten
  runs): four items at each of the nine pairs of source and target
  widths, every target byte compared - a narrow source zero-filled into
  a wide target (8 to 32 bits: B0 00 00 00, B1 00 00 00 ...), a wide one
  truncated to its low bytes (32 to 8: B0 B4 B8 BC), nothing written past
  the fourth item.
- **The level outranks the channel number** (letter i, ten runs): two
  memory-to-memory blocks of 1024 words between fixed cells, started one
  store apart, counts read in four quiet windows with nothing touching
  the controller - channel 1 at low, enabled first, stood at 1022 through
  every window while channel 7 at very_high fell 963, 901, 838, 776, and
  took the bus back only once channel 7 completed; at one level (medium)
  the same order with the numbers swapped, channel 7 first held while
  channel 1 ran. Some 62 items a window, the controller's six cycles an
  item (letter b). The tie is the rule `test_ch32_serial` letter u
  stages its overrun with.

- **In the CH32V003's Sleep the controller moves nothing** (measured
  with `bench_ch32` letter d on the CH32V003F4P6, the loop idling
  through the platform's `idle()` until the completion interrupt): a
  512-byte copy took 24535 cycles and a 256-byte fill 37810, each
  finished only after the tick woke the core, and a block paced at 10
  kHz ran 7.7 times slower than its pace - the controller served
  requests only while the core was awake; behind the SPI host's
  engines a receive overran and never completed. The QingKe V2A's
  `idle()` therefore does not sleep while a channel works -
  `Dma::any_working()`, a channel enabled and circular or with items
  left (EN stays set after a block, above), one load with the gate
  closed and two a channel with it open - and with it the same lines
  read 2160 and 1786 to 1788 cycles, the paced block 1.00 of its pace, and the
  SPI host's engined write at the wire (spi.md). The CH32V003's
  platform says why and how (platform.md, "On the CH32V003F4P6"). The
  CH32V006's QingKe V2C does not stop it: the same letter there, its
  `idle()` sleeping over the working channel, copies 2048 bytes in
  3484 cycles - 6.0 cycles an item, the controller's own rate - and
  runs the paced block at its pace, so that part's `idle()` sleeps over
  a working channel.

### A released requester

Every transport with an engine - the `Uart`, the SPI host, the I2C host -
starts its `init()` from the block's reset line, the gate just opened, before
it writes a register or arms a channel, and its `release()` stops the engines,
clears the block's enable, closes the gate and gives the pads back with no
reset; the timers' and the ADC's `init()` and `release()` do the same
([../design/dma.md](../design/dma.md), the release contract). The case that
reset answers, measured on the transports themselves, seven runs of each letter
and three of `z`, three stagings a run:

- **USART2's receive request** (`test_ch32_serial` letter l, the CH32V006K8U6):
  a frame banged in with DMAR set and channel 7 stopped, so RXNE stands under
  DMAR with no channel to take it, then `release()`, which leaves DMAR set and
  closes the gate over the raised request. The same port initialized again
  holds no byte before a frame comes, and the next burst of eight arrives whole
  and in order. THE CONTROL: the same staging, the gate opened with no reset and
  channel 7 armed circular by hand for USART2's receive, moves one item with
  nothing banged, every time: the held request, a bogus first byte in the ring.
- **SPI1's receive request** (`test_ch32_spi` letter l, both parts, wireless):
  a frame written by hand with RXDMAEN set and channel 2 not enabled, then
  `release()`, which drains, clears SPE and closes the gate with RXDMAEN and RXNE
  left as they were. The same host initialized again runs a read of eight on the
  engines to `spi_ok`, one interrupt, nothing left in the receive buffer (a stray
  first item would complete the receive block a frame early and leave the last
  frame in DATAR, whatever MISO carries). THE CONTROL: the same staging, the gate
  opened with no reset and channel 2 armed by hand for SPI1's receive, moves one
  item with nothing clocked, every time, on both parts.

Each count is exact, so no tolerance: the banged line or the host's own clock is
the only source, and 3 ms of settling (144 000 cycles at 48 MHz) leave no item in
flight.

## Not covered yet

Driver gaps, each with its reason:

- The loop and ping-pong engines a block stream is served by
  (util/block_stream.hpp's two concepts over a circular channel and a
  pair of halves): born with their first block user on this family,
  a source the ADC's stall makes worth measuring first (adc.md).
- Half-transfer as a verb of the transfer engines: the flag and its
  enable are the channel's (`DmaFlag::half`, `arm()`), and the receive
  engine's circular shape takes it on every ring (the lap count's second
  mark, and a byte transport's edge); no other engine acts on it until a
  stream needs the midpoint.

Implemented but not bench-verified, each with what would measure it:

- **The copy engine's `busy()` and `abandon()` under its own
  interrupt**: each takes a block's end in one masked decision shared
  with `isr()`, so a poll with interrupts masked ends and each block is
  ended once. Two legs of `test_ch32_dma`'s letter `g` measure it: one
  block polled by `busy()` with interrupts masked, the handler judged to
  count nothing once the mask lifts - which establishes that `busy()`
  takes the end and its flags, the leg running under an outer mask that
  hides whether the take is masked of its own -, and `abandon()` swept
  across an 8-word block's end, 4096 trials each judged ended exactly
  once, which stages the race itself. Ten runs would establish both.
- **The I2C host's engines on the CH32V003F4P6**: `test_ch32_i2c`
  letter g in its group image against a peer, which that board's desk
  has not got (on the CH32V006K8U6 the letter is green, above).
