# Basic DMA, version 1 of ST's block

This page is for a programmer who wants bytes moved with no CPU in the path:
a serial port or a bus whose blocks a channel carries, a waveform played into
a converter for ever, a stream captured into two buffers in turn, a memory
copy. The block is version 1 of ST's basic DMA controller: up to eight
channels, each moving one block of items between two addresses, one bus read
and one bus write an item, no FIFO and no burst. The STM32G0 and the STM32G4
carry it, and so do WCH's CH32V003, CH32V006, CH32V203, CH32V303 and CH32X035,
whose controller has the same registers; one driver, `brio/st/bdma_v1.hpp`,
serves them all ([README.md](README.md) says what a version is and how its
description is proven). Section numbers 10.n on this page are RM0444's, the
STM32G0's manual; section 12.n of RM0440, the STM32G4's, is the same section,
word for word bar the implementation table (10.3.1, 12.3.1). **On a CH32 read
"On a CH32", below, beside the rest**: five things are otherwise there, and the
engines have a few verbs more.

Most programs meet the DMA only by naming an engine in a transport's template
(`Uart`, `SpiHost` and `I2cHost` take `DmaTxEngine` and `DmaRxEngine` as
optional parameters, called engine parameters on this page). The rest of the
driver is for a program that moves something else. A program includes its
family's `dma.hpp` and writes the names that header gives: `Dma<n>` is a
controller, `DmaChannel<n, ch>` one channel, and five engines over them are the
shapes a program uses. They are aliases of this driver's `BdmaV1` types over
the family's table of facts, and a program names neither.

What a chip decides around the block - how many controllers and channels, their
clock gates, their interrupt lines, and how a request reaches a channel - is on
the family's page: [the STM32G0's](../stm32g0/dma.md),
[the STM32G4's](../stm32g4/dma.md), [the CH32V00x's](../ch32v00x/dma.md),
[the CH32V203's and the CH32V303's](../ch32vx03/dma.md) and
[the CH32X035's](../ch32x035/dma.md). On the two STM32 a request multiplexer
stands in front of the controllers, a block with a page of its own,
[dmamux_v1.md](dmamux_v1.md); on a CH32 each request is wired to one channel.

The smallest use, a memory-to-memory copy with no peripheral and no
request:

```cpp
using Copy = brio::DmaCopyEngine<1, 1>;
Copy::arm();                                  // the clock, no request, the word
(void)Copy::copy(dst_words, src_words, 512);  // 512 words, word beats
extern "C" void DMA1_Channel1_IRQHandler() {
    const uint8_t f = Copy::service();
    if ((f & Copy::flag_error) != 0u) { (void)Copy::abandon(); }
    else if ((f & Copy::flag_complete) != 0u) { (void)Copy::complete(); }
}
```

What decides correctness even there. A channel belongs to one owner for
the whole image: the request it serves, or a tag where no peripheral paces
it. A second owner does not compile where both are claimed: a transport
and a copy engine claim by themselves, as the copy above does, and an
engine a program arms itself claims nothing until the program writes the
claim ("One owner a channel", below). `arm()`
runs once before the first block: it opens the clock, routes the
request and keeps the channel's control word, which the register
cannot hold between blocks. The channel's vector is the program's to
bind, and the handler calls the engine's `service()` and then
`complete()` or `abandon()`: a transfer error disables the channel in
hardware and nothing re-enables it until the error flag is cleared,
which `abandon()` does. What the program stored into a source is in memory
when the channel reads it, for every start places a compiler fence before the
enable; what the channel wrote the program reads through `volatile`, or after
a fence of its own. The element type of the buffers is the beat
(the width of each access), so a span wider than the engine's element
does not compile and a misaligned run is refused at run time. And the
priority an engine arms at follows a rule ([design/dma.md](../design/dma.md)):
a receive engine runs at `very_high` because its peripheral overruns
when starved, and two memory copies alternating with each other can
starve anything below them.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0444 Rev 6, chapter 10 (STM32G0) | the block; the section numbers of this page |
| RM0440 Rev 9, chapter 12 (STM32G4) | the same chapter |
| CH32V003 manual V1.9, chapter 8; CH32V00X manual V1.5, chapter 8; CH32X035 manual V1.8, chapter 9; CH32F/V20x_V30x_V31x manual V2.3, chapter 11 | the same registers under WCH's names, and what is otherwise ("On a CH32") |
| ES0548 Rev 3, 2.4.1 (STM32G0B1/C1); ES0418, the same number (STM32G071/081); ES0487, 2.3.1 (STM32G031/041) | the one item on the block ("Errata" below) |

The STM32G4's errata sheet, ES0430, has not been read for this block.

Driver: `brio/st/bdma_v1.hpp`, over the register description
`brio/st/regs/bdma_v1.hpp`; the family's names in `stm32g0/dma.hpp` and in
`stm32g4/dma.hpp`, and for the CH32 in `ch32v00x/dma.hpp`, `ch32vx03/dma.hpp`
and `ch32x035/dma.hpp` over `brio/wch/dma_engines.hpp`. The words a transport
needs to name an engine without including the controller (`DmaPriority`,
`NoDmaEngine`, an STM32's `DmaIrq`) are in each family's `dma_engine.hpp`.

Test suite: `test/st/bdma_v1_suite.hpp`, one for every chip that carries the
block ("The suite" below), and `test/wch/dma_engines_suite.hpp`, the same with
the letters a CH32 adds. `bench_stm32` measures the costs on the STM32G0B1.

## What the silicon does

**A channel is four registers and an enable discipline.** CCR carries
the direction, the circular and memory-to-memory bits, the two
increments, the two access widths, the priority and the three interrupt
enables; CNDTR the number of data items; CPAR and CMAR the two ends.
CCR's configuration and CNDTR are READ-ONLY while EN is set (10.6.3,
10.6.4), all but CIRC, which like the interrupt enables "must not be
written" then - so `configure()` and `set_count()` refuse rather than store
into a register the silicon ignores.

**Suspend and resume is not a thing.** 10.4.5 is explicit: disabling an
active channel and re-enabling it without reprogramming "is not
supported by the DMA hardware". The supported sequence is
abort-and-restart - disable, reconfigure, enable, in SEPARATE writes to
CCR - and `load()` is exactly that. What this driver never offers is the
unsupported one.

**A transfer error disables the channel in hardware** (10.4.7) and EN
cannot be set again until TEIFx is cleared. That is the one place a
`false` from this driver means the SILICON refused rather than the
driver did.

**DIR does not say "peripheral" or "memory": it says which side is the
source.** With DIR = 0 the CPAR side is read and the CMAR side written;
with DIR = 1 it is the other way round, and in memory-to-memory mode the
register names mean nothing at all. `DmaDirection`'s enumerators are
therefore spelled from the source.

**The arbiter grants one single transfer at a time** (10.4.4): the highest
level asking, the lower channel number between equals, and after every
transfer of a memory-to-memory channel the bus to any other channel that asks,
whatever its level. So one copy starves nothing; two copies alternate with each
other, and a channel ranked below them waits for the pair.

**How a request reaches a channel is not the block's.** A channel has one
request input. What feeds it is the chip's: a multiplexer on the STM32G0 and
the STM32G4, wires on a CH32. An engine takes the number its
peripheral publishes and hands it to the family's table; 0 is no request.

## Errata

One item concerns the block, "DMA disable failure and error flag omission upon
simultaneous transfer error and global flag clear" (ES0548 2.4.1, ES0418 2.4.1,
ES0487 2.3.1): a write of CGIFx that coincides with a transfer error loses both
TEIFx and the automatic disabling of the channel. The driver cannot write
CGIFx: `DmaFlag::all` does not contain the global bit and `clear()` masks it
out, on a CH32 too. Clearing the three specific flags clears GIFx anyway
(10.6.2), so it costs nothing.

## Types and verbs

`Dma<n>` is the block (bus clock, reset, the two flag registers, the
channel count, `irq(ch)`). `DmaChannel<n, ch>` is one channel, numbered
as the silicon numbers it - from ONE.

Five engines sit on top, each driving one channel and knowing nothing
about the peripheral it serves - the data address and the request id are
handed in at `arm()`:

- `DmaTxEngine<n, ch, Elem>` / `DmaRxEngine<n, ch, Elem>` - the transfer
  pair: one run of memory into a peripheral's register, one run filled
  from it. The receive engine has a SECOND SHAPE on the same binding, the
  CIRCULAR one: a ring's whole storage handed to `arm()`, written lap
  after lap with its count register as the ring's producer index (below,
  "The circular receive"). They are what the engine parameters of `Uart`,
  `SpiHost` and `I2cHost` take - the bus hosts run the
  one-shot receive, the `Uart` the ring. Their `abandon()` is cold and
  out of line, so a driver that flattens its interrupt body into its
  vector or into SRAM ([the STM32G0's platform
  page](../stm32g0/platform.md), "Code in SRAM") leaves the error path in the flash.
- `DmaLoopEngine<n, ch, Elem>` - `util/block_stream.hpp`'s
  **BlockPlayer**: one caller-owned table played into a peripheral for
  ever, on a CIRCULAR channel.
- `DmaPingPongEngine<n, ch, Elem>` - `util/block_stream.hpp`'s
  **BlockSource**: fill one caller-owned buffer while the caller drains
  the other, on a NON-circular one.
- `DmaCopyEngine<n, ch>` - memory to memory: `copy(dst, src, count)` and
  `fill(dst, cell, count)`, the element type of the two pointers the beat
  (uint8_t, uint16_t or uint32_t) and the count in elements, the fill's
  cell a word of the caller's MEMORY (the channel reads an address);
  `busy()`, `complete()` from the handler or `poll()`, `abandon()`. This
  surface is every family's.

The level an engine arms at is its peripheral's ([design/dma.md](../design/dma.md)):
`DmaPriority` lives in the family's `dma_engine.hpp`, so a transport names a
level without including the controller, and each engine's `arm()`
defaults to the rule's level for its direction - the receive engine and
the ping-pong source at `very_high` (their peripheral overruns: a USART's
ORE, an SPI's OVR, the ADC's OVR, a capture's CCxOF), the transmit engine
and the player at `high` (theirs waits, or holds its last value a
period), the copy at `low` (no request paces it). The drivers name
theirs at the call with the chapter's reason: the `Uart`'s ring at
`UartOptions::rx_priority` (`very_high` by default) and its transmit at
`high`, the `SpiHost`'s receive at `very_high` and transmit at `high`
(RM0444 35.5.11: the RXFIFO full, OVR discards the frame and every one after
it), the `I2cHost`'s two at `high` (RM0444 32.4.7: a byte not taken or not
written stretches SCL, nothing overruns). One paced output of the STM32G0 is
an exception to "only slows": the DAC, whose trigger finding its request
unacknowledged converts the old data and raises DMAUDR, the stream to be
restarted (RM0444 16.4.8) - the player stays at `high`, and a program that plays
one beside copies on higher channels ranks it at the call. The raw
channel's `DmaChannelConfig` keeps CCR.PL's reset value, `low`.

`Elem` is the widest beat the binding allows - the peripheral register's
width - and one `sizeof` decides PSIZE, MSIZE and the address arithmetic
together, so they cannot disagree; a type that is not 1, 2 or 4 bytes
wide is a compile error at the engine that named it. The transfer
engines' `start()` is overloaded on spans of uint8_t, uint16_t and
uint32_t and takes its beat from the span: an SPI's engines are uint16_t
and serve a byte frame with a byte beat and a 16-bit frame with a
half-word one, and a span wider than `Elem` is a compile error at the
call. A run misaligned for its beat (10.4.3's note) is refused at run
time, false. A driver that can ask first does, with `dma_engine.hpp`'s
`dma_beat_aligned()`: the SPI host answers such a request `spi_rejected`
before anything moves.

### Two moments: arm() once, five stores a block

`arm()` writes everything that is constant for a binding: the controller's
clock gate (opened there and never per block), the channel stopped, the
request routed, CPAR - and the CCR WORD (direction,
priority, the interrupt enables, the circular bit), which the ENGINE
keeps because the register cannot: every CCR field but the enables is
read-only while EN is set (10.6.3) and a block restarts only with EN
down. A block's start is `DmaChannel::restart()`, 10.4.5's abort and
restart reduced to what changes - CCR = the word with EN clear, IFCR =
the channel's three flags, CMAR, CNDTR, CCR = the word with EN - FIVE
STORES AND NO READ; memory to memory adds CPAR, six. The enable is not
read back: the IFCR store clears TEIF before it, and TEIF is the only
thing that makes the silicon refuse EN (10.4.7). ST's own
`HAL_DMA_Start_IT()`, read as the oracle (stm32g0xx-hal-driver 1.4.7),
spends fourteen accesses on the same restart - three read-modify-writes
of CCR, the multiplexer's flags, CPAR again - and clears the global flag this
driver never writes (ES0548 2.4.1).

The controller's offer, item by item:

| item (RM0444) | used? |
|---|---|
| the register file: CCR, CNDTR, CPAR, CMAR (10.6.3-10.6.6) | CPAR at `arm()`, CMAR and CNDTR a block, CCR's word kept in the engine |
| the width fields PSIZE and MSIZE (10.4.5) | the beat per `start()`, equal on both sides; table 51's unequal widths (packing, zero-extension) stay the channel verbs' - an engine moves one item a beat |
| circular mode (10.4.5) | the player's (`DmaLoopEngine`), and the receive engine's second shape: a ring's storage written lap after lap, its count register the ring's producer index (`util/ring.hpp`'s `HardwareRing`), the transfer-complete flag counting laps; the half-transfer flag armed on the ring alone, the edge of a stream with no silence |
| a self-trigger or a chain between channels | none on this controller: a channel is one block. The multiplexer's events chain channels ([dmamux_v1.md](dmamux_v1.md)), used by no engine |
| the clock gate (the chip's) | opened by `arm()`, once |
| the flags (10.6.1, 10.6.2) | cleared by a write-one IFCR store of the three specific bits, never CGIFx (ES0548 2.4.1): one store a block start, one a completion |
| the interrupt enables (10.5) | in the kept word: `DmaIrq` (`dma_engine.hpp`) - the error always, the completion unless the driver holds another proof of it |
| memory to memory (MEM2MEM, 10.4.5) | `DmaCopyEngine` |
| the requests (10.3.2) | the number is the peripheral's, handed to `arm()`, and the chip's table routes it |

**One interrupt per transaction.** A driver that holds another edge
arms an engine for its errors alone (`DmaIrq::error_only`). The SPI host
does it to its transmit engine - the receive block's completion is
strictly after the transmit block's last beat, since every frame that
came back was clocked out first - and the I2C host to both of its: the tenure's STOP after NBYTES proves the
transmit block, and the driver completes the engine on that proof
(`complete()`); of the receive block it proves only the wire, so the STOPF entry
reads the channel's count ([the STM32G0's I2C page](../stm32g0/i2c.md), "The receive channel at STOPF").

**The mask covers one test-and-set.** A transport starts blocks from two
contexts, its thread and its completion handler, so `DmaTxEngine` splits
a start into three verbs: the run-time `claim()`, a test-and-set of
`busy()` that takes the engine for one block (nothing to do with the
compile-time claim of "One owner a channel"); `launch(span)`, the five
stores; and `unclaim()`. `start()` is the three together, for a driver
with one starting context; `mark_busy()` is the flag alone, for an owner
whose own state says no block of its is in flight (the I2C host, whose
tenures end their blocks). The USART's `pump_tx()` holds its guard around
`claim()` alone - seven instructions - and launches unmasked: a free
engine has no block in flight, so no completion can run under the
programming.

### Reading a channel's progress costs nothing

CNDTR is a live register the controller decrements and software may read
at any time (10.6.4), so there is no harvest ceremony on this silicon:
`DmaRxEngine::take()`
is one register read and a subtraction, and `remaining()` - the circular
shape's producer index - is the register read alone.

### The circular receive: a ring the channel writes

`DmaRxEngine`'s second `arm()` takes a ring's whole storage, an array
whose element is the beat: `arm(data, request, storage, priority)` binds
it for good and keeps a word with CIRC, MINC, the beat, the priority,
TCIE and TEIE beside the storage and its length; `start()` - no run -
is the five stores, and from then on the controller writes the storage
lap after lap and reloads CNDTR and its internal address at every wrap
(10.4.5, 10.6.4) with no CPU in the path. Nothing re-arms it, so nothing
is lost between runs: there are none. The engine is
`util/ring.hpp`'s `RingCounter` for that ring:

- `remaining()` is CNDTR, one load - decremented after each "read
  followed by write" (10.6.4), so it never counts an element whose write
  has not landed;
- `laps()` is the marks turned into a count by `count_marks(f)` in the
  channel's handler, `f` the byte `service()` handed back: a lap for the
  transfer-complete flag - so it lags the counter by a handler's latency
  - and two when the half and the full mark stand at one entry, the one
  lead (below).

`HardwareRing<storage, DmaRxEngine<n, ch, Elem>>` is the consumer half
([../design/ring.md](../design/ring.md)): Ring's consumer verbs, and the
accounting of a lap the consumer did not keep up with (`overruns()`),
which is the view's because only the consumer knows where its tail is.
The half-transfer flag is not the view's: it reads the counter whenever
it looks, and the wrap is the one edge its arithmetic needs. It is the
transport's: the ring's word carries HTIE beside TCIE, and `service()`
reports the half mark while the ring runs, so the transport's handler
can tell its consumer twice a lap on a stream that never pauses for the
line's own end-of-burst flag. The two marks are also what tells a handler
held off past half a lap - a masked section, a long handler at the same
level - from one served in time: a flag latches any number of wraps, so
a handler held a lap and more finds one transfer-complete flag for two,
and the ring would be a lap low and hand out bytes written over as the
stream. The engine's `count_marks(f)`, which the USART's transport calls,
counts the marks of one entry with `util/ring.hpp`'s
`ring_laps_of_marks()`: both at once count two laps, one
more than they prove, and the view's next look counts an overrun and
skips ([../design/ring.md](../design/ring.md), "A handler held past half
a lap"). The ring's half lap is therefore the longest hold-off it rides
without a skip: 32 frames of the default 64-byte ring, 347 us at
921600 baud, against the 1.68 ms a masked row program takes
([the STM32G0's flash
page](../stm32g0/nvm.md)). The one-shot verbs stay usable on a ring binding - `start(run)` runs a block
that replaces the ring until the next `start()` - and a one-shot `arm()`
leaves the ring the circular one bound where it was. The ring's length
is a compile-time fact and is refused past CNDTR's 65535 at the `arm()`,
a ring wider than the engine's element likewise.

**Stopping one has an order.** 10.4.5 stops a circular transfer by
stopping the peripheral's requests FIRST and disabling the channel
after, a channel that never ends having no idle moment of its own; so
the transport sequences it, and `Uart::release()` disables the USART before
it stops its engines.

The `Uart` of both families runs its receive engine in this shape over
its whole receive ring ([the STM32G0's USART
page](../stm32g0/usart.md)): a byte that lands is
readable at once through `read_span()`, `read_byte()` and
`read_bulk()`, the channel's completion handler counts a lap, and
`harvest()` - run by the transport's two vectors, the USART's on the
line's IDLE and the channel's on the half and full marks - is left with
the housekeeping (the receive errors read and cleared through ICR, a
channel a transfer error stopped started again with the view cleared)
and with the edge a ring with no publish step cannot give by itself:
true when bytes stand in a ring the consumer had looked at and found
empty since the last true. `consume()` there answers whether the run was intact, and
`rx_overruns()` counts the laps a consumer lost.

### The two verbs a full-duplex bus needs

`DmaTxEngine::start_fixed(cell, n)` sends the SAME cell `n` times and
`DmaRxEngine::start_discard(cell, n)` throws `n` elements into one -
the memory pointer simply does not increment, MINC being the one bit
the verb ORs into the kept word. The cell's type is the beat, as a
span's element is. They exist because a full-duplex bus has no
half-transaction: the transmit side of a READ must still put something
on the wire to make the clock run, and the receive side of a WRITE must
still be drained or the peripheral overruns. `st/spi_v3.hpp`'s engined
host is their first user (a null `tx` feeds all-ones from a held
half-word, a null `rx` drains into a held sink; a byte beat reads and
writes the cell's low byte): its requests on the engines with one buffer
or none are their proof on the STM32G0B1 ([spi_v3.md](spi_v3.md),
"Against a second board").

### One example per use

Each block is an excerpt: the buffers, the timers and the USART's pins are
the program's, brought up as their own pages say, and each vector name is
the program's to bind (the vectors, the timers and the platform's name here are
the STM32G0B1's).

Memory to memory - no peripheral, no request, runs on the enable:

```cpp
using Copy = brio::DmaCopyEngine<1, 1>;
Copy::arm();                                  // the clock, no request, the word
(void)Copy::copy(dst_words, src_words, 512);  // 512 words, word beats
extern "C" void DMA1_Channel1_IRQHandler() {
    const uint8_t f = Copy::service();
    if ((f & Copy::flag_error) != 0u) { (void)Copy::abandon(); }
    else if ((f & Copy::flag_complete) != 0u) { (void)Copy::complete(); }
}
// or, armed with brio::DmaIrq::error_only: while (!Copy::poll()) {}
```

A waveform played for ever, with the CPU out of the path - an engine a
program arms itself, so the program claims its channel for the request
it hands (below, "One owner a channel"):

```cpp
using Player = brio::DmaLoopEngine<1, 1, uint32_t>;
static_assert(brio::dma_claim<brio::DmaSlotId<1, 1>,
                              brio::DmaOwner<brio::DmaPeriph::tim, 2, brio::DmaSignal::update>>);
Player::arm(Tim2::ccr_address(0), Tim2::dma_update_request());
Tim2::interrupts(Tim2::update_dma, true);
Player::start(duty_table, 8);          // and that is all: CIRC does the rest
extern "C" void DMA1_Channel1_IRQHandler() {
    if ((Player::service() & Player::flag_complete) != 0u) { (void)Player::complete(); }
}
```

A sampled stream into a `BlockRelay`:

```cpp
using Source = brio::DmaPingPongEngine<1, 4, uint32_t>;
static_assert(brio::dma_claim<brio::DmaSlotId<1, 4>,
                              brio::DmaOwner<brio::DmaPeriph::tim, 3, brio::DmaSignal::update>>);
using Relay  = brio::BlockRelay<brio::Stm32g0Platform<>, Subs, Source>;
Source::arm(&TIM2->CNT, Tim3::dma_update_request());
Source::start(buffer_a, buffer_b, 32);
// in the channel's handler, after Source::complete():
brio::post<Relay>(brio::BlockDone{});
```

A USART that moves its bytes without the CPU - the engine parameters are
empty by default and cost an engineless image nothing; the receive side is
the ring above:

```cpp
using Serial = brio::Uart<2, pins, 64, 256,
                          brio::DmaTxEngine<1, 6>, brio::DmaRxEngine<1, 7>>;
extern "C" void DMA1_Ch4_7_DMA2_Ch1_5_DMAMUX1_OVR_IRQHandler() {
    // a block sent, or the ring's half or full mark: the edge on true
    if (Serial::dma_isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
extern "C" void USART2_LPUART2_IRQHandler() {
    // the line's IDLE, a receive error: the edge on true
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
```

A receive ring any peripheral fills, read in place:

```cpp
uint8_t rx_ring[256];
using Rx   = brio::DmaRxEngine<1, 5>;
static_assert(brio::dma_claim<brio::DmaSlotId<1, 5>,
                              brio::DmaOwner<brio::DmaPeriph::usart, 3, brio::DmaSignal::rx>>);
using View = brio::HardwareRing<rx_ring, Rx>;
Rx::arm(brio::Usart<3>::rx_data_address(), brio::Usart<3>::dma_rx_request(), rx_ring);
Rx::start();
// the channel's handler: Rx::count_marks(Rx::service());   (the laps both marks show)
const auto run = View::read_span();   // the bytes where the channel wrote them
const bool intact = View::consume(static_cast<uint32_t>(run.size()));
```

## One owner a channel

The ownership rule ([design/dma.md](../design/dma.md), "The ownership
rule") on this controller. A slot is a channel, `DmaSlotId<c, ch>`,
numbered from one as the silicon numbers it. The request is the owner's,
never part of the key: one request on two channels is the other half of the
check. Who claims, all at compile time through
`util/dma_owner.hpp`, at no byte and no cycle:

- **a transport, for the engines it is given**: `Uart` and `LpUart` claim
  their channels for the instance's transmit and receive
  (`DmaOwner<DmaPeriph::usart, n, ...>`, `lpuart` for an LPUART),
  `SpiHost` and `I2cHost` for theirs, in the class body, so a second owner
  on either channel, or the same request on another channel through a
  second transport type, does not compile. One host used at two element
  widths, or one peripheral under two transport types, is one owner and
  compiles;
- **`DmaCopyEngine<n, ch>`, for itself**: no request paces a copy, so the
  engine claims its channel for its own tag, `DmaCopyOwner<n, ch>`;
- **the program, for every engine it arms itself and every channel it
  programs through `DmaChannel`**: `DmaTxEngine`, `DmaRxEngine`,
  `DmaLoopEngine` and `DmaPingPongEngine` learn their request at `arm()`,
  at run time, so they claim nothing; a program that arms one names the
  request in a claim beside it (the examples above). One that programs a
  channel by hand does the same where a peripheral paces the channel, and
  names a tag of its own, any empty class, one tag a channel, where none
  does.

What a part's channel count leaves room for is on [the STM32G0's
page](../stm32g0/dma.md); the STM32G4 has at least twelve channels. On a CH32
the wiring decides more than the count, and each family's page has the table of
what excludes what.

## The block stream

`util/block_stream.hpp` is a fixed point a controller's stream
machinery is measured against, so that friction shows up as "this
concept does not fit" instead of as silent divergence
(`docs/design/block-stream.md`). Both concepts are satisfied here as
written, and the measurements are what say why.

**`BlockPlayer` fits circular mode exactly, and gains by it.** A
controller with no circular mode re-arms a loop from a completion
interrupt: one interrupt per lap, and a window at every lap boundary in
which the peripheral is unserved. Here CCR.CIRC reloads
CNDTR and both current address registers in hardware, so the interrupt at
the wrap only COUNTS the lap. Measured on the STM32G0B1: a circular channel with its
interrupt DISARMED and its NVIC line masked was still enabled 25 ms
later with CNDTR moving, and the captured block was self-checking to the
tick. The sentence in the design doc that says a player "publishes
nothing per lap and `laps()` moving is the one fact that says the stream
is alive" is exactly right here - and cheaper than on a controller that
has to re-arm. An interrupt held off for more than a lap leaves the count
short, the stream untouched: the flag is one bit, whatever wrapped under it.

**`BlockSource` does NOT fit circular mode, and the reason is the
doctrine rather than the API.** Circular plus the half-transfer flag
looks like a ping-pong for free: one buffer, two halves, HT and TC as the
two edges. It cannot honour the contract's central trade - "an overrun
means the source SKIPPED a block rather than tear one" - because A
CIRCULAR CHANNEL NEVER STOPS. When the caller still holds the half the
controller is about to write, the only moment software could intervene is
the interrupt AFTER the edge, and by then the controller has already
begun writing that half. The tear happens while the software is deciding
not to allow it, and it is invisible: nothing in the block says which of
its elements belong to this lap and which to the next.

Measured on the STM32G0B1 at 64 MHz, with a handler whose whole body is "disable the channel and
read CNDTR" at the half-transfer edge:

| request rate | elements already written into the next half when the handler stopped the channel |
|---|---|
| 10 kHz | 0 |
| 2 MHz | 6 |

So under CIRC the guarantee would be a hope about interrupt latency, and
its failure would be silent. `DmaPingPongEngine` therefore uses a
NON-CIRCULAR channel that stops itself at the end of every block: the
swap into the other buffer happens with the channel idle, and the
guarantee is structural. The suite's letter `k` reads CCR back while the
engine streams and finds CIRC clear.

**What the non-circular choice costs, and why it is smaller here.**
Between a completion and the handler's next `start()` the peripheral is
unserved. On this controller 10.4.3's request is a LEVEL the peripheral
holds until it is acknowledged, so a request raised inside that window is
served LATE rather than lost; what can still be lost is a SECOND arrival
inside one window, and that loss is the peripheral's own overrun flag to
report - which is exactly where the contract already puts it.

**The concepts hold here word for word** (`docs/design/block-stream.md`).
What this implementation makes sharper is their own framing: they are
about BLOCKS and not about DMA, and the proof is that the same two
concepts are met by a controller whose natural streaming mode is the one
the contract cannot use.

## On a CH32

The controller of WCH's CH32V003, CH32V006, CH32V203, CH32V303 and CH32X035 is
this one: the registers, their places and their bits are the ones described
above, the STM32F1's map, under other names (CFGR, CNTR, PADDR, MADDR, INTFR and
INTFCR for CCR, CNDTR, CPAR, CMAR, ISR and IFCR). This page and the driver write
ST's names. The description is held against WCH's device headers by
`test/wch_registers/compare.py`, which reads them from the directory
`$BRIO_WCH_HEADERS` names, for they may not be kept here, and is skipped without
it. What a CH32 does otherwise is asked of the chip's table while the program
compiles (`BdmaV1Book`, `brio/st/bdma_v1.hpp`), so an STM32's code carries none
of it.

### What is otherwise

| the question | the STM32G0 and the STM32G4 | a CH32 |
|---|---|---|
| how a request reaches a channel | a multiplexer, any to any | wired: a transport refuses, while the program compiles, an engine on another channel than its request's |
| `dma_copies_give_way`: does a memory copy share the bus? | after every item, with any channel that asks (10.4.4) | no: what the copy outranks, by level and then by number, moves nothing until the copy ends. Measured on every family |
| `dma_error_holds`: does TEIF hold EN down? | yes (10.4.7) | the manuals say that an error clears EN and no more; the driver clears the flag first on both |
| `dma_held_fields`, `dma_holds_addresses`: what a write leaves as it was while EN is set | every field of CCR but CIRC and the interrupt enables, and the count (10.6.3, 10.6.4); a write to the addresses is forbidden and no more (10.6.5, 10.6.6) | DIR, CIRC, PINC, MINC, the count and both addresses, which can be written only while the channel is off (CH32V003 8.2.1, CH32FV2x_V3x 11.2.1, CH32X035 9.2.1, the note after the configuration steps). Of PSIZE, MSIZE, PL and MEM2MEM the manuals say nothing, and the driver changes none of them while a block runs |
| `dma_page_bytes`: do the addresses wrap? | no | on the CH32V303's DMA1, at 64 KB: a block, a ring or a table that crosses is refused |
| `dma_apart`: channels past the eighth | none | the CH32V303's DMA2 has eleven, the last four in registers and flags of their own |
| `dma_tells_running`: must somebody know which channels run? | no, a channel runs in Sleep | on the CH32V203 and the CH32V303, where Sleep stops the DMA: the table is told before EN rises and after it falls, and keeps the core awake between the two. The CH32V003 and the CH32X035 ask the registers instead (`brio/wch/dma_working.hpp`) |
| the controller's reset | a bit in RCC | none: every register written back to its reset value |
| an address nobody owns | not measured | most end as a block like any other, no error; which, and where an error does come, is on each family's page |

**On a part whose table is told, a block that ends is put down.** EN stays set
after a block on this controller. Where the core must stay awake for a running
channel that would hold it awake for ever, so there the engines' `complete()`
stops the channel, one store more. A program that programs a `DmaChannel` by
hand calls its `stop()`.

### The engines' names, and their verbs

A CH32 program names `DmaChannel`, `DmaTxEngine`, `DmaRxEngine` and
`DmaCopyEngine`, and on the CH32V203 and the CH32V303 `DmaLoopEngine` and
`DmaPingPongEngine` too. They are the classes of this page with the verbs
WCH's families call on top, `brio/wch/dma_engines.hpp`:

- **`arm(data, events, level)`** takes the events that interrupt as a mask of
  the engine's own names (`flag_complete`, `flag_error`), none to leave the
  channel's line off, and no request number. It answers false, the channel
  stopped, for a data register out of step with the engine's element. The
  form with no mask interrupts on both.
- **The claim can be written in `arm()`**: `arm<Owner>(...)` claims the channel
  ("One owner a channel", above). What stands there by default is the family's.
- **`service(word)`** answers from a flag register's word that `block_flags()`
  has read: one load for a transport's two engines.
- **A ring** is bound by `arm(data, storage, level)` or bound and started by
  `arm_ring(...)`; false for a storage the channel cannot run round.
- **`launch()` marks the engine busy itself**, so an owner whose own state says
  that nothing of its is in flight (an I2C host) needs no claim, and `abandon()`
  ends its block like any other; a refused one leaves the engine free.
  `complete()` on the receive
  engine ends a one-shot run, and `harvest()` says how much of it has come.
- **`DmaCopyEngine` ends its own block.** Its `service()` - `isr()` is the same
  body - does `complete()`'s or `abandon()`'s work before it answers, and so
  does a `busy()` that finds the end before the vector does: each block is
  ended once, by whichever comes first, and the other answers nothing. So a
  poll of `busy()` ends with interrupts masked too.
- **`DmaLoopEngine::start()`** is refused while a table plays, and its mark in
  the vector is `lap()`.

A copy on a CH32, complete:

```cpp
using Copy = brio::DmaCopyEngine<1, 1>;       // DmaCopyEngine<1> on a one-controller part
Copy::arm();                                  // low level, interrupting
(void)Copy::copy(dst_words, src_words, 512);
BRIO_CH32_VECTOR(dma1_channel1_handler) { (void)Copy::service(); }
```

### A block source that never stops

`DmaPingPongEngine` on the CH32V203 and the CH32V303 is
`brio/wch/dma_circular_source.hpp`'s: ONE CIRCULAR CHANNEL over both buffers, its
half and full marks the two blocks' ends. "The block stream", above, says why
the version's own source is not circular, and the reason holds: a circular
channel cannot skip a block, so a block held too long is overwritten. Those
parts' converters decide it the other way. They run free with no overrun flag,
so an item lost while a channel is stopped is lost in silence and every later
block starts on another channel of the scanned sequence. This source therefore
counts the tear: a block held past one block's time is written under its holder,
`overruns()` counts it, and its `release()` answers false. `start()` first takes
a request that already stands into a cell nobody reads, so that the first block
begins with the stream's first item, and answers a `DmaStreamStart` that says
what it found. It voids every loan of the stream before.

## The suite

One suite judges the driver for every chip that carries the block,
`test/st/bdma_v1_suite.hpp`. It is written against the block's description, the
manual's and the registers', and it asks nothing of the core that runs it: what
it judges is what was moved, how much, in which order between channels and
which flags stand, and where a handler has to keep up with a stream the suite
measures first what a look at the block costs this core and sets the stream's
rate from it. **No board has run it: it has run on the block's model only.**

On an STM32 it needs no wire. Most letters move memory to memory; those that need a
peripheral's requests take them from a USART in single-wire mode, whose frames
come back on its own receiver inside the chip. A letter is one group of
verdicts, and on a board one command key of the console:

| Letter | What it judges |
|---|---|
| `a` | the registers of every channel: the reset values, a word of its own in each and its complement, the controller's reset; with EN set, the count and whatever else the chip's manual names written and found as they were; on a CH32 the fields its manual does not name are written too, and what became of them is printed |
| `b` | a channel's verbs: what each writes and takes back, and what is refused |
| `c` | every channel of every controller moves a block, and raises its own flags and its own interrupt line and no other |
| `d` | the nine pairs of access widths and both increments, from either side, against 10.4.6's table |
| `e` | the copy engine at its three widths: `copy()` and `fill()`, the end asked for by `poll()`, `stop()` in mid-copy and the next copy; a run misaligned or empty refused, and an `abandon()` with nothing running |
| `f` | the arbiter: four levels, the channel's number between equals, a memory copy that takes turns whatever its level, or on a CH32 one that keeps the bus: there what it outranks may move an item for each access of the core to the controller between two readings, three, against more than 64 of the first |
| `g` | a transfer error: the channel down, held down while TEIF stands, up again after it is cleared; what each engine tells of it, and the next block of the copy and of the transmitter |
| `h` | the transmit and the receive engine, a run at a time: the three widths, a cell in place of a run, the claim, the refusals. Of a beat wider than the requester's data register the bytes above the register are printed and not judged |
| `i` | the receive engine's ring: the laps against the count register, two marks at one entry, a restart |
| `j` | one table played for ever: its laps, its place, a table of one element, a fault and the start in phase after it |
| `k` | two buffers in turn: every block whole and in order, both held, the stall counted and the way back |
| `l` | a transmit block given up at 64 moments: one end each, `complete()` or `abandon()`; what the wire carried is the run's beginning, and the whole of a run that ended; nothing moves after; the next block is whole; and `stop()` at many moments around a block's end, some before it and some after, against a handler that starts the next one: nothing is left running on an engine that says it is free |
| `m` | a requester that stops asking in the middle of a block: the channel waits where it was, and goes on from there |
| `n` | flags nobody armed, and two channels on one vector |
| `o` | two controllers at once, where the chip has two |
| `p` | where the table is told of running channels: told before every enable and after every end, by each engine's way out |
| `q` | where the addresses wrap: a block, a ring and a table across the page's end refused; a block that ends there, one that begins there and a cell before it moved; the same span moved whole by a controller that does not wrap |

`p` and `q` do not exist on a chip whose table answers neither. A CH32 runs the
same suite with these letters after it (`test/wch/dma_engines_suite.hpp`):

| Letter | What it judges |
|---|---|
| `r` | a transport's two engines by the verbs above: the mask of events, `arm()`'s refusals, the claim given back, a launch with no claim given up like any other, the two forms of `start()`, the levels |
| `s` | the copy that ends itself, by its vector and by a poll of `busy()`, and by the two at once, the poll put from before the end to after it |
| `t` | the player, refused while it plays |
| `u` | a channel by hand: the gate it opens, the configuration read back, an address out of step refused |
| `v` | whether any channel works |
| `w` | two buffers under one circular channel, on the parts that have that source |
| `x` | a block to and from a hole of the memory map |
| `y` | the platform's idle with a channel at work, on a board alone |

There the requester is SPI1 as a host, whose requests are wired to channels 2
and 3 of the first controller on every one of these parts, and it hears itself
through **one wire from its MOSI to its MISO**: a CH32V006's USART in
single-wire mode does not receive what it sends.

**On a PC** the suite runs on a model of the block
(`brio/host/sim_bdma_v1.hpp`), written from the manual, at five core speeds.
The model lists each rule of the manual the driver breaks on the way: one is a
failure. Beside the letters the program stages what no board can: an
interrupt at every instant of the races between a verb and the handler, and how
long interrupts stay masked. What this proves is the driver against the
description, not the silicon.

The suite's own strength was measured by breaking the driver on purpose: of 115
changes, each in a place a person gets wrong, the suite and those cases tell
110. One of the other five changes nothing but a register read. Four open a
window where the model, which interrupts at the accesses to a register and at
once, cannot step in: a guard taken away from `DmaTxEngine::abandon()` and from
`DmaPingPongEngine::release()`, the player's flag raised after its channel, the
two buffers' stream put down after its channel.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_bdma_v1)
build-cmake/host/test_st_bdma_v1
```

The CH32's letters and the version's own run on models of two of its shapes,
`test_wch_dma_one` (one controller of seven channels, nobody told) and
`test_wch_dma_two` (two controllers, the last four channels apart, the page, the
table told), with the races between a poll and a vector, and between the table's
count and a block given up, staged at every instant. `sim_dma_wch.hpp` has their
rules. Of 140 changes to what a CH32 adds, the larger chip's program tells 137.
The other three are a guard taken away from the circular source's `release()`,
the same blind spot; CIRC not looked at by the question whether a channel works,
the count of a circular channel never being seen at zero; and the table left told
after an enable the silicon refused, which no manual of these parts describes.

**On a board** the suite is the application `test_st_bdma_v1` of the family's
project, whose source names the USART and its pad, or SPI1's two pads on a CH32.
`brio flash` writes it, and `brio run <board> z` runs every letter and counts
the verdicts.

**What it leaves out**: the costs, which `bench_stm32` measures; the engines
inside a transport, which are that transport's to judge; `BlockRelay` in a
kernel (`test/test_block_stream/` judges it with no DMA); the core's Sleep and
Stop; the errata.

## Bench findings

Measured on the STM32G0B1RE at 64 MHz unless a line names another chip, with no
wires. No figure here is an STM32G4's or a CH32's - the CH32's are on their
families' pages - and none comes from the suite above, which no board has run.

**A REQUEST IS A LEVEL SERVED ON ENABLE, NOT AN EDGE LATCHED ON THE
RISE** - the reason this driver has no `kick()`, on any peripheral: the engined SPI host
kicks nothing either, and its data phase moves whole with the channels
merely enabled. Staged on USART1 brought up with its pads never claimed
(so nothing leaves the die) and TXE therefore standing: a channel armed
over that standing request moved its whole four-byte block with no
software trigger of any kind, and the control - the same channel over the
same standing TXE with CR3.DMAT clear - moved nothing at all.

**Two memory-to-memory channels ALTERNATE, and the software priority
does not enter into it.** 10.4.4 says so in a clause easy to read past:
re-arbitration between every single transfer, and "the DMA arbiter
automatically alternates and grants the other highest-priority requested
channel, WHICH MAY BE OF LOWER PRIORITY than the memory-to-memory
channel". Measured over 512-word blocks: at the first finish the loser
was within 2 to 5 of the winner in ALL THREE arrangements - very-high
against low, low against very-high, and equal. A priority obeyed would have put the very-high channel a whole
block ahead. Channel 1 was ahead every time, including when it was the
low-priority channel; it is both the lower number and the channel enabled
first, so this does not show which of the two put it there.

**The level between two paced channels did not show.** Two channels
over-requested by timers at 32 million update events a second each, five times
the throughput measured below, finished within one or two counts of each other
whichever way their levels were set.

**ONE COPY STARVES NOTHING; TWO DO, AND THE LEVEL IS WHAT KEEPS A RING
FIRST**. The alternation above is between a memory-to-
memory channel and ANY other requester, so a single copy of any length
never starved USART2's receive ring (16 KB copies, 127 character times at
921600, lost nothing). Two copies launched together on channels 4 and 5
alternate with EACH OTHER, and a ring on channel 7 at their level waits
for the pair: 2.6 character times at 115200 with 2 KB copies, 3.7 to 22
at 921600 with 256 B to 2 KB ones (ten runs of each letter on the
STM32G0B1RE, a PC sending).
At the ring's default `very_high` the same pairs starved nothing - every
byte of three 2.5 s legs in sequence, no overrun, no kick of the FIFO's
cure; told `rx_priority = low`, the ring was starved for real and the
receive FIFO's kick absorbed every starvation up to nine characters with
no byte lost, and past that every gap was counted ([the STM32G0's USART page](../stm32g0/usart.md),
"The receive FIFO under a starved channel", has the table). The pair ran
its blocks at about 3.5 cycles a byte each, the two together.

**A RELEASED REQUESTER HOLDS NOTHING HERE, AND THE RESET AT `init()`
TAKES THE ONE THING THAT COMES BACK**. [design/dma.md](../design/dma.md)'s release contract: a transport's `release()`
gates its block and pulses no reset, its `init()` starts from the reset
line. Under
one owner a channel, a request held across a release can reach only that
owner's channel, and only when the owner is initialized again.
Measured with USART1's transmit (TXE behind DMAT), SPI1's transmit (TXE
behind TXDMAEN) and TIM3's update (one software update behind UDE), each
brought up with its request standing and no channel listening, then
released, then DMA1's channel 5 routed to the same request and enabled
over four bytes into the requester's own register, the shape of the
owner's channel; where the clock was gated it is opened again afterwards
and the count read once more. Items moved,
before / after the clock reopened, on the STM32G0B1RE:

| the release | USART1_TX | SPI1_TX | TIM3_UP |
|---|---|---|---|
| A: the contract - the DMA enable left set, clock gated, no reset, then `init()`'s first step, the clock opened and the reset pulsed, before the channel | 0 / 0 | 0 / 0 | 0 / 0 |
| ... and the owner brought up again, its block on the channel | 4 | 4 | 1 |
| B: DMA enable cleared, clock gated, no reset | 0 / 0 | 0 / 0 | 0 / 0 |
| C: the control - as A with the reset at init removed: the DMA enable left SET, clock gated, then opened, no reset | 0 / 0 | 0 / 4 | 0 / 1 |
| D: DMA enable cleared, clock left on, no reset | 0 / 0 | 0 / 0 | 0 / 0 |
| E: nothing released (the detector's control) | 2 / 2 | 4 / 4 | 1 / 1 |

Unlike the CH32V203's, a gated block here withdraws its request, and so
does a DMA enable cleared with the clock on: nothing reaches a channel
while the gate is closed. What does survive is a DMA ENABLE LEFT SET: the
moment anything opens the block's clock again without a reset, SPI1 asks
again for every frame and TIM3 serves its pending update (USART1 asked
for nothing, its UE being clear) - C, the control. Most transports'
`release()` leaves that enable set: the USART and LPUART tasks, the SPI
host and client, the I2C resource and the ADC, whose `release()` does not
touch CFGR1.DMAEN. The DAC's `release()` clears its channels and
the timers' clears DIER, so the TIM3 column, with UDE left set,
is a worst case staged by hand. Their `init()` opens the clock and pulses
the reset before it configures the block or arms a channel, which clears
every enable: A, the request gone and the owner's block exact. THE
DIRECTION MATTERS TO THE DETECTOR: USART1's standing transmit request
moved nothing into a channel reading a RAM cell into RAM and two items
into one writing TDR (the second into the shift register, then the wire's
pace), so the detector's channel writes where the owner's channel would.

**Throughput.** 512 words (2048 bytes) memory to memory in 2658 to 2693
cycles = 5.19 to 5.26 cycles a word, about 49 MB/s at 64 MHz - the two
AHB accesses 10.4.3 describes for every single transfer plus the
re-arbitration 10.4.4 places between the transfers of a memory-to-memory
block. The chapter gives no cycle figure, so the cost is printed and how
it divides is not claimed. `bench_stm32`'s letter `d` measures 5.00 a word by
the difference of two sizes, the call and the poll around the block
taken out.

**Table 51's alignment rules hold as printed.** A byte source into a
halfword destination is ZERO-EXTENDED, one item per address step of two
(0xC0 reads back 0x00C0); a word source into a byte destination keeps the
LOW byte of each word (0x11110003 reads back 0x03) - a truncation, not an
error. PINC clear turns a block into a FILL.

**A transfer error is exactly what 10.4.7 promises.** A read of
0x30000000 - between the SRAM and the peripherals, belonging to nobody -
raised TEIF and GIF together and the channel came back DISABLED with
nothing in software having noticed first. EN could not be set again
until TEIF was cleared, and could immediately after.

**A flag nobody armed stands anyway.** The hardware sets HTIF, TCIF and TEIF
whatever CCR's enables say; `service()` reports and clears what is armed alone,
so a poller still finds a completion nobody asked to be interrupted for, and a
handler on a vector two channels share cannot take its neighbour's.

**In Sleep and in Stop** the controller follows HCLK, which Sleep keeps and
Stop takes away.

**A channel keeps running with the CPU asleep.** A 512-word block
armed with its completion interrupt, then WFI: the transfer finishes,
its own completion is what wakes the core, and the destination is
exact. So the DMA is a way to spend a Sleep, not a thing that stops
with it.

**A channel is FROZEN by a Stop, not broken by it.** A TIM6-paced
stream at 10 kHz, CNDTR read on both sides of a 60 ms Stop 1 woken
by an LPTIM1 compare on LSE: 391 before, 391 on the wake, 382 a
millisecond later. Not one request was served while HCLK was down
and the very same block goes on afterwards.

**A request of one peripheral can move data between two others** (10.4.5's
first sense): TIM6's update paced a channel that read TIM3's compare register
and wrote TIM4's, both increments off. It is two addresses and a request
number, and nothing in the driver names the arrangement.

**The receive engine as a ring**, on the STM32G0B1. USART1 in single-wire
half duplex hears every byte it sends (33.5.15), so its two engines -
transmit on channel 2, receive on channel 3 in the circular shape over a
64-byte ring - make a loop with no second board, at 1 Mbaud. ON THE
PAIRED DESK PA9 also carries the link wire to the far board's receive
pad, and an open-drain loop's rise on the pull-up into that load gives
out below 1 Mbaud ([the STM32G0's USART page](../stm32g0/usart.md)); so the loop's single wire is
DRIVEN (`single_wire_push_pull`: push-pull while a frame goes out, the
pull-up holding it between frames) and every figure below is a paired
board's, the far board on a console that leaves its pad hi-Z. The ring under a foreign sender's clock is
on the USART's page ([the STM32G0's USART page](../stm32g0/usart.md), "Against a far
board"):

- At rest the channel is CIRCULAR, its count the ring's 64, the lap's
  completion, the half lap and the error armed.
- **4096 bytes came back byte-exact in 40986 us against 40960 of wire**,
  read where the channel wrote them, through 64 laps each counted once
  by its own completion (a restart would have zeroed the count), with no
  ring overrun, no ORE and no fault.
- **The loop's rate is the rate asked**, which the loop itself cannot
  tell, one divisor serving both ends: 1024 frames through the transmit
  engine, timed from the first `write_bulk()` to TC against their time
  at 1 Mbaud, read **1001 thousandths** (the divisor 64 is
  exact, its neighbours read 984 and 1015): the 16-byte
  transmit ring keeps the wire busy.
- **A burst with the consumer away loses nothing.** With the tail at 40
  of the 64, 60 bytes landed with nobody reading, harvesting or
  re-arming, and all 60 read back exact - the ring wrapped the storage by
  itself. The same stimulus on the ONE-SHOT shape (a run to the end of
  the storage, re-armed by a poll) delivered 22 of the 60: the
  run ended with the storage, the receiver's FIFO and RDR took a few
  more, and ORE stood over the rest.
- **A consumer a lap behind is told and the stream goes on.** 80 bytes
  with nobody reading: ONE overrun counted, nothing of the lapped bytes
  delivered (the view skips rather than tears), the next 20 exact - and
  no ORE: the silicon lost nothing, the consumer did.
- **The edge comes from the vectors** over a ring nobody publishes into:
  the line's IDLE tells once for bytes landing on a ring the consumer had
  drained, a `harvest()` asked after it hears nothing new, a
  consumer that has not drained is not told again, the next byte after a
  drain is an edge again.
- **What a harvest costs**, best of eight on the ruler with the ruler's
  own 65..68 cycles taken out: 65..71 cycles with the consumer told and
  still reading, 102..122 on a drained ring (the look at the producer
  included; two builds differing by one store on the restart path read
  102..105 and 122, the slower with the look behind a backward branch -
  the same instructions, so the 20 cycles are the fetch at two wait
  states, measured and not dissected); a poll over the one-shot
  shape on the same stimulus - the
  receive errors, `take()`, the re-arm test - costs 115..125. In the
  release listing (`-Os`, a transport with both engines) `harvest()` is
  252 bytes and runs about 20 instructions on the told path, about 45
  with the look (the ring's `waiting()`, which writes nothing), three
  peripheral reads at most (USART ISR, CCR, CNDTR), against
  244 bytes, a 136-byte re-arm and about 50 instructions on the quiet
  path of a poll over the one-shot shape. The cost moved to the consumer: a run
  read costs two looks, `HardwareRing::read_span()` 112 bytes and
  `consume()` 88 against `Ring`'s index loads, and a lap costs one
  completion interrupt (the ISR load, one IFCR store, the count) - every
  64 bytes at this ring's size.

### The engines' cost (`bench_stm32` letter `d`)

On the Nucleo-G0B1RE at 64 MHz, the lines in
[../design/benchmark.md](../design/benchmark.md)'s grammar, each the best
of eight runs: `wall` from before the start to the completion seen by the
waiting loop, the completion an interrupt and the wait the masked idle
path. `launch` is the start call alone, timed with interrupts masked
(one ruler read, some 62 cycles, is in it). The wire of a memory
operation is one word in two cycles, 10.4.3's read and write - the same
128 MB/s as the core's own copy floor.

| op | n | wall | busy | irq | isr | launch | x |
|---|---|---|---|---|---|---|---|
| copy | 16 | 595 | 421 | 1 | 93 | 166 | 74.37 |
| copy | 256 | 809 | 423 | 1 | 93 | 166 | 6.32 |
| copy | 4096 | 5609 | 423 | 1 | 93 | 166 | 2.73 |
| fill | 16 | 583 | 409 | 1 | 93 | 154 | 72.87 |
| fill | 256 | 797 | 411 | 1 | 93 | 154 | 6.22 |
| fill | 4096 | 5597 | 411 | 1 | 93 | 154 | 2.73 |
| paced | 1024 | 164340 | 776 | 3 | 181 | 125 | 1.00 |

- **5.00 cycles a word**, copy and fill alike, by the difference of the
  4096- and the 256-byte walls: a fill is no cheaper, because the
  channel reads its cell once a beat. That is 0.8 bytes a cycle, where
  the runtime's own memcpy and memset of 4096 bytes (letter `m`, x 1.41
  and x 1.58 of the core's floors) move 1.42 and 2.53: the core copies
  1.8 times and fills 3.2 times faster than the channel. What a copy
  engine buys is the core given back - 423 cycles of busy for a
  4096-byte block that walls 5609.
- **The fixed cost of a block is some 480 cycles**: the launch (~100
  net of the ruler), the completion's entry and handler (93 with the
  meter's stamps), the WFI's wake and the waiting loop's turn with the
  idle window's own two ruler reads. A 16-byte block is all fixed cost;
  its wall is the launch, the window and the wake around a transfer of
  twenty cycles.
- **`paced`**: 256 words from a table into one cell on TIM3's update at
  100 kHz (`DmaTxEngine<1, 4, uint32_t>`): the wall is the 256 periods
  (163 840 cycles) plus 500 - the launch, the completion, the wake and
  the timer stopped. The timer and the ruler count the same HCLK, and
  the spread of the eight walls is 0 cycles: the last word lands on the
  same cycle every run. A run whose completion lands behind a SysTick
  handler reads 93 more - the moment the completion is SEEN moves, not
  the pace. One completion interrupt a block (the other two are the
  SysTick's), 776 cycles of busy for 2.6 ms.
- **The SPI host's engines** have their numbers in [spi_v3.md](spi_v3.md):
  the same 16 cycles a byte as the wire at PCLK/2, with both widths of
  frame, and 991 to 1016 cycles of fixed cost a transaction.

## Not covered yet

Driver gaps:

- **Peripheral to peripheral** has no engine: a program writes it with
  `DmaChannel`'s verbs, as measured above.
- **No linked list and no repeated block**, because the controller has none: a
  channel is one block, and the only repetition it offers is CIRC.
- **No one-shot burst vocabulary** in `util/`, a finite capture started and
  stopped: nothing on this controller asks for one
  ([design/block-stream.md](../design/block-stream.md) says why).

Implemented but not bench-verified - it compiles for every part, but no silicon
has run it:

- **the driver in this form and the suite, on any board.** The figures above
  were measured on the STM32G0 with the family's own driver, whose engines this
  one carries.
- **the STM32G4.** Every figure on this page is another chip's.
- **the CH32 with this driver.** The figures on their pages were measured with
  a driver of each family's own, which writes the same registers with the same
  32-bit accesses.
- **`count_marks()` finding two marks at one entry**, the ring at a half-word or
  a word beat, and the ring's restart after a transfer error: the suite's
  letters `g` and `i` judge the first two, on the model alone so far; the third
  needs an address no transport hands an engine.

Measured, and repeated by no test:

- a request that stands before the channel is enabled, of a USART, an SPI and a
  timer; what each of the three holds across its release;
- a receive ring starved by two copies, and the FIFO's cure;
- a channel in Sleep and in Stop;
- a converter's or a timer's stream through `DmaPingPongEngine` and
  `DmaLoopEngine`; `BlockRelay` over the first in a kernel;
- peripheral to peripheral;
- the throughput beside anything but `bench_stm32`'s.

Findings left open, with what would settle them:

- **the cost of an item is measured and not explained to the cycle**: 5.00
  cycles a word memory to memory, against two bus accesses and a re-arbitration
  the chapter names and does not time. ST's application note on this
  controller's timing, AN2548, would say; it has not been read.
- **which of the two orders wins between equal copies**, the channel's number
  or the enable that came first: the same measurement with channel 2 enabled
  first would tell. On the model it is the number, 10.4.4's word.
