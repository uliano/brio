# DMA (STM32F4)

This document is for a programmer who wants data moved without the CPU:
a block of memory copied or filled, a peripheral's register fed from a
buffer or drained into one, a serial line's bytes landing in a ring. The
STM32F4 has two DMA controllers of eight streams each, and
`stm32f4/dma.hpp` holds them in four layers: `Dma<n>`, one controller
(its clock, its reset, its flag registers); `DmaStream<n, s>`, one
stream's registers under the chapter's enable discipline, for a program
that drives a stream by hand; `DmaTxEngine` and `DmaRxEngine`, the
engines a transport takes as template parameters (an engine, in brio, is a
driver layer that drives one stream and moves a run - a buffer and its
length - into or out of a peripheral's register; the `Uart` transport has
two optional engine parameters, the SPI and I2C hosts a pair each); and
`DmaCopyEngine`, copy and fill from memory to memory on DMA2. Most
programs meet the engines only as template arguments of a transport
([usart.md](usart.md), [spi.md](spi.md)); this page is where their
rules and their cost are.

The smallest use, the first block of "How to use it" below, a copy and a
fill with no peripheral involved:

```cpp
using Copier = brio::DmaCopyEngine<2, 4>;   // any DMA2 stream: no request is involved
Copier::arm(brio::DmaPriority::high);
(void)Copier::copy(frame_out, frame_in, 1024);          // 1024 uint32_t: word beats
while (Copier::busy()) { }
static uint16_t background = 0x001F;                     // the fill's cell: in memory, kept until done
(void)Copier::fill(pixels, &background, 320 * 40);      // half-word beats
while (Copier::busy()) { }
```

Line by line: `Copier` names a copy engine on DMA2's stream 4 - a copy
answers no peripheral's request, so any DMA2 stream serves, and a DMA1
stream does not compile; `arm()` is the binding, done once: it opens the
controller's clock, stops the stream, sets its FIFO up and keeps the
stream's configuration word, at the priority given; `copy()` starts a
block of 1024 elements of the arrays' own type (`uint32_t` here, so each
bus access moves a word) and returns at once, false and nothing started
while a block runs, for an empty block or one past 65535 elements, or
for an address not aligned on its element; `busy()` reads the stream's
flags and stays true until the block has ended; `fill()` writes 320 x 40
copies of the half-word `background` holds into `pixels`, reading that
cell at every beat.

What decides correctness even there. A stream belongs to one owner for
the whole image: the request it serves, or a tag where no peripheral paces
it. A second owner does not compile where both are claimed: a transport and
a copy engine claim by themselves, as this copy does, and an engine or a
stream a program drives itself claims nothing until the program writes the
claim ("One owner a stream"). The buffers are lent to the
stream: `frame_in`, `frame_out`, `pixels` and the fill's cell stay in
place and untouched from the start until `busy()` answers false, and
nothing checks it. A buffer the stream writes needs the compiler told
before the program reads it back, because the compiler sees only an address
handed to a register and may keep the old bytes in a register of its own:
a `volatile` read, or a compiler fence between the completion and the read
("Bench findings" below). An address no DMA master reaches - the
core-coupled memory at 0x1000 0000 - ends the block with a transfer
error, which `busy()` counts in `faults()`. The engine's state is not
guarded by a mask, so only one context may call an engine's verbs. And the
level is a choice with a cost: a copy arms at `low` by default because three
copies ranked above a receive ring on the same controller starve it (measured
below), so an excerpt that arms one at `high`, as this one does, is a
program's decision to weigh.

## Documents of record

RM0090 Rev 22 ch. 10, and its twins RM0390 Rev 6 ch. 9
and RM0383 Rev 4 ch. 9 - one IP, three manuals, identical register by
register. What differs between them is the request mapping: RM0090's
tables 43 and 44, RM0390's 28 and 29, RM0383's 27 and 28 are three
different tables, and RM0386 Rev 6's 29 and 30 (F469/F479) and RM0368
Rev 5's 28 and 29 (F401) two more, read for the forced choices ("One
owner a stream"). Errata: neither ES0206 Rev 24 nor ES0298 Rev 8 has a DMA
section at all (their items with "DMA" in the title are the DAC's request
behaviour, that chapter's business); ES0287 Rev 6 has one item about this
controller, 2.2.11, quoted below. ES0206 2.2.7 / ES0298 2.2.7, the delay
after an RCC clock enable, reaches every peripheral and is answered in
`stm32f4/clock.hpp`. Driver: `stm32f4/dma.hpp`; the per-part request cells
and the presence facts are in `stm32f4/device_tables.hpp` (the reserve:
the table of what each part has, read off the device header, with the
facts no header carries keyed on the device-select define). Bench suite:
`test_stm32f4_dma`, and `test_stm32f4_serial` letter g for a receive
ring against copies on its own controller (a letter is one command key
of the suite's console and the group of verdicts it runs, `z` the key
that runs them all, unless a letter is said to run by name, its own key alone). Family fixture
`test/family_stm32f4/dma.cpp` plus nine negatives under `brio check
stm32f4`, three of them the ownership check's.

## What the silicon does

**A stream is the unit, and a channel is only a multiplexer input.** Two
controllers, eight streams each; a stream owns a FIFO, a priority, a pair
of memory pointers, a counter and a vector of its own, and it selects one
of eight request lines with `SxCR.CHSEL` (10.3.3). That is the opposite
economy of the STM32G0's controller, where a channel is the unit and a
multiplexer points it at any of 77 request lines: here **a peripheral can
be served by the one to three (controller, stream, channel) cells the request
mapping gives it, and by no other**. The mapping is a fixed wiring per part
class and no device header carries it, so it is keyed on the device-select
define in the reserve exactly as the frequency ladders are - and only for
the four part classes whose manual was read. A part outside them has no
table, and an engine on it is refused rather than run on a guessed channel.

**The tables really do differ.** USART1, USART2, USART3, UART4, UART5 and
USART6 sit on the same cells in RM0090 and RM0390; RM0383 adds a second
receive cell for USART2 (DMA1 stream 7, channel 6) that no other manual
shows, and RM0090's channel 5 rows for UART7 and UART8 are marked
"available on STM32F42xxx and STM32F43xxx only". An instance the part does
not bond has no cells whatever its class's table says about the number.

**Only DMA2 can move memory to memory, and no register says so.** DMA1's
AHB peripheral port is not connected to the bus matrix (figures 33 and 34,
note 1 under each), so the port that would be a memory-to-memory transfer's
source cannot reach a memory at all. Nothing in DMA1's registers refuses
the mode - the stream would simply take a bus error - so the refusal is the
driver's, at compile time where the controller is a template argument and
at run time where the configuration is a value.

**The FIFO is a configuration, not a buffer the caller sees.** Four words
per stream, a threshold of a quarter, a half, three quarters or full, and
table 49's list of which (memory burst, threshold, memory width) triples
the silicon accepts. The rest are not merely unwise: the stream raises
FEIF **at the enable** and clears its own EN (10.3.18). The rule behind the
table is arithmetic - the threshold in bytes must be a whole number of
memory bursts, and a burst must fit in the four-word FIFO - and the driver
carries the arithmetic rather than the table, which is what lets the family
fixture assert all forty-eight cells against it. The note under the table
is the second half: with a peripheral burst that fills the whole FIFO
(`PBURST x PSIZE` = 16 bytes), a three-quarter threshold underruns for
ever, and it is refused too.

**Direct mode is the FIFO switched off** (`SxFCR.DMDIS` clear, the reset
state), and it costs three things: the two widths must be equal and are
PSIZE's (MSIZE is *don't care* and forced by hardware), neither port may
burst, and memory-to-memory is forbidden outright (10.3.12). What it buys
is the shortest path from a request to a single beat, which is what a byte
transport wants - and what both engines here use.

**A request is a level served on enable.** 10.3.2's handshake is the
STM32G0's: the peripheral drives its request, the controller acknowledges,
the peripheral releases. A stream enabled while its peripheral's request
already stands is served at once, so there is no software-trigger register
on this controller and no verb here to kick a stalled first beat.

**EN is not a switch, it is a request - in both directions.** A write of 0
takes effect only when the current transfer has finished and, on a
peripheral-to-memory or memory-to-memory stream, when the FIFO has been
flushed into the destination (10.3.14) - so `EN` reads back 1 until then,
and **the flush sets TCIF**, which means a caller that reads the flags
after an abort sees a completion that is really an abort - and, with TCIE
standing, a vector that runs one. So `DmaStream::stop()` disarms the
stream's interrupts before it aborts and clears the flags after, and an
owner drops the block it has in flight before it stops the stream (a
transmit engine's `stop()` takes the block's end first, as `abandon()`
does; the transports drop their own flag). A write of 1 is
not visible to the load that follows it either (measured; see the findings
below).

**SxNDTR counts peripheral-side items** (10.3.10) whichever side the
peripheral port is on, and it is a live register readable at any time. That
is what makes a receive engine's "how much has arrived" one register read
and a subtraction, with nothing suspended - and, on a circular stream, what
makes the count register a ring's producer index: it decrements after the
datum is stored (10.3.2's three operations, the post-decrement last), and
in direct mode a datum is "immediately drained and stored into the
destination" (10.3.6), so a count read says only what memory holds. Where
the two ports have different widths the controller packs, and table 48 is
the price: with PSIZE below MSIZE the last memory access would be
incomplete unless NDT divides by MSIZE/PSIZE.

**Suspend and resume is supported here** (10.3.14), unlike on the STM32G0's
controller where the chapter forbids it: disable, wait for EN to read 0,
read SxNDTR, advance the addresses, write the remainder, enable again. The
driver offers the pieces and no verb that pretends to do it, because only
the caller knows how its addresses advance.

**Circular mode reloads SxNDTR and both addresses in hardware** (10.3.8),
and the double buffer (10.3.9) is circular mode with two memory pointers
that the hardware swaps at every end of transaction - `SxCR.CT` says which
is current, and setting DBM forces CIRC whatever CIRC says. The one write
into an address register a running stream allows is the half it is not
using: with CT = 0 only M1AR, with CT = 1 only M0AR, and **the wrong one
sets TEIF and disables the stream**. Circular mode is forbidden with
memory-to-memory and with the peripheral flow controller; a circular block
with a memory burst must be a whole number of bursts, or "the DMA behavior
and data integrity are not guaranteed".

**The peripheral can be the flow controller** (`SxCR.PFCTRL`, 10.3.15) for
the one peripheral of this family that can signal an end of transfer: the
SDIO. NDTR is then forced to 0xFFFF at the enable whatever was written, and
the count transferred is 0xFFFF minus what remains.

**Five flags per stream, in two registers and out through two more.**
LISR carries streams 0..3 and HISR streams 4..7, six bits per stream with
bit 1 reserved, the four groups at 0, 6, 16 and 22 - the shifts do not
tile, which is why the driver's shift is a table. LIFCR and HIFCR are the
write-one-to-clear twins, write-only and bit-independent, so clearing one
stream's flags is a single store and never a read-modify-write. There is no
global bit as on the STM32G0, and therefore none of that controller's
erratum about clearing it.

**The arbiter ranks streams, port by port.** Each controller arbitrates
its eight streams for each of its two AHB ports separately - "based on
their priority for each of the two AHB master ports" - by SxCR.PL's four
levels, the lower stream number winning between equals (10.3.4); a burst
is indivisible, "AHB transfers are locked" for its beats (10.3.11). The
two controllers meet only in the bus matrix, whose arbitration "uses a
round-robin algorithm" (RM0090 2.1.10). Nothing in the chapter says how
long a lower stream can wait behind a higher one that never stops asking
- the copy - and the bench findings below measure it.

**Errors come in three kinds and only two of them stop the stream**
(10.3.18). TEIF is a bus error on a read or a write, or a write into the
wrong memory address register under the double buffer, and the hardware
clears EN with it; FEIF raised by an illegal burst/threshold pair at the
enable does the same; FEIF raised by an overrun or underrun, and DMEIF (a
direct-mode request arriving before the previous datum reached memory,
peripheral-to-memory with MINC clear), leave the stream running, because no
data is lost when they happen.

**ES0287 2.2.11, the F411's alone**: DMA2 managing concurrent AHB and APB2
requests can perform a transfer over its peripheral port several times,
corrupting what a QUADSPI, an FSMC or a GPIO register receives. The
workaround is to put such a destination on the memory port instead. This
driver can express that - DIR names which side is the source and the two
ends are separate arguments - but cannot choose it: only the application
knows what its addresses are. Stated as an obligation on the caller.

## Types and verbs

The driver owns the FABRIC - the block, the streams, the FIFO, the flags,
the vectors - and NOT the request vocabulary: it takes a plain channel
number and knows nothing about USARTs. A peripheral publishes its own cells
of the request mapping, and `stm32f4/usart.hpp` checks an engine's
(controller, stream, channel) against them at compile time.

- Vocabulary: `DmaWidth` (`byte`/`half`/`word`) + `dma_width_bytes` +
  `dma_width_of<Elem>()`; `DmaPriority`; `DmaDirection`
  (`peripheral_to_memory` / `memory_to_peripheral` / `memory_to_memory`);
  `DmaBurst` (`single`/`incr4`/`incr8`/`incr16`) + `dma_burst_beats`;
  `DmaFifoThreshold` + `dma_fifo_threshold_bytes`; `DmaFifoStatus`;
  `DmaFlag` (`fifo_error`, `direct_mode_error`, `transfer_error`, `half`,
  `complete`, `all`, `errors`); `dma_flow_control_count`.
- `DmaStreamConfig` and `dma_stream_config_valid(config, controller)` -
  table 50's combinations and table 49's cells as one predicate;
  `dma_fifo_burst_valid(...)` is table 49 on its own.
- `DmaTransfer` (both ends, the double buffer's second memory, the count)
  and `dma_transfer_valid(transfer, controller)` - table 48, the
  alignments, the circular burst rule; `dma_address_aligned`.
- `Dma<n>` - `instance`, `streams`, `memory_to_memory`, `regs()`,
  `bus_clock(on)` / `bus_clock()`, `init()`, `reset()`, `low_flags()` /
  `high_flags()` / `stream_flags(s)`, `flag_shift(s)`, `clear(s, mask)`,
  `irq(s)`.
- `DmaStream<n, s>` - `controller`, `index`, `memory_to_memory_capable`,
  `regs()`, `irq()`; `enabled()` / `enable()` / `abort(spins)`;
  `configure(config)` / `control()` / `fifo_control()`; the read-backs
  `channel()`, `circular()`, `priority()`, `double_buffer()`, `flow_controlled()`,
  `direct_mode()`, `direction()`, `fifo_status()`; `set_count()` /
  `count()`, `set_peripheral()`, `set_memory()`, `set_memory1()`;
  `current_target_is_m1()` / `set_idle_buffer(address)`; `prepare(t)` /
  `load(t)` / `trigger()`; `flags()` / `flag(mask)` / `clear(mask)` /
  `arm(mask, on)` / `armed()` / `isr()`; `progress(programmed)`; `stop()`.
- `dma_control_word(config)`, `dma_fifo_word(config)`, `dma_beat_word(w)`
  - SxCR's configuration fields, SxFCR's two and a beat's PSIZE/MSIZE pair
  as words: `configure()` writes them, an engine computes its own once.
- `DmaTxEngine<n, s, ch, Elem>` and `DmaRxEngine<n, s, ch, Elem>` - what
  the engine parameters of `stm32f4/usart.hpp`'s `Uart` and the bus hosts take, with the
  other strata's surface: `present`, `controller`, `stream`, `channel`,
  `width` and `element` (the WIDEST beat the binding takes),
  `flag_complete` / `flag_half` / `flag_error` / `flag_fifo_error`,
  `service()`, `arm(data, priority, interrupts)`, `start()` over a span of
  bytes, half-words or words up to the element, `start_fixed()` (transmit)
  and `start_discard()` (receive) over a cell of each width, `claim()`,
  `mark_busy()` (the flag alone, for an owner whose own state says no
  block of its is in flight, an I2C host) and `start_claimed()` (transmit),
  `take()` / `idle()` / `full()` /
  `capacity()` / `taken()` (receive), `complete()` / `busy()` /
  `in_flight()` (transmit), `progress()`, `abandon()`, `faults()` /
  `clear_faults()`, `stop()`. The receive engine's CIRCULAR shape:
  `arm(data, ring, priority)` over a whole span of bytes, half-words or
  words up to the element (the binding and the only start), its ISR body
  `service_ring()`, and `remaining()` / `laps()` - the two functions that
  make the engine util/ring.hpp's `RingCounter`, the producer a
  `HardwareRing` over the same storage reads.
- `DmaCopyEngine<n, s>` - copy and fill on a DMA2 stream, the surface
  every family's copy engine has: `arm(priority)`, `copy(dst, src, n)` and
  `fill(dst, cell, n)` over `n` elements of a byte, a half-word or a word
  (the element is the beat, the fill's cell an element in memory),
  `busy()`, `abandon()`, `faults()`; `controller`, `stream`. Refused at
  compile time on DMA1.
- In `stm32f4/dma_engine.hpp`, beside `NoDmaEngine`, the empty engine
  parameter, what a driver names without including the controller:
  `DmaPriority` (the level an engine arms at, by docs/design/dma.md's
  rule), `DmaInterrupts` (`completion`, `errors_only`, `none`) and
  `dma_max_items` (65535, SxNDTR's sixteen bits).
- The engines' levels, by DIRECTION as defaults: `DmaRxEngine` in both
  shapes `very_high` (its peripheral overruns), `DmaTxEngine` `high` (its
  peripheral waits), `DmaCopyEngine` `low` (no request paces it); the raw
  `DmaStreamConfig` keeps SxCR.PL's reset value, `low`. Every transport
  names its own at the call: the `Uart`'s receive ring at
  `UartOptions::rx_priority` (`very_high` by default) and its transmit at
  `high` ([usart.md](usart.md)), the SPI host's receive `very_high` and
  transmit `high` ([spi.md](spi.md)), the I2C and FMPI2C hosts' two at
  `high` - their bus stretches SCL rather than overrun, a read's last byte
  apart, which stretches nothing ([i2c.md](i2c.md), [fmpi2c.md](fmpi2c.md)). A DAC stream is the exception a program ranks
  itself: a DMA underrun "disables" the DAC's transfers until both ends
  are re-initialized (RM0090 14.3.7), so it does not only slow
  ([dac.md](dac.md)).
- In the reserve (`stm32f4/device_tables.hpp`): `dma_base`, `dma_present`,
  `dma_streams`, `dma_channels`, `dma_fifo_words`, `dma_stream_base`,
  `dma_stream_present`, `dma_clock_mask`, `dma_reset_mask`,
  `dma_stream_irq`, `dma_memory_to_memory_capable`, `DmaPlacement` /
  `DmaPlacements`, `usart_dma_placements`, `usart_dma_placement_valid`.

## The engines against the chapter

**Two moments, and 10.3.17's procedure says which step is which.**
`arm()` is the BINDING and runs once: the controller's gate opened, the
stream stopped, step 2 (SxPAR), step 8 (SxFCR) and steps 5, 7 and 9
(SxCR: the channel, the priority, the direction, the interrupt enables) -
the configuration word kept in the engine, because a block needs it
back. A block start is steps 1, 3, 4 and 10 and nothing else: the flags
cleared in one store, SxM0AR, SxNDTR, EN. SxCR's configuration is
COMPARED with the word the block needs - its beat and its memory
increment are the block's own - and stored only where it differs, so a
run of bytes after a run of bytes stores four registers and reads one.
ST's library stores five a block and reads SxCR three times
(`HAL_DMA_Start_IT`: NDTR, PAR, M0AR, IFCR, and SxCR read-modify-written
for DBM, the enables and EN).

**A block start never waits.** An engine's own stream between two blocks
is already stopped: EN falls in hardware at the end of a non-circular
block (10.3.13) and at a transfer error (10.5.5), and `abandon()` and
`stop()` wait for it themselves. So a start reads SxCR once, BEFORE any
store, and REFUSES while EN stands - no poll, which is what lets a
transport mask its test of the engine alone, the run-time `claim()` - and nothing reads SxCR after the EN
store (the wedge below).

**The beat is the element of the run.** `Elem` is the widest beat the
binding allows - the width of the register the stream is pointed at -
and a start takes a span of any narrower element too: one engine pair
carries an SPI's bytes and its half-word frames, the width from the
span's type. An address not aligned on its element is refused (10.3.6);
the SPI host asks first and answers such a request `spi_rejected`.

**The receive engine has two shapes, and the stream decides which a
consumer wants.** A BOUNDED block - the data phase of a bus read, a block
of conversions - is the one-shot shape above: a start a block, the
completion its end. An UNBOUNDED stream - a serial line - is the CIRCULAR
shape: `arm(data, ring, priority)` points the stream at the caller's whole
storage with CIRC set, and that binding is the only start there will be,
because under CIRC "the number of data items to be transferred is
automatically reloaded ... and the DMA requests continue to be served"
(10.3.8). Nothing re-arms the stream between two laps, so there is no
moment at which a byte can arrive with the receiver unserved. The engine
is then a `RingCounter`: `remaining()` is SxNDTR read live and `laps()`
the laps its ISR body `service_ring()` has counted - the completion flag
the end of a lap, raised as the count reaches zero, so the lap count lags
the counter by the handler's latency, the order util/ring.hpp's
`HardwareRing` is built on. The half-transfer flag is armed always, and
the two marks are counted together: a flag latches any number of wraps,
so a handler held for a lap and more finds one completion for two, and
the half mark is what tells it. The full mark alone is one lap, the half
mark alone none, and both at one entry two, one more than they prove,
which the view reads as an overrun and skips (util/ring.hpp's
`ring_laps_of_marks()`, [ring.md](../design/ring.md), "A handler held
past half a lap"). The price is a skip for a hold past half a lap even
when nothing was lost, so a ring is sized for its half lap to outlast
the handler's worst hold-off. The count costs the vector little, read in
the release listing of `test_stm32f4_dma` on the STM32F411CE (the count
inline in the vector, no call): an entry with the half mark alone tests
and branches, two instructions and no store of `laps()`; one with the
full mark runs nine - the test and branch, the load, a test of the half
mark, an IT block of two conditional moves choosing one lap or two, the
add and the store. The same marks are a byte transport's
receive edge: a stream that never falls silent tells its consumer twice
a lap. What the circular shape cannot do is wait for
a consumer: one that falls a lap behind is written over, and the view
counts that as its overrun and skips. Its own ISR body, so the one-shot
shape's drivers pay nothing for a count they have no use for.

**What the chapter offers, and what the engines take of it:**

| the controller's offer | taken? | why |
|---|---|---|
| a register file per stream, every field write-protected while EN is set | yes, written at the binding and compared per block | the configuration is constant for a binding (10.3.17's steps 5-9) |
| PSIZE/MSIZE, three widths | yes, per block from the run's element | the frame is the beat; one pair of streams serves both frame sizes |
| direct mode | yes, the transfer engines | "an immediate and single transfer after each DMA request" (10.3.12) is a peripheral register's shape |
| the FIFO, threshold and bursts (table 49) | the copy engine alone | memory to memory forbids direct mode (10.3.12), and sixteen-byte bursts are a third faster; a transport's runs have no length the burst rules could rely on |
| circular mode, NDTR reloaded (10.3.8) | the receive engine's second shape | an unbounded stream (a serial line) wants a ring the stream never stops writing: SxNDTR is the producer index of a `HardwareRing` ([ring.md](../design/ring.md)), the completion the lap; the transmit side and a bounded block keep the one-shot shape |
| the half-transfer flag | always, at the circular binding | the two marks tell a handler held past half a lap, whose one completion flag may stand for two wraps, and `service_ring()` counts them as laps, so a binding without the half mark would count a missed lap as none; they are also the receive edge of a stream with no silence in it, a byte transport's, the USART's idle line being the edge of one that pauses ([usart.md](usart.md)); the cost is a second interrupt a lap |
| the double buffer (10.3.9) | declined | a `BlockSource`, born with its first block user (below) |
| a software trigger or a chain | none on this controller | memory to memory starts on EN; no stream triggers another |
| the gate (RCC_AHB1ENR) | once, at the binding | ES0206 2.2.7's read-back costs an AHB round trip every time it is paid |
| write-one-to-clear flag registers (10.5.3) | one store a block | no read-modify-write, safe from any context |
| the four priority levels and the stream-number tie (10.3.4) | yes, by direction, each transport naming its own | what a starved peripheral loses decides the level (docs/design/dma.md); a receive ring armed low beside three copies loses bytes, at very_high nothing (bench findings) |
| the interrupt enables | chosen once (`DmaInterrupts`) | the SPI's transmit stream needs only its errors - the receive block's end proves the transmit block's |
| memory to memory (DMA2) | `DmaCopyEngine` | copy and fill, the beat the element, the bursts from the addresses |
| a timer's request through CHSEL | the paced transfer (bench letter d) | TIM1_UP on DMA2 stream 5, channel 6 - a cell of every manual's table |
| the peripheral flow controller (10.3.15) | declined | the SDIO is the one peripheral that can drive it, and this stratum has no SDIO driver |

**The controller's gate is opened by the stream's configuring verbs**, the
way `stm32f4/pin.hpp`'s port clock is: a caller cannot forget it, and a
program that configures no stream pays for none of it. `Dma<n>::init()` is
for the case where the block is wanted before any stream is.

## One owner a stream

The ownership rule ([design/dma.md](../design/dma.md), "The ownership
rule") on this controller. A slot is a STREAM, `DmaSlotId<c, s>`: DMA1's
or DMA2's stream 0 to 7, never the channel cell CHSEL picks on it - two
cells of one stream cannot run at once (RM0090 10.3.3), so they are one
slot, and USART1's transmit (DMA2 stream 7, cell 4) and QUADSPI (stream 7,
cell 3) are two owners of one stream. Who claims, all at compile time
through `util/dma_owner.hpp`, at no byte and no cycle:

- **a transport, for the engines it is given**: `Uart` claims its
  streams for the instance's transmit and receive (`DmaOwner<DmaPeriph::
  usart, n, ...>`, the UARTs under the same kind), `SpiHost`, `I2cHost`
  and `FmpI2cHost` theirs, in the class body - so a second owner on a
  stream, whatever its cell, or a request on a second stream through a
  second transport type (SPI1's transmit has streams 3 and 5 of DMA2)
  does not compile. One host used at two element widths, or one
  peripheral under two transport types, is one owner and compiles;
- **`DmaCopyEngine<2, s>`, for itself**: no request paces a copy, so the
  engine claims its stream for its own tag, `DmaCopyOwner<2, s>`;
- **the program, for every engine it arms itself and every stream it
  drives through `DmaStream`**: an engine given to no transport - a
  converter's or a DAC's stream ([adc.md](adc.md), [dac.md](dac.md)), a
  paced transfer - and a stream a peripheral paces by hand are claimed by
  number for that request, `dma_claim<DmaSlotId<c, s>, DmaOwner<...>>`; a
  stream no peripheral paces takes a tag of the program's own, any empty
  class, one tag a stream (the examples below). `dma_engine_claim<E,
  Owner>()`, the helper the transports use in their class bodies, names the
  engine's type, so outside a class body it can move the image with no
  instruction changed (`util/dma_owner.hpp`).

What the map leaves to choose is the cell, and with it the instance: each
request is wired to one to three (stream, cell) pairs, so two requests
whose every cell lies on one stream exclude each other, and only another
instance separates them. The choices that forces, read off RM0090 tables
43 and 44 (the F405 class without the rows of their note 1, the F42x/F43x
with them), RM0390 tables 28 and 29 (F446), RM0383 tables 27 and 28
(F411), RM0368 tables 28 and 29 (F401) and RM0386 tables 29 and 30
(F469/F479). A pair where one request has a second cell is not listed, the
cell separating them, and neither is a timer's request: a stream bound to
one timer also excludes what shares it (TIM6_UP against USART3's receive on
DMA1 S1; TIM4_UP against USART2's transmit and DAC channel 2 on DMA1 S6, in
the manuals above), and no driver here takes an engine for a timer:

| parts | stream | on DMA, this ... | ... forbids |
|---|---|---|---|
| F405 class, F42x/F43x, F446, F469/F479 | DMA1 S5 | DAC channel 1 | USART2's receive (on the F446, FMPI2C1's transmit too) |
| F405 class, F42x/F43x, F446, F469/F479 | DMA1 S6 | DAC channel 2 | USART2's transmit (F42x/F43x, F469/F479: UART8's receive too; F446: SPDIFRX's control flow) |
| F405 class, F42x/F43x, F446, F469/F479 | DMA1 S4 | SPI2's transmit | I2C3's transmit and UART4's transmit |
| every part with I2C2 and UART5 | DMA1 S7 | I2C2's transmit | UART5's transmit |
| F405 class, F42x/F43x, F469/F479 | DMA1 S2 | I2C3's receive | UART4's receive |
| F446 | DMA1 S2 | FMPI2C1's receive | UART4's receive |
| F42x/F43x, F469/F479 | DMA1 S0, S1, S3, S6 | UART8's transmit; UART7's transmit; UART7's receive; UART8's receive | UART5's receive; USART3's receive; SPI2's receive; USART2's transmit |
| F446, F469/F479 | DMA2 S7 | QUADSPI | USART1's transmit (USART6's has S6 and S7) |
| F446 | DMA1 S1 | SPDIFRX's data | USART3's receive |
| F437, F439, F479 | DMA2 S5, S6, S7 | CRYP's output; CRYP's input; HASH's input | SPI6's transmit; SPI6's receive; USART1's transmit |
| F415, F417 | DMA2 S7 | HASH's input | USART1's transmit |

The SPDIFRX, CRYP and HASH rows are silicon no driver here takes an
engine for. Counted over the uses most programs combine - a console UART
with both engines, an SPI host's two, one converter stream, one DAC
stream, one timer-paced stream, a second UART with both engines and an
I2C host's transmit - every class with a manual on the desk places them
all at once (sixteen streams and the second cells most of these requests
have leave room). The F410, F412 and F413/F423 are unread. The one pair no
choice separates is the F479's QUADSPI and HASH's input, both wired to
DMA2's stream 7 alone (RM0386 table 30).

## How to use it

**A copy and a fill** - memory to memory on a DMA2 stream, polled:

```cpp
using Copier = brio::DmaCopyEngine<2, 4>;   // any DMA2 stream: no request is involved
Copier::arm(brio::DmaPriority::high);
(void)Copier::copy(frame_out, frame_in, 1024);          // 1024 uint32_t: word beats
while (Copier::busy()) { }
static uint16_t background = 0x001F;                     // the fill's cell: in memory, kept until done
(void)Copier::fill(pixels, &background, 320 * 40);      // half-word beats
while (Copier::busy()) { }
```

**The same with the stream's verbs** - every field the caller's, the
general and validating `load()`:

```cpp
using Copy = brio::DmaStream<2, 0>;
struct CopyHand {};                    // the stream is programmed by hand: a tag owns it
static_assert(brio::dma_claim<brio::DmaSlotId<2, 0>, CopyHand>);
brio::DmaTransfer t{};
t.peripheral = source;                 // SxPAR is the SOURCE here
t.memory = destination;
t.count = 2048;
t.config.direction = brio::DmaDirection::memory_to_memory;
t.config.peripheral_increment = true;
t.config.memory_increment = true;
t.config.use_fifo = true;              // direct mode is forbidden in this mode
t.config.fifo_threshold = brio::DmaFifoThreshold::full;
t.config.memory_burst = brio::DmaBurst::incr4;
t.config.peripheral_burst = brio::DmaBurst::incr4;
if (Copy::load(t)) {
    while (!Copy::flag(brio::DmaFlag::complete)) { }
    Copy::clear(brio::DmaFlag::all);
}
```

**A console whose bytes leave and arrive without the CPU** - the two
engine parameters of `Uart`, given the cells
USART1's requests are wired to; the receive engine runs circular over the
transport's whole receive ring ([usart.md](usart.md)):

```cpp
using Tx = brio::DmaTxEngine<2, 7, 4>;     // DMA2 stream 7, channel 4
using Rx = brio::DmaRxEngine<2, 2, 4>;     // DMA2 stream 2, channel 4
using Serial = brio::Uart<1, console_pins, 64, 256, Tx, Rx>;

// The edge comes from three vectors: the USART's (an idle line, a
// burst's first frame) and the two streams' (the lap's marks).
extern "C" void USART1_IRQHandler() {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
extern "C" void DMA2_Stream7_IRQHandler() {
    if (Serial::dma_isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
extern "C" void DMA2_Stream2_IRQHandler() {
    if (Serial::dma_isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}

Serial::init(clock, 115200);
brio::print(serial, "this goes out through a stream", brio::crlf);
```

**A ring the stream writes for ever** - the receive engine's circular
shape under any peripheral, read through the view whose producer it is:

```cpp
using Rx = brio::DmaRxEngine<2, 2, 4>;          // USART1's receive cell
static_assert(brio::dma_claim<brio::DmaSlotId<2, 2>,
                              brio::DmaOwner<brio::DmaPeriph::usart, 1, brio::DmaSignal::rx>>);
static uint8_t ring[256];                       // a power of two, one lap
using Bytes = brio::HardwareRing<ring, Rx>;     // remaining() and laps() are the producer
extern "C" void DMA2_Stream2_IRQHandler() { (void)Rx::service_ring(); }   // the marks counted as laps

brio::Usart<1>::dma_receive(true);
(void)Rx::arm(brio::Usart<1>::data_address(), std::span<uint8_t>(ring));
Bytes::clear();                                 // the stream starts at ring[0], laps at zero
// the consumer, as often as a lap needs:
const auto run = Bytes::read_span();            // contiguous, never wrapping
use(run);
(void)Bytes::consume(run.size());               // false: the run was written over while held
```

A wrong cell is a compile error naming the tables, and so is a part class
whose manual was not read.

**A table played into a peripheral for ever** - circular mode, with nothing
in the CPU's path between laps:

```cpp
static_assert(brio::dma_claim<brio::DmaSlotId<2, 7>,
                              brio::DmaOwner<brio::DmaPeriph::usart, 1, brio::DmaSignal::tx>>);
brio::DmaTransfer t{};
t.peripheral = brio::Usart<1>::data_address();
t.memory = const_cast<char*>(table);
t.count = sizeof(table);
t.config.channel = 4;
t.config.direction = brio::DmaDirection::memory_to_peripheral;
t.config.circular = true;
t.config.memory_increment = true;
brio::Usart<1>::dma_transmit(true);
(void)brio::DmaStream<2, 7>::load(t);
```

**Two buffers filled in turn** - the double buffer, with the half the
stream is not using replaced under it. This excerpt and the next continue
the block above: `t` is its transfer and `Stream` its `DmaStream<2, 7>`, with
its claim; `second_half`, `next_block`, `buffer` and `length` are the
program's:

```cpp
t.memory1 = second_half;
t.config.double_buffer = true;         // forces circular
(void)Stream::load(t);
// in the handler, on the completion flag - the target has just changed:
(void)Stream::set_idle_buffer(next_block);
```

**Stopping one, and picking it up again** (10.3.14):

```cpp
if (Stream::abort()) {                       // waits for EN to read 0
    const uint16_t left = Stream::count();   // and this is what is left
    t.memory = &buffer[length - left];
    t.count = left;
    (void)Stream::load(t);
}
```

## Bench findings

Unless a finding names its part, the figures are the STM32F429ZI's at 180
MHz (over-drive) and the STM32F469NI's, whose console engines sit on DMA1
(USART3: stream 3 out, stream 1 in, channel 4 both - RM0386 table 29); neither
has run the receive engine's circular shape (the gap list). `test_stm32f4_dma`
runs 112 verdicts in `z` on the STM32F446RE with that shape, and letters u and
p beside `brio stress`. The engines' costs are `bench_stm32f4`'s letter d on
the STM32F446RE at 180 MHz.

**A block start is one read and four stores, 37 cycles.** One
`DmaTxEngine::start()` on an idle stream, timed on the DWT with its read
included: 37 cycles - about twenty instructions inlined into the caller,
SxCR read once, then the flag clear, SxM0AR, SxNDTR and EN, and a fifth
store only when the block's beat or increment differs from the last.
Built from a validated transfer, aborted and reconfigured field by field,
the same start took 647. What that bought where it is spent, measured in
the same letter:

| | the block start rebuilt (647 cycles) | two moments (37 cycles) |
|---|---|---|
| an engined SPI request, wall minus its wire (SCK 22.5 MHz) | 2472 cycles, 2 interrupts | 652 to 664 cycles, 1 interrupt |
| a 16-byte copy, start to completion | 1040 cycles | 86 cycles |
| a transport's masked window | the whole start | the run-time `claim()`: twelve instructions |

The SPI's numbers are spi.md's, the masked window usart.md's. The copy's
row was timed with a bare poll of the completion; the letter's poll
carries a call and a ruler read a turn, and reads 135 cycles for the same
copy.

**The DMA copies memory slower than the core, and frees it.** Word beats
with sixteen-byte bursts at both ports, SRAM to SRAM: 0.87 cycles a byte
at the margin (4096 bytes in 3694 cycles) and a fixed 122 cycles a block,
start to completion, the poll's turn included (a call and a ruler read
each); a fill, its source the caller's cell read single, 1.22 cycles a
byte and 116 fixed. The runtime's memcpy moves the same 4096 bytes in 2878
and memset in 1541 (`bench_stm32f4` letter m).
Against one beat a cycle of the DMA's clock - four bytes a cycle - the
copy runs at 3.6 x: both ports serve one SRAM, so every word is a read
and a write on the same slave, two cycles at best, and the FIFO's
bursts are the rest (the throughput ladder below says the same at 2048
bytes). What the engine buys is the core's time and not the block's.

**A timer-paced stream holds its pace to the tick.** TIM1's update at 1 MHz
moving the timer's own counter (through TIMx_DMAR, the burst base on CNT)
into 256 words: every word reads 3 ticks of 180 MHz after its update - no
spread at all, one interrupt for the block, 186 busy cycles while the core
idled through its 256 us.

**The enable does not read back in the load that follows its store.** This
is the finding that shaped a verb. A store into SxNDTR is visible to the
very next load - zero stale reads, measured - but the EN bit is not: the
load right after the store reads 0 and the one after it reads 1, so a
read-back taken at once reports a running stream as one that refused to
start - and on the STM32F446 that load WEDGES the stream (below).
`DmaStream::enable()` therefore stores EN and reads nothing back, and
letter b's "it starts on the enable alone" is what stands guard over
that.

**A memory-to-memory block is over in microseconds**: 256 bytes take about
1.4 us at 180 MHz, less than the time a print takes to reach the wire, so a
later look at `enabled()` can find the block already done.

**The throughput ladder**, on the STM32F446RE: 2048 bytes SRAM to SRAM,
both ports at the same width and the same burst, threshold full, each
rung timed from the enable to the completion the poll saw (one turn of
it included), every rung run before any is printed:

| beat | single | INCR4 | INCR8 |
|------|--------|-------|-------|
| byte | 8659..8678 cycles (0.23 B/cycle) | 6085 (0.33) | 5315 (0.38) |
| half-word | 4545 (0.45) | 3247 (0.63) | 2863..2873 (0.71) |
| word | 2499 (0.81) | 1839 (1.11) | refused by table 49 |

**The width is worth more than the burst, and both are worth having.** A
word beat moves four bytes for the two bus accesses a byte beat pays for -
3.3x - and bursting both ports on top of that buys another 1.3 to 1.6x.
The fastest legal configuration on this silicon moves 2048 bytes in 1839
core cycles, a byte and a tenth per cycle; the slowest legal one takes
4.7 times as long for the same block.

**All forty-eight cells of table 49 answer as the table says**: twelve
single-burst cells plus eleven bursting ones are accepted (seven at the
byte width, three at the half-word, one at the word), the other twenty-five
are refused before the enable, and every accepted one moves its block
byte-exact with no FIFO error.

**Priority arbitration, measured** on the STM32F446RE, every race run
before any is printed: a 512-byte memory-to-memory block takes 2235
cycles with the controller to itself (2321 at 100 MHz on the STM32F411 -
the DMA's clock is HCLK). Two of them started a few cycles apart finish
in 2367 and 4217 cycles when stream 3 is `very_high` and stream 0 `low` -
and the order follows the PRIORITY and not the stream index, because
reversing the two reverses the result (2279 against 4253; on the
STM32F411 2726 against 4312 and 4299 against 3059). So the loser pays 1.9x
for the company - what sharing two AHB ports costs - and what the winner
pays is within the measurement (2367 and 2279 against 2235 alone, the
second figure for the stream enabled first).

**A load of SxCR in the cycles after the EN store WEDGES the stream - on
the STM32F446 and the STM32F411, every other time.** A memory-to-memory block enabled and
then asked at once whether EN took (a read of SxCR in the instruction
after the store) stops sixteen bytes in on every second block: the FIFO
full, nothing drains, EN standing, no flag, and it stays so until the
controller is reset through the RCC - `abort()` cannot bring EN down.
The same block with the store left alone completes, back to back, as many
times as asked; a read of LISR at once is harmless; ST's library, which
never reads back, never sees it. It looked like a property of the second
block (twenty variants of register sequence, memory, width, stream, clock
and reset all "hung"), until a program built on that library alone ran
the blocks back to back on the same board and the one difference left
was the read-back. The STM32F429 takes the read-back without harm. On the
STM32F411 a `low` stream enabled right after a `very_high` one on the same
controller stalled the same way, FIFO full and EN standing, while its enable
read back; with `enable()` as it stands the suite's back-to-back probe reads
both streams finished on the STM32F446RE. No errata sheet has an item. `enable()` therefore stores
EN and reads nothing back - the one refusal the silicon could make at
that point, 10.3.18's burst against the threshold, is `configure()`'s
before the store - and a program that wants to know whether a stream is
running asks later, as a handler or a poll would anyway. `Dma<n>::init()`
is the way back for a stream a read-back wedged.

**What a copy can starve: one or two copies nothing, three a ring armed
low, nothing a ring at very_high.** `test_stm32f4_serial` letter g on
the STM32F446RE: USART6's receive ring on DMA2's stream 1 at 5.625 and
11.25 Mbaud (a frame every 320 and 160 cycles), fed by the thread one
frame at a time, beside copies of 4 KB restarted the moment they end on
DMA2's streams 0, 4, 5 and 7, all at very_high - the ring armed at its
default level and at `rx_priority = low`; of 4096 frames, over two runs
of the letter at both rates:

| copies | ring at low | ring at very_high |
|---|---|---|
| none | 0 lost | 0 lost |
| two | 0 lost | 0 lost |
| three | all but 2 to 5 of 4096 lost | 0 lost |
| four | all but 1 to 3 of 4096 lost | 0 lost |

Word and byte beats alike. While the ring is starved the USART's vector takes its wait for a frame down
(usart.md), 4 entries a leg, and the thread that feeds the line runs at most 2700
cycles late. So on this controller the level DECIDES CORRECTNESS, and it takes a third copy
where the STM32G0's takes a second; why the third and not the second is
not measured.

**A copy on DMA2 never starves a ring on DMA1.** Letter p on the
STM32F446RE, whose console is USART2 on DMA1: four copies of 4 KB kept
busy on DMA2's streams 3 to 6 for the whole window - some 89000 blocks
a leg - at low and at very_high, the host's stream at 115200 and 921600
into the console's ring: every byte in order, no overrun, the two
controllers meeting only in the bus matrix's round robin.

**A released requester: a gated clock holds a raised request, a cleared
enable or the reset at `init()` withdraws it.** Letter r, no wire. The
release contract (docs/design/dma.md): a transport's `release()` gates
its block and pulses no reset, its `init()` starts from the reset line.
Under one owner a stream, a request held across a release can reach only
that owner's stream, on its own cell, and only when the owner is initialized
again. Four requesters are brought up with their request
standing and no stream listening, released five ways, then a stream on
the requester's own cell is enabled for 12 us (2160 core cycles at 180 MHz), set up to move four items
between memory and the requester's register (and read once more after the
requester's clock reopens, no reset). A live requester moves what it asks for
in that time: one for a timer's single update or a single conversion, two for
a USART (the data register and the shifter, then the wire's pace), all four
for an SPI. Items moved, before / after the clock reopened, on the STM32F446RE:

| release | USART6_TX | SPI1_TX | TIM1_UP | ADC1 |
|---|---|---|---|---|
| A: the contract - the DMA enable left set, gated, no reset, then `init()`'s first step, the clock opened and the reset pulsed (the ADC: CR2 and CR1 cleared with the clock on), before the stream | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| ... and the owner brought up again, its block on the stream | 4 | 4 | 1 | 1 |
| B: the DMA enable cleared, gated | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| C: the control - as A with the reset at init removed: the DMA enable left SET, gated, the stream enabled under the gate, then the clock opened | 1 / 2 | 1 / 2 | 1 / 1 | 1 / 2 |
| D: the DMA enable cleared, clocked | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| E: live (the detector's control) | 2 / 2 | 4 / 4 | 1 / 1 | 1 / 1 |
| F: the ADC's own `release()` (CR2 cleared, then gated) | - | - | - | 0 / 0 |

So THIS controller is neither the CH32V203's nor the STM32G0's: a request
standing when the clock is gated reaches a stream on its cell while the
clock is still off - the stream takes the stray item from the frozen
request line, as the CH32V203's channel does - but clearing the DMA
enable withdraws it, as on the STM32G0. A transport's `release()` closes
the gate over whatever request bit stands, which is C: the `Uart`'s stands
always, and the classic I2C host's only after an abandoned tenure; the FMPI2C host
takes both down at every tenure's end. The SPI
host raises and drops its bits around each block, so one released idle has
none set. The DAC's `release()` clears its channels, which by its own erratum
does not withdraw a pending request ("DMA request not automatically cleared by
clearing DMAEN", ES0206 2.6.1, ES0298 2.7.1), and the timers' clears DIER, so
letter r's TIM1 column, with UDE left set, is a worst case staged by hand.
Their `init()` opens the clock and pulses the reset
before it configures the block or arms a stream - A: nothing moved, and
the owner's block exact. The ADC is the one transport without a reset
line of its own: it is every converter's and the common block's (RM0090
6.3.9), so its `init()` clears CR2 and CR1 with the clock on instead, the
same as B, and its `release()` clears CR2 with the clock on before the
gate - F. QUADSPI has no verb that sets its DMAEN.

**A clear ahead of a beat can leave a stray beat for the next DMA block.** When EN's
clear reaches a stream with no transfer under way, the stream stops with the peripheral's
data unread or still to come. If that register is then read by the core with the
peripheral's DMA enable still up, the next DMA block's start takes a beat by itself, the stray
beat: its count one down with nothing sent. The manual does not describe it, and the peripherals
differ. All on the STM32F446RE, each row a count of stops of the kind the second column names:

| the requester | the clear | DR read with the enable up: stops that left a stray beat | the enable down first |
|---|---|---|---|
| FMPI2C1's receive, DMA1 stream 2 (`test_stm32f4_fmpi2c` letter `r`, its enable let up and EN cleared in the next store) | ahead of the DMA request | 1500 of 1500 | 0 of 1500 |
| the same, under a load past what APB1 takes (letter `v`, which `z` does not run) | over a DMA request not yet granted | 300 of 300, seen as the next read wrong under `i2c_ok`, the host's order changed for a control | 0 of 1500 |
| USART6's receive, DMA2 stream 1 (`test_stm32f4_serial` letter `i`) | any time before the frame's end | 98839 of 98839, a frame left in DR each | 0 of 98559 |
| I2C1's receive, DMA1 stream 0 (`test_stm32f4_i2c` letter `p`) | ahead of the DMA request | 0 of 1500 | 0 of 1500 |

A transfer under way does finish before EN falls, and a DMA request being served is one
([fmpi2c.md](fmpi2c.md)). A program that stops a stream by hand and then reads the peripheral's
data register takes the peripheral's DMA enable down first; that is the order every zero above
ran. The FMPI2C host takes its enable down at EN low; neither the USART's transport nor the classic
I2C host reads a data register over a stream it stopped ([usart.md](usart.md), [i2c.md](i2c.md)).
The SPI host takes both its enables down ahead of any stream's stop, on every end of a request
([spi.md](spi.md)), and no letter stages the stray beat on it (the second list below).

**DMA1 can take all of APB1, and what stands below it then is not served.** A stream of DMA1 pointed
at a timer's counter on APB1, a word to one cell of SRAM, moves at most 1502 beats in 100 us at
180 MHz by itself, one every 12 core cycles however fast it is paced, and two together move no more.
Three or more together reach 2250, 45 MHz at two clocks an access, and no pacing went past it (a sweep
of `test_stm32f4_fmpi2c` letter `u`'s load in a scratch build; the suite's own rows print the rate
of the pacing each one runs). Paced past that figure, three
streams every 5, asking 5400 beats in 100 us, a stream at `high` under them at `very_high` is not
served at all while they stand (letter `v`). Below it, four copies on DMA2 with three paced streams
have held a stream at `high` past twice the wire and three ticks of the tenure ([i2c.md](i2c.md)
has the rows), and made one late against a wire that does not wait for it
([fmpi2c.md](fmpi2c.md)). A timer's gate closed over its raised request, with a stream at
`very_high` left on that cell, seen once with no log kept, does the same with one stream, and
EN's clear on a stream below it ran out `abort()`'s whole bound, 200000 reads of SxCR: the
release contract above is what keeps a correct program out of that.

**The abort's wait is real and short**: EN comes down in 32 core cycles on
an idle stream and 74 on one in the middle of a memory-to-memory block -
the flush - on the STM32F446RE, each span taken masked on the DWT; and the
flush sets TCIF, so an abort looks like a completion to anything that only
reads the flags. SxNDTR then says exactly how much was left (2034 of 2048
in the suite's run), and 10.3.14's resume from that count finishes the
block.

**Circular mode needs no CPU at all**: five laps of a sixteen-byte table
into the console's transmitter, with nothing re-arming anything, NDTR
reloaded to 16 at every wrap, and the half-transfer flag falling exactly at
NDTR = 8.

**The double buffer swaps in hardware and can be re-pointed while it
runs**: four laps, four CT flips, the first from memory 0; the idle half
replaced at the completion of the second lap appears on the third with no
transfer error - `[buffer A]`, `[buffer B]`, `[buffer A]`, `[buffer C]` on
the console.

**A transfer error is a bus error, and the address at 0x1000 0000 is one**:
the core-coupled memory is on the CPU's own D-bus and no DMA master reaches
it (and on the parts without a CCM nothing is mapped there at all). A
memory-to-memory block writing there raises TEIF alone - no FIFO error, no
direct-mode error - the hardware clears EN, and SxNDTR says where the block
died (47 of 64 items left: the FIFO had already absorbed the rest). The
enable says nothing of it: `enable()` stores EN and answers true, so a caller
judges an error by the flags; the stream takes the next block once the
flags are cleared.

**The console's own transmitter is a DMA console**: 575 bytes through the
transmit stream in 50 ms, which is the LINE's time and not the CPU's (a
byte is ten bits at 115200, so the block's own length says 49 ms; the
letter's bound, 48 to 51 ms, is the tick count's millisecond either way,
the truncation and the baud generator's rounding), with no block thrown
away.

**Single-wire half duplex is the wire this family does not need**: with
HDSEL the receiver listens on the transmit pad, so everything the port
sends it also hears - 128 bytes out through the transmit stream and 128
back in through the receive stream, byte for byte, on one pad and no wire.

**A buffer a bus master writes needs the compiler told.** The compiler sees
an address handed to a register as an integer nothing dereferences, and
is free to keep the buffer's old bytes in a register across the
transfer: a value that printed as zero compared equal to the pattern in
the same function said so (measured in the accelerator's chapter, true
of every stream here). A `volatile` read answers it, and so does a compiler
fence between the completion and the read: `HardwareRing` reads plain storage
behind its own fences, and a block read after the kernel delivers its
completion event is behind the event queue's.

**The circular receive loses nothing between laps - and the one-shot one
did lose between runs.** The receive side of an engined `Uart` was a run
of the ring that stopped when it filled and waited for `harvest()` to
start the next; the bytes that arrived in between were lost, the first
one held in DR with ORE raised behind it. Letter u feeds the receive
engine from the host (`brio stress`, its xorshift at three rates for a
second) with the consumer paced by the tick - one look a millisecond, as
a TimeEvent would look - over a ring of 256 bytes, and judges every byte
against the generator, resynchronising over a gap to count it:

| rate | the run re-armed by `harvest()` | the circular stream |
|---|---|---|
| 115200 | 10302 of 10688 in, 386 lost in 73 gaps, the first at byte 257; ORE 73 | 10688 of 10688, no gap, ORE 0 |
| 460800 | 27367 of 30820 in, 3453 lost in 203 gaps; ORE 204 | 30820 of 30820, no gap |
| 921600 | 28705 of 32200 in, 3495 lost in 217 gaps; ORE 218 | 32200 of 32200, no gap |

The run engine's gaps and its ORE counts agree to within one: a gap is a
run that filled before the next look re-armed the stream, the first after
256 bytes (the 255 of the first run and the one DR held while the stream
stood still). The circular stream's received counts are the host's sent
counts to the byte. The half-duplex echo says the same with no wire: 128
bytes through a ring of 64, the run engine reading 127 (the gap at the run
boundary, no flag at all), the circular stream all 128 - two laps counted,
SxNDTR reloaded to 64 by the hardware at the second wrap, and CIRC still
set at the end: nothing re-armed it.

**A lap slept through is counted once and skipped.** 160 bytes through a
ring of 64 with nobody looking: the stream counts three laps, the
consumer's first look finds the tail more than a lap behind the head,
counts ONE overrun and skips to the head (nothing offered), and the 32
bytes sent after it read whole and in order. The run engine in the same
place offered nothing, counted nothing and raised ORE.

**A vector held past a lap loses the lap unseen when only the full mark
is counted.** Letter `o` holds the receive stream's vector under PRIMASK
for 1.5 laps of a 64-byte ring at 115200, from the second lap's last four
bytes, and judges what the ring hands out by content. On the STM32F411CE,
with the lap count taking the completion flag alone, every pass of ten
runs read the same: 96 bytes moved under the mask, the lap count at 2 for
3 wraps, one gap of exactly 64 bytes in what was handed out, and the skip
epoch unmoved. `service_ring()` therefore counts both marks (above).

**What one `harvest()` costs** (the least of three, the ruler's own pair
taken off): 65 core cycles with nothing new and 88 with bytes waiting -
the restart flag, one look of the view (SxNDTR and the lap count) and the
gate, no call and no register of the USART: the edge is the vectors' now
([usart.md](usart.md)), and `harvest()` the same gate asked from the
consumer's side by a driver that still asks.

**The copy engine at every width and every misalignment** (letter `s`):
37 elements - an odd count, so no width divides into whole bursts -
copied at every source and destination offset from 0 to 15 in steps of
the element, and filled at every destination offset: bytes 272 cases of
272, half-words 72 of 72, words 20 of 20 land exact with the sixteen
guard bytes on either side untouched, the ports bursting from a
sixteen-byte boundary and beating singly off one; an element off its
own alignment is refused before anything starts. **`abandon()`** two
microseconds after the first word of a 1024-word block lands stops it
with part of the block landed - the rest could not have: the memory port
moves at most a word a cycle, and 1023 more need 5.7 us - counts it lost,
frees the engine, and the next block copies whole.

**The reset state**: both AHB1 gates closed, every flag register at zero,
every stream's SxCR at zero and SxFCR at 0x21 (the FIFO empty, threshold a
half, direct mode on).

## Not covered yet

Driver gaps, each with its reason:

- **The request mapping beyond the peripherals that use it.** The reserve
  carries the cells of the serial instances, the SPIs, the I2Cs, FMPI2C1,
  the ADCs, the DAC and QUADSPI - the peripherals whose drivers hold an
  engine. The timers' rows, the SDIO's, the SAIs', the DCMI's, CRYP's and
  HASH's and SPDIFRX's are born with the first driver that takes an
  engine there: a row for a peripheral no code can reach is a list
  somebody has to keep. The paced transfer of `bench_stm32f4` names
  TIM1_UP's cell (DMA2 stream 5, channel 6, the same in the three tables)
  by hand.
- **The part classes with no request table in the reserve** (F401, F410,
  F412, F413/F423) refuse an engine, exactly as a clock above the reset
  rate is refused. The F401's manual, RM0368 Rev 5, is on the desk and its
  request map read (tables 28 and 29, the forced choices above): its entry
  is not written because no board here carries the part to run it on.
  RM0401, RM0402 and RM0430 are not on the desk; each would add one
  entry.
- **The block-stream engines** (`util/block_stream.hpp`'s `BlockPlayer` and
  `BlockSource`, which the STM32G0 and the CH32Vx03 have as
  `DmaLoopEngine` / `DmaPingPongEngine`) are not built here. This
  controller's DOUBLE BUFFER is a better ping-pong than either of theirs -
  the hardware swaps the target, so there is no re-arm window and no race
  between a handler and a running stream - and the shape that uses it
  belongs with its first user, not before it.
- **The peripheral flow controller is configurable and untested**: the SDIO
  is the one peripheral of this family that can signal an end of transfer
  (10.3.15), and this stratum has no SDIO driver. The verbs and
  `dma_flow_control_count` are there, and the family fixture prepares such
  a stream; nothing on the bench can make one run.
- **PINCOS with a peripheral burst, and the packing table's exotic rows.**
  `peripheral_increment_fixed4` is written and read back; the increment
  offset it selects only matters for a peripheral whose data registers are
  four bytes apart, which is a peripheral chapter's case.
- **The double buffer's error case is not provoked**: writing the memory
  address register the stream IS using sets TEIF and disables the stream
  (10.3.9). `set_idle_buffer()` makes that unreachable through the driver -
  it reads CT and writes the other one - so there is no path to it, and the
  suite measures the legal write instead.

Implemented but not bench-verified, each with what would measure it:
- What stands a core still under a load near all of APB1. One form is explained and closed: an
  I2C host's event vector re-entering on BTF under a starved stream ([i2c.md](i2c.md)), which leaves the
  core in Handler mode and answers a halt. The two recorded here did not, and stay open. Twice, each on a load of 2250 beats in 100 us or
  near it (four streams every 8 at 2251 in a sweep; three every 12 and the copies with a 1 MHz partner
  and a host's `init()` under it), the core stood in Thread mode with SysTick and USART2 pending until a
  reset. The probe's halt timed out, the probe read the private peripheral bus and the flash and not
  SRAM or the peripherals, and the program counter, sampled through DWT_PCSR, stood on a load from
  the RCC. These are observations with no log kept. They read as the core's System-bus access
  waiting behind a store to APB1, which nothing here establishes. Fifteen runs each of
  `test_stm32f4_fmpi2c` letter `v` and `test_stm32f4_i2c` letter `r`, some 3000 starts of such a load,
  did not repeat it, so those two letters run by their own keys and not under `z`. What load a program
  may keep under is not established beyond this: these two stands were at or near 2250 beats, and
  every row a suite runs under `z` stops at 2120. That load repeated under the independent watchdog,
  with the probe reading what stands at its reset, would measure it.
- The stray beat on the SPI hosts: the order above is read from the code. The orders of
  `test_stm32f4_serial` letter `i` on an SPI's receive stream would measure whether that peripheral
  remembers a DMA request as FMPI2C1 does.

- **FEIF and DMEIF.** Both are implemented (the flag, the enable, the ISR
  body, the accounting). Every burst/threshold pair table 49 forbids is
  refused before the enable, so the configuration's FEIF is never raised; a
  driver that could write SxFCR behind `configure()`'s back would measure it,
  and deliberately is not offered. The direct mode's two (RM0383 9.3.18) can
  rise under an engine: the SPI hosts' receive streams run in direct mode, and
  a request naming no receive buffer pours into one sink byte with MINC clear,
  the one shape DMEIF asks for. `test_stm32f4_spi` letter `e` on the
  STM32F411CE stages it - write-only requests at PCLK2/2 beside copies on DMA2
  at both levels, and requests into a buffer beside the same copies as the
  manual's counter-condition - and takes each stream's flags in the vectors'
  glue before the bodies run; it judges what must hold whatever the silicon
  raises (every request ends within its bound, DMEIF never with MINC set) and
  prints how often DMEIF and FEIF rose. Its runs, ten to twenty, would measure
  the rate; neither flag is enabled by an engine, so neither ends a request.
- **DMA1's streams** are exercised through the F446's console cells and the
  refusals; every measurement of the fabric above runs on DMA2, because
  memory-to-memory is the instrument and DMA1 has not got it. `test_stm32f4_spi`
  letter `d` on the STM32F411CE measures DMA1's own arbitration with two
  peripherals: SPI2's engines on streams 3 and 4 beside TIM2's update request on
  stream 1, whose engine writes a word into TIM2's CCR1 65535 times at that level,
  low, high and very_high in turn. It judges what 9.3.4 promises: beside the hog at
  low every request ends `spi_ok` whole while the hog's block still runs; and at
  every level no request ends `spi_ok` short and every lost frame ends
  `spi_dma_fault`. At high and very_high the outcome rests on whether the hog's
  request, raised again by TIM2 after each acknowledge (9.3.2), stands at every
  arbitration, which the manual does not say: the frames lost and which block ended
  first are printed. Written; its runs, ten to twenty, would measure it.
- **The engines on the other three boards.** Letter d and the suites ran on
  the STM32F446RE; the F429's SPI and I2C suites and the F411's and F469's
  `test_stm32f4_dma` (letters m and n among them, the circular receive on
  DMA2 and on DMA1's other cells) are owed a run with the two-moment
  engines and the circular shape - and letters p and r with the levels and
  the reset at `init()`. On the F429 and the F411 letter p is the stronger
  measurement: their console is USART1, its ring DMA2's stream 2, and the
  four copies share its arbiter.
- **A ring on DMA1 under paced streams.** Every ring measured here is on DMA2. The load
  of paced streams above is measured against the I2C hosts' streams, not against a USART's
  ring on DMA1, whose receive stream would overrun where a host's stretches the bus; USART2
  or USART3 on a stream of DMA1 under letter `u`'s load would measure it.
- **The held request of the I2C and FMPI2C blocks** is not staged: a
  standing request wants a tenure past its address phase. Both start their
  `init()` from the reset, applied by reading from the four requesters
  letter r measures.
- **The contract through the transports' own verbs.** Letter r stages each
  requester's release and `init()` at the register level, in the order the
  transports' `init()` and `release()` take them (read in their code).
  `test_stm32f4_spi` letter `t` on the STM32F411CE runs the verbs themselves on
  the SPI1 host: `release()` 300 us into a block on the engines, `init()`, then a
  block of sixteen frames judged at its receiving end (every frame the MISO pad's
  pulled-down level, where a stray item would read the old frame's) and on the wire
  (SCK's rising edges counted on the pad by its EXTI line: 128, where a stray frame
  would add eight), ten rounds. Written; its runs would measure it. Its first
  verdict, that the released block never completes, stages the order of a
  stop on every round: the abort's TCIF (10.3.14) ends a running block, and
  `DmaStream::stop()` disarms before it aborts and clears after, while the
  host drops its block before its streams stop, so no completion is reported
  for the released block. The UART and I2C transports' verbs are not run this
  way.
- **The circular shape's half-word and word rings, and its restart.**
  `arm(data, ring)` over a span of `uint16_t` or `uint32_t` is compiled
  (the family fixture) and run nowhere - a converter's stream would
  measure it ([adc.md](adc.md)). The transport's re-binding after a
  transfer error stopped the stream is staged by letter `t` on every board
  of the suite: the console's half-duplex ring running, its stream moved
  under the transport to letter j's 0x1000 0000 (disabled with its vector
  held off, SxM0AR rewritten, enabled again), the next byte faulting it,
  the consumer's `harvest()` binding it again on the ring, and 32 bytes
  after it judged by content; its runs would measure it.
- **Both marks counted, the held vector's lap skipped.** `service_ring()`
  counting the two marks with `ring_laps_of_marks()`, with the half mark
  armed at every circular binding, is compiled on every part and run on
  no board; letter `o` on the STM32F411CE would measure it: every gap the
  content shows counted in the skip epoch and three laps counted for the
  three wraps, ten to twenty runs.
- **ES0287 2.2.11** (the F411's DMA2 corruption on concurrent AHB and APB2
  requests) is stated as a caller obligation. Letter `q`, on the STM32F411
  alone, stages it with a GPIO register as the destination: TIM1's update
  paces DMA2 writing PB0's BSRR from a set/reset table, one write every
  10 us, 2000 a run, through the peripheral port and through the memory
  port (the erratum's workaround), beside SPI1's transmit stream at
  PCLK2/2; PB0's edges are counted on its EXTI line, where a write performed
  again after the next one adds two. It judges the controls (no APB2 load,
  and the memory port beside the load: exactly 2000 edges, ten runs each)
  and prints how often the peripheral port beside the load shows more; its
  runs would measure the rate.
- **The read-back wedge of the STM32F446 and the STM32F411, characterized.** It is measured,
  reproduced at will and avoided; how many cycles after the store a load
  of SxCR stays dangerous, and why every other block, are not measured,
  and no errata sheet has an item. Letter `w`, asked for by name, sweeps
  it: the EN store and the SxCR load in one block of assembly with 0 to 12
  sixteen-bit instructions between them, the span from the store to the
  load measured in core cycles on the cycle counter read in the same block
  and printed per row; sixteen memory-to-memory blocks at each distance,
  alone and beside a very_high block on a rival stream (the STM32F411's
  recorded condition), and sixteen of each with no load as the controls. A
  block not complete 100 us after its enable is read (SxCR, its flags, the
  FIFO's status) and counted wedged only with EN standing and no flag, then
  the controller is reset with `Dma<2>::init()` (the way back above) and the
  next block on the stream judged byte-exact. The run says per part whether
  any block wedged. Its runs on the STM32F411CE and the STM32F446RE would
  measure the window in cycles; why every other block stays unexplained.
