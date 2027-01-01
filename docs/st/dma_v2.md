# DMA, version 2 (ST)

This document is for a programmer who wants data moved without the CPU on a
chip that carries version 2 of ST's DMA controller: a block of memory copied or
filled, a peripheral's register fed from a buffer or drained into one, a serial
line's bytes landing in a ring. The controller has eight STREAMS. A stream
moves one block of data items between a peripheral's register and memory, or
between two memories, through a FIFO of four words of its own, and counts the
items as it goes.

The STM32F4 carries the block, two controllers a part. Which peripheral reaches
which stream, the interrupt lines, the errata and every figure measured are on
[the STM32F4's page](../stm32f4/dma.md).

Most programs meet the block only by naming an ENGINE as a template argument of
a transport, the serial port's or a bus's. An engine, in brio, is a driver
class that drives one stream and moves a run - a buffer and its length - into
or out of a peripheral's register. This page is for the program that arms one
itself, and for the rules both live under.

A program includes its family's `dma.hpp` and writes the names that header
gives: `Dma<n>`, `DmaStream<n, s>`, `DmaTxEngine`, `DmaRxEngine`,
`DmaCopyEngine`. The smallest use is a copy and a fill, with no peripheral
involved:

```cpp
using Copier = brio::DmaCopyEngine<2, 4>;   // stream 4 of DMA2, one that can copy memory
Copier::arm(brio::DmaPriority::high);
(void)Copier::copy(frame_out, frame_in, 1024);          // 1024 uint32_t: word beats
while (Copier::busy()) { }
static uint16_t background = 0x001F;                     // the fill's cell: in memory, kept until done
(void)Copier::fill(pixels, &background, 320 * 40);      // half-word beats
while (Copier::busy()) { }
```

`arm()` is the binding, done once: it opens the controller's clock, stops the
stream, sets its FIFO up and keeps the stream's configuration word. `copy()`
starts a block of 1024 elements of the arrays' own type, so each bus access
moves a word, and returns at once. `busy()` reads the stream's flags and stays
true until the block has ended. `fill()` writes 320 x 40 copies of the
half-word `background` holds, reading that cell at every beat.

What decides correctness even there:

- **A stream has one owner in the whole image**, checked when the program
  compiles ("One owner a stream" below). A copy engine and a transport claim
  their streams themselves; a program that arms another engine writes the claim.
- **The buffers are lent to the stream.** Both arrays and the fill's cell stay
  in place and untouched until `busy()` answers false. Nothing checks it.
- **A buffer the stream writes needs the compiler told.** The compiler sees an
  address handed to a register and may keep the buffer's old bytes in a
  register of its own. A `volatile` read answers it, or a compiler fence
  between the completion and the read. The other way needs nothing of the
  program: every start places a compiler fence before the enable, so what was
  stored into a source is there when the stream reads it.
- **A false answer means nothing was started**: a block still runs, the block
  is empty or longer than 65535 elements, an address is null or not aligned on
  its element.
- **An address no DMA access reaches ends the block with a transfer error**,
  which `busy()` counts in `faults()`; `busy()` answers false after it as after
  any other end.
- **The level is a choice with a cost.** A copy arms at `low` by default: no
  request paces it, and copies ranked above a receive ring can starve the ring
  ([design/dma.md](../design/dma.md); measured on [the STM32F4's
  page](../stm32f4/dma.md)).

## Documents of record

| Document | What it gives here |
|---|---|
| RM0090 Rev 22, chapter 10 (STM32F405/407, F415/417, F42x, F43x) | the block; the section and table numbers of this page |
| RM0390 Rev 6 (F446), RM0383 Rev 4 (F411), RM0386 Rev 6 (F469/F479), RM0368 Rev 5 (F401), chapter 9 of each | the same block, the request mapping apart |

Driver: `brio/st/dma_v2.hpp`, over the register description
`brio/st/regs/dma_v2.hpp`; the family's names in `stm32f4/dma.hpp`. The words a
transport needs to name an engine without including the controller
(`DmaPriority`, `DmaInterrupts`, `NoDmaEngine`) are in `stm32f4/dma_engine.hpp`.

Test suite: `test/st/dma_v2_suite.hpp`, one for every chip that carries the
block ("The suite" below).

## What the silicon does

**A stream chooses between eight request lines.** `SxCR.CHSEL` picks one of
eight inputs, the stream's CHANNELS, and which peripheral drives which input is
wired (10.3.3). So a peripheral is served by the few (controller, stream,
channel) cells the part's table gives it and by no other, and an engine has all
three in its type.

**A request is a level, served on enable.** The peripheral raises its request,
the controller acknowledges, the peripheral releases (10.3.2). A stream enabled
while its peripheral already asks is served at once: the controller has no
software trigger, and no verb here kicks a first item.

**A stream's registers are written while EN reads 0** (10.5.5 to 10.5.10). The
one write a running stream takes, beside EN's own clear, is the memory address
the double buffer is not using. The count may be read at any time.

**EN is a request.** Clearing it "is not immediately effective since it is
actually written to 0 once all the current transfers have finished" (10.3.17),
and a stream that writes memory first flushes its FIFO there (10.3.14). EN
reads 1 until then. The stop raises TCIF, so a caller that reads the flags
after it sees a completion that is a stop.

**The FIFO is a configuration, not a buffer the caller sees**: a threshold of a
quarter, a half, three quarters or full, at which it is drained towards memory
or refilled from it. Table 49 says which memory bursts a threshold can feed;
for the others the stream raises FEIF at the enable and disables itself
(10.3.18). The rule under the table is arithmetic: the threshold in bytes is a
whole number of memory bursts, and a burst fits in sixteen bytes. The table's
note adds one more: a peripheral burst that fills the whole FIFO does not go
with a threshold of three quarters.

**Direct mode is the FIFO switched off**, the reset state. One item moves on
each request. Both ports then have one width, neither may burst, and memory to
memory is not allowed (10.3.12).

**The count is in items of the peripheral port** (10.3.10), whichever side that
port is on, and it is decremented after the item's last access (10.3.2). Where
the two ports have different widths the controller packs or unpacks, and with
the peripheral's narrower than the memory's the count must fill the last memory
access (table 48).

**A stopped block can be picked up again** (10.3.14): once EN reads 0 the count
says what is left, and a new block with the addresses advanced and that count
finishes the work.

**Circular mode reloads the count and both addresses in hardware** (10.3.8), and
the double buffer (10.3.9) is circular mode with two memory addresses the
hardware swaps at each end. `SxCR.CT` says which is in use. Writing the one in
use raises TEIF and stops the stream.

**The peripheral can say when the block ends** (`SxCR.PFCTRL`, 10.3.15). The
count is then forced to 0xFFFF at the enable, and what was moved is 0xFFFF
minus what remains.

**The arbiter ranks streams, port by port**: the level first, then the lower
stream number (10.3.4). A burst is not interrupted (10.3.11).

**Three kinds of error, and not all of them stop the stream** (10.3.18). TEIF is
a bus error or the wrong memory address written under the double buffer; the
hardware clears EN with it. FEIF from a burst its threshold cannot feed does the
same. FEIF from an overrun or an underrun of the FIFO, and DMEIF - a direct mode
request that arrives before the last item reached memory, with the memory
address fixed - leave the stream running.

## Types and verbs

- Vocabulary: `DmaWidth`, `DmaDirection`, `DmaBurst`, `DmaFifoThreshold`,
  `DmaFifoStatus`, `DmaFlag` (`fifo_error`, `direct_mode_error`,
  `transfer_error`, `half`, `complete`, and the sets `all` and `errors`);
  `dma_flow_control_count`.
- `DmaStreamConfig` and `dma_stream_config_valid(config, controller)`: table
  50's combinations and table 49's cells as one predicate, and
  `peripheral_increment_fixed4` (PINCOS, the peripheral address stepping by
  four) refused in direct mode or beside a peripheral burst, where the enable
  would clear it and the address step by its width (10.5.5);
  `dma_fifo_burst_valid()` is table 49 alone. `DmaTransfer` and
  `dma_transfer_valid(transfer, controller)` add the addresses' alignment,
  table 48 and 10.3.8's rules for a circular block: its bytes a whole number
  of memory bursts and, where the peripheral port bursts, its count a multiple
  of the burst's beats times the width in bytes. That is the manual's text to
  the letter: INCR4 of half-words asks for a multiple of 8 items. A
  peripheral port of single accesses takes any count. Not checked: a burst
  that crosses a 1 Kbyte boundary, which the hardware does not report either
  (10.3.11). A program that sets bursts by hand aligns its addresses on them.
- `Dma<n>`, one controller: `bus_clock()`, `init()` and `reset()`, which take
  all eight streams back to their reset values; `low_flags()`, `high_flags()`,
  `stream_flags(s)`, `clear(s, mask)`, `irq(s)`.
- `DmaStream<n, s>`, one stream by hand. `load(transfer)` is 10.3.17's whole
  procedure: it checks, stops the stream, clears its flags, writes the block and
  enables it. `prepare()` is the same without the enable and `trigger()` the
  enable alone. The parts: `configure()`, `set_count()`, `set_peripheral()`,
  `set_memory()`, `set_memory1()`, each refused while EN reads 1; `enable()`,
  `abort()`, `stop()`; `arm(mask, on)` and `armed()`, the five interrupt
  enables; `flags()`, `flag()`, `clear()` and `isr()`; `count()` and
  `progress(programmed)`; `set_idle_buffer(address)`, the memory the double
  buffer is not using; and one reader for each mode bit.
- `DmaTxEngine<n, s, ch, Elem>` and `DmaRxEngine<n, s, ch, Elem>`, the pair a
  transport takes. `Elem` is the widest access the binding allows, the width of
  the peripheral's register. `arm(data, priority, interrupts)` binds; `start()`
  takes a span of bytes, half-words or words up to `Elem`, and the span's type
  is the width of the access. `start_fixed()` sends one cell many times and
  `start_discard()` throws many items into one, the two halves a full-duplex
  bus needs when it only reads or only writes. `service()` is the interrupt's
  body: it clears the flags the binding armed, hands them back and acts on
  nothing. The transmitter's block ends with `complete()` or `abandon()`; the
  receiver answers `take()`, `full()` and `idle()`. `faults()` counts what
  `abandon()` dropped, and `stop()` drops a block uncounted.
- `DmaRxEngine`'s second shape, a ring: `arm(data, ring, priority)` over the
  ring's whole storage is the binding and the only start. `service_ring()` is
  its interrupt body, `remaining()` and `laps()` what
  [`HardwareRing`](../design/ring.md) reads.
- `DmaCopyEngine<n, s>`, on a controller that can copy memory:
  `arm(priority)`, `copy(dst, src, n)`, `fill(dst, cell, n)`, `busy()`,
  `abandon()`, `faults()`.

The levels an engine arms at by default follow the rule of
[design/dma.md](../design/dma.md): the receive engine `very_high`, for its
peripheral overruns; the transmit engine `high`, for its peripheral waits; the
copy `low`. A transport names its own.

**Who calls what.** `arm()`, `configure()`, `prepare()`, `load()`, `init()` and
`reset()` are setup verbs. A block is started from an active object's handler or
from its completion's handler; an owner that starts blocks from both puts its
own guard around `claim()` and then calls `start_claimed()`. `service()`,
`service_ring()` and `isr()` run in the stream's vector, which the program
binds. The readings are safe from any context, but for `take()`, which stores
what it has counted and belongs to the context that starts the runs. So are
the copy engine's `busy()` and `abandon()`, a handler that comes in under the
copy's own start included. A transmit engine's `abandon()` is for a block that
has started: between `claim()` and `start_claimed()` there is none.

**What waits.** `abort()`, `stop()`, `abandon()`, `load()`, `prepare()` and an
engine's `arm()` wait for EN to read 0: the access in progress and at most
sixteen bytes of FIFO, bounded by `dma_disable_spins` reads. A block's start
never waits: it refuses while the stream runs. Interrupts are masked for the
taking of a block's end and for the change of a register, never for a wait.

## How the engines use it

**Two moments.** `arm()` writes what is constant for a binding: the clock gate,
the peripheral's address, the FIFO, and the configuration word, which the engine
keeps. A start writes what a block changes: the flags cleared in one store, the
memory address, the count, EN. SxCR is read once, before any store; it is
stored before the enable only when the block's width or its increment differs
from the last block's.

**Nothing reads SxCR right after EN is set.** On two STM32F4 parts that read can
wedge a memory-to-memory stream until the controller is reset ([the STM32F4's
page](../stm32f4/dma.md), "Bench findings"); no manual says so. So `enable()`
and the engines' starts store EN last and read nothing after it, and `enable()`
always answers true. A program that asks `enabled()`, `idle()` or `control()`
does it later, as a handler or a poll would. The verbs that stop load SxCR first
too: `abort()`, `stop()`, `abandon()` and an engine's `arm()` are not for a
memory-to-memory stream in the cycles after its start. Nothing refuses them.

**Stopping an engine while its interrupt is alive.** The interrupt that ends a
block can enter at any instruction of `abandon()` or `stop()`, and its handler
may start the next block. The engine is marked before its stream is touched. A
start under the mark is refused, a `complete()` under it answers 0, and the mark
comes down after the last register is written. So exactly one of `complete()`
and `abandon()` ends a block.

**The ring's two marks.** The half-transfer flag and the completion both
interrupt, always. A flag latches any number of wraps, so a handler held for
more than a lap finds one completion for two of them. The half mark beside it is
what tells: both at one entry count two laps, which the ring's view reads as an
overrun and skips ([design/ring.md](../design/ring.md)). A ring is therefore
sized so that half of it outlasts the longest time its handler can be held.

**What the controller offers and what the engines take of it:**

| the controller's offer | taken? | why |
|---|---|---|
| configuration registers held while EN is set | written at the binding, compared per block | the configuration is constant for a binding |
| two access widths, packed by the FIFO (10.3.10) | one width a block, from the run's element | the peripheral's frame is the access; unequal widths are `DmaStream`'s |
| direct mode (10.3.12) | the two transport engines | one item a request is a peripheral register's shape |
| the FIFO, thresholds and bursts (table 49) | the copy engine | memory to memory forbids direct mode; a transport's run has any length, and a threshold would hold received items back |
| circular mode (10.3.8) | the receive engine's ring | a serial line has no end, and nothing between two laps needs the CPU |
| the double buffer (10.3.9) | no engine; `DmaStream` has it | no program here needs two blocks in turn |
| the interrupt enables | chosen at the binding | a driver that has the end from another edge arms the errors alone, or nothing |
| the four levels (10.3.4) | by direction, or the transport's word | what a starved peripheral loses decides |
| the peripheral as flow controller (10.3.15) | no engine; `DmaStream` has it | one peripheral of the STM32F4 can end a block, the SDIO, and it has no driver here |

**The copy engine's bursts.** Each port moves sixteen bytes a burst from an
address on sixteen bytes, and single accesses elsewhere: a burst must not cross
a 1 Kbyte boundary (10.3.11), and one of sixteen bytes on sixteen cannot. The
end is read in the status register, never in SxCR.

## One owner a stream

The ownership rule ([design/dma.md](../design/dma.md)) is kept on the STREAM,
`DmaSlotId<c, s>`, whichever of its eight channels is chosen: two channels of
one stream cannot run at once (10.3.3). It is checked when the program compiles
and costs nothing at run time.

- **A transport claims the engines it is given**, for its peripheral's request.
  A second owner on a stream does not compile, nor does one request on two
  streams through two transport types.
- **`DmaCopyEngine<n, s>` claims its stream for itself**, under the tag
  `DmaCopyOwner<n, s>`.
- **The program claims every engine it arms itself and every stream it drives
  through `DmaStream`**: by the request that paces it, `DmaOwner<...>`, or by a
  tag of its own, any empty class, one tag a stream. The examples below do.

`Dma<n>::reset()` and `init()` stop all eight streams, whoever owns them.

## How to use it

Each block is an excerpt: the buffers, the clock and the pins are the program's.

**A block with every field the caller's**, checked and loaded:

```cpp
using Copy = brio::DmaStream<2, 0>;
struct CopyHand {};                    // the stream is programmed by hand: a tag owns it
static_assert(brio::dma_claim<brio::DmaSlotId<2, 0>, CopyHand>);
brio::DmaTransfer t{};
t.peripheral = source;                 // between two memories SxPAR is the SOURCE
t.memory = destination;                // both on sixteen bytes, for the bursts
t.count = 2048;                        // bytes: the two widths are left at a byte
t.config.direction = brio::DmaDirection::memory_to_memory;
t.config.peripheral_increment = true;
t.config.memory_increment = true;
t.config.use_fifo = true;              // direct mode is forbidden in this mode
t.config.fifo_threshold = brio::DmaFifoThreshold::full;
t.config.memory_burst = brio::DmaBurst::incr4;
t.config.peripheral_burst = brio::DmaBurst::incr4;
if (Copy::load(t)) {
    while (!Copy::flag(brio::DmaFlag::complete | brio::DmaFlag::transfer_error)) { }
    Copy::clear(brio::DmaFlag::all);
}
```

**A serial port whose bytes leave and arrive without the CPU.** The two engines
are the last arguments of `Uart`, on the cells the part's table gives the
port's requests; a wrong cell does not compile. The receive engine runs as a
ring over the port's whole receive buffer:

```cpp
using Tx = brio::DmaTxEngine<2, 7, 4>;     // DMA2 stream 7, channel 4: USART1's transmit
using Rx = brio::DmaRxEngine<2, 2, 4>;     // DMA2 stream 2, channel 4: its receive
using Serial = brio::Uart<1, console_pins, 64, 256, Tx, Rx>;

extern "C" void USART1_IRQHandler() {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
extern "C" void DMA2_Stream7_IRQHandler() {
    if (Serial::dma_isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
extern "C" void DMA2_Stream2_IRQHandler() {
    if (Serial::dma_isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
```

**A ring any peripheral fills**, read in place:

```cpp
using Rx = brio::DmaRxEngine<2, 2, 4>;
static_assert(brio::dma_claim<brio::DmaSlotId<2, 2>,
                              brio::DmaOwner<brio::DmaPeriph::usart, 1, brio::DmaSignal::rx>>);
static uint8_t ring[256];                       // a power of two, one lap
using Bytes = brio::HardwareRing<ring, Rx>;     // remaining() and laps() are the producer
extern "C" void DMA2_Stream2_IRQHandler() { (void)Rx::service_ring(); }

brio::Usart<1>::dma_receive(true);
(void)Rx::arm(brio::Usart<1>::data_address(), std::span<uint8_t>(ring));
Bytes::clear();                                 // the stream starts at ring[0], laps at zero
// the consumer, before the stream gains a lap on it:
const auto run = Bytes::read_span();            // contiguous, never wrapping
use(run);
(void)Bytes::consume(run.size());               // false: the run was written over while held
```

**A table played into a peripheral for ever**, with no interrupt:

```cpp
using Player = brio::DmaStream<2, 7>;
static_assert(brio::dma_claim<brio::DmaSlotId<2, 7>,
                              brio::DmaOwner<brio::DmaPeriph::usart, 1, brio::DmaSignal::tx>>);
brio::DmaTransfer t{};
t.peripheral = brio::Usart<1>::data_address();
t.memory = table;
t.count = sizeof(table);
t.config.channel = 4;
t.config.direction = brio::DmaDirection::memory_to_peripheral;
t.config.circular = true;
brio::Usart<1>::dma_transmit(true);
(void)Player::load(t);
```

**Two buffers in turn**, continuing the block above; the idle one is replaced
while the stream runs:

```cpp
t.memory1 = second_half;
t.config.double_buffer = true;         // forces circular
(void)Player::load(t);
// soon after each completion flag, when the memory in use has just changed:
(void)Player::set_idle_buffer(next_block);
```

`set_idle_buffer()` reads which memory is in use and writes the other. A block
that ended between the two would make it the wrong one, and the stream would
stop with a transfer error: call it early in the block.

**A block stopped and picked up again** (10.3.14), `t` a block of `length` bytes
that is not circular:

```cpp
if (Player::abort()) {                       // waits for EN to read 0
    const uint16_t left = Player::count();
    if (left != 0u) {                        // 0: the block had ended
        t.memory = &buffer[length - left];
        t.count = left;
        (void)Player::load(t);
    }
}
```

**Before a peripheral is switched off, its stream is stopped** (10.3.17), and a
program that stops a stream by hand and then reads the peripheral's data
register takes the peripheral's DMA enable down first: the order is measured on
[the STM32F4's page](../stm32f4/dma.md).

## The suite

One suite judges the driver for every chip that carries the block,
`test/st/dma_v2_suite.hpp`. It is written against the block's description, the
manual's and the registers', and it asks nothing of the core that runs it. It
judges what was moved, how much, in which order between streams, and which
flags stand. Where a handler has to keep up with a peripheral the suite measures
first what a look at the block costs this core, and sets the peripheral's rate
from it. **No board has run it: it has run on the block's model only.**

It needs no wire. Most letters move memory to memory; the others take their
requests from a USART in single-wire mode, whose frames come back on its own
receiver inside the chip. A letter is one group of verdicts, and on a board one
command key of the console:

| Letter | What it judges |
|---|---|
| `a` | the registers of every stream: the clock gate, the reset values, a word of its own in each and its complement, the reset; with EN set, the count, SxPAR and the two configurations written and found as they were |
| `b` | a stream's verbs by hand: what each writes and reads back, what is refused and its neighbour that is taken, a block prepared, started, stopped and loaded again, the clock gate opened |
| `c` | every stream of every controller: the FIFO error at its own place, alone and beside the other seven's, and EN down with it, its own interrupt line, and a block moved on each stream that can copy memory; the other flags that stand beside the error are printed |
| `d` | table 49, every cell: the driver takes the permitted ones and each moves its block, the block itself refuses the others with FEIF and EN down; the peripheral port's bursts |
| `e` | the nine pairs of access widths, the target's address moving and fixed, from either port |
| `f` | the copy engine at its three widths and every pair of alignments: `copy()`, `fill()`, where it bursts, the refusals, `abandon()` and `arm()` over a running block |
| `g` | the arbiter: of two blocks the higher level ends first, between equals the lower stream; a transport beside a copy |
| `h` | a transfer error, read and write: TEIF, EN down, the next block; what each engine tells of it |
| `i` | a block stopped at many moments: EN, the flag, what the count says is what was moved, and the rest completes the block; the same on a transmission |
| `j` | the transmit and the receive engine, a run at a time: the three widths, one cell each way, the claims, the choice of interrupts, `take()`, the refusals; EN reads 0 in the handler of an end |
| `k` | the FIFO under a peripheral: items held to the threshold, a stop that writes them, words unpacked and packed |
| `l` | a circular block: five laps with no gap, the count reloaded, one half mark a lap |
| `m` | the receive engine's ring: the laps by their marks, a reader a lap behind, two marks at one entry, a restart, the wider widths |
| `n` | two memories in turn: the order, the idle one replaced, the one in use replaced and the error it raises |
| `o` | a transmit block given up at many moments: one end each; what was sent is the run's beginning; nothing moves after; the next block is whole |
| `p` | a peripheral that stops asking in mid-block: the stream waits where it was and goes on from there |
| `q` | flags and enables one by one, two streams' flags apart, and the count under a peripheral's flow control |

**On a PC** the suite runs on a model of the block
(`brio/host/sim_dma_v2.hpp`), written from the manual, at five core speeds, with
the requester on either controller. The model lists each rule of the manual the
driver breaks on the way, and one is a failure. So is a read of SxCR as the
first access after the enable, which is the bench's rule and not the manual's.
The model sees that first access alone; that no letter loads SxCR of a running
stream within a microsecond of its start is the suite's own care.
Beside the letters the program stages what no board can: an interrupt at every
instant of the races between a verb and the handler, a bus that never answers,
how many accesses a start costs and how many are masked, the direct mode's
error, and a peripheral that ends its block. What this proves is the driver
against the description, not the silicon.

The suite's own strength was measured by breaking the driver on purpose: of 161
changes, each in a place a person gets wrong, the suite and those cases tell
154. Two of the other seven change nothing a program can see. The other five
open a window between two instructions that touch memory alone - three guards
taken away from `DmaTxEngine`, its flag lowered before its count is read, its
count stored after the enable - where the model, which interrupts at the
accesses to a register, cannot step in.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_dma_v2)
build-cmake/host/test_st_dma_v2
```

**On a board** the suite is the application `test_st_dma_v2` of the family's
project, whose source names the USART and its pad. `brio flash` writes it, and
`brio run <board> z` runs every letter and counts the verdicts.

**What it leaves out**: the costs, which `bench_stm32f4` measures; the engines
inside a transport, which are that transport's to judge; the core's Sleep and
Stop; the errata; the wedge a read of SxCR can cause, which it keeps away from
and does not provoke.

## Not covered yet

Driver gaps:

- **Sixteen channels a stream.** The device headers of the STM32F413 and the
  STM32F423 give CHSEL a fourth bit. The driver knows eight channels, refuses a
  higher number and writes that bit as zero.
- **The block-stream engines** (`util/block_stream.hpp`'s `BlockPlayer` and
  `BlockSource`). The circular mode and the double buffer are what they would be
  written on; no program here has asked for them.
- **`peripheral_increment_fixed4`** (PINCOS) belongs to `DmaStream` alone: no
  engine uses it.

Implemented but not bench-verified:

- **The driver in this form and the suite, on any board.** The figures of [the
  STM32F4's page](../stm32f4/dma.md) were measured with the family's own driver,
  whose engines this one carries.
- **The peripheral as flow controller.** Letter `q` judges the count at the
  enable; a block ended by its peripheral runs on the model alone.
- **DMEIF**, provoked on the model alone, and **a FIFO overrun or underrun**,
  provoked nowhere.
- **EN low when a handler sees the completion flag**, on which a start from a
  completion's handler rests. The manual says the hardware clears EN at the end
  of a block (10.3.13) and not in which order with the flag. The model assumes
  EN first, so on a PC this proves nothing; letter `j` judges it on a chip.
- **SxNDTR where a transfer error stops the block.** Nothing judges what the
  count says then, and the manual does not state it. A copy whose addresses run
  into a reserved region after a known number of items, and the count read after
  TEIF, would measure it.
- **The flags beside a FIFO error raised at the enable.** The manual does not say
  whether the hardware raises the completion flag too when it takes such a
  stream down; letters `c` and `d` print what stands.
