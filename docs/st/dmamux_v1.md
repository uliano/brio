# DMA request multiplexer, version 1 of ST's block

This page is for a programmer who wants more of the DMAMUX than its routing:
a DMA channel that moves a counted batch at each edge of a signal, or one
channel that paces another, with no interrupt in between. The block stands in
front of the DMA controllers, one of its channels wired to each of theirs, and
decides which peripheral's request each of them serves. The STM32G0 and the
STM32G4 carry version 1 of it, and one driver, `brio/st/dmamux_v1.hpp`, serves
both ([README.md](README.md) says what a version is and how its description is
proven). Section numbers 11.n on this page are RM0444's, the STM32G0's manual;
section 13.n of RM0440, the STM32G4's, is the same section, word for word bar
the tables of what is wired to the inputs (11.3.2, 13.3.2).

Most programs never meet it. An engine of the DMA
([bdma_v1.md](bdma_v1.md)) is armed with the number its peripheral publishes
for a request, and the family's table routes it here. A program that wants the
rest includes its family's `dma.hpp`, which gives the names: `DmaMux` the
channels, `DmaMuxGenerator<x>` the four request generators, `DmaMuxSync` a
synchronization, `DmaMuxEdge` an edge.

The smallest use, eight words copied at each rising edge of trigger input 22,
which on the STM32G0 is TIM14's output compare, with no pad:

```cpp
using Channel = brio::DmaChannel<1, 1>;
using Edge = brio::DmaMuxGenerator<0>;
static_assert(brio::dma_claim<brio::DmaSlotId<1, 1>, MyEdgeCopy>);   // an empty class of the program's

brio::Dma<1>::bus_clock(true);                       // the multiplexer's clock too
(void)Channel::prepare({.peripheral = src, .memory = dst, .count = 64,
                        .config = {.peripheral_increment = true,
                                   .peripheral_width = brio::DmaWidth::word,
                                   .memory_width = brio::DmaWidth::word}});
(void)Edge::configure(22, brio::DmaMuxEdge::rising, 8);
(void)brio::DmaMux::request(Channel::mux_channel, Edge::request_id);
(void)Channel::enable(true);
Edge::enable(true);
```

An excerpt: `src` and `dst` are arrays of 64 words, and the timer is the
program's. What decides correctness: the clock of the DMA controller open
first, for the block has none of its own to a program; the generator configured
before it is enabled; a request routed to one active channel at a time (11.4.4's
caution); and a trigger slower than the batch it asks for, or the overrun flag
stands and edges are lost.

What a chip decides around the block - how many channels it has and which DMA
channel each serves, the numbers of the requests, what is wired to the trigger
and synchronization inputs, the interrupt line of the overruns, the clock gate
and the reset - is on the family's page: [the STM32G0's](../stm32g0/dma.md) and
[the STM32G4's](../stm32g4/dma.md).

## Documents of record

| Document | What it gives here |
|---|---|
| RM0444 Rev 6, chapter 11 (STM32G0) | the block; the section numbers of this page |
| RM0440 Rev 9, chapter 13 (STM32G4) | the same chapter |
| ES0548 Rev 3, 2.5.1 to 2.5.4 (STM32G0B1/C1); ES0418, the same items (STM32G071/081); ES0487, 2.4.1 to 2.4.4 (STM32G031/041) | the flags and the synchronization ("Errata" below) |

The STM32G4's errata sheet, ES0430, has not been read for this block.

Driver: `brio/st/dmamux_v1.hpp`, over the register description
`brio/st/regs/dmamux_v1.hpp`. Test suite: `test/st/dmamux_v1_suite.hpp`, one for
every chip that carries the block ("The suite" below).

## What the silicon does

**A channel routes one request** (11.4.4). There is no enable: a channel whose
DMAREQ_ID is zero passes nothing. Requests 1 to 4 are the block's own
generators; the others are the part's table.

**A synchronized channel holds its request back.** With SE set, the
peripheral's request waits until an edge of the chosen polarity arrives on the
chosen input; then NBREQ + 1 requests go through, and the next edge is waited
for. An edge that finds no request pending is discarded. An edge that arrives
while the count of the previous one still runs raises SOFx.

**A channel can count and tell.** With EGE set it emits a pulse of one AHB
cycle at every NBREQ + 1 requests served. The pulses of channels 0 to 3 are
wired back as trigger and synchronization inputs 16 to 19, on both families
(`dmamux_trigger_event()`), which is how one channel paces another.

**A generator turns an edge into requests** (11.4.5): GNBREQ + 1 of them, on
its own request line, at each edge of the chosen polarity on the chosen trigger
input. An edge that arrives before the batch is served raises OFx. "There is no
hardware write protection" on GNBREQ, which may be written only with GE clear:
the driver's refusal is the only one.

**NBREQ too has its moment**: it "must only be written when both SE and EGE
bits are low" (11.6.1). The driver takes a channel that counts out of its mode,
NBREQ unchanged, before it writes the new word.

## Errata

The items are the STM32G0's; the numbers here are ES0548's.

| Item | What | How it is answered here |
|---|---|---|
| 2.5.4 | a CxCR write that turns synchronization on while SPOL already holds an edge routes the previous request | `request()` leaves SPOL at zero with SE clear, and `request_synchronized()` writes SE and SPOL in one word: no verb leaves the illegal combination behind |
| 2.5.1 | an SOFx raised by another channel during a CFR write is lost. No workaround | stated on `DmaMux::clear_overrun()`: do not run two synchronized channels that can both overrun |
| 2.5.3 | the same of OFx during an RGCFR write. No workaround | stated on `DmaMuxGenerator::clear_overrun()` |
| 2.5.2 | for a batch of more than two, a trigger that lands on its very last request loses OFx and makes the next batch one single request | the caller of `configure()` keeps its trigger's period clear of the batch's end: only the program knows it |

On some dies the EXTI's lines cannot trigger or synchronize the block (ES0418
2.2.4, ES0487 2.2.4): [the STM32G0's page](../stm32g0/dma.md) has which.

## Types and verbs

`DmaMux` addresses a channel by the multiplexer's own number, from 0;
`DmaChannel<n, ch>::mux_channel` is the number of a DMA channel. Every verb is
a few loads and stores, waits for nothing and masks nothing; a channel and a
generator have one owner, whose context calls their verbs. A verb that refuses
answers false and writes nothing.

An engine of the DMA has no such answer: its `arm()` returns nothing, so a
request number above 127 given to it is refused here and heard by nobody. The
channel keeps the request it had, and what is started on it never moves, or
moves for that one. The numbers the drivers publish are constants, and a driver
with none for an instance does not compile; a number a program writes by hand
is the program's to get right.

| Verb | What it does |
|---|---|
| `DmaMux::request(x, id)` | route request `id` to channel `x`, no synchronization |
| `DmaMux::request_synchronized(x, id, sync)` | the same, held back as `DmaMuxSync` says: the input, the edge, how many requests an edge lets through (1 to 32), the event, the overrun's interrupt |
| `DmaMux::request_counted(x, id, n)` | route, and emit the channel's event every `n` requests, with no synchronization |
| `DmaMux::request(x)`, `release(x)` | the request routed; the channel back at zero |
| `DmaMux::overruns()`, `overrun(x)`, `clear_overrun(mask)` | SOFx: the whole word, one channel's, and its clearing |
| `DmaMuxGenerator<x>::configure(input, edge, n)` | `n` requests (1 to 32) at each edge; refused while the generator is enabled |
| `enable(on)`, `overrun_interrupt(on)`, `overrun()`, `clear_overrun()`, `release()` | GE, OIE, OFx and its clearing, the register back at zero |
| `DmaMuxGenerator<x>::request_id` | the request the generator is, x + 1 |

**One channel pacing another**, four items for one:

```cpp
// the first channel's requests are a peripheral's; at every fourth, event 0
(void)brio::DmaMux::request_counted(0, peripheral_request, 4);
// the event is a generator's trigger, and the generator a second channel's request
using Pace = brio::DmaMuxGenerator<1>;
(void)Pace::configure(brio::dmamux_trigger_event(0), brio::DmaMuxEdge::rising);
(void)brio::DmaMux::request(Second::mux_channel, Pace::request_id);
Pace::enable(true);
```

An excerpt: `Second` is a `DmaChannel` prepared and enabled, and multiplexer
channel 0 is DMA1's channel 1, whose engine must have been armed before: its
`arm()` routes the request plain.

**The overruns' interrupt** is the block's one line, whose name is the
family's. The DMA's engines never arm it. On the STM32G0 it is the vector of
DMA1's upper channels and of DMA2 too, so a program that disables it stops
their completions with it.

## The suite

One suite judges the driver for every chip that carries the block. It is
written against the block's description, the manual's and the registers', and
it asks nothing of the core that runs it: the block has no output but the
requests it hands to the DMA, so it is judged by what a channel moves, counted.
**No board has run it: it has run on the block's model only.**

It needs no wire. One DMA channel feeds a USART's transmitter in single-wire
mode, its multiplexer channel counts and sends an event, and that event is the
edge every generator waits for: the edges are exactly as many as the suite asks
for. A synchronized channel waits for the edges of a level the desk holds on an
input, and for the event's where the desk has none, as on the STM32G4.

**The first suspect, if `d`, `e` or `f` alone fail on a chip**, is that event
as an edge. It is a pulse of one AHB cycle, and 11.4.4 says that a synchronized
channel sees an edge only "if the state following the edge remains stable for
more than two AHB clock cycles"; 11.4.5 says the same of a generator. Taken at
its word the rule leaves the events no use, and an STM32G0B1's generator does
take an event's rising edge ("Bench findings"). What was never measured is an
event as a synchronization input, and its falling edge. With a level on the
desk only letter `e` asks for either, a verdict each; without one `d`, `e` and
`f` all do.

| Letter | What it judges |
|---|---|
| `a` | the registers against their description; the word each verb writes, on every channel and every generator; what is refused; `release()` |
| `b` | every channel of every controller moves for the request it is routed, and for no other |
| `c` | the four generators: batches of 1 to 32 at each of five edges, and nothing while disabled |
| `d` | a synchronized channel: nothing before its edge, then the count at each; the way back to a plain request; an edge that finds nothing pending is discarded |
| `e` | the events of channels 0 to 3 on inputs 16 to 19, their rising edge and their falling one; an event that synchronizes a channel, and a chain of two channels |
| `f` | the overruns of a generator and of a channel: the flag, its clearing alone, its interrupt |
| `g` | rising, falling and both, of a generator and of a synchronized channel, on a level the program holds; skipped where the desk has no such level |

**On a PC** the suite runs on a model of the block
(`brio/host/sim_dmamux_v1.hpp`), written from the manual, at five core speeds;
the model lists each rule of the manual the driver breaks, and one is a
failure. It runs again on a part of 21 inputs with no level, the STM32G4's
shape, and every letter but `e` once more in a block whose events synchronize
nothing. The suite's strength was measured by breaking the driver on purpose:
of 38 changes, each in a place a person gets wrong, it tells every one.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_dmamux_v1)
build-cmake/host/test_st_dmamux_v1
```

**On a board** the suite is the application `test_st_dmamux_v1` of the family's
project, whose source names the USART, its pad and the level. `brio flash`
writes it, and `brio run <board> z` runs every letter and counts the verdicts.

**What it leaves out**: the inputs a part wires to its EXTI and its timers, bar
the one that is the desk's level; the errata; what a trigger faster than the
block's clock does.

## Bench findings

Measured on the STM32G0B1RE at 64 MHz, with no wires, unless a line names
another chip. No figure here is an STM32G4's, and none comes from the suite
above, which no board has run. The edges are TIM14's output compare (input 22
of both of the STM32G0's tables), and the requests a timer's update.

**A generator turns an edge into requests, on a trigger with no pad.** Ten
triggers at 1 kHz with GNBREQ + 1 = 4 moved exactly 40 words. Over ten periods
of the square wave, rising moved 10 words, falling 10, both 20. With the DMA
channel left disabled, so that no request was served, the second trigger set
OFx as 11.4.5 warns, and RGCFR cleared it.

**One channel paces another through the fabric alone.** With a channel that
emits an event every four served requests and a generator triggered by it, a
paced stream of 64 requests on DMA1's channel 1 moved exactly 16 words on
channel 5, which has no peripheral of its own.

**A synchronized channel moves its count at each edge.** Requests at 20 kHz,
edges at 1 kHz, a window of 5 ms:

| Arrangement | Words moved |
|---|---|
| unsynchronized | 64, the whole transfer |
| 4 requests an edge, rising | 18 |
| 4 requests an edge, falling | 20 |
| 4 requests an edge, both | 39 |
| 1 request an edge, rising | 5 |

The window holds five or six edges, and its last batch can be cut by the read.

**A synchronization overrun is reported.** With eight requests asked for at
each edge and half a request arriving between two, SOF stood, CFR cleared it,
and with SOIE set the same arrangement interrupted 7 times. A handler that
clears SOFx is what would hide it from a poller.

**A software EXTI trigger, SWIER, did not reach a generator, and why is not
known.** Trigger inputs 0 to 15 are the EXTI's lines on the STM32G0. Five SWIER
pulses on line 9, with its rising trigger selected and its interrupt and event
masks set, moved no word on a channel that TIM14 drove in the same run. On the
STM32G071 and the STM32G031 the same five pulses moved five words
([the STM32G0's page](../stm32g0/dma.md)).

## Not covered yet

Driver gaps:

- **No names for the inputs.** The trigger and the synchronization inputs are
  plain numbers of the part's tables; the block's own four events have
  `dmamux_trigger_event()`.
- **Nothing checks that a request is routed to one active channel.** The
  ownership check ([bdma_v1.md](bdma_v1.md), "One owner a channel") sees what
  is claimed.

Implemented but not bench-verified:

- **the driver in this form and the suite, on any board.** The figures above
  were measured on the STM32G0 with the family's own driver.
- **the STM32G4**: nothing of the block has run there.

Findings left open:

- **SWIER on the STM32G0B1** (above). Whether the block watches a signal SWIER
  does not drive on that die, or the pad left in analog mode, which blinds an
  EXTI line ([exti.md](../stm32g0/exti.md)), blinds this path too: the same
  five pulses with the pad a digital input would tell.
