# GPDMA, version 1 of ST's block

This page is for a programmer who wants data moved without the CPU: a
serial line's bytes landing in a ring, a run of memory poured into a
peripheral's data register, a block of memory copied or filled. The block
is version 1 of ST's GPDMA, the general purpose DMA: controllers of eight
channels, each with a FIFO, a register file and an interrupt line of its
own, and a list in memory from which a channel can load its next block. The
STM32H5 carries it, and one driver, `brio/st/gpdma_v1.hpp`, serves it
([README.md](README.md) says what a version is and how its description is
proven). Section, table and figure numbers on this page are RM0481's, the
STM32H5's manual, unless another document is named.

What a chip decides around the block - how many controllers it has, their
addresses, clock gates and interrupt lines, each channel's FIFO, which
peripheral raises which request - is on the family's page:
[the STM32H5's](../stm32h5/dma.md).

A program includes its family's `dma.hpp` and writes the names that header
gives, in four layers: `Dma<n>`, one controller (its clock gate, its reset,
its interrupt summary); `DmaChannel<n, ch>`, one channel's registers, its
class, its stop, and a raw block for a program that drives a channel by
hand; `DmaTxEngine` and `DmaRxEngine`, the engines a transport takes as
template parameters, and `DmaLoopEngine`, the player that pours one table
into a peripheral for ever (a DAC's waveform); and `DmaCopyEngine`, copy and
fill from memory to memory. They are aliases of this driver's `GpdmaV1`,
`GpdmaV1Channel` and `GpdmaV1TxEngine` to `GpdmaV1CopyEngine` over the
family's table of facts, and a program names neither the classes nor the
table.

Three terms of brio's own carry the page. A TRANSPORT is the driver that
carries a peripheral's data stream for a program - the serial port, `Uart`,
is one, with two optional engine parameters. An ENGINE is the driver layer
that owns one channel and moves a RUN, a buffer and its length, into or out
of a peripheral's register. A BEAT is one element moved by the channel, a
byte, a half-word or a word. Most programs meet the engines only as
template arguments of a transport; this page is where their rules and their
cost are. The family's `dma_engine.hpp` holds the vocabulary a transport
names without including the controller: `NoDmaEngine`, the default of an
engine parameter that holds no engine; the four levels of the arbiter,
`DmaPriority`; `DmaIrq`; and the claim.

The smallest use, a copy with no peripheral involved (an excerpt: it
assumes the program has run its clock's `init()` and that `frame_in`,
`frame_out` are arrays of 1024 `uint32_t` in SRAM):

```cpp
#include "stm32h5/dma.hpp"

using Copier = brio::DmaCopyEngine<1, 4>;   // GPDMA1's channel 4: a 32-byte FIFO
Copier::arm();                              // once: gate, channel reset, the level
if (Copier::copy(frame_out, frame_in, 1024u)) {   // word beats: the arrays' own type
    while (Copier::busy()) { }
}   // busy() answering false is a compiler fence: frame_out may be read here
```

`arm()` is the binding, done once: it opens the controller's clock,
resets the channel and keeps the channel's level in the arbiter
(`low_weight_low` by default, "The levels"). `copy()` starts a
block of 1024 elements of the arrays' type and returns at once; it answers
false, and starts nothing, while a block runs, for an empty block or one
past 65535 bytes, or for an address not aligned on its element. `busy()`
stays true until the block has ended.

What decides correctness even there. A channel belongs to one owner for the
whole image: the request it serves, or a TAG - an empty type a program names
as the owner - where no peripheral paces it ("One owner a channel" below). The
buffers are lent to the channel: `frame_in` and `frame_out` stay in place and
untouched from the start until `busy()` answers false, and nothing checks it.
A buffer the channel writes needs the compiler told before the program reads
it back, because the compiler sees only an address handed to a register and
may keep old values in its own registers: `busy()` tells it - every answer
once the channel's enable reads clear is a compiler fence
(`std::atomic_signal_fence`), and `copy()`, `fill()` and every start of the
other engines place one before the enable, so the program's stores into the
source are made first. A program that
learns of a completion another way (a channel's flags polled by hand, as in "A
channel by hand" below) places the fence itself, or reads through `volatile`;
util/ring.hpp's HardwareRing places its own. The fences are compiler-only,
which is the assumption util/ring.hpp's contract carries for every family with
DMA: an in-order core with no data cache between it and the channel ([the
ring's design page](../design/ring.md), "No critical section, no platform").
On the STM32H5 the data cache sits on the core's system bus and caches only
the external memories, the SRAMs bypassing it (RM0481 9.3), so no cache
maintenance is owed around a block in SRAM. And an address no GPDMA master
reaches - the core's private bus at 0xE000 0000 - ends the block with a
transfer error, which `busy()` counts in `faults()`.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0481 Rev 6, chapter 16 (STM32H52x/53x/56x/57x) | the block: 16.3.2 (table 140, the channel classes), 16.4.2 to 16.4.4 (direct programming, suspend, abort), 16.4.5 to 16.4.9 (linked lists), 16.4.10 (the FIFO, bursts, data handling, tables 147 and 148), 16.4.11 (requests and arbitration, figure 93), 16.4.13 (circular buffering), 16.4.14 (peripheral flow control), 16.4.17 (errors), 16.6 and 16.7 (low power, interrupts), 16.8 (registers) |
| The vendor's library, stm32h5xx_hal_dma.c and stm32h5xx_hal_dma.h, STM32CubeH5 HAL V1.5.0 | read as the oracle of a block start's shape and cost (DMA_SetConfig, HAL_DMA_Start_IT, HAL_DMA_Abort) |

Driver: `brio/st/gpdma_v1.hpp`, over the register description
`brio/st/regs/gpdma_v1.hpp`; the family's names in `stm32h5/dma.hpp`.

Test suite: `test/st/gpdma_v1_suite.hpp`, one for every chip that carries
the block ("The suite" below).

## What the silicon does

A controller has eight channels, and each channel has its own FIFO,
its own level, its own vector and its own register file: two transfer
registers (CxTR1: the beat widths, bursts, increments, master ports and
data handling of the source and the destination; CxTR2: the request, the
trigger, when the completion event rises), a block register (CxBR1: the
size in BYTES, 16 bits, the field BNDT), the source and destination
addresses, and a linked-list address (CxLLR) with its base (CxLBAR).
Table 140 gives the channels three classes:

| channels | FIFO | addressing | table 140's use |
|---|---|---|---|
| 0 to 3 | 8 bytes | fixed or incremented | an APB or AHB peripheral and SRAM |
| 4 and 5 | 32 bytes | fixed or incremented | a demanding AHB peripheral and SRAM, external memories |
| 6 and 7 | 32 bytes | 2D: an offset after every burst and every block, blocks repeated | as 4 and 5, and rectangles |

Channels 0 and 7 alone take the peripheral's early end of a block
(table 144, the I3C's receive).

Every transfer goes through the FIFO (16.4.10): a burst from the source
into it over the master port CxTR1.SAP names, a burst from it to the
destination over CxTR1.DAP's port, pipelined. A source burst waits for
room in the FIFO and a destination burst for the FIFO to hold it, and a
burst longer than half the FIFO is cut into smaller ones. So BNDT, the
count of source bytes still to read, falls ahead of what the destination
holds; CxDAR is "the address of the next burst transfer to the
destination", updated "after each completed destination burst" (16.8.15).

There is no request multiplexer in front of the channels: CxTR2.REQSEL
takes the request's number from the chip's table (table 142), any request
on any channel. One request on two enabled channels is forbidden and
not reported (16.8.11's caution). With DREQ set - the peripheral is the
destination - "the first memory read of a ... block ... is gated by the
occurrence of the corresponding and selected hardware request" (16.4.11).

A request is an event the channel takes, not a level it may take again.
Two things follow for a channel on a USART's requests, both measured on
the STM32H562RG with the USART's FIFO off:

- **A USART asks for a byte once each time its data register TDR
  empties.** A channel that answers the request and writes something other
  than TDR moves one beat, and waits for ever for the next: TDR was not
  filled, so it does not empty again. The transmit engine and the player
  write the register they are bound to, so bind them to the register of the
  peripheral whose request they name. A raw block that only borrows a
  USART's request as a pace needs somebody else to write TDR whenever it is
  empty.
- **A USART with its overrun flag ORE up asks for no received byte.** A
  receiver left running with no run of the receive engine standing overruns
  at its second byte, and a run started then gets what was asked for before
  and nothing after. Clear ORE and empty the data register RDR right before
  such a run starts, or keep a run or a ring standing for as long as the
  receiver is enabled. At the line's highest rates the time between two
  one-shot runs can be enough for an overrun; a ring has no such gap.

The register file is written with EN clear. EN clears itself when a
block completes, when a transfer error or a setting error stops the
channel, and at a reset; writing 0 to it is ignored (16.8.9). A running
channel is stopped by 16.4.4's sequence: SUSP, then SUSPF, then
CxCR.RESET, which resets the FIFO, the channel's internal state, EN and
SUSP. After a transfer error the reset is required before the channel is
enabled again (16.4.17).

A linked list makes the channel load its own registers. At the end of a
block the channel reads from memory the registers CxLLR's update bits
name, from the item at CxLBAR plus CxLLR.LA, and goes on; an item that
names itself and updates nothing but the destination address (CxLLR.UDA
set, the other update bits clear) is "recursive" and runs for ever, BNDT
"internally restored with the programmed value" after each block (16.4.7,
16.8.12). That is 16.4.13's circular buffer, and the receive ring below.

The arbiter has four levels in two tiers (16.4.11, figure 93). Level 3
is the time-sensitive class, served ahead of the others by fixed
priority and round robin among the channels at that level. Levels 0, 1
and 2 share what level 3 leaves through three queues: a request at level
0 sits in queue 0, one at level 1 in queues 0 and 1, one at level 2 in
queues 0, 1 and 2; each queue grants its requests in turn, and a second
round robin alternates between the queues that hold one. So against a
level-0 request a level-1 one takes all of queue 1's grants and half of
queue 0's, three quarters to one quarter, and a level-2 one all of queues
1 and 2 and half of 0, five sixths to one sixth: three and five times its
share, 16.4.11's example 1. Each master port is arbitrated apart, and the
arbiter decides again after every single beat or burst it grants.

The two master ports carry a channel's two bursts at the same time when
the bursts are given one each. What a port reaches, and which memories share
a slave of the bus matrix, is the chip's.

## The silicon's offer, and what this driver takes

| What the chapter offers | Here | Why |
|---|---|---|
| A request on any channel (REQSEL) | used | the transport supplies the request's number at `arm()`; the ownership check stands in for 16.8.11's unchecked caution |
| The channel classes of table 140 | stated per channel (`DmaChannel::fifo_bytes`, `two_d`) | the copy engine sizes its burst from them; which channel a transport takes is the program's choice, guided by the family's page ([../stm32h5/dma.md](../stm32h5/dma.md), "Which channel for what") |
| Configuration once, a block as few stores as the chapter allows | used | `arm()` writes everything a block does not change; a transmit block is CxFCR, the memory address, CxBR1 and CxCR with EN - four stores and no load of the channel ("The engines against the chapter", which gives the receive and copy blocks' counts) |
| A receive ring by a recursive linked-list item | used | no CPU between laps; the item is one word |
| A player by the same item turned round | used | `DmaLoopEngine`: the item restores CxSAR at every lap, so a table repeats with no CPU between laps; the DAC's waveform ([../stm32h5/dac.md](../stm32h5/dac.md)) |
| The FIFO and bursts on the memory side of a transport | declined | a burst of words packed from bytes (PAM) holds received bytes in the FIFO until a word is whole, so the tail of a burst would not land; a word read unpacked into bytes on the transmit side needs a run that starts on a word (16.8.14) and is a whole number of words (16.8.12), which a ring's runs are not; single beats of the element width at both ends |
| Bursts of half the FIFO on a copy | used | the largest burst the channel issues whole (16.4.10); measured against single beats and longer bursts in "Bench findings" |
| Two master ports | used | a transport's peripheral on port 0 and its memory on port 1; a copy's ports chosen per block by the addresses: split between two slaves, one port within one SRAM (measured) |
| The four levels | used | the levels by direction ("The levels" below) |
| Half and complete events | used by the transports | the ring's two marks; a transmit block's completion; the error flags armed with them (`DmaIrq`) |
| A completion interrupt on a copy | not used | the copy engine polls (`busy()`); born with its first user, a program that must learn of a copy's end without polling for it |
| Suspend and resume | used inside `DmaChannel::reset()` | the chapter's only way to stop a running channel, its wait ended by the block's own end too ("Stopping a channel" below); no verb suspends and resumes, nothing here needs to look at a running channel's steady state |
| Triggers (table 146) and the trigger overrun | not used | born with their first user (a timer-paced transfer, a channel chained to another's completion) |
| Link step mode, a list built at run time, a list item inserted by a second channel | not used | born with a user that needs more than one item |
| 2D addressing and the repeated block (channels 6 and 7) | not used | born with the display stack's rectangles ([../design/gfx.md](../design/gfx.md)) |
| Data handling: byte and half-word exchange, padding, sign extension, packing (PAM, SBX, DBX, DHX - CxTR1's fields for them) | not used, and refused by `dma_block_valid()` | equal widths at both ends throughout; born with a user that converts on the way |
| Block requests (BREQ, table 143) and peripheral flow control (PFREQ, tables 144 and 145) | not used | the LPTIMs' update requests and the I3C's receive; born with those drivers |
| TrustZone and privilege attributes | not used | left at their reset values: every channel nonsecure and unprivileged |
| The masked interrupt summary (GPDMA_MISR) | offered (`Dma<n>::pending()`) | each channel has its own vector, so no engine needs it |

## Types and verbs

`Dma<n>`: `init()` opens the gate if it is closed and does
nothing else, which is what every engine's `arm()` calls; `reset()` pulses
the RCC's reset of the whole controller, a verb for a program that owns
every channel of it; `bus_clock()` and `pending()`.

`DmaChannel<n, ch>` (ch = 0..7): `fifo_bytes`, `two_d`, `irq()`; the readbacks
`enabled()`, `idle()`, `status()`, `flags()`, `fifo_level()`,
`remaining_bytes()`, `source()`, `destination()`, `control()`; `clear(mask)`;
`reset(spins)`, 16.4.4's stop, which waits at most `dma_suspend_spins` turns
for the suspension or the block's end and answers false, leaving the channel
suspended or still running, if neither came; `load(const DmaBlock&)` and
`enable()`, the raw block. `DmaBlock` names a block field by field (addresses,
size, widths, increments, bursts in beats, ports, the request and which side
it paces, the level), and `dma_block_valid()` is the arithmetic the hardware
would otherwise answer with a setting error.

`DmaTxEngine<n, ch, Elem>` and `DmaRxEngine<n, ch, Elem>`: `Elem` is the
widest beat the binding allows, the width of the peripheral register the
channel points at (`uint8_t` for a USART). The transmit engine's verbs for
a program are `arm(data, request, priority, irq)`, `start(run)`,
`start_fixed(cell, length)`, `service()` (the ISR body: the armed flags
read, cleared and handed back in a byte, `flag_complete`, `flag_half`,
`flag_error`), `complete()`, `busy()`, `in_flight()`, `source_left()`
(the bytes the channel has still to read from memory, CxBR1.BNDT, which
stands at the block's length until the peripheral's first request),
`abandon()`, `faults()`, `stop()`; `claim()`, `unclaim()`, `mark_busy()` and
`launch(run)` are a transport's, which splits a start into a masked claim
and an unmasked block ("Contexts" below), and a program need not call
them. The receive engine has a one-shot shape - `arm(data, request,
priority, irq)`, `start(run)`, `start_discard(cell, length)`, `take()`,
`full()`, `idle()`, `source_left()` (the bytes still to read from the
peripheral) - and a circular one - `arm(data, request, storage, priority)`,
`start()`, and the counter util/ring.hpp's HardwareRing reads,
`remaining()` and `laps()`, with `count_marks(f)` counting laps in the
channel's handler from the half and full marks `service()` handed back
(both at one entry: two laps, so a lap a held handler missed reads as an
overrun: "The engines against the chapter", below).

An engine armed by hand is serviced by the program: the handler of the
channel's vector calls `service()` and acts on what it hands back -
`abandon()` on `flag_error`; otherwise `complete()` on `flag_complete` for a
one-shot block and `count_marks(f)` for a ring. Until `complete()` runs, a
transmit engine stays busy and refuses every start ("A transmit engine by
hand" below).

`DmaLoopEngine<n, ch, Elem>`, util/block_stream.hpp's `BlockPlayer`:
`arm(data, request, priority, irq)` (the binding: the peripheral's
register, its request with DREQ, `low_weight_high` by default),
`start(table)` (the channel reset - on a disabled channel one load of
CxCR and stores of CxCR and CxFCR - then the table's block, the one-word
item holding its first address, CxLLR.USA, LAP and EN in ten stores:
CxTR1, CxTR2, CxBR1, CxSAR, CxDAR, CxLBAR, CxLLR, CxFCR and CxCR twice,
besides three loads and three stores of the engine's own state, once a
waveform), `service()`, `complete()` (a lap counted, nothing re-armed),
`laps()`, `length()`, `remaining()`, `running()`, `abandon()`,
`faults()`, `stop()`. The table is lent to the channel until `stop()`.

`DmaCopyEngine<n, ch>`: `arm(priority)`, `copy(dst, src, count)`,
`fill(dst, cell, count)`, `busy()`, `abandon()`, `faults()`,
`burst_bytes`.

Contexts. The bindings (`arm()`, `load()`, `DmaChannel::reset()`,
`Dma<n>::init()` and `Dma<n>::reset()`) are setup verbs, for main or the
owner's setup. `DmaChannel::reset()`, and with it the engines' `stop()` and
`abandon()` and the receive ring's `start()`, waits for a running channel's
suspension or for the end of its block, at most `dma_suspend_spins` (200 000)
turns: a turn of the release build's loop is one CxSR and one CxCR load and
seven instructions with a taken branch, some seventeen cycles on an STM32H5,
so some 14 ms at 250 MHz - on a bus that no longer answers, the one case that
takes it. A transmit engine's `stop()` takes its block's end before the
channel is reset, masked for two stores as `abandon()` does, so a block that
completes while the channel is being suspended reports nothing through
`complete()` and no `claim()` starts another under the stop; a transport drops
its own request before it stops its engines. The receive engine's `stop()` and
`abandon()` refuse a run instead: from their first store to their last a
`start(run)` or a `start_discard()` in a handler that enters meanwhile answers
false and touches nothing, so a program that chains runs in the channel's
handler finds the channel stopped when the verb returns. The ring's `start()`
is not refused there: a handler that restarts a ring is kept out by its owner.
No block start waits. The
transmit engine's start reads no register of the channel: its own busy flag,
taken down by `complete()` in the completion interrupt or by `abandon()`, says
the register file may be written. The receive engine's one-shot start reads
the engine's mark of a stop under way and then CxCR once, refusing a running
channel, and the copy engine's start reads CxCR
once, refusing a running channel, and CxSR once, for a transfer error the last
block left. No start masks interrupts, and of the other verbs `abandon()` and
a transmit engine's `stop()` alone do, for the stores that take the block's
end; `claim()` is the test-and-set a transport with two starting contexts
masks itself (the USART's transport masks it, the critical section four instructions long).
`service()` is called from the channel's own vector and nowhere else.

## The engines against the chapter

The transmit engine's binding writes CxTR2 (the request and DREQ), CxDAR (the
peripheral's register, fixed), CxLLR cleared and CxCR's word (the level, the
enables), after a channel reset. A block is CxFCR (the flags), CxSAR, CxBR1
(the size in bytes) and CxCR with EN - four stores. CxTR1 holds the block's
beat and memory increment, and is stored only when they differ from the last
block's, compared with the engine's own copy: a run of bytes after a run of
bytes stores nothing there. Read in the release disassembly of a serial
transport's transmit vector, which completes a block and starts the next: the
flags one load and one store, the claim four instructions under PRIMASK (the
load of the busy flag, its test, and its store), the USART's TC cleared, then
the four stores - no call in the transport's path, no read of the channel
before its EN; the engine's own state is read beside the stores (its kept
CxTR1 and its CxCR word). The vendor's library stores six times a block -
seven with a half-transfer callback, eight with a suspend one - and reads
CxBR1 once and CxCR two to four times (DMA_SetConfig's read-modify-write of
CxBR1 and three stores, then HAL_DMA_Start_IT's read-modify-writes of CxCR,
the enable among them).

The receive engine's one-shot block reads the mark of a stop under way (one
load and one branch) and CxCR once (a running channel refuses it), and stores eight times - CxTR1, CxTR2, CxSAR, CxLLR, CxFCR,
CxDAR, CxBR1, CxCR with EN - because the circular start below shares the
binding and writes its own CxTR1 and CxLLR over it. A start that stores
only what the last block changed is born with the bus hosts, the shape's
first users ("Not covered yet").

The receive ring's binding names the ring's storage; `start()` writes the
whole register file - CxTR1 (single beats, the source fixed on the
USART's receive data register over port 0, the destination incremented
over port 1), CxTR2 (the request, and TCEM, the field that says when the
completion rises: at the end of each block), CxBR1 (the ring's bytes),
CxSAR, CxDAR (the ring's first element), CxLBAR and CxLLR (UDA set, LA
the item's own offset) - then CxCR without EN and with it. From there the
channel writes the ring lap after lap, reloading CxDAR from the one-word
item at every lap's end, and nothing re-arms it. `remaining()` is the
ring's end less CxDAR, shifted to elements: one load of the channel, two
of the engine's state (the ring's end and the shift), a subtraction and a
shift, read in the disassembly of the consumer's look. CxDAR and not
BNDT, because BNDT counts what left the USART for the FIFO and CxDAR what
reached memory: a consumer that read BNDT could find its last element not
yet written. The two marks interrupt, half and full, so a stream with no
silence wakes its consumer twice a lap. `laps()` is counted in the
handler and lags the address by the handler's latency: between CxDAR's
reload and the handler the address says "a new lap" while `laps()` still
counts the old one, and HardwareRing reads `laps()` first, the address
second, and adds back the lap a head that went backwards shows
(util/ring.hpp's HardwareRing, "Positions, not indices").

The two marks also tell a handler held off past half a lap from one served in
time. A flag latches any number of its events, so a vector held a lap and more
finds one full mark for two wraps, and an owner that counted the full mark
alone would hand out the bytes a lap ahead as the stream (measured on the
STM32H562's serial ring, [../stm32h5/dma.md](../stm32h5/dma.md), "The serial
ring"). The engine's `count_marks(f)`, which the transport calls, counts the
marks of one entry with `util/ring.hpp`'s `ring_laps_of_marks()`: both at once
count two laps, one more than they prove, the one way `laps()` leads the
address, and the view's next look counts an overrun and skips
([../design/ring.md](../design/ring.md), "A handler held past half a lap").
The cost: one more test on the flags the vector already read, and a skip
whenever the vector is held more than half a lap's time, lost bytes or not.

The copy engine's binding writes CxTR2 (SWREQ, the software request of a
memory-to-memory transfer) and CxCR's level, and both stand from block to
block; a block is CxTR1 (its beat, bursts and ports), CxSAR, CxDAR, CxBR1
and CxCR with EN - five stores, after one load of CxCR and one of CxSR.
The burst is half the channel's FIFO, the largest the channel issues
whole: four bytes on channels 0 to 3, sixteen on 4 to 7. The destination
port is chosen per block: port 1 when source and destination are on
different slaves of the bus matrix, port 0 like the source when they are
on one (the family's `one_slave()`, a dozen instructions without a branch on the
STM32H5).

The engine keeps no state of its own but the count of its faults: the channel
holds the rest. EN, which the hardware clears at the end of a block and at an
error (16.8.9), says whether a block runs; CxSR's error flags say whether the
last one failed; CxCR, read for EN, carries the level into the next enable,
with SUSP cleared in that same store: a stop that ran out of turns (`reset()`
answering false) leaves SUSP set, which only a reset clears (16.8.9), and a
block that then ends by itself clears EN alone, so the next enable from CxCR's
word as read would suspend the new block at once and leave `busy()` true for
good. The completion flags are never read, so they are never cleared: no
interrupt is enabled on them, and 16.4.2's sequence has no clear before an
enable. What this rests on is measured ("Bench findings"). `busy()` is inline
in the caller's loop and reads CxCR alone while the block runs, so a poll loop
touches no SRAM; once EN is clear it reads CxSR for an error. A failed block
is counted in `faults()` and its channel reset, as 16.4.17 asks before the
next enable, by the `busy()` that answers false for it or, when nobody asked,
by the next start.

The start is one call deep and saves five registers, some forty-five
instructions in the release disassembly: ten check the run and the
destination, a dozen choose the port, two load the channel and five store
to it. It takes 67 cycles from the call to its return, and the `busy()`
that answers false 15: 82 a block, on an STM32H562. The vendor's library
(HAL_DMA_Start and HAL_DMA_PollForTransfer, compiled with the same options
and run on the same board) takes 56 cycles for its start and 71 to find a
block ended, 127 a block, its software lock and state included. Its start
is eleven cycles shorter: it checks no address and keeps the ports the
program set at its init.

## Stopping a channel

16.4.4's sequence is: write SUSP, wait for CxSR.SUSPF, write RESET. SUSPF does
not come when SUSP is written close to the block's end: the block completes,
EN clears, TCF rises, and a wait for SUSPF alone runs to its limit (measured
on a copy; the chapter does not describe it). `DmaChannel::reset()` therefore
ends its wait on either, SUSPF or EN clear, the two steady states 16.8.9 names
for a reset. It also writes SUSP with EN clear in the same store: a 0 into EN
is ignored on a running channel (16.8.9), where a 1 would enable again a
channel whose block ended between the load of CxCR and the store. A block that
ends by itself while `abandon()` stops it is counted as abandoned, although
its destination may be whole.

## One owner a channel

A channel is what docs/design/dma.md's ownership rule calls a SLOT - the
unit it gives to one owner - named `DmaSlotId<n, ch>`, and its owner is
the request it serves - `DmaOwner<usart, 3, tx>` for USART3's transmit -
or a tag. A `Uart` claims its engines' channels for its two requests in
its class body; a `DmaCopyEngine<n, ch>` claims its channel for
`DmaCopyOwner<n, ch>`. A second owner on a claimed channel does not
compile, nor a second channel for a claimed request, the error naming the
slot and both owners, or the owner and both slots
(test/family_stm32h5/neg's `dma_copy_on_a_uart_channel.cpp` for the
first, `dma_one_request_on_two_channels.cpp` for the second). A bare
`DmaTxEngine` or `DmaRxEngine` claims nothing, nor does a `DmaChannel` a
program loads by hand: such a program writes the claim beside it,

```cpp
static_assert(brio::dma_claim<brio::DmaSlotId<1, 2>, brio::DmaOwner<brio::DmaPeriph::spi, 1, brio::DmaSignal::tx>>);
```

and nothing checks that it did. Evaluating `dma_claim` records the owner,
and a second claim on the same channel in the same source file fails to
compile; claims in two different source files are not compared (the
design page, "The ownership rule").

## The levels

`DmaPriority` names the arbiter's four: `low_weight_low`, `low_weight_mid`,
`low_weight_high` and `high`. An engine's default follows from what its
channel loses when it is not served: a receive engine takes `high`, because
the peripheral it empties overruns; a transmit engine and the player take
`low_weight_high`, because a peripheral they feed waits; a copy takes
`low_weight_low`. Every `arm()` takes another.

What the arbiter makes of the levels depends on how ready a channel is:
between two copies in bursts of half the FIFO the levels change nothing,
because a channel with a full FIFO is not ready again until it has written,
and the other channel takes the port meanwhile; in single beats the weights
are exactly 16.4.11's, three to one and five to one, and level 3 takes
everything ("Bench findings"). A paced channel - a receive engine, ready
once its peripheral has an element, or a transmit one, ready while there is
room - asks beat by beat, so it meets the weights as single beats do. Under
channels of a higher level that always ask it is not served at all.

## How to use it

A serial port on the engines is on the STM32H5's page
([../stm32h5/dma.md](../stm32h5/dma.md), "A serial port on the GPDMA"). The
controller and channel numbers and the vectors' names below are the
STM32H5's.

### A copy and a fill

The smallest use above is the copy. A fill writes copies of one element
the channel reads at every beat (an excerpt; `pixels` is a `uint16_t`
array of 320 x 40):

```cpp
using Copier = brio::DmaCopyEngine<1, 5>;
static const uint16_t background = 0x001Fu;   // the cell: in memory, kept until done
Copier::arm();
if (Copier::fill(pixels, &background, 320u * 40u)) {
    while (Copier::busy()) { }
}   // busy() answering false is the fence: pixels may be read here
```

A copy's completion raises no interrupt here: an active-object program
does not spin in `busy()` for long, it asks `busy()` again from a timer's
event or between other work.

### A transmit engine by hand

A program that drives a peripheral's register itself arms a bare engine,
claims its channel, and services its vector (an excerpt: `spi_dr` is the
data register's address and 7 is SPI1's transmit request in table 142):

```cpp
using Tx = brio::DmaTxEngine<1, 2>;
static_assert(brio::dma_claim<brio::DmaSlotId<1, 2>, brio::DmaOwner<brio::DmaPeriph::spi, 1, brio::DmaSignal::tx>>);

extern "C" void GPDMA1_Channel2_IRQHandler() {
    const uint8_t f = Tx::service();
    if ((f & Tx::flag_error) != 0u) {
        (void)Tx::abandon();     // counted in faults(); the channel reset, the binding kept
    } else if ((f & Tx::flag_complete) != 0u) {
        (void)Tx::complete();    // the engine free again: the next start() is taken
    }
}

// at setup: Tx::arm(spi_dr, 7u);  then, with the run kept until complete():
// if (!Tx::start(std::span<const uint8_t>(frame))) { /* a block is still in flight */ }
```

### A channel by hand

A program that drives a channel itself loads a `DmaBlock` and claims the
channel (an excerpt, with `src` and `dst` word arrays of 64 elements):

```cpp
using Ch = brio::DmaChannel<2, 4>;
struct ScratchTag {};
static_assert(brio::dma_claim<brio::DmaSlotId<2, 4>, ScratchTag>);
brio::Dma<2>::init();
if (Ch::reset() && Ch::load(brio::DmaBlock{.source = reinterpret_cast<uintptr_t>(src),
                                           .destination = reinterpret_cast<uintptr_t>(dst),
                                           .bytes = sizeof(src),
                                           .source_width = brio::DmaWidth::word,
                                           .destination_width = brio::DmaWidth::word,
                                           .source_burst = 4,
                                           .destination_burst = 4})) {
    std::atomic_signal_fence(std::memory_order_seq_cst);   // src's stores before the enable
    Ch::enable();
    while ((Ch::status() & (brio::DmaFlag::complete | brio::DmaFlag::error)) == 0u) { }
    std::atomic_signal_fence(std::memory_order_seq_cst);   // dst read after the flags
}
```

## The suite

One suite judges the driver for every chip that carries the block,
`test/st/gpdma_v1_suite.hpp`. It is written against the block's description,
the manual's and the registers', and it asks nothing of the core that runs
it: a verdict rests on bytes, on register bits, on the order and the number
of events, and on time in the controller's own clock. **It passes on
the block's model and on an STM32H562.**

It needs no wire. The peripheral it serves is one that hears itself: what
the transmit engine pours into it comes back to the receive engine. A letter
is one group of verdicts, and on a board one command key of the console:

| Letter | What it judges |
|---|---|
| `a` | both controllers' registers: the reset values, every bit a program may write kept, the gate, `init()` over an open one and a closed one, the reset pulse |
| `b` | 512 bytes on each of the sixteen channels, exact and nothing around them; the flags, both addresses, BNDT and the FIFO after them; the channel's own line and bit of GPDMA_MISR; each flag cleared alone; a block loaded over another transfer's words |
| `c` | the raw block: every beat, five source bursts by four destination ones up to 64 beats, both ports, fixed addresses, across 1-Kbyte boundaries, on an 8- and a 32-byte FIFO; 65535 bytes |
| `d` | the copy engine: copy and fill at every beat, 25 pairs of offsets, every length from 1 to 40; between two slaves of the bus matrix |
| `e` | everything the driver refuses, a start over a running block included, each channel register read before and after |
| `f` | a data, a link and the setting errors, one by one, the line raised and the channel usable after its reset; each engine's error counted once and the next block whole |
| `g` | the transmit engine: blocks of 1 to 200 bytes, one interrupt each, a block in the time of its frames; one cell sent again and again; `claim()` and `launch()`; `DmaIrq`, and the line an engine armed with no interrupt closes |
| `h` | the receive engine's run: what `take()` counts is in memory; `start_discard()`; `abandon()` in the middle |
| `i` | the ring: seven laps with nobody re-arming it, two marks a lap, the counter while it runs, a run and the ring again, its handler held for two laps |
| `j` | the player: laps joined with no frame empty between them, another table over a running one - one receive run, started on a receiver just emptied, in which the new table follows what was left of the first - `stop()`, `abandon()` |
| `k` | both transport engines and the player with beats of two and four bytes; where the beats go to memory, the program keeps the peripheral's data register filled, so that its request comes again |
| `l` | a block suspended at 24 moments: it stands still, what is left, held and landed adds up to it, and it ends whole when resumed |
| `m` | a copy given up at 200 moments and a transmit block stopped at 48, from start to past the end; a copy that never ends; a requester that is not there |
| `n` | what the end stands on: the last element and the flag in the very next access after EN reads clear, alone and among seven channels that never stop |
| `o` | the levels: the share of the port two copies take at each pair of levels; the ring under four channels that always ask, above and below it |
| `p` | figures, judged by nobody: bytes a cycle by beat, burst and port, and what a copy costs the core |

**On a PC** the controllers are a model (`brio/host/sim_gpdma_v1.hpp`),
written from the manual, whose channels move the PC's own memory: the FIFO
and its bursts, the arbiter, the requests, the linked list, the suspension
and the errors. Its peripheral asks as a USART was
measured to: once each time its data register empties, and for no received
byte while its overrun flag is up. The suite runs on it at six core speeds, from a register
access a cycle to one every two hundred, and at three of them once more letter
after letter without a reset, as a board runs it; the model lists each rule of
the manual the driver breaks on the way: one is a failure. Beside the letters
the program judges what no board can show: the length and the port of every
burst, the end of a transmit block or of a receive run falling between any two
accesses of a stop, its handler starting the next, a channel that does not
stop. What this proves is the driver against the description,
not the silicon.

The suite's own strength was measured by breaking the driver on purpose: of 164
changes, each in a place a person gets wrong, the suite and those cases tell 154,
and the other ten make no difference to what the channel or the program does.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_gpdma_v1)
build-cmake/host/test_st_gpdma_v1
```

**On a board** the suite is the application `test_st_gpdma_v1` of the
family's project. `brio flash` writes it, and `brio run <board> z` runs every
letter and counts the verdicts. The application's source names the peripheral
that hears itself, the pad it takes and what holds that line between frames.

**What it leaves out**: the transports over the engines and the way a
peripheral raises and drops its request, which are the peripheral's; what
the controller does while the core sleeps.

## Bench findings

Measured on the STM32H562 (RGT6 and VGT6, revision X) at 250 MHz, ten runs
or more on each of two boards; the figures were the same on both unless a
range is given. They were taken apart from the suite above.
CPU cycles and cycles of the controllers' clock are the same there.

- **The reset values and a channel's reset**. After the RCC's pulse every
  channel reads 16.8's reset values. CxCR.RESET on a disabled channel clears
  EN and SUSP; CxTR1 and CxTR2, which the reset's store does not write, kept
  their values. CxCR read back 0x0082 0100, its level, LAP (the port a linked
  list is read over) and TCIE (the completion's interrupt enable), but
  `DmaChannel::reset()` writes those back in the very store that sets RESET,
  so the reading cannot tell kept from rewritten.
- **A block on every channel**: 1028 bytes in four-word bursts,
  across a 1-Kbyte boundary, on all sixteen channels, byte-exact; after
  it TCF and IDLEF set, EN clear, BNDT 0, CxSAR and CxDAR one past the
  block - the property the receive ring's `remaining()` stands on.
- **The copy engine**: 384 cases a channel - copy and fill at byte,
  half-word and word beats, every source and destination offset from 0 to
  7 elements, across a 1-Kbyte boundary - byte-exact with the guard bytes
  around the destination untouched, on channel 4 (sixteen-byte bursts) and
  channel 2 (four-byte bursts). `abandon()` 200 cycles into an 8192-byte
  block had copied the first 144 bytes when it stopped the channel, in
  every run, and the next copy on it was exact.
- **The throughput ladder**, bytes per core cycle for 8192 bytes,
  channel 4 unless named. SRAM1, SRAM2 and SRAM3 are three slaves of the
  STM32H562's bus matrix, and a column with one port has both ends on it:

  | beat and burst | SRAM1 to SRAM1, one port | split ports | SRAM1 to SRAM3, one port | split ports |
  |---|---|---|---|---|
  | byte single | 0.50 | 0.50 | 0.25 | 0.50 |
  | byte INCR16 | 0.50 | 0.48 | 0.47 | 0.91 |
  | half-word single | 1.00 | 1.00 | 0.50 | 1.00 |
  | half-word INCR8 | 1.00 | 0.94 | 0.89 | 1.67 |
  | word single | 1.99 | 1.99 | 1.00 | 1.99 |
  | word INCR4, INCR8, INCR16 | 1.99 | 1.77 | 1.59 | 2.89 |
  | word single and INCR4 on channel 0 (8-byte FIFO) | | 1.33 | | |

  (INCRn is a burst of n beats.) SRAM2 to SRAM3 split ran as SRAM1 to SRAM3.
  So: within one SRAM a copy is bound by the one slave at a beat every other
  cycle, and two ports only queue at it; between two SRAMs the two ports
  overlap and bursts reach 2.89 bytes a cycle, 72 % of one 32-bit port's 4; a
  burst beyond half the FIFO buys nothing, since the hardware cuts it there.
  An 8-byte channel moved a word every three cycles where the 32-byte channel
  moved one every two, single beats and bursts alike, two thirds of the rate;
  the cause is not established - the chapter gives the FIFO's size and not its
  pipelining. The engine itself, from the call to the answer that the block is
  done: 1.96 within SRAM1 and 2.82 from SRAM1 to SRAM3, against the CPU's
  memcpy at 1.75 and 1.76. Eight loads of a channel register take 36 cycles,
  eight stores and a DSB 17 (30 and 15 in an image that differs elsewhere: a
  few cycles are the code's placement). The same copy into SRAM3 waited for by
  a poll loop that stores and reloads four words of its stack each turn - the
  stack is in SRAM3 - ran at 2.48, and at 2.44 when the loop also read a word
  in SRAM1: the core's accesses take turns with the channel's at the bus
  matrix, which is why `busy()` polls CxCR alone, inline.
- **What a copy costs the core**, in cycles, two reads of the ruler being one
  apart: the start 67 within SRAM1, to SRAM3 and after a block nobody asked
  `busy()` about, 68 for a fill; 33 for a start refused over a running block;
  15 for the `busy()` that answers false. The start and the refusal are timed
  under a mask, over a 1024-byte block: the refusal's window, from the first
  start's enable to the second start's read of CxCR, is under 120 cycles, and
  no copy moves more than the 4 bytes a cycle of one 32-bit port, so the block
  runs 256 cycles at least and no interrupt can end it inside the window. A
  whole copy of words on channel 4, from the call to that answer, beside the
  CPU's memcpy:

  | bytes | engine, within SRAM1 | engine, SRAM1 to SRAM3 | memcpy, within SRAM1 | memcpy, SRAM1 to SRAM3 |
  |---|---|---|---|---|
  | 16 | 92 | 94 | 40 | 39 |
  | 32 | 104 | 100 | 53 | 52 |
  | 64 | 116 | 112 | 86 | 85 |
  | 128 | 152 | 130 | 122 | 121 |
  | 256 | 212 | 178 | 194 | 193 |
  | 512 | 344 | 262 | 338 | 337 |
  | 1024 | 596 | 442 | 626 | 625 |
  | 2048 | 1112 | 790 | 1202 | 1201 |

  The figures are the least of 32 copies a run, the same on all 40 runs (one
  cell one cycle less, twice); the longest of a run was up to 49 cycles more
  in some rows, and a start took 111 once, the tick interrupt running beside
  the measurement. So a copy waited for is finished sooner than memcpy's from
  256 bytes between two SRAMs and from 1024 within one; and the core's own
  share, the start and the last `busy()`, 82 cycles, is under memcpy's from 64
  bytes on, which is what a program gains that has other work meanwhile.
- **`abandon()` across a block's end**: 64 words within SRAM1, given up after
  a wait of 0 to 319 cycles, each in eight phases, 2560 blocks a run: 770 to
  772 stopped and counted, the others found over and counted as nothing, every
  channel stopped, the next copy exact. It took 31 cycles when the block was
  over; the longest of a run was 83 to 276, the tick interrupt running beside
  the sweep (what lengthened each was not counted). A stop that waits for
  SUSPF alone, on the same sweep, ran to its limit at every step of a stretch
  21 steps long at least (the sweep ended there): CxSR read 0x301, TCF and HTF
  and IDLEF with no SUSPF, after 2 001 102 cycles.
- **What `busy()` stands on**: 16 000 blocks a run of one to 64 words or
  bytes, to SRAM1 and SRAM3, and as many again with twelve other copy engines
  at `high` running 2-Kbyte blocks, restarted between the short ones. CxCR
  read in the first access after the start showed EN set, or the block already
  over; in the first access after EN read clear, TCF stood (half of the
  blocks) and the last element was in memory (the other half). And 4000 blocks
  a run from or to 0xE000 ED00, an address no master reaches: the error flag
  stood once EN read clear, each was counted once, by `busy()` or by the next
  start, the next copy was exact, and CxCR kept its level (`high`, 0x00C0
  0000) throughout. No exception on the 40 runs.
- **The errors**: a source on the core's private bus ends the block
  with DTEF (the data transfer error) and IDLEF (the channel idle), EN
  cleared (CxSR 0x0003 0401); after the reset the same channel moves a
  good block. Six bytes at word beats is a setting error, USEF (the user
  setting error), the channel disabled (CxSR 0x1001). The copy engine counts
  such an error, resets the channel and copies again.
- **The arbiter's weights**: two copies of 4096 bytes on channels
  4 and 5, both reading SRAM1 over port 0 and writing it over port 1,
  their bytes read (BNDT) 600 cycles after both enables. In bursts of four
  words the levels changed nothing (616 bytes and 624, whatever the
  levels). In single beats: equal levels 612 and 624; level 0 against
  level 1, 308 and 928 (3.01); against level 2, 208 and 1032 (4.96);
  against level 3, 8 and 1232.
- **A USART's requests**, on the STM32H562RG, the USART's FIFO off. A block
  of thirteen one-byte beats on the transmit request, a word in memory for
  its destination and nobody writing TDR: one beat moved and the block stood
  there, CxSAR four bytes on, which is what the FIFO had taken in; with the core writing TDR whenever it was empty the block
  ended, 3 runs of 3. A receive run started on a receiver whose overrun flag
  was up: one byte, and nothing more.
- **The player and a converter's ring at 500 ksps**, whole under fourteen
  copies: measured by the analog peripherals' own suite, on the STM32H5's
  page ([../stm32h5/dma.md](../stm32h5/dma.md)).

## Not covered yet

Driver gaps:

- **Triggers** and the trigger overrun: born with the first
  transfer paced by a timer or chained to another channel.
- **Linked lists beyond the ring's one item** (link step mode, scatter
  and gather, an item inserted at run time): born with a user that needs
  more than one block per start.
- **2D addressing and the repeated block**: born with the display stack's
  rectangles.
- **Data handling** (packing, padding, sign extension, byte exchanges):
  declined for the engines, which need every element in memory as soon as
  it arrives; born with a user that converts on the way.
- **Block requests and peripheral flow control** (tables 143 to 145): born
  with the LPTIM and I3C drivers that raise them.
- **An engine paced by a timer's burst**: born with the timer chapter's first
  user; the one-shot receive start that stores only what the last block
  changed comes with it (the bus hosts take the engines as they are).
- **A copy's completion interrupt**: the copy engine polls; born with the
  first program that must learn of a copy's end without asking.
- **A copy longer than 65535 bytes**: one block is BNDT's sixteen bits;
  a longer copy would chain blocks through a list or repeat a block on a
  2D channel, born with the first user.
- **A transfer across Stop**: the registers are kept and the GPDMA has no
  wake-up from Stop (16.6, table 141); what a running ring or block does
  across it - frozen and resumed, or bytes lost at the USART - was not
  measured; born with the first program that stops with a transport
  running.
- **The transmit engine's `bind()` discards `DmaChannel::reset()`'s
  false**: a channel whose suspension never comes is left running, and
  `bind()`'s CxCR store resumes it while the engine reads free; a
  `start()` then answers true over a block it did not write. Reachable
  only under a stalled bus, a suspension that never completes; the fix,
  not built, keeps the engine busy and counts a fault there.

Implemented but not bench-verified:

- **How full a source burst may find the FIFO.** 16.4.10 prints the
  condition with half the FIFO's size, which leaves the two bursts it calls
  pipelined little overlap; the model runs the suite both ways, and no
  register shows which one a chip follows.
