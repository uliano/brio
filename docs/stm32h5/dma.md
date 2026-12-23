# GPDMA - data moved without the CPU (STM32H5)

This page is for a programmer who wants data moved without the CPU: a
serial line's bytes landing in a ring, a run of memory poured into a
peripheral's data register, a block of memory copied or filled. The
STM32H5 has two GPDMA controllers of eight channels each, and
`brio/stm32h5/dma.hpp` holds them in four layers: `Dma<n>`, one
controller (its clock gate, its reset, its interrupt summary);
`DmaChannel<n, ch>`, one channel's registers, its class, its stop, and a
raw block for a program that drives a channel by hand; `DmaTxEngine` and
`DmaRxEngine`, the engines a transport takes as template parameters, and
`DmaLoopEngine`, the player that pours one table into a peripheral for
ever (a DAC's waveform); and `DmaCopyEngine`, copy and fill from memory
to memory. Three terms of
brio's own carry the page. A TRANSPORT is the driver that carries a
peripheral's data stream for a program - here the serial port, `Uart`,
which has two optional engine parameters. An ENGINE is the driver layer
that owns one channel and moves a RUN, a buffer and its length, into or
out of a peripheral's register. A BEAT is one element moved by the
channel, a byte, a half-word or a word. Most programs meet the engines
only as template arguments of a transport ([usart.md](usart.md)); this
page is where their rules and their cost are.
`brio/stm32h5/dma_engine.hpp` holds the vocabulary a transport names
without including the controller: `NoDmaEngine`, the default of an engine
parameter that holds no engine; the four levels of the arbiter,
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
(`low_weight_low` by default, "The priority rule here"). `copy()` starts a
block of 1024 elements of the arrays' type and returns at once; it answers
false, and starts nothing, while a block runs, for an empty block or one
past 65535 bytes, or for an address not aligned on its element. `busy()`
stays true until the block has ended.

What decides correctness even there. A channel belongs to one owner for
the whole image: the request it serves, or a TAG - an empty type a
program names as the owner - where no peripheral paces it ("One owner a
channel" below). The buffers are lent to the channel: `frame_in` and
`frame_out` stay in place and untouched from the start until `busy()`
answers false, and nothing checks it. A buffer the channel writes needs
the compiler told before the program reads it back, because the compiler
sees only an address handed to a register and may keep old values in its
own registers: `busy()` tells it - every answer once the channel's enable
reads clear is a compiler fence (`std::atomic_signal_fence`), and `copy()`
and `fill()` place one before the enable, so the program's stores into
the source are made first. A program that learns of a completion another
way (a channel's flags polled by hand, as in "A channel by hand" below)
places the fence itself, or reads through `volatile`; util/ring.hpp's
HardwareRing places its own. The fences are compiler-only, which is the
assumption util/ring.hpp's contract carries for every family with DMA: an
in-order core with no data cache between it and the channel
([the ring's design page](../design/ring.md), "No critical section, no
platform"). On the STM32H5 the data
cache sits on the core's system bus and caches only the external
memories, the SRAMs bypassing it (RM0481 9.3), so no cache maintenance is
owed around a block in SRAM. And an address no GPDMA
master reaches - the core's private bus at 0xE000 0000 - ends the block
with a transfer error, which `busy()` counts in `faults()`.

## Documents of record

| Document | Revision | Sections used |
|----------|----------|---------------|
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 6 | ch. 16 GPDMA: 16.3.2 (table 140, the channel classes), 16.3.4 (table 142, the requests), 16.3.5 (table 143), 16.3.6 (table 144), 16.3.7 (table 146, the triggers), 16.4.2 to 16.4.4 (direct programming, suspend, abort), 16.4.5 to 16.4.9 (linked lists), 16.4.10 (the FIFO, bursts, data handling), 16.4.11 (requests and arbitration, figure 93), 16.4.13 (circular buffering), 16.4.14 (peripheral flow control), 16.4.17 (errors), 16.6, 16.7 (interrupts), 16.8 (registers: 16.8.12 and 16.8.13 CxBR1, 16.8.14 CxSAR, 16.8.15 CxDAR); 2.1.5 and 2.1.7 (the masters' buses, the bus matrix); 9.3 (what the data cache caches); 11.8.19 and 11.8.26 (the gate and reset); 56.5.20 (the USART under DMA) |
| ES0621, STM32H523/533 errata | Rev 3, revision A | 2.2.2, 2.15.2 and 2.16.1, ES0565's 2.2.2, 2.16.2 and 2.17.1 word for word |
| ES0565, STM32H562/563/573 errata | Rev 9, revision X | 2.2.2 (a trigger wired to the RTC's wake-up interrupt: triggers are not used here); 2.16.2 and 2.17.1 (DMAT cleared and set again: st_usart sets it once) |
| The vendor's library, stm32h5xx_hal_dma.c and stm32h5xx_hal_dma.h | STM32CubeH5 HAL V1.5.0 (V1.2.0 and V1.3.0 the same in what is used) | read as the oracle of a block start's shape and cost (DMA_SetConfig, HAL_DMA_Start_IT, HAL_DMA_Abort) and of the request numbers, which match table 142 |

## What the silicon does

Each controller has eight channels, and each channel has its own FIFO,
its own level, its own vector and its own register file: two transfer
registers (CxTR1: the beat widths, bursts, increments, master ports and
data handling of the source and the destination; CxTR2: the request, the
trigger, when the completion event rises), a block register (CxBR1: the
size in BYTES, 16 bits, the field BNDT), the source and destination
addresses, and a linked-list address (CxLLR) with its base (CxLBAR).
Table 140 gives the channels three classes, the same on both controllers:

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
takes the request's number from table 142 (USART1's receive is 21, its
transmit 22, and so on), any request on any channel; no device header
spells the numbers. One request on two enabled channels is forbidden and
not reported (16.8.11's caution). With DREQ set - the peripheral is the
destination - "the first memory read of a ... block ... is gated by the
occurrence of the corresponding and selected hardware request" (16.4.11).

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

Both master ports reach every memory and peripheral (2.1.5): the flash,
SRAM1, SRAM2, SRAM3, the backup SRAM, AHB1 to AHB4 and the APB
peripherals behind them, the FMC and the OCTOSPI. They do not reach the
core's private bus. The bus matrix arbitrates round robin between its
masters - the core, the two GPDMAs and the others - at each of its
SLAVES, the targets it serves, each SRAM a slave of its own (2.1.7).

In Sleep the controllers run on and their interrupts wake the core - but
with a memory's clock stopped in Sleep (`Rcc::sleep_gate()`, off by
default) a transfer that touches it is corrupted with no error flag
([pwr.md](pwr.md), "The memories' clocks in Sleep"); in
Stop the registers are kept, and table 141 gives the GPDMA no wake-up
from it; Standby powers them down (16.6). What a channel left running
across Stop does is not measured ("Not covered yet").

## The silicon's offer, and what this driver takes

| What the chapter offers | Here | Why |
|---|---|---|
| A request on any channel (REQSEL) | used | the transport supplies table 142's number at `arm()`; the ownership check stands in for 16.8.11's unchecked caution |
| The channel classes of table 140 | stated per channel (`DmaChannel::fifo_bytes`, `two_d`) | the copy engine sizes its burst from them; which channel a transport takes is the program's choice, guided by "Which channel for what" below |
| Configuration once, a block as few stores as the chapter allows | used | `arm()` writes everything a block does not change; a transmit block is CxFCR, the memory address, CxBR1 and CxCR with EN - four stores and no load of the channel ("The engines against the chapter", which gives the receive and copy blocks' counts) |
| A receive ring by a recursive linked-list item | used | no CPU between laps; the item is one word |
| A player by the same item turned round | used | `DmaLoopEngine`: the item restores CxSAR at every lap, so a table repeats with no CPU between laps; the DAC's waveform ([dac.md](dac.md)) |
| The FIFO and bursts on the memory side of a transport | declined | a burst of words packed from bytes (PAM) holds received bytes in the FIFO until a word is whole, so the tail of a burst would not land; a word read unpacked into bytes on the transmit side needs a run that starts on a word (16.8.14) and is a whole number of words (16.8.12), which a ring's runs are not; single beats of the element width at both ends |
| Bursts of half the FIFO on a copy | used | the largest burst the channel issues whole (16.4.10); measured against single beats and longer bursts in "Bench findings" |
| Two master ports | used | a transport's peripheral on port 0 and its memory on port 1; a copy's ports chosen per block by the addresses: split between two slaves, one port within one SRAM (measured) |
| The four levels | used | the levels by direction ("The priority rule here"); the receive ring's level is `UartOptions::rx_priority` |
| Half and complete events | used by the transports | the ring's two marks; a transmit block's completion; the error flags armed with them (`DmaIrq`) |
| A completion interrupt on a copy | not used | the copy engine polls (`busy()`); born with its first user, a program that must learn of a copy's end without polling for it |
| Suspend and resume | used inside `DmaChannel::reset()` | the chapter's only way to stop a running channel, its wait ended by the block's own end too ("Stopping a channel" below); no verb suspends and resumes, nothing here needs to look at a running channel's steady state |
| Triggers (table 146) and the trigger overrun | not used | born with their first user (a timer-paced transfer, a channel chained to another's completion); ES0565 2.2.2 then applies |
| Link step mode, a list built at run time, a list item inserted by a second channel | not used | born with a user that needs more than one item |
| 2D addressing and the repeated block (channels 6 and 7) | not used | born with the display stack's rectangles ([../design/gfx.md](../design/gfx.md)) |
| Data handling: byte and half-word exchange, padding, sign extension, packing (PAM, SBX, DBX, DHX - CxTR1's fields for them) | not used, and refused by `dma_block_valid()` | equal widths at both ends throughout; born with a user that converts on the way |
| Block requests (BREQ, table 143) and peripheral flow control (PFREQ, tables 144 and 145) | not used | the LPTIMs' update requests and the I3C's receive; born with those drivers |
| TrustZone and privilege attributes | not used | TrustZone is off in the configuration this stratum is built for (the TZEN option byte clear, the program linked at the nonsecure addresses): every channel nonsecure, the attributes ignored |
| The debug freeze (DBGMCU_AHB1FZR) | not used | when a debugger halts the core every channel keeps running: the register stays at its reset value, which this driver does not change |
| The masked interrupt summary (GPDMA_MISR) | offered (`Dma<n>::pending()`) | each channel has its own vector, so no engine needs it |

## Types and verbs

`Dma<n>` (n = 1 or 2): `init()` opens the gate if it is closed and does
nothing else, which is what every engine's `arm()` calls; `reset()` pulses
the RCC's reset of the whole controller, a verb for a program that owns
every channel of it; `bus_clock()` and `pending()`.

`DmaChannel<n, ch>` (ch = 0..7): `fifo_bytes`, `two_d`, `irq()`; the
readbacks `enabled()`, `idle()`, `status()`, `flags()`, `fifo_level()`,
`remaining_bytes()`, `source()`, `destination()`, `control()`;
`clear(mask)`; `reset(spins)`, 16.4.4's stop, which waits at most
`dma_suspend_spins` turns for the suspension or the block's end and
answers false, leaving the channel suspended or still running, if neither
came; `load(const
DmaBlock&)` and `enable()`, the raw block. `DmaBlock` names a block field
by field (addresses, size, widths, increments, bursts in beats, ports, the
request and which side it paces, the level), and `dma_block_valid()` is
the arithmetic the hardware would otherwise answer with a setting error.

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
`abandon()` on `flag_error`; otherwise `complete()` on `flag_complete` for
a one-shot block and `count_marks(f)` for a ring. Until
`complete()` runs, a transmit engine stays busy and refuses every start
("A transmit engine by hand" below).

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
owner's setup. `DmaChannel::reset()`, and with it the engines' `stop()`
and `abandon()` and the receive ring's `start()`, waits for a running
channel's suspension or for the end of its block, at most
`dma_suspend_spins` (200 000) turns: a turn of the release build's loop is
one CxSR and one CxCR load and seven instructions with a taken branch,
some seventeen cycles, so some 14 ms at 250 MHz - on a bus that no longer
answers, the one case that takes it. A transmit engine's `stop()` takes
its block's end before the channel is reset, masked for two stores as
`abandon()` does, so a block that completes while the channel is being
suspended reports nothing through `complete()` and no `claim()` starts
another under the stop; a transport drops its own request before it stops
its engines. No block start waits. The transmit engine's start reads no register of the
channel: its own busy flag, taken down by `complete()` in the completion
interrupt or by `abandon()`, says the register file may be written. The
receive engine's one-shot start reads CxCR once, refusing a running
channel, and the copy engine's start reads CxCR once, refusing a running
channel, and CxSR once, for a transfer error the last block left. Nothing
in this file masks
interrupts; `claim()` is the test-and-set a transport with two starting
contexts masks itself (st_usart masks it, the critical section four
instructions long). `service()` is called from the channel's own vector
and nowhere else.

## The engines against the chapter

The transmit engine's binding writes CxTR2 (the request and DREQ), CxDAR
(the peripheral's register, fixed), CxLLR cleared and CxCR's word (the
level, the enables), after a channel reset. A block is CxFCR (the flags),
CxSAR, CxBR1 (the size in bytes) and CxCR with EN - four stores. CxTR1
holds the block's beat and memory increment, and is stored only when they
differ from the last block's, compared with the engine's own copy: a run
of bytes after a run of bytes stores nothing there. Read in the release
disassembly of the suite (the loop's transmit vector, which completes a
block and starts the next): the flags one load and one store, the claim
four instructions under PRIMASK (the load of the busy flag, its test, and
its store), the USART's TC cleared, then the four stores - no call in the
transport's path (the suite's tallying wrapper around it adds one), no
read of the channel before its EN; the engine's own state is read beside
the stores (its kept CxTR1 and its CxCR word). The vendor's library
stores six times a block - seven with a half-transfer callback, eight
with a suspend one - and reads CxBR1 once and CxCR two to four times
(DMA_SetConfig's read-modify-write of CxBR1 and three stores, then
HAL_DMA_Start_IT's read-modify-writes of CxCR, the enable among them).

The request is taken as a level. A transmit block started over an idle
USART, whose transmit request has stood since UE rose, moves at once
(letters `f` and `g` of the suite, "Bench findings"), and a channel enabled on a request no channel has
served yet takes it (letter `i`): the transport never kicks the first
beat.

The receive engine's one-shot block reads CxCR once (a running channel
refuses it) and stores eight times - CxTR1, CxTR2, CxSAR, CxLLR, CxFCR,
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

The two marks also tell a handler held off past half a lap from one
served in time. A flag latches any number of its events, so a vector
held a lap and more finds one full mark for two wraps: letter `o`, the
vector held under PRIMASK for 1.5 laps of the 512-byte ring from a lap's
last four bytes, counted 2 laps for 3 wraps and the ring handed out the
bytes a lap ahead as the stream - 512 bytes gone, no skip, at 1 and
10 Mbaud, six passes of six, with a transport that counted the full mark
alone. With both marks counted the same letter found 3 laps for 3 wraps,
one gap of 828 to 830 bytes in every pass and the skip epoch moved once
for it, no stray byte, no overrun at the USART - six passes in each of
ten runs of the suite on each board. The engine's `count_marks(f)`, which the transport calls, counts
the marks of one entry with `util/ring.hpp`'s `ring_laps_of_marks()`:
both at once count
two laps, one more than they prove, the one way `laps()` leads the
address, and the view's next look counts an overrun and skips
([../design/ring.md](../design/ring.md), "A handler held past half a
lap"). The cost: one more test on the flags the vector already read, and
a skip whenever the vector is held more than half a lap's wire time (256
bytes of this ring: 2.56 ms at 1 Mbaud, 256 us at 10 Mbaud), lost bytes
or not.

The ring runs without the kick. On the STM32G0 a receive channel starved
for a little over a character time can leave the USART's receive FIFO
wedged, its request standing and taken no more, and the cure there is the
KICK: DMAR, the USART's receive DMA enable, dropped and raised under the
running ring (StUsart's `rx_request_restart()`,
[../stm32g0/usart.md](../stm32g0/usart.md), "The receive FIFO under a
starved channel"). RM0481 56.5.20 forbids it here: DMAR "must not be
cleared before the DMA end of transfer", and a ring never reaches one. So
the family's traits turn the kick off (`Stm32h5Usart::rx_request_restart`
is false), and letter `j` measured the consequence the kick exists for: a
ring starved below copies, then the same receiver with no load, whole -
no wedge in the 40 starved runs, which shows that this starvation did not
wedge it, not that no other can ("Not covered yet").

The copy engine's binding writes CxTR2 (SWREQ, the software request of a
memory-to-memory transfer) and CxCR's level, and both stand from block to
block; a block is CxTR1 (its beat, bursts and ports), CxSAR, CxDAR, CxBR1
and CxCR with EN - five stores, after one load of CxCR and one of CxSR.
The burst is half the channel's FIFO, the largest the channel issues
whole: four bytes on channels 0 to 3, sixteen on 4 to 7. The destination
port is chosen per block: port 1 when source and destination are on
different slaves of the bus matrix, port 0 like the source when they are
on one (`dma_detail::one_slave()`, a dozen instructions without a branch).

The engine keeps no state of its own but the count of its faults: the
channel holds the rest. EN, which the hardware clears at the end of a
block and at an error (16.8.9), says whether a block runs; CxSR's error
flags say whether the last one failed; CxCR, read for EN, carries the
level into the next enable, with SUSP cleared in that same store: a stop
that ran out of turns (`reset()` answering false) leaves SUSP set, which
only a reset clears (16.8.9), and a block that then ends by itself clears
EN alone, so the next enable from CxCR's word as read would suspend the
new block at once and leave `busy()` true for good. The completion flags are never read, so they
are never cleared: no interrupt is enabled on them, and 16.4.2's sequence
has no clear before an enable. Letter `n` measured what this rests on
("Bench findings"). `busy()` is inline in the caller's loop and reads CxCR
alone while the block runs, so a poll loop touches no SRAM; once EN is
clear it reads CxSR for an error. A failed block is counted in `faults()`
and its channel reset, as 16.4.17 asks before the next enable, by the
`busy()` that answers false for it or, when nobody asked, by the next
start.

The start is one call deep and saves five registers, some forty-five
instructions in the release disassembly: ten check the run and the
destination, a dozen choose the port, two load the channel and five store
to it. It takes 67 cycles from the call to its return, and the `busy()`
that answers false 15 (letter `l`): 82 a block. The vendor's library
(HAL_DMA_Start and HAL_DMA_PollForTransfer, compiled with the same options
and run on the same board) takes 56 cycles for its start and 71 to find a
block ended, 127 a block, its software lock and state included. Its start
is eleven cycles shorter: it checks no address and keeps the ports the
program set at its init.

## Stopping a channel

16.4.4's sequence is: write SUSP, wait for CxSR.SUSPF, write RESET. SUSPF
does not come when SUSP is written close to the block's end: the block
completes, EN clears, TCF rises, and a wait for SUSPF alone runs to its
limit (measured on a copy, letter `m`; the chapter does not describe it). `DmaChannel::reset()` therefore ends its wait on
either, SUSPF or EN clear, the two steady states 16.8.9 names for a
reset. It also writes SUSP with EN clear in the same store: a 0 into EN is
ignored on a running channel (16.8.9), where a 1 would enable again a
channel whose block ended between the load of CxCR and the store. A block
that ends by itself while `abandon()` stops it is counted as abandoned,
although its destination may be whole. Letter `m` sweeps `abandon()` across
a copy's end; a transport's channel, paced by a request, is stopped by the
same verb and was not swept ("Not covered yet").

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

## The priority rule here

The levels by direction (`DmaPriority`, stm32h5/dma_engine.hpp): a
receive engine at `high`, the class nothing below delays past one burst;
a transmit engine at `low_weight_high`, first among the rest; a copy at
`low_weight_low`. The USART's traits state the same two (`rx_dma_priority`,
`tx_dma_priority`), and `UartOptions::rx_priority` ranks the receive ring
otherwise. What the arbiter makes of the levels depends on how ready a
channel is, measured in "Bench findings": between two copies in bursts
of half the FIFO the levels change nothing, because a channel with a full
FIFO is not ready again until it has written, and the other channel takes
the port meanwhile; in single beats the weights are exactly 16.4.11's,
three to one and five to one, and level 3 takes everything. A paced
channel - a receive ring, ready once a character is in the receive data
register, or a transmit channel, ready while the USART has room - asks
beat by beat, so it meets the weights as single beats do: the ring at
`high` lost nothing at 10 Mbaud beside thirteen copies, and with the
copies at `high` above both the USART's channels, the transmit engine
never finished its first block and the ring, fed only the bytes that
reached the line, overran on most runs (letter `j`).

## The release contract here

The USART's `init()` pulses its reset before it arms a channel, and its
`release()` gates the clock and pulses nothing (docs/design/dma.md, "The
release contract"). A USART's transmit request behaves two ways behind a
closed gate, both measured by letter `i` with the request staged at
register level (UE, TE and DMAT set, a channel writing a scratch word so
the request never falls):

- a request no channel has served yet is HELD: a channel enabled behind
  the closed gate takes it (four bytes moved with the USART's clock off),
  and one enabled after the gate reopens takes it again. The reset at
  `init()` withdraws it: it clears DMAT, CR3 reads 0, and a channel moves
  nothing;
- a request a channel has served is LOST when the gate closes over it,
  however briefly (the letter closes and reopens it back to back and
  finds it lost): a channel enabled behind the gate moves nothing, and
  with the gate reopened, no reset, nothing either - although CR1 still
  reads UE and TE, CR3 DMAT, and ISR TXFNF (0x0020 00C0). UE dropped and
  raised brings it back, ES0565 2.16.2's workaround for a USART that
  stopped raising its transmit request after DMAT was cleared and set: a
  gate closed over a served request does to it what that erratum's DMAT
  does.

A transport's own `release()` clears UE before it closes the gate, and
behind it a channel on its request moves nothing. Whatever else left the
USART gated with UE set - a program that stopped the transport some other
way, a debugger - the next `init()` covers both cases: its reset
withdraws a held request, and it then configures the USART (which
`configure()` refuses while UE is set, so the reset is also what lets
`init()` proceed) and raises UE from clear, the rise a lost request needs.
Letter `i` initializes the transport again over each state, the request
held and the request lost, and both times the loop carries every byte.
The receive request is not covered ("Not covered yet").

## Which channel for what

A transport takes the channel the program names, any of the sixteen; the
classes say which to give it. Measured here: a USART's two engines on
channels 0 and 1 (letter `f`), the transmit engine on channel 7 (letter
`g`), and a copy's rate on an 8-byte and a 32-byte channel (letter `e`);
and in the analog suite, the ADC's ring on GPDMA1's channel 1 and the
DAC's player on its channel 0 at 500 ksps, whole under fourteen copies
(`test_stm32h5_analog`'s letters `i` and `j`, [adc.md](adc.md)). The
rest is what the next chapters are expected to take, from table 140 and
the peripheral's own rate, each to be measured by its chapter.

- **A USART's transmit and receive**: channels 0 to 3. Single beats at
  both ends; the 8-byte FIFO holds more than one character's worth, and
  the 32-byte channels are better left to what needs them. Both engines
  of one USART may sit on one controller or two.
- **A copy**: channels 4 and 5. The sixteen-byte burst is theirs, and a
  copy on an 8-byte channel ran at two thirds of the rate of the same
  copy on a 32-byte one ("Bench findings"); 6 and 7 add the 2D addressing
  a display's rectangles want.
- **An SPI's two directions** (the SPI chapter): channels 0 to 3 for
  single beats, a data frame a request; the 32-byte channels where the
  SPI's own FIFO and its threshold let one request take a burst.
- **An I2C host's two directions** (the I2C chapter): channels 0 to 3:
  about a hundred kilobytes a second at most (Fast-mode Plus, 1 MHz, nine
  clocks a byte), single beats.
- **A timer's burst** (TIMx_DMAR, the timer chapter): channels 0 to 3, a
  few registers a request.
- **The ADC's stream**: channels 0 to 3 at a sample a request - the
  converter raises one request a conversion and the ring takes half-word
  beats, so an 8-byte FIFO holds four samples, more than a request needs;
  channels 4 to 7 when a burst of conversions is collected at a time.
  Measured on channel 1.
- **The DAC's stream**: channels 0 to 3, one word a request (one sample,
  or two in the double-data mode). Measured on channel 0.
- **The display's rectangles**: channels 6 and 7, the 2D addressing.

## How to use it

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

### A serial port on the GPDMA

A `Uart` with both engine parameters filled (a complete program's
file-scope part and main; the board file supplies the clock type, and
USART3 on PB10/PC4 stands for any port):

```cpp
#include "board.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/usart.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;
constexpr brio::UartPins pins{.tx = {'B', 10, brio::PinFunction::af7}, .rx = {'C', 4, brio::PinFunction::af7}};
using Link = brio::Uart<3, pins, 512, 1024, brio::DmaTxEngine<1, 0>, brio::DmaRxEngine<1, 1>>;

extern "C" void USART3_IRQHandler() { (void)Link::isr(); }               // the line's idle and the errors
extern "C" void GPDMA1_Channel0_IRQHandler() { (void)Link::dma_isr(); }  // a transmit block's end
extern "C" void GPDMA1_Channel1_IRQHandler() { (void)Link::dma_isr(); }  // the ring's half and full marks

int main() {
    if (!SysClock::init() || !Link::init(clock, 1'000'000u)) {
        for (;;) {}
    }
    brio::enable_interrupts();
    for (;;) {
        const auto run = Link::read_span();
        if (!run.empty()) {
            (void)Link::write_bulk(run);   // an echo; a full transmit ring takes what fits
            // false: the channel wrote over the run while it was held, counted
            // in rx_overruns(); an echo has nothing to undo
            (void)Link::consume(static_cast<uint32_t>(run.size()));
        }
    }
}
```

The `Uart` arms both engines in `init()`: the receive engine as a ring
over its 512-byte storage at `high`, the transmit engine at
`low_weight_high`. `isr()` and `dma_isr()` answer true when the ring
holds bytes the consumer has not been told of - an active-object program
posts an event to its consumer on that answer (design/serial.md); this
excerpt polls instead. `consume()` answers false when the channel wrote
over the run while it was held, which `rx_overruns()` counts.

### A transmit engine by hand

A program that drives a peripheral's register itself arms a bare engine,
claims its channel, and services its vector (an excerpt: `spi_dr` is the
data register's address and 7 is SPI1's transmit request in table 142;
the one-shot shapes are not yet measured, "Not covered yet"):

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

## Bench findings

All on the STM32H562RGT6 and the STM32H562VGT6 (revision X) at 250 MHz, by
`test_stm32h5_dma` (a suite: a menu of single-letter tests over the
console, `z` running them all), `z` ten times on each board, 48 verdicts
each time, every one green, and letters `c`, `d`, `h`, `j`, `l`, `m` and
`n` ten more times on each; the figures are those runs', the same on both
STM32H562 boards unless a range is given.

- **The player and a converter's ring** (`test_stm32h5_analog`, letters
  `i` and `j`, `z` ten times and `j` ten more on each board). The loop
  engine played a 26-word table into the DAC at 500 ksps and an ADC's ring
  of 512 half-words took the converter's data at the same pace, every one
  of 16384 samples in order: the player's vector once a lap (24.1 cycles
  an interrupt with the suite's tally), the ring's twice a lap (23.5 to
  23.6); under fourteen copy engines at `low_weight_low` the same on all
  40 runs, the interrupts 36.9 to 37.7 and 30.8 to 32.3 cycles - figures
  that move with the image's layout ([dac.md](dac.md), "Not covered
  yet"). Ranked at `low_weight_low` below the copies at `high` (printed,
  not judged), the player completed no lap and the DAC reported an
  underrun, and the ring received no sample in 39 of the 40 runs and one
  in the other, before the run's 26 ms limit.
- **The reset values and a channel's reset** (letter `a`). The two gates
  read closed out of reset (RCC_AHB1ENR's GPDMA1EN and GPDMA2EN); after
  the RCC's pulse every channel reads 16.8's reset values. CxCR.RESET on a
  disabled channel clears EN and SUSP; CxTR1 and CxTR2, which the reset's
  store does not write, kept their values. CxCR read back 0x0082 0100,
  its level, LAP (the port a linked list is read over) and TCIE (the
  completion's interrupt enable), but `DmaChannel::reset()` writes those back in
  the very store that sets RESET, so the reading cannot tell kept from
  rewritten.
- **A block on every channel** (`b`): 1028 bytes in four-word bursts,
  across a 1-Kbyte boundary, on all sixteen channels, byte-exact; after
  it TCF and IDLEF set, EN clear, BNDT 0, CxSAR and CxDAR one past the
  block - the property the receive ring's `remaining()` stands on.
- **The copy engine** (`d`): 384 cases a channel - copy and fill at byte,
  half-word and word beats, every source and destination offset from 0 to
  7 elements, across a 1-Kbyte boundary - byte-exact with the guard bytes
  around the destination untouched, on channel 4 (sixteen-byte bursts) and
  channel 2 (four-byte bursts). `abandon()` 200 cycles into an 8192-byte
  block had copied the first 144 bytes when it stopped the channel, in
  every run, and the next copy on it was exact.
- **The throughput ladder** (`e`), bytes per core cycle for 8192 bytes,
  channel 4 unless named; every figure the same on all twenty runs but
  two, word single SRAM2 to SRAM3 split at 1.98 three times and word
  INCR4 SRAM1 to SRAM3 split at 2.87 once:

  | beat and burst | SRAM1 to SRAM1, one port | split ports | SRAM1 to SRAM3, one port | split ports |
  |---|---|---|---|---|
  | byte single | 0.50 | 0.50 | 0.25 | 0.50 |
  | byte INCR16 | 0.50 | 0.48 | 0.47 | 0.91 |
  | half-word single | 1.00 | 1.00 | 0.50 | 1.00 |
  | half-word INCR8 | 1.00 | 0.94 | 0.89 | 1.67 |
  | word single | 1.99 | 1.99 | 1.00 | 1.99 |
  | word INCR4, INCR8, INCR16 | 1.99 | 1.77 | 1.59 | 2.89 |
  | word single and INCR4 on channel 0 (8-byte FIFO) | | 1.33 | | |

  (INCRn is a burst of n beats.) SRAM2 to SRAM3 split ran as SRAM1 to
  SRAM3. So: within one SRAM a copy is bound by the one slave at a beat
  every other cycle, and two ports only queue at it; between two SRAMs the
  two ports overlap and bursts reach 2.89 bytes a cycle, 72 % of one
  32-bit port's 4; a burst beyond half the FIFO buys nothing, since the
  hardware cuts it there. An 8-byte channel moved a word every three
  cycles where the 32-byte channel moved one every two, single beats and
  bursts alike, two thirds of the rate; the cause is not established - the
  chapter gives the FIFO's size and not its pipelining. The engine itself,
  from the call to the answer that the block is done: 1.96 within SRAM1
  and 2.82 from SRAM1 to SRAM3, against the CPU's memcpy at 1.75 and 1.76.
  Eight loads of a channel register take 36 cycles, eight stores and a DSB
  17 (30 and 15 in an image that differs elsewhere: a few cycles are the
  code's placement). The same copy into SRAM3 waited for by a poll loop that stores and
  reloads four words of its stack each turn - the stack is in SRAM3 - ran
  at 2.48, and at 2.44 when the loop also read a word in SRAM1: the core's accesses take turns with the channel's at the bus
  matrix, which is why `busy()` polls CxCR alone, inline.
- **What a copy costs the core** (`l`), in cycles, two reads of the ruler
  being one apart: the start 67 within SRAM1, to SRAM3 and after a block
  nobody asked `busy()` about, 68 for a fill; 33 for a start refused over a
  running block; 15 for the `busy()` that answers false. The start and the
  refusal are timed under a mask, over a 1024-byte block: the refusal's
  window, from the first start's enable to the second start's read of
  CxCR, is under 120 cycles, and no copy moves more than the 4 bytes a
  cycle of one 32-bit port, so the block runs 256 cycles at least and no
  interrupt can end it inside the window (ten runs of `l` on each board,
  33 every time). A whole copy of
  words on channel 4, from the call to that answer, beside the CPU's
  memcpy:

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

  The figures are the least of 32 copies a run, the same on all 40 runs
  (one cell one cycle less, twice); the longest of a run was up to 49
  cycles more in some rows, and a start took 111 once, the suite's tick
  interrupt running beside the letter. So a
  copy waited for is finished sooner than memcpy's from 256 bytes between
  two SRAMs and from 1024 within one; and the core's own share, the start
  and the last `busy()`, 82 cycles, is under memcpy's from 64 bytes on,
  which is what a program gains that has other work meanwhile.
- **`abandon()` across a block's end** (`m`): 64 words within SRAM1, given
  up after a wait of 0 to 319 cycles, each in eight phases, 2560 blocks a run: 770
  to 772 stopped and counted, the others found over and counted as nothing,
  every channel stopped, the next copy exact. It took 31 cycles
  when the block was over; the longest of a run was 83 to 276, the suite's
  tick interrupt running beside the sweep (what lengthened each was not
  counted). A stop
  that waits for SUSPF alone, on the same sweep, ran to its limit at every
  step of a stretch 21 steps long at least (the letter gave up there): CxSR
  read 0x301, TCF and HTF and IDLEF with no SUSPF, after 2 001 102 cycles.
- **What `busy()` stands on** (`n`): 16 000 blocks a run of one to 64 words
  or bytes, to SRAM1 and SRAM3, and as many again with twelve other copy
  engines at `high` running 2-Kbyte blocks, restarted between the short
  ones. CxCR read in the first access
  after the start showed EN set, or the block already over; in the first
  access after EN read clear, TCF stood (half of the blocks) and the last
  element was in memory (the other half). And 4000 blocks a run from or to
  0xE000 ED00, an address no master reaches: the error flag stood once EN
  read clear, each was counted once, by `busy()` or by the next start, the
  next copy was exact, and CxCR kept its level (`high`, 0x00C0 0000)
  throughout. No exception on the 40 runs.
- **The receive ring and the transmit engine** (`f`), USART3 in
  half duplex on PB10, push-pull, 16384 bytes through a 512-byte ring and
  a 2048-byte transmit ring, at 1 and at 10 Mbaud: every byte, in order,
  32 laps counted, the receive channel's vector 64 times (half and full
  mark of each lap), the transmit channel's 24 times for 79 writes, the
  USART's twice (the line's idle), the ring never stopped. The two DMA
  vectors together took 615 to 634 cycles per 1024 bytes at 10 Mbaud and
  672 to 673 at 1 Mbaud, about 0.6 cycles a byte, the suite's tallying
  wrapper included; an entry cost on average 108 to 122 cycles on the
  receive channel and 121 to 124 on the transmit one, run to run, and
  under letter `j`'s copies 140 to 147 and 173 to 177 (these two move with
  the image's layout: 171 to 179 and 163 to 170 in another).
- **The console through the transmit engine** (`g`): 1024 bytes queued
  in 1113 cycles (the copy into the ring and the block's start); one
  interrupt, the channel's completion, 78 cycles; no USART entry;
  `tx_idle()` seen 22 242 325 to 22 242 359 cycles after the write, the
  wire time of 1024 frames at BRR 2170 (115 200 baud from 250 MHz,
  22 220 800 cycles) plus most of the idle frame `init()`'s TE sends ahead
  of them, and the poll that saw it.
- **The errors** (`h`): a source on the core's private bus ends the block
  with DTEF (the data transfer error) and IDLEF (the channel idle), EN
  cleared (CxSR 0x0003 0401); after the reset the same channel moves a
  good block. Six bytes at word beats is a setting error, USEF (the user
  setting error), the channel disabled (CxSR 0x1001). The copy engine counts
  such an error, resets the channel and copies again.
- **A released requester** (`i`): "The release contract here", every
  figure the same on all twenty runs.
- **Under contention** (`j`, item 7b of the definition of done): letter
  `f`'s loop at 10 Mbaud while thirteen copy engines - thirteen of the
  fourteen other channels of both controllers, all but GPDMA2's channel 7,
  the console's in letter `g`, at `low_weight_low` - ran 2-Kbyte blocks
  back to back: every byte, 32 laps, 64 receive interrupts, no overrun, no
  fault, in 20 runs on each board, while the copies moved 6177 to 6193
  blocks (some 12 Mbytes) and every last block of each was exact. With the
  knob turned down - the ring at `low_weight_low`, the copies at `high` -
  a transmit engine at `low_weight_high` never completed its first block
  (no transmit interrupt), so of the 2047 bytes its ring took only 42 to
  61 came back before the letter's time limit (165 ms), and the ring saw
  the USART's overrun on 17 of 40 runs only; after it, the same USART with
  no load carried 4096 bytes whole on all 40. A run with no overrun proves
  nothing about a wedge, so the letter sends that run from the interrupt
  transmitter, which the copies do not starve, requires the overrun (ORE)
  and a moved skip epoch, judges every byte released before the first
  counted loss, and then the 4096 bytes whole. Measured on four runs: all
  16384 bytes sent, 4273 to 4378 received, the overrun counted on every
  run (its 8-bit count stopping at 255), the skip epoch moved 11877 to
  11977 times, and the 4096 bytes after it whole on all four; no byte was
  released before the first counted loss, the ring starved from the first
  bytes, so the order verdict judged nothing. The letter therefore starts
  the copies only once 1024 bytes have come back, and requires those
  bytes and every one after them up to the first counted loss in order:
  in that form, ten runs on each board, the overrun counted and the skip
  epoch moved in every run, those bytes in order, and the 4096 after it
  whole.
- **The arbiter's weights** (`k`): two copies of 4096 bytes on channels
  4 and 5, both reading SRAM1 over port 0 and writing it over port 1,
  their bytes read (BNDT) 600 cycles after both enables. In bursts of four
  words the levels changed nothing (616 bytes and 624, whatever the
  levels). In single beats: equal levels 612 and 624; level 0 against
  level 1, 308 and 928 (3.01); against level 2, 208 and 1032 (4.96);
  against level 3, 8 and 1232.
- **A transmit engine's `stop()` across its block's end** (`q`, the FIFO
  on, eight deep): 1768 stops swept across a block's last beats, the
  crossing about 1750 cycles after the start (seven frames), 552 cut the
  block short and 1216 found it whole, the first at a wait of 1725
  cycles; every stop left a prefix of the block on the wire, in order,
  nothing of it kept for later; `stop()` took 64 to 197 cycles and left
  the channel disabled and the engine free; no start was refused, and
  after the sweep a block ran whole on the same channel - the same on
  every run.
- **Every serial instance's transmit request** (`r`): a raw channel on
  table 142's request number moved its four bytes, with a control that
  moved none, for each of the eleven instances of the STM32H562 that are
  neither the console's nor the loop's (USART2, UART4, UART5, USART6,
  UART7, UART8, UART9, USART10, USART11, UART12, LPUART1); no pad is
  driven.
- **The receive ring under a peer's stream** (`test_stm32h5_serial`
  letters s and g, USART2 between two STM32H562 boards, ten runs
  in each orientation): 65536 numbered frames at 10 Mbaud, every one in
  its place, 128 channel entries, alone and under thirteen copies at the
  ring's level; with a consumer that stops and with the USART's vector
  masked 300 us, every byte handed out in its place or after a move of
  the skip epoch ([usart.md](usart.md)).
- **The receive engine's `take()` and `source_left()`**: the I2C host
  calls both for a receive channel still running at the STOP, which its
  letter j reaches in every one of 48 short reads under copies above the
  channel ([i2c.md](i2c.md)). The one-shot `start(run)`,
  `start_discard()` and the transmit engine's `start_fixed()` are run by
  the SPI host's requests, the last two by a request with no receive or
  no transmit buffer ([spi.md](spi.md), letter v); the transmit engine's
  `source_left()` by the I2C host's address NACK under `dma`
  ([i2c.md](i2c.md), letter d).

## Not covered yet

Driver gaps:

- **The H503 and the H5Ex/H5Fx**: their manuals (RM0492, and the
  H5Ex/H5Fx's) were not read, so their channel classes and request maps
  are unknown; every channel is refused there by name
  (`neg/dma_manual_unread.cpp`). The vendor's library gives the H503 the
  same request numbers as table 142, which is not its manual.
- **Triggers**, the trigger overrun and ES0565 2.2.2: born with the first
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
- **The timer engines**: the timer chapter's; the one-shot receive start
  that stores only what the last block changed comes with them (the SPI
  and I2C hosts take the engines as they are: [spi.md](spi.md),
  [i2c.md](i2c.md)).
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
- **The debug freeze of a channel** (DBGMCU_AHB1FZR): a halted core
  leaves every channel running, the register at its reset value; born
  with a debugging session that wants a channel stopped with the core.
- **The transmit engine's `bind()` discards `DmaChannel::reset()`'s
  false**: a channel whose suspension never comes is left running, and
  `bind()`'s CxCR store resumes it while the engine reads free; a
  `start()` then answers true over a block it did not write. Reachable
  only under a stalled bus, a suspension that never completes; the fix,
  not built, keeps the engine busy and counts a fault there.

Implemented but not bench-verified:

- **The engines on every serial instance but USART1 (its transmit
  engine), USART2 (its receive engine, `test_stm32h5_serial` letters r,
  s and g, [usart.md](usart.md)) and USART3 (both)**: each instance's
  transmit request is measured on a raw channel (letter `r`), and the
  family fixture compiles both engines on USART6 and the basic UART4, a
  transmit engine on USART2 and both on LPUART1; the engines themselves
  need channels the suite's image has all given to other letters (sixteen
  of sixteen claimed), so an image of their own would run them.
- **The copy's port choice on a part with other SRAM sizes**: it reads
  the SRAM boundaries off the device header; measured on the STM32H562
  alone.
- **The receive request across a gate**: the transmit request is held or
  lost across a gate as letter `i` shows; the receive one needs a
  received character to raise it, which the loop could stage with HDSEL
  and a transmitter, and was not.
