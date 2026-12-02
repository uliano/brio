# GPDMA - data moved without the CPU (STM32H5)

This page is for a programmer who wants data moved without the CPU: a
serial line's bytes landing in a ring, a run of memory poured into a
peripheral's data register, a block of memory copied or filled. The
STM32H5 has two GPDMA controllers of eight channels each, and
`brio/stm32h5/dma.hpp` holds them in four layers: `Dma<n>`, one
controller (its clock gate, its reset, its interrupt summary);
`DmaChannel<n, ch>`, one channel's registers, its class, its stop, and a
raw block for a program that drives a channel by hand; `DmaTxEngine` and
`DmaRxEngine`, the engines a transport takes as template parameters (an
engine, in brio, is a driver layer that drives one channel and moves a
run - a buffer and its length - into or out of a peripheral's register;
the `Uart` transport has two optional engine parameters); and
`DmaCopyEngine`, copy and fill from memory to memory. Most programs meet
the engines only as template arguments of a transport
([usart.md](usart.md)); this page is where their rules and their cost
are. `brio/stm32h5/dma_engine.hpp` holds the vocabulary a transport names
without including the controller: the empty slot `NoDmaEngine`, the four
levels `DmaPriority`, `DmaIrq` and the claim.

The smallest use, a copy with no peripheral involved (an excerpt: it
assumes the clock task has run and `frame_in`, `frame_out` are arrays of
1024 `uint32_t` in SRAM):

```cpp
#include "stm32h5/dma.hpp"

using Copier = brio::DmaCopyEngine<1, 4>;   // GPDMA1's channel 4: a 32-byte FIFO
Copier::arm();                              // once: gate, channel reset, the level
if (Copier::copy(frame_out, frame_in, 1024u)) {   // word beats: the arrays' own type
    while (Copier::busy()) { }
}
```

`arm()` is the binding, done once: it opens the controller's clock,
resets the channel and keeps the level (`low_weight_low` by default, the
copy's place in the arbiter). `copy()` starts a block of 1024 elements of
the arrays' type and returns at once; it answers false, and starts
nothing, while a block runs, for an empty block or one past 65535 bytes,
or for an address not aligned on its element. `busy()` stays true until
the block has ended, and retires it.

What decides correctness even there. A channel belongs to one owner for
the whole image: the request it serves, or a tag where no peripheral paces
it ("One owner a channel" below). The buffers are lent to the channel:
`frame_in` and `frame_out` stay in place and untouched from the start
until `busy()` answers false, and nothing checks it. A buffer the channel
writes needs the compiler told before the program reads it back, because
the compiler sees only an address handed to a register: a `volatile`
read, or a compiler fence such as `std::atomic_signal_fence` between the
completion and the read (util/ring.hpp's HardwareRing places its own
fences). And an address no GPDMA master reaches - the core's private bus
at 0xE000 0000 - ends the block with a transfer error, which `busy()`
counts in `faults()`.

## Documents of record

| Document | Revision | Sections used |
|----------|----------|---------------|
| RM0481, STM32H52x/53x/56x/57x reference manual | Rev 6 | ch. 16 GPDMA: 16.3.2 (table 140, the channel classes), 16.3.4 (table 142, the requests), 16.3.5 (table 143), 16.3.6 (table 144), 16.3.7 (table 146, the triggers), 16.4.2 to 16.4.4 (direct programming, suspend, abort), 16.4.5 to 16.4.9 (linked lists), 16.4.10 (the FIFO, bursts, data handling), 16.4.11 (requests and arbitration), 16.4.13 (circular buffering), 16.4.14 (peripheral flow control), 16.4.17 (errors), 16.6, 16.7 (interrupts), 16.8 (registers); 2.1.5 and 2.1.7 (the masters' buses, the bus matrix); 11.8.19 and 11.8.26 (the gate and reset); 56.5.20 (the USART under DMA) |
| ES0565, STM32H562/563/573 errata | Rev 9, revision X | 2.2.2 (a trigger wired to the RTC's wake-up interrupt: triggers are not used here); 2.16.2 and 2.17.1 (DMAT cleared and set again: st_usart sets it once) |
| The vendor's library, stm32h5xx_hal_dma.c and stm32h5xx_hal_dma.h | STM32CubeH5 HAL V1.5.0 | read as the oracle of a block start's shape and cost (DMA_SetConfig, HAL_DMA_Start_IT, HAL_DMA_Abort) and of the request numbers, which match table 142 |

## What the silicon does

Each controller has eight channels, and each channel has its own FIFO,
its own level, its own vector and its own register file: two transfer
registers (CxTR1: the beat widths, bursts, increments, master ports and
data handling of the source and the destination; CxTR2: the request, the
trigger, when the completion event rises), a block register (CxBR1: the
size in BYTES, 16 bits), the source and destination addresses, and a
linked-list address (CxLLR) with its base (CxLBAR). Table 140 gives the
channels three classes, the same on both controllers:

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
source count, runs ahead of what the destination holds; CxDAR is "the
address of the next burst transfer to the destination", updated "after
each completed destination burst" (16.8.15).

There is no request multiplexer in front of the channels: CxTR2.REQSEL
takes the request's number from table 142 (USART1's receive is 21, its
transmit 22, and so on), any request on any channel; no device header
spells the numbers. One request on two enabled channels is forbidden and
not reported (16.8.11's caution).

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
names itself and updates nothing but the destination address is
"recursive" and runs for ever, BNDT "internally restored with the
programmed value" after each block (16.4.7, 16.8.12). That is 16.4.13's
circular buffer, and the receive ring below.

The arbiter has four levels in two tiers (16.4.11, figure 93). Level 3
is the time-sensitive class, served ahead of the others by fixed
priority and round robin among the channels at that level. Levels 0, 1
and 2 share what level 3 leaves, round robin with weights: a request at
level 1 is entered in two of the three low queues and one at level 2 in
all three, so against one level-0 request they take three and five times
its share. Each master port is arbitrated apart, and the arbiter decides
again after every single or burst it grants.

Both master ports reach every memory and peripheral (2.1.5): the flash,
SRAM1, SRAM2, SRAM3, the backup SRAM, AHB1 to AHB4 and the APB
peripherals behind them, the FMC and the OCTOSPI. They do not reach the
core's private bus. The bus matrix arbitrates between masters round
robin (2.1.7), each SRAM a slave of its own.

In Sleep the controllers run on and their interrupts wake the core; in
Stop the registers are kept, and table 141 gives the GPDMA no wake-up
from it; Standby powers them down (16.6).

## The silicon's offer, and what this driver takes

| What the chapter offers | Here | Why |
|---|---|---|
| A request on any channel (REQSEL) | used | the transport supplies table 142's number at `arm()`; the ownership check stands in for 16.8.11's unchecked caution |
| The channel classes of table 140 | stated per channel (`DmaChannel::fifo_bytes`, `two_d`) | the copy engine sizes its burst from them; which channel a transport takes is the program's choice, guided by "Which channel for what" below |
| Configuration once, a block as few stores as the chapter allows | used | `arm()` writes everything a block does not change; a transport block is CxFCR, the memory address, CxBR1 and CxCR with EN - four stores and no load ("The engines against the chapter") |
| A receive ring by a recursive linked-list item | used | no CPU between laps; the item is one word |
| The FIFO and bursts on the memory side of a transport | declined | a burst of words packed from bytes (PAM) holds received bytes in the FIFO until a word is whole, so the tail of a burst would not land; a word read unpacked into bytes on the transmit side needs a run that starts on a word and is a whole number of words (16.8.12's note), which a ring's runs are not; single beats of the element width at both ends |
| Bursts of half the FIFO on a copy | used | the largest burst the channel issues whole (16.4.10); measured against single beats and longer bursts in "Bench findings" |
| Two master ports | used | a transport's peripheral on port 0 and its memory on port 1; a copy's ports chosen per block by the addresses: split between two slaves, one port within one SRAM (measured) |
| The four levels | used | the levels by direction ("The priority rule here"); the receive ring's level is `UartOptions::rx_priority` |
| Half and complete events | used | the ring's two marks; a transmit block's completion; the error flags always armed by a transport |
| Suspend and resume | used inside `DmaChannel::reset()` | the chapter's only way to stop a running channel; no verb suspends and resumes, nothing here needs to look at a running channel's steady state |
| Triggers (table 146) and the trigger overrun | not used | born with their first user (a timer-paced transfer, a channel chained to another's completion); ES0565 2.2.2 then applies |
| Link step mode, a list built at run time, a list item inserted by a second channel | not used | born with a user that needs more than one item |
| 2D addressing and the repeated block (channels 6 and 7) | not used | born with the display stack's rectangles ([../design/gfx.md](../design/gfx.md)) |
| Data handling: byte and half-word exchange, padding, sign extension, packing (PAM, SBX, DBX, DHX) | not used, and refused by `dma_block_valid()` | equal widths at both ends throughout; born with a user that converts on the way |
| Block requests (BREQ, table 143) and peripheral flow control (PFREQ, tables 144 and 145) | not used | the LPTIMs' update requests and the I3C's receive; born with those drivers |
| TrustZone and privilege attributes | not used | TrustZone is off on these parts: every channel nonsecure, the attributes ignored |
| The debug freeze (DBGMCU_AHB1FZR) | not used | the upload leaves every channel running under a halted core, the reset value |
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
`dma_suspend_spins` reads for the suspension and answers false if it never
came; `load(const DmaBlock&)` and `enable()`, the raw block. `DmaBlock`
names a block field by field (addresses, size, widths, increments, bursts
in beats, ports, the request and which side it paces, the level), and
`dma_block_valid()` is the arithmetic the hardware would otherwise answer
with a setting error.

`DmaTxEngine<n, ch, Elem>` and `DmaRxEngine<n, ch, Elem>`: `Elem` is the
widest beat the binding allows, the width of the peripheral register the
channel points at (`uint8_t` for a USART). The transmit engine's verbs are
`arm(data, request, priority, irq)`, `start(run)`, `start_fixed(cell,
length)`, `claim()` / `unclaim()` / `mark_busy()` and `launch(run)`,
`service()` (the ISR body: the armed flags read, cleared and handed back
in a byte, `flag_complete`, `flag_half`, `flag_error`), `complete()`,
`busy()`, `in_flight()`, `abandon()`, `faults()`, `stop()`. The receive
engine has a one-shot shape - `arm(data, request, priority, irq)`,
`start(run)`, `start_discard(cell, length)`, `take()`, `full()` - and a
circular one - `arm(data, request, storage, priority)`, `start()`, and the
counter util/ring.hpp's HardwareRing reads, `remaining()` and `laps()`,
with `complete()` counting a lap in the channel's handler.

`DmaCopyEngine<n, ch>`: `arm(priority)`, `copy(dst, src, count)`,
`fill(dst, cell, count)`, `busy()`, `abandon()`, `faults()`,
`burst_bytes`.

Contexts. The bindings (`arm()`, `load()`, `reset()`, `Dma<n>::init()` and
`reset()`) are setup verbs, for main or the owner's setup. `reset()`, and
with it the engines' `stop()` and `abandon()` and the receive engine's
`start()`, waits for a running channel's suspension, at most
`dma_suspend_spins` (200 000) reads of CxSR, some 3 ms at 250 MHz. A
block start never waits and reads no register of the channel: the engine's
busy flag, taken down in the completion interrupt or by `abandon()`, says
the register file may be written. Nothing in this file masks interrupts;
`claim()` is the test-and-set a transport with two starting contexts masks
itself (st_usart masks it, the critical section a few instructions long).
`service()` is called from the channel's own vector and nowhere else.

## The engines against the chapter

The transmit engine's binding writes CxTR2 (the request and DREQ: the
peripheral is the destination, so "the first memory read of a block is
gated by the occurrence of the corresponding hardware request", 16.4.11),
CxDAR (the peripheral's register, fixed), CxLLR cleared and CxCR's word
(the level, the enables), after a channel reset. A block is CxFCR (the
flags), CxSAR, CxBR1 (the size in bytes) and CxCR with EN - four stores.
CxTR1 holds the block's beat and memory increment, and is stored only
when they differ from the last block's, compared with the engine's own
copy: a run of bytes after a run of bytes stores nothing there. Read in
the release disassembly of the suite (the loop's transmit vector, which
completes a block and starts the next): the flags one load and one store,
the claim three instructions under PRIMASK, the USART's TC cleared, then
the four stores - no call, no read of the channel before its EN. The
vendor's library stores seven times a block and reads CxBR1 and CxCR back
(DMA_SetConfig, then two read-modify-writes of CxCR in HAL_DMA_Start_IT).

The receive ring's binding names the ring's storage; `start()` writes the
whole register file - CxTR1 (single beats, the source fixed on RDR over
port 0, the destination incremented over port 1), CxTR2 (the request,
TCEM at block level), CxBR1 (the ring's bytes), CxSAR, CxDAR (the ring's
first element), CxLBAR and CxLLR (UDA set, LA the item's own offset) -
then CxCR without EN and with it. From there the channel writes the ring
lap after lap, reloading CxDAR from the one-word item at every lap's end,
and nothing re-arms it. `remaining()` is the ring's end less CxDAR,
shifted to elements: one load of the channel and three operations, read
in the disassembly of the consumer's look. CxDAR and not BNDT, because
BNDT counts what left the USART for the FIFO and CxDAR what reached
memory: a consumer that read BNDT could find its last element not yet
written. The two marks interrupt, half and full, so a stream with no
silence wakes its consumer twice a lap; `laps()` is counted in the
handler and lags the address by the handler's latency, never leads it.

The copy engine's binding keeps CxTR2 (SWREQ) and CxCR's level; a block
is CxTR1 (its beat, bursts and ports), CxFCR, CxSAR, CxDAR, CxBR1 and
CxCR with EN. The burst is half the channel's FIFO, the largest the
channel issues whole: four bytes on channels 0 to 3, sixteen on 4 to 7.
The destination port is chosen per block: port 1 when source and
destination are on different slaves of the bus matrix, port 0 like the
source when they are on one (`dma_detail::slave_of()`, a few compares).
`busy()` reads CxCR while the block runs, inline in the caller's loop,
and CxSR once EN has cleared, out of line, to retire it: a poll loop
touches no SRAM.

## One owner a channel

A channel is a slot of docs/design/dma.md's ownership rule, `DmaSlotId<n,
ch>`, and its owner is the request it serves - `DmaOwner<usart, 3, tx>`
for USART3's transmit - or a tag. A `Uart` claims its engines' channels
for its two requests in its class body; a `DmaCopyEngine<n, ch>` claims
its channel for `DmaCopyOwner<n, ch>`. A second owner on a claimed
channel does not compile, nor a second channel for a claimed request,
the error naming the slot and both owners (test/family_stm32h5/neg's
`dma_copy_on_a_uart_channel.cpp`, `dma_uart_engines_one_channel.cpp`). A
bare `DmaTxEngine` or `DmaRxEngine` claims nothing, nor does a
`DmaChannel` a program loads by hand: such a program writes the claim
beside it,

```cpp
static_assert(brio::dma_claim<brio::DmaSlotId<1, 2>, brio::DmaOwner<brio::DmaPeriph::spi, 1, brio::DmaSignal::tx>>);
```

and nothing checks that it did. The check sees one translation unit, as
the design page says.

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
channel - a receive ring, ready once a character is in RDR - meets the
arbiter in the second way: at `high` it lost nothing at 10 Mbaud beside
thirteen copies, and ranked below copies at `high` it was starved
outright.

## The release contract here

The USART's `init()` pulses its reset before it arms a channel, and its
`release()` gates the clock and pulses nothing (docs/design/dma.md, "The
release contract"). On this family a released USART holds no request; it
loses one. USART3's transmit request, staged at register level with UE,
TE and DMAT set, moves a channel's four bytes. With the gate closed
behind it the channel moves none, and with the gate reopened, no reset,
none either - although CR1 still reads UE and TE, CR3 DMAT, and ISR
TXFNF (0x0020 00C0). UE dropped and raised brings the request back,
ES0565 2.16.2's workaround for a USART that stopped raising its transmit
request after DMAT was cleared and set: a gate does to the request what
that erratum's DMAT does. Behind the task's own `release()` (UE cleared,
the gate closed) the channel moves nothing (letter `i`). So the reset at
`init()` is what makes the next binding work here: without it, a
transport initialized again over a block left enabled behind a gate would
wait for a first transmit request that never comes.

## Which channel for what

A transport takes the channel the program names, any of the sixteen; the
classes say which to give it. The first two items are measured here; the
rest are what the next chapters are expected to take, from table 140 and
the peripheral's own rate, each to be measured by its chapter.

- **A USART's transmit and receive**: channels 0 to 3. Single beats at
  both ends; the 8-byte FIFO holds more than one character's worth, and
  the 32-byte channels are better left to what needs them. Both engines
  of one USART may sit on one controller or two.
- **A copy**: channels 4 and 5. The sixteen-byte burst is theirs, and a
  copy on an 8-byte channel ran at two thirds of the rate measured on a
  32-byte one; 6 and 7 add the 2D addressing a display's rectangles want.
- **An SPI's two directions** (the SPI chapter): channels 0 to 3 for
  single beats, a data frame a request; the 32-byte channels where the
  SPI's own FIFO and its threshold let one request take a burst.
- **An I2C host's two directions** (the I2C chapter): channels 0 to 3:
  at most a few hundred kilobytes a second, single beats.
- **A timer's burst** (TIMx_DMAR, the timer chapter): channels 0 to 3, a
  few registers a request.
- **The ADC's stream** (the analog chapter): channels 4 to 7 when a burst
  of conversions is collected at a time, 0 to 3 at a sample a request.
- **The DAC's stream**: channels 0 to 3, one sample a trigger.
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
}
```

### A serial port on the GPDMA

A `Uart` with both slots filled (a complete program's file-scope part and
main; the board file names the console's pads, and USART3 on PB10/PC4 is
an example of another port):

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
            (void)Link::consume(static_cast<uint32_t>(run.size()));
        }
    }
}
```

The `Uart` arms both engines in `init()`: the receive engine as a ring
over its 512-byte storage at `high`, the transmit engine at
`low_weight_high`. `isr()` and `dma_isr()` answer true when the ring
holds bytes the consumer has not been told of - the edge an active object
posts on; this excerpt polls instead. `consume()` answers false when the
channel wrote over the run while it was held, which `rx_overruns()`
counts.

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
    Ch::enable();
    while ((Ch::status() & (brio::DmaFlag::complete | brio::DmaFlag::error)) == 0u) { }
}
```

## Bench findings

All on the STM32H562RGT6 and the STM32H562VGT6 (revision X) at 250 MHz,
by `test_stm32h5_dma` (a suite: a menu of single-letter tests over the
console, `z` running them all), `z` ten times on each board with the
final image, 39 verdicts each time, every one green, and letter `j` ten
more times on each (with an earlier image, identical in the engines, `z`
ten times more on each, 38 verdicts); the figures are those runs', the
same on both boards unless a range is given.

- **The reset values and a channel's reset** (letter `a`). The gates are
  closed out of reset (RCC_AHB1ENR 0xD000 0100); after the RCC's pulse
  every channel reads 16.8's reset values. CxCR.RESET on a disabled
  channel clears EN and SUSP and leaves the rest: CCR 0x0082 0100 kept
  its level, LAP and TCIE, and CxTR1 and CxTR2 kept their values.
- **A block on every channel** (`b`): 1028 bytes in four-word bursts,
  across a 1-Kbyte boundary, on all sixteen channels, byte-exact; after
  it TCF and IDLEF set, EN clear, BNDT 0, CxSAR and CxDAR one past the
  block - the property the receive ring's `remaining()` stands on.
- **The copy engine** (`d`): 320 cases a channel - copy at byte,
  half-word and word beats and fill at byte and word, every source and
  destination offset from 0 to 7 elements, across a 1-Kbyte boundary -
  byte-exact with the guard bytes around the destination untouched, on
  channel 4 (sixteen-byte bursts) and channel 2 (four-byte bursts).
  `abandon()` 200 cycles into an 8192-byte block left 128 bytes in place,
  the channel stopped, and the next copy on it exact.
- **The throughput ladder** (`e`), bytes per core cycle for 8192 bytes,
  channel 4 unless named, the same on every run:

  | beat and burst | SRAM1 to SRAM1, one port | split ports | SRAM1 to SRAM3, one port | split ports |
  |---|---|---|---|---|
  | byte single | 0.50 | 0.50 | 0.25 | 0.50 |
  | byte INCR16 | 0.50 | 0.48 | 0.47 | 0.91 |
  | half-word single | 1.00 | 1.00 | 0.50 | 1.00 |
  | half-word INCR8 | 1.00 | 0.94 | 0.89 | 1.67 |
  | word single | 1.99 | 1.99 | 1.00 | 1.99 |
  | word INCR4, INCR8, INCR16 | 1.99 | 1.77 | 1.59 | 2.89 |
  | word single and INCR4 on channel 0 (8-byte FIFO), split | 1.33 | | | |

  SRAM2 to SRAM3 split ran as SRAM1 to SRAM3. So: within one SRAM a copy
  is bound by the one slave at a beat every other cycle, and two ports
  only queue at it; between two SRAMs the two ports overlap and bursts
  reach 2.89 bytes a cycle, 72 % of one 32-bit port's 4; a burst beyond
  half the FIFO buys nothing, since the hardware cuts it there; the
  8-byte channels lose a third. The engine itself, from the call to the
  retired block: 1.94 within SRAM1 and 2.76 from SRAM1 to SRAM3, against
  the CPU's memcpy at 1.75 and 1.76; its start took 102 cycles from the
  call to its return - some sixty instructions, eight registers saved and
  restored, a load and six stores to the channel (eight loads of a
  channel register take 30 to 34 cycles, eight stores and a DSB 17 to
  18). The same copy into SRAM3 waited for by a poll loop that pushes
  four registers a turn onto the stack, which lives in SRAM3, ran at
  2.31, and at 2.13 when the loop also read the engine's state in SRAM1:
  the core's accesses take turns with the channel's at the bus matrix,
  which is why `busy()` polls CxCR alone, inline.
- **The receive ring and the transmit engine** (`f`), USART3 in
  half duplex on PB10, push-pull, 16384 bytes through a 512-byte ring and
  a 2048-byte transmit ring, at 1 and at 10 Mbaud: every byte, in order,
  32 laps counted, the receive channel's vector 64 times (half and full
  mark of each lap), the transmit channel's 24 times for 79 writes, the
  USART's once or twice (the line's idle), the ring never stopped. The
  two DMA vectors together took 608 to 634 cycles per 1024 bytes at
  10 Mbaud and 672 at 1 Mbaud, about 0.6 cycles a byte, the suite's
  tallying wrapper included; an entry cost 106 to 139 cycles on the
  receive channel and 120 to 172 on the transmit one, the larger figures
  under letter `j`'s copies.
- **The console through the transmit engine** (`g`): 1024 bytes queued
  in 1107 to 1133 cycles (the copy into the ring and the block's start);
  one interrupt, the channel's completion, 94 cycles; no USART entry; the
  last stop bit 22 242 364 to 22 242 385 cycles after the write, the
  wire time of 1024 frames at BRR 2170 (22 220 800) plus most of the idle
  frame `init()`'s TE sends ahead of them.
- **The errors** (`h`): a source on the core's private bus ends the block
  with DTEF and IDLEF, EN cleared (CxSR 0x0003 0401); after the reset the
  same channel moves a good block. Six bytes at word beats is a setting
  error, USEF, the channel disabled (CxSR 0x1001). The copy engine counts
  such an error, resets the channel and copies again.
- **Under contention** (`j`, item 7b of the definition of done): letter
  `f`'s loop at 10 Mbaud while thirteen copy engines - every other channel
  of both controllers, at `low_weight_low` - ran 2-Kbyte blocks back to
  back: every byte, 32 laps, 64 receive interrupts, no overrun, no fault,
  in 20 runs on each board, while the copies moved 6043 to 6063 blocks
  (some 12 Mbytes) and every last block of each was exact. With the knob
  turned down - the ring at `low_weight_low`, the copies at `high` - the
  transmit engine at `low_weight_high` never completed its first block
  and the receive ring took 40 to 57 bytes of the 2047 queued before the
  window closed, with one to three overruns counted on 13 runs of 80. After it, the
  same USART with no load carried 4096 bytes whole: with no kick
  (`Stm32h5Usart::rx_request_restart` is false) a starved receive FIFO
  did not wedge the request.
- **The arbiter's weights** (`k`): two copies of 4096 bytes on channels
  4 and 5, both reading SRAM1 over port 0 and writing it over port 1,
  600 cycles after both enables. In bursts of four words the levels
  changed nothing (612 to 616 bytes and 624, whatever the levels). In
  single beats: equal levels 612 and 624; level 0 against level 1, 308
  and 928 (3.01); against level 2, 208 and 1032 (4.96); against level 3,
  8 and 1232.
- **A released requester** (`i`): "The release contract here", ten runs on
  each board.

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
- **The SPI, I2C, timer, ADC and DAC engines**: each its chapter's.
- **A copy longer than 65535 bytes**: one block is BNDT's sixteen bits;
  a longer copy would chain blocks through a list or repeat a block on a
  2D channel, born with the first user.
- **The debug freeze of a channel** (DBGMCU_AHB1FZR): the upload leaves
  every channel running under a halted core, the reset value; born with a
  debugging session that wants a channel stopped with the core.

Implemented but not bench-verified:

- **LPUART1 and every USART/UART but USART1 (its transmit engine) and
  USART3 (both) on the engines**, and an engine on a basic UART: compiled
  in the family fixtures; a serial suite on a pair would run them.
- **The receive engine's one-shot shape** (`start(run)`, `take()`,
  `start_discard()`) and the transmit engine's `start_fixed()`: the bus
  hosts' shapes, born with the SPI and I2C chapters, which will measure
  them.
- **The copy's port choice on a part with other SRAM sizes**: it reads
  the SRAM boundaries off the device header; measured on the STM32H562
  alone.
- **The receive request across a gate**: the transmit request is lost
  across a gate and comes back with UE (letter `i`); the receive one
  needs a received character to raise it, which the loop could stage
  with HDSEL and a transmitter, and was not.
- **The ring under a peer's stream**: the loop is one USART hearing
  itself; the host's stream into the console's ring (`brio stress`) or
  the pair's wires would judge it against an independent sender.
