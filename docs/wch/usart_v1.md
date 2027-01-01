# USART, version 1 of WCH's block

This page is for a programmer who needs a serial port on a CH32 - a console, a
line of commands, a byte stream to another chip - or one of the other shapes the
block can take: one shared wire, LIN, IrDA, a smartcard, a synchronous master, a
receiver that sleeps until it is addressed. The block has one character of data
each way, a status register whose error flags are cleared by reading, and a
divisor fed by the bus clock. The CH32V003 and CH32V00x, the CH32V203 and
CH32V303 and the CH32X035 carry it, and its driver is `brio/wch/usart_v1.hpp`
([README.md](README.md) says what a version is). Its register map is the one of
the STM32F1's USART; what the silicon does under it is not always the same, and
this page says what was measured.

Section numbers 18.n are the CH32FV2x_V3xRM's, the CH32V203's and CH32V303's
manual ("Documents of record" maps them to the other three).

What a chip decides around the block - which ports it has and what each can do,
their buses, gates, interrupt lines, DMA channels and pads - is on the family's
page, with what was measured on its boards: [CH32V00x](../ch32v00x/usart.md),
[CH32V203 and CH32V303](../ch32vx03/usart.md), [CH32X035](../ch32x035/usart.md).

A program includes its family's `usart.hpp` and writes the names that header
gives. `Usart<n>` is the instance, one function per register fact. `Uart<n, P,
...>` is the byte transport, a ring each way served from the interrupt. They are
aliases of this driver's `WchUsartV1` and `WchUsartV1Uart` over the family's
table, and a program names neither the templates nor the table.

The smallest use, a console (an excerpt: `clock` is the program's clock object):

```cpp
using P = brio::Ch32vx03Platform<>;        // the family's own name on another family
using Serial = brio::Uart<1, P>;           // USART1 on its reset column of pads, 8N1, rings of 64 and 64
constexpr Serial serial;

BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }

...
if (!Serial::init(clock, 115200)) { for (;;) {} }   // after the clock's own init()
brio::print(serial, "hello", brio::crlf);           // interrupts enabled
```

Line by line: `P` is the platform, which the rings ask how an index is shared
with an interrupt handler; `Serial` is instance 1 with every other argument at
its default - the ring sizes, 8N1, no DMA engines, column 0 of the pads, the
default options; `serial` is an empty object, the argument `print` takes; the
handler, bound under the startup code's name for the vector, calls the
transport's interrupt body; `init()` takes the clock's object and the baud rate.

What decides correctness even there: `init()` after the clock's, since the
divisor is computed from the rate the clock type claims for the port's bus and
is not read from the hardware; the vector bound to `isr()` by the program, since
an unbound one is the startup code's default handler, a spin; and the rings' one
producer and one consumer, so `write_byte()`, `write_bulk()` and `print()`
belong to `main` or to an active object's handler (a component with its own
event queue, served one event at a time by the kernel), never to an interrupt
handler. `print()` waits until the transmit ring has taken every byte
([design/serial.md](../design/serial.md)): a message longer than the ring
printed with interrupts off, or into a port whose `init()` answered false, waits
for ever.

## Documents of record

| Document | Revision | Chapter |
|---|---|---|
| CH32FV2x_V3xRM, the CH32V203's and CH32V303's manual | V2.3 | 18 |
| CH32X035RM | V1.8 | 14 |
| CH32V003RM | V1.9 | 12 |
| CH32V00XRM, the CH32V002 to CH32V007's | V1.5 | 14 |

The four chapters describe one block. The CH32X035's and the CH32V003's have the
first one's sections in the same order: 18.m is 14.m there and 12.m here, and
18.10.m is 14.10.m and 12.10.m. The CH32V00x's leaves out the synchronous mode
and the smartcard, so its numbers close up:

| Subject | 18.n | CH32V00XRM |
|---|---|---|
| the frame, TE's idle frame | 18.2 | 14.2 |
| the divisor | 18.3 | 14.3 |
| the synchronous mode | 18.4 | - |
| one wire | 18.5 | 14.4 |
| the smartcard | 18.6 | - |
| IrDA | 18.7 | 14.5 |
| DMA, interrupts | 18.8, 18.9 | 14.6, 14.7 |
| the registers | 18.10.m | 14.8.m |

WCH publishes no errata sheet for these parts. Its library writes the registers
with accesses of 16 bits; the manuals describe them as 32 bits wide, the upper
half reserved, and this driver makes every access of 32.

## What a chip's table states

The concept `WchUsartV1Chip` in `brio/wch/usart_v1.hpp` lists what the driver
asks of a chip, each member with its reason. In short:

- each instance: whether the part has it, its registers, interrupt line, clock
  gate and reset, the rate of its bus, and the DMA channel each request is wired
  to;
- each instance's features (`WchUsartV1Features`): the synchronous clock, the
  smartcard, the flow-control pair, and whether the part may be of a lot that
  has CTLR4. A verb or an option that needs one an instance has not got does not
  compile. LIN, IrDA, one wire, mute mode and the DMA requests are every
  instance's;
- the pads: which column a remap code gives, whether the package brings it out,
  whether the debug port holds it, and how a pad is handed over;
- three facts about cost: the length from which `write_bulk()` copies with
  `memcpy`, whether it does without an engine too, and whether `isr()` gains by
  running from SRAM.

## What the silicon does

**One character each way.** DATAR is two registers at one address with a shift
register behind each. TXE says the first can take the next character, TC that
the last has left the wire, RXNE that one has arrived; a character completed
while RXNE stands is lost, and ORE says so, DATAR keeping the earlier one
(18.10.1).

**The flags are cleared by sequences** (18.10.1):

| Flag | Cleared by |
|---|---|
| PE, FE, NE, ORE, IDLE | a read of STATR, then a read of DATAR |
| RXNE | a read of DATAR, or a written 0 |
| TC | a read of STATR, then a write of DATAR; or a written 0 |
| TXE | a write of DATAR |
| LBD, CTS | a written 0 |

**The read of DATAR clears more than the read of STATR saw.** The manuals do not
say what becomes of a flag that rises between the two reads. Measured with a DMA
channel reading DATAR and the CPU never:

- a read of STATR ARMS the clear, and the next read of DATAR clears every one of
  the five flags standing at that moment, those its own character has just
  raised included; a flag with no read of STATR since the last read of DATAR
  stands (CH32V203C8T6 and CH32V006K8U6 for the errors and IDLE, CH32X035F8U6
  for PE);
- clearing IDLE takes away the arming the character had just given the next one:
  one character after an idle that was read raises no IDLE, two do (the same
  three chips; on the CH32X035F8U6 a read of STATR that found IDLE down does not
  arm its clear, and the idle behind that single character is told);
- a write of DATAR leaves PE standing: 1024 of 1024 odd frames into an even
  receiver that was transmitting all the while (CH32V203C8T6, CH32V303CBT6);
- a polled receiver that lets time pass between the two reads loses the
  character that completes there, and its ORE is cleared unseen (CH32X035F8U6 at
  3 Mbaud). Read DATAR the moment STATR says RXNE.

**A DMA request once raised is held** until a channel answers it or the block's
reset line is pulsed. Clearing DMAT, DMAR or UE, or closing the clock gate,
leaves it standing, and a channel enabled later moves one item at once
(CH32V203C8T6, CH32V303VCT6, CH32V006K8U6, CH32X035F8U6). A read of DATAR by the
CPU does not withdraw it either: the channel still stores that character
(CH32V203C8T6, CH32V303VCT6, CH32V006K8U6).

**ORE raises RXNEIE's interrupt by itself** (18.10.4), and with RXNE down there
is no character whose reading would clear it: an entry that only looks at RXNE
is entered again without end.

**The divisor.** BRR holds bus clocks per bit, rounded: a mantissa of twelve
bits and a fraction of four (18.3), so 16 is the least and the top rate is a
sixteenth of the bus. It is taken at once.

**M counts the parity bit** (18.2, 18.10.4): eight data bits with parity are a
word of nine, seven exist only with parity, nine only without. The received
parity bit is the word's top bit in DATAR (measured on the CH32V203C8T6 and the
CH32V303CBT6).

**The half stop bits are not everybody's.** 18.10.5 has codes for half a stop
bit and one and a half. The CH32V006K8U6 and the CH32X035F8U6 send them as they
are written; the CH32V203C8T6 and the CH32V303VCT6 send one and two instead.
They are a smartcard's.

**TE sends an idle frame first** (18.2): a character written right after the
enable waits a whole frame. On a CH32V006K8U6 whose TX pad was left to the block
through its reset and its enable, a far receiver saw a low pulse; a program that
reconfigures a live port on such a wire parks the pad high as an output, raises
TE, and hands the pad over two bit times and 20 us later. No such pulse was
found on the CH32V203C8T6 and the CH32V303VCT6. The CH32X035 was not looked at.

**One wire** (18.5): with HDSEL the block drives and hears the TX pad and leaves
the RX pad alone. The pad is an open drain on a pull-up the board supplies, or
on the CH32X035 push-pull, its only alternate output. An instance is not its own
loop-back: the CH32V006K8U6 (six arrangements of the pads) and the CH32X035F8U6
do not hear their own characters. They hear another chip's on that pad: the
CH32V006K8U6 with the pad an alternate open drain and not as a plain input, the
CH32X035F8U6 with it an input.

**The break** SBK sends is ten bits of low, thirteen in LIN mode (CH32V203C8T6,
CH32V303VCT6, CH32V006K8U6; the ten also on the CH32X035F8U6). A CH32V203C8T6
then sends the last character once more; whether the others do was not looked
at.

**LBCL** set puts the last data bit's clock pulse out. CH32V003RM 12.10.5 says
so, 18.10.5 and CH32X035RM 14.10.5 say the opposite, and the CH32V203C8T6 and
the CH32V003F4P6 do as the first: eight pulses a character with it, seven
without. No CH32X035 was measured.

**The synchronous master's receiver** still wants a start bit on the
CH32V203C8T6: a clocked character with the RX line idle raises no RXNE. The
CH32V003F4P6 stores one character of the idle line for each it clocks out.

**A smartcard's clock** runs while TE is set, at the bus clock over twice the
prescaler (CH32V203C8T6).

**The level CTLR4 holds the parity bit at** (18.10.8) is the receiver's check
alone under a frame with a parity bit: a CH32V303CBT6 goes on sending the
computed bit. In a word of nine bits with no parity it holds the ninth bit sent.

**The modes exclude each other** (18.4 to 18.7). LIN wants no clock, card, one
wire or IrDA; IrDA one stop bit and none of the others; the smartcard sets its
clock and its one and a half stop bits itself. Every verb refuses the company
its section forbids - false, and nothing written.

## Types and verbs

- `UartFormat{bits, parity, stop}`: `UartBits` seven, eight or nine data bits,
  `UartParity`, `UartStop` with all four codes; 8N1 by default.
  `uart_format_valid()`, `uart_data_mask()`.
- `usart_divisor(bus_hz, baud)`, `usart_divisor_valid()`, `usart_actual_baud()`,
  `usart_min_hz()`.
- `Usart<n>`, refused where the part has no such port. The registers through
  `regs()`; `bus_clock()`, `reset()`, `remap(code)`; `enable()`,
  `transmitter()`, `receiver()`; `configure(format, divisor)`, which leaves
  every other bit alone, `stop_bits()`, `set_brr()`, `actual_baud(bus_hz)`;
  `mute_mode()`, `mute()`, `unmute()`; `lin()`, `send_break()`; `half_duplex()`;
  `irda()`; `smartcard()`; `synchronous()`, while TE and RE are clear;
  `flow_control(rts, cts)`; an `*_off()` and an `*_enabled()` for each mode;
  `dma_transmit()`, `dma_receive()`; one verb per interrupt enable; `status()`,
  `flag(mask)`, `clear_flags(mask)` for the four a written 0 clears,
  `clear_by_read()` and `take_errors()` for the others; `read_data()`,
  `read_word()`, `write_data()`, `write_word()`. On a CH32V303 also
  `ctlr4_present()`, `mark_space()`, `short_word()` and their kin, which ask the
  die ([its page](../ch32vx03/usart.md)).
- `UartOptions`: `half_duplex`, `rts`, `cts`, `rx_priority`, and on the CH32V00x
  the `format`. RTS speaks for DATAR and not for the receive ring: the handler
  empties DATAR, and a channel writes on, whatever the ring holds, so a consumer
  that stops reading loses characters while RTS invites more, and
  `rx_overruns()` counts them.
- `Uart<n, P, rx_size = 64, tx_size = 64, ...>`, the transport. After the two
  ring sizes the parameters are the family's: `TxEngine, RxEngine, remap,
  options, Placement` on the CH32V00x; `format` ahead of these on the others,
  and no placement on the CH32V203 and CH32V303.
  - `init(clock, baud)`: false, and no register of the port written, for a rate
    out of reach or a column whose pads the debug port holds; false with the
    port left disabled for a receive ring the engine cannot run. `release()`:
    the engines stopped, the pads let go, the block disabled, its gate closed,
    both rings emptied; bytes still queued are not sent, and a read verb finds
    nothing and starts no channel.
  - `isr()`, and with engines `dma_isr()`: the interrupt bodies. True is the
    receive edge, the moment to tell the consumer.
  - `write_byte()`, `write_bulk()`, `tx_room()`, `tx_capacity()`; `tx_idle()`,
    true when nothing is queued and the last stop bit is off the wire;
    `tx_drained()`, true once each time the ring ran dry, raised in `isr()`,
    with a transmit engine too, and read by the program right after it;
    `tx_tail_frames`, the two frames still to go at that moment.
  - `read_byte()`; `read_span()` with `consume()`, the received run in place;
    `rx_pending()`; `harvest()`, the edge asked for from the main context - the
    vectors' own gate, so a program posts on their answer and need not ask, and
    one that drops their answer and asks here alone can miss a burst.
  - `rx_overruns()`, `hw_overruns()`, `frame_errors()`, `parity_errors()`,
    `noise_errors()`, `dma_faults()`: sixteen bits each, stopping at 65535;
    `clear_errors()` clears them all. `rx_skips()`: the gaps in what the receive
    ring hands out, never cleared, the number `util/line_reader.hpp` watches.
  - `set_baud(hz, baud)`, `prepare(hz)`, `commit(hz)`, `fail_over(hz)`: below.
    `actual_baud(bus_hz)`, `can_baud(bus_hz, baud)`, `min_hz_for(baud)`.

## How to use it

The console whose lines an active object assembles - `SerialLines` stands for
the program's `LineReader` (`util/line_reader.hpp`):

```cpp
BRIO_CH32_VECTOR(usart1_handler) {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
```

`isr()` is true when the ring goes from empty to not empty: one event for each
such moment, not one for each byte.

A stream received without the CPU, on the channels the instance's requests are
wired to. The numbers are the CH32V203's and CH32V303's for USART2; the family's
page has its own:

```cpp
using Link = brio::Uart<2, P, 256, 256, brio::UartFormat{}, brio::DmaTxEngine<1, 7>, brio::DmaRxEngine<1, 6>>;

BRIO_CH32_VECTOR(usart2_handler) {
    if (Link::isr()) { brio::post<LinkLines>(brio::RxActivity{}); }       // an idle line, a first character
}
BRIO_CH32_VECTOR(dma1_channel6_handler) {
    if (Link::dma_isr()) { brio::post<LinkLines>(brio::RxActivity{}); }   // half and full laps
}
BRIO_CH32_VECTOR(dma1_channel7_handler) { (void)Link::dma_isr(); }        // transmit blocks
```

A mode beyond the transport, on the resource - a LIN break, a receiver that
sleeps until its address:

```cpp
using U = brio::Usart<2>;
(void)U::lin({.break_11bit = true, .break_interrupt = true});
U::send_break();                     // the hardware takes the bit back in the break's stop bit

(void)U::mute_mode({.wake = brio::MuteWake::address_mark, .address = 5});
(void)U::mute();                     // until a word of nine bits carries 0x105; false while RXNE stands
```

## The receive side

**Without an engine** each character is one interrupt. One with a parity,
framing or noise error is dropped and counted, since a corrupted byte in a line
of text is worse than a gap, and so is one that comes with an overrun beside it.
Every loss is reported to the ring, and the consumer's next look discards what
the ring held and moves `rx_skips()`, so a reader never joins the two sides of a
hole. A seven-bit frame's byte is handed on without its parity bit.

**With a receive engine the ring is the channel's.** The engine writes the whole
receive storage lap after lap, is armed once and never between bytes, and its
count is the ring's producer index: a byte is readable the moment it is stored.
What a consumer can lose is a lap it did not keep up with, which `rx_overruns()`
counts. The vectors tell laps by the half and the full mark; a vector held off
past half a lap counts one lap more than the marks prove, so a missed lap is
skipped and never handed out as the stream. The half lap's time on the wire is
therefore the longest hold-off a ring rides without a skip: 2.8 ms for 64 bytes
at 115200. The CPU does not take characters from DATAR while the engine owns it.
One with an error is stored like any other, and counted. The engine moves
DATAR's low byte whole, so a port with one refuses a seven-bit format, whose
parity bit is that byte's bit 7.

**The burst edge comes from the block's own vector**, a machine of two states:

| State | Armed | An entry means | Then |
|---|---|---|---|
| waiting for the end of a burst | IDLEIE, PEIE, EIE | an idle line, or an error | count the errors, tell the consumer, wait for a character |
| waiting for a character | RXNEIE | one came, and the engine's read of it finished the clear the last status read began | tell the consumer, wait for the end |

Two interrupts a burst, none a byte; the half and full marks tell a stream that
never falls silent. The consumer is told once from the time it found the ring
empty until it finds it empty again.

**Error counts under an engine are lower bounds; the bytes are all there.** What
the channel's read clears, nobody counts:

- a run of errored characters counts every other one (four of eight, on the
  CH32V203C8T6, the CH32V303VCT6, the CH32V006K8U6 and the CH32X035F8U6); errors
  with a good character between them count each;
- the first character of a burst after an idle the vector saw may go uncounted,
  and on the CH32X035, whose idle flag outlives one read more, the first two;
- every other read of STATR arms the same clear for the next character: a
  program's `status()` or `flag()`, the transport's `tx_idle()` with nothing
  queued, which `set_baud()` and `prepare()` ask too, `write_byte()` and
  `write_bulk()` where they start a block, and the transmitter's own
  entries. A program that wants the counts whole does not poll while it
  receives;
- where the channel reads between the vector's look at its count and the
  vector's own status read, the clear is armed for the character after: a window
  of a few cycles;
- an overrun goes the same way only if the channel and the vector are both kept
  away for more than a character.

**An engine that does not move.** While a channel is starved, RXNE stands and
its interrupt enters again at once, which nothing but the channel's read can
stop. So the entries that find the channel's count unmoved are counted, and the
255th gives the channel up: `dma_faults()` counts it, the receive interrupts go
down, the consumer is told, and its next look starts the ring again, empty,
`rx_skips()` moved by one. A live channel that another keeps from its turn for
that long is given up too. An overrun left standing with no character to take is
cleared by the vector, with a read of DATAR.

**A transfer error** stops the channel. It is counted once and ends the same
way. A transmit block that fails stays in the ring and goes out again, from its
start, with the next write.

**A released port and its DMA requests.** `release()` stops the engines and
gives no reset pulse, and a request that stood at that moment is held. The next
`init()` of the port pulses the reset before it arms a channel. A program that
wants to serve the request by hand after a `release()` calls
`Usart<n>::bus_clock(true)` and `Usart<n>::reset()` first. A channel given to
another peripheral is not concerned by this one's request, except where the two
share the channel's request line ([design/dma.md](../design/dma.md)).

### A change of rate

`set_baud(hz, baud)` moves a running port to another rate; a program whose clock
changes lists the port among the clock's users, and `prepare()` and `commit()`
do it. `hz` is the core clock, and the port derives its bus's. Neither waits.
`busy` is the answer while a byte is queued or on its way out: the program waits
for the transmit edge and two frames more. Received characters are kept. One
arriving across the change is broken, and it is the two ends' agreement that
avoids it. `fail_over()`, for a crystal that has failed, does not ask: what was
going out is lost.

## The engine slots

`TxEngine` and `RxEngine` take one of the family's DMA engines each, and default
to `NoDmaEngine`; an empty slot compiles to nothing. The transport refuses at
compile time an engine that does not sit on the channel the instance's request
is wired to, two engines on one channel, a receive ring that is no power of two
or longer than 32768 bytes, and an engine somebody else in the program owns.

The receive engine arms at `UartOptions::rx_priority`, the controller's highest
level by default, and the transmit engine at the next one: DATAR holds one
character, so a starved receiver loses the next, and a starved transmitter
leaves the line quiet and loses nothing.

A transmit block takes the ring's contiguous run, less the last byte the ring
holds. The critical section covers the claim of the engine, and the block starts
with interrupts on.

**The ring's last byte is written by the USART's vector**, so that TC tells of
that byte and of nothing earlier. A channel's writes of DATAR do not take TC
down, and a 0 written before a block does not settle it: the character before
can end after that store and ahead of the engine's first write, and an engine
kept waiting inside a block leaves the wire idle for a while. Either way TC
rises early and stands, and `tx_idle()` would be true with a character on the
wire. A byte the vector writes, TC written 0 behind it, leaves no such gap.

So a run ends with one entry of `isr()`, which writes the byte, frees the engine
and raises the transmit edge, or starts the next block if the program has queued
more meanwhile. A ring that holds one byte starts no block.

**A block starts only where DATAR is empty**, or straight behind the engine's
own block. TXE raised a request for the byte the vector wrote, that request is
held, and a channel started then would move its first byte at once, over the one
that waits. So a writer that finds TXE down arms the interrupt, and the vector
starts the block.

**The placement.** With `brio::InRam` as the last parameter, where the family
takes one, the DMA vector's body runs from SRAM: the flags' read, the block's
end and the next one's start. On the CH32X035 `isr()` goes with it. What it buys
is on the families' pages.

## The suite

One suite judges the driver for every chip that carries the block:
`test/wch/usart_v1_suite.hpp`, over the instruments of
`test/wch/usart_v1_tools.hpp`. It is written against the block's description,
and it asks nothing of the core that runs it: a time is known between two looks
at a counter and judged only where the looks are close enough, and what the core
costs is printed and fails nothing. That counter may be a kernel tick's, which
loses time when interrupts are masked for a tick or longer: the suite masks for
less, and where it must hold the port off for longer it masks the port's own
lines. **No board has run it: it has run on the block's model only, and so has
the driver in this form, its 32-bit register accesses included.**

It needs one instance, its TX wired to its own RX. What a loop cannot tell - a
frame laid out wrong the same way at both ends, a receiver that hears a bad
character - is read off the wire, or made by the program's own hand: the RX pad
driven as an output, one bit after the other. A letter is one group of verdicts,
and on a board one command key of the console:

| Letter | What it judges |
|---|---|
| `a` | the registers after a reset, and the bits each verb writes and takes back |
| `b` | what is refused: a mode beside another, a value the block has not |
| `c` | the divisor on the wire, ten settings timed; half a stop bit and one and a half pass as written or as the next whole number, and the letter says which |
| `d` | frames of every length, parity and stop, round the loop, off the wire and from the hand |
| `e` | parity, framing, noise and overrun, each beside its character; a break |
| `f` | one register each way: the overrun, TXE and TC, and what clears them |
| `g` | the idle line |
| `h` | mute mode, left by an idle line and by an address |
| `i` | LIN: the break sent, and detected at both lengths |
| `j` | RTS and CTS, wired to each other |
| `k` | the synchronous master: its clock's pulses, polarity, phase, read on the pad; which way LBCL reads is printed |
| `l` | IrDA: the pulse's width in normal and low-power mode, and the decoder |
| `m` | a smartcard: the guard time, a NACK each way, its clock |
| `n` | one wire: what is on it, that it is let go, another end's characters; whether the instance hears itself is printed |
| `o` | each interrupt by its own flag |
| `p` | a later lot's registers on a CH32V303; on a die without them, that they are refused |
| `q` | the transport: a stream, the transmit edge, `tx_idle()` |
| `r` | the transport in its other shapes: two stop bits, parity, one wire, flow control |
| `s` | what the transport loses and says so: a consumer that stops, a late vector, bad characters |
| `t` | the transport on the DMA engines |
| `u` | errors, a break and an overrun under the receive engine, and vectors held off for a lap and a half |
| `v` | `set_baud()` and a change of clock |
| `w` | `release()`: the registers, the pads, the rings and the clock it leaves; `init()` over a request left standing |
| `x` | a receive engine stopped by a transfer error, and started again by the consumer's look |

A letter that needs what a chip or a board has not got says so and judges
nothing.

**On a PC** the wire, the DMA and the interrupts are simulated too, and the
model of the block (`brio/host/sim_wch_usart_v1.hpp`) puts every bit on the pad
and samples it where 18.3 says. It is written from the manual, and from a
measurement where the manual is silent, which it says. The suite runs on it at
core speeds from a register access a cycle to one every hundred and fifty, and
the model lists each rule of the manual the driver breaks on the way: one is a
failure. It runs with each measured behaviour on and off - the clear of a flag
that stands, the idle forgotten, a chip that does not hear itself, whole stop
bits for half ones, the character repeated behind a break - on an instance
without the clock and the card, on a UART of each lot, with pads that are no
open drain, and forward, back and each letter twice with no power-on between.
Beside the letters the program stages what no board can: noise inside a bit, a
character that ends at every instant of the vector taking the one before it, a
channel that fails or is starved, a byte written at every cycle around the end
of the character before it, vectors late by up to three laps, a bus divider that
changes. What this proves is the driver against the description, not the
silicon.

The suite's own strength was measured by breaking the driver on purpose, one
line at a time: of 127 such changes, in the resource, the transport's bring-up,
its two vector bodies and its engines, the program fails 126. The one it passes
takes away the second look at the channel's count in the vector that turns to
waiting for a frame. That look serves a character taken between the first and
the arming of RXNEIE at once; without it the character is covered all the same
by the edge told behind the arming, so no program can tell the two apart but by
an entry more or less.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_wch_usart_v1)
build-cmake/host/test_wch_usart_v1
```

**On a board** the suite is the application `test_wch_usart_v1` of the family's
project, whose source names the instance, the pads, the wires and what the board
must have unplugged. One board, wires between its own pads:

| Chip | Instance | Wires | Console |
|---|---|---|---|
| CH32V006 | USART2, column 3 | PD2 to PD3; on the CH32V006K8 also PA0 to PA1 | USART1, PD5 and PD6 |
| CH32V203, CH32V303 | USART2, column 0 | PA2 to PA3, PA0 to PA1; PA4 left free | USART1, PA9 and PA10 |
| CH32X035F8 | USART4, column 0 | PB0 to PB1 | USART2, PA2 and PA3 |

It is built as several images where one does not fit the flash (the
application's `groups`), and `brio run <board> z` runs an image's letters and
counts the verdicts. The CH32V003 has no program of it: its one USART is the
console's.

## The cost

Every option is tested with `if constexpr`, and every engine branch stands
behind the slot: what a program does not name compiles to nothing.

- **Without engines** the vector is entered once for each character sent and
  once for each received, and once more to find the transmit ring dry. A byte
  sent costs one store beyond DATAR's, TC written 0.
- **With a receive engine**, twice a burst and once each half lap. **With a
  transmit engine**, once a block in the channel's vector, a block being the
  ring's contiguous run, and once in the USART's vector for the ring's last
  byte; a single byte costs that one entry and no block.
- **The mask** covers the claim of the transmit engine, a test and a store; on a
  port with a receive engine also the arming of TXEIE, a read-modify-write of a
  register the vector writes too.

The cycles and the rates are on the families' pages.

## Not covered yet

Driver gaps, each with its reason:

- **Nine-bit words through the transport**: the rings carry bytes. The
  resource's `read_word()` and `write_word()` speak them.
- **Seven data bits with a receive engine**: the parity bit would have to be
  taken off each byte in the consumer.
- **Exact error counts under a receive engine**: they would need the CPU's read
  of DATAR. Measured: the held request keeps the character for the channel even
  so, which would let the vector read DATAR right behind an idle line's status
  read and do without its second state. Not built.
- **The held parity bit on the wire**: `mark_space()` leaves the frame as
  `configure()` made it, and in one with a parity bit the CH32V303CBT6 does not
  send the held level.
- **The LIN protocol layer** (identifiers, checksums), **the card's protocol**,
  and **a synchronous link's data path** (the block is a master only): an
  application's.

Not judged by the suite, and so without a repeatable proof on this driver:

- **A second chip at the far end**: two clocks that part, the widest rate a
  receiver follows, the top rates gapless. A loop shares one divisor. What was
  measured with a second chip is on the families' pages.
- **A smartcard's NACK on the CH32X035**: its TX pad is no open drain, and a
  card would pull against it.
- **The receive ring beside other channels of its controller**: which level a
  ring needs is the DMA's to say; what was measured is on the families' pages.
- **What happens when TXE rises twice for one held request**: the driver assumes
  one item moves, never two. No measurement says.
- **An overrun between the interrupt receiver's two reads**: the read of DATAR
  clears an ORE that rises a few cycles after the status read, uncounted.

Implemented and not run on a board in this form: everything, until a board has
run the suite. The smartcard's verbs were never run on a CH32V003.
