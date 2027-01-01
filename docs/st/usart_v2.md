# USART, version 2 of ST's block

This page is for a programmer who needs a serial port - a console, a line of
commands, a byte stream to another chip - or one of the other shapes the
block can take: one shared wire, LIN, IrDA, a smartcard, a synchronous
master, a receiver that sleeps until it is addressed. The block is version 2
of ST's USART: one character of data each way, a status register whose error
flags are cleared by reading, and a divisor fed by the bus clock. The STM32F4
carries it, and its driver is `brio/st/usart_v2.hpp` ([README.md](README.md)
says what a version is and how its description is proven). [Version
4](usart_v4.md) is the later design, with FIFOs and a clock of its own.
Section numbers 25.n are RM0390's, the STM32F446's manual ("Documents of
record" maps them to the other three).

What a chip decides around the block - which instances it has and what each
can do, their addresses, clock gates, interrupt lines, DMA requests and pads -
is on the family's page: [the STM32F4's](../stm32f4/usart.md), which also
holds what was measured on its boards.

A program includes its family's `usart.hpp` and writes the names that header
gives: `Usart<n>` is the instance, one function per register fact;
`Uart<n, pins, ...>` the byte transport, with a ring each way served from the
interrupt. They are aliases of this driver's `UsartV2` and `UsartV2Uart` over
the family's table of facts, and a program names neither the templates nor
the table.

The smallest use, the console on the Nucleo-F446RE's virtual COM port (an
excerpt: `clock` is the program's clock object):

```cpp
constexpr brio::UartPins console_pins{
    .tx = {'A', 2, brio::PinFunction::af7},   // USART2_TX, DS10693 table 11
    .rx = {'A', 3, brio::PinFunction::af7},   // USART2_RX
};
using Serial = brio::Uart<2, console_pins>;
constexpr Serial serial;

extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }

if (!Serial::init(clock, 115200)) { for (;;) {} }  // after SysClock::init(); false: the rate is out of reach
brio::print(serial, "hello", brio::crlf);
```

`console_pins` names the two pads with the alternate function the data sheet
gives them, which nothing in the code can check; `Serial` is instance 2 with
every other argument at its default - the ring sizes, no DMA engines, the
default options; `serial` is an empty object, the argument `print` takes; the
handler, under the part's name for the vector, calls the transport's interrupt
body; `init()` takes the clock's object and the baud rate.

What decides correctness even there: `init()` after the clock's, since the
divisor is computed from the rate the clock type claims for the instance's bus
and is not read from the hardware; the vector bound to `isr()` by the program,
since nothing else serves the rings; and the rings' one producer and one
consumer, so `write_byte`, `write_bulk` and `print` belong to `main` or an
active object's handler (a component with its own event queue, served one event
at a time by the kernel), never to an interrupt handler. `print` waits until
the transmit ring has taken every byte
([design/serial.md](../design/serial.md)).

## Documents of record

| Document | Revision | Chapters used |
|----------|----------|---------------|
| RM0390, STM32F446 reference manual | Rev 6 | ch. 25 (25.3 table 148 the implementation, 25.4 the functional description, 25.6 the registers) |
| RM0383, STM32F411 reference manual | Rev 4 | ch. 19 |
| RM0090, STM32F405/407/42x/43x reference manual | Rev 22 | ch. 30 (30.5 the implementation) |
| RM0386, STM32F469/479 reference manual | Rev 6 | ch. 30 |
| ES0298, STM32F446 errata | Rev 8 | 2.13.1 to 2.13.9 |
| ES0321 (STM32F469/479), ES0287 (STM32F411), ES0206 (STM32F42x/43x) | Rev 14, Rev 6, Rev 24 | 2.13, 2.10, 2.11: the same nine items |

25.n.m is 30.n.m in RM0386. RM0383 and RM0090 put the implementation table
after the interrupts, so 25.4.m is 19.3.m and 30.3.m there, 25.5 is 19.4 and
30.4, 25.3 is 19.5 and 30.5, and 25.6.m keeps its number. The text is the same
in all four.

**The errata, and what the driver does with each.** The nine items stand in
every sheet under the same titles; the numbers are ES0298's.

| Item | What happens | Here |
|---|---|---|
| 2.13.1 | an idle frame followed by a character is not detected when the sender's clock is the faster | no workaround exists: two bursts are told as one ("The receive side") |
| 2.13.2 | in full duplex a write of DR can clear PE before the receiver has read it | the option `parity`: the interrupt receiver judges each word's parity itself |
| 2.13.3 | an address with a parity error ends mute mode and PE stays 0 | no workaround exists: a program that uses the address mark and parity checks the address itself |
| 2.13.4 | a break goes out whatever CTS says, and a receiver that was not ready loses it | no workaround exists; stated at `send_break()` |
| 2.13.5 | RTS goes low again after a character that overran | a far end that respects RTS never sends one; the overrun is counted |
| 2.13.6 | a smartcard's NACK is looked for at 10.5 bit times and not at 11 | no workaround exists; it matters to a certification |
| 2.13.7 | a break asked for during a character, CTS rising meanwhile, can keep TC from being set | stated at `send_break()`: ask for the break after TC |
| 2.13.8 | the smartcard's guard time is not respected for a character written on TXE | stated at `smartcard()`: write the next one on TC |
| 2.13.9 | RTS is low from the moment RTSE is set, the receiver ready or not | the transport hands the RTS pad over after RE and UE, and takes it back before they fall |

## What a chip's table states

The concept `UsartV2Chip` in `brio/st/usart_v2.hpp` lists what the driver asks
of a chip, each member with its reason, on top of what every ST driver asks
(`StChip`, `brio/st/chip.hpp`). In short:

- each instance: whether the part has it, its registers, its interrupt line,
  its clock gate and reset, its two DMA requests, the rate of its bus;
- each instance's row of the features (`UsartV2Features`): oversampling by 8,
  the one-sample method, the half stop bits, the synchronous clock, the
  smartcard, the flow control. A verb or an option that needs a row an
  instance has not got does not compile. Mute mode, one wire, LIN, IrDA and
  the DMA requests are every instance's and have no row;
- two facts of the chip: `copy_crossover`, the length from which
  `write_bulk()` copies with `memcpy` and not byte by byte, and
  `assign_bit()`, how one bit of a register is written so that no handler
  comes between its read and its write.

## What the silicon does

**One character each way.** DR is two registers behind one address, and
behind each stands a shift register. TXE says the first can take the next
character, TC that the last has left the wire, RXNE that one has arrived; a
character completed while RXNE stands is lost, and ORE says so, DR keeping the
earlier one (25.6.1).

**The flags are cleared by sequences** (25.6.1), not by a clear register:

| Flag | Cleared by |
|---|---|
| PE, FE, NF, ORE, IDLE | a read of SR, then a read of DR |
| RXNE | a read of DR, or a written 0 |
| TC | a read of SR, then a write of DR; or a written 0 |
| TXE | a write of DR |
| LBD, CTS | a written 0 |

So the interrupt body reads SR once, decides from that copy, and lets the
access of DR do the clearing. That is also why an overrun with no character
still reads DR.

**A TC that rises between the read of SR and the write of DR** is not in the
manual: 25.6.1 does not say whether that write clears it. The driver does not
rest on it: its vector writes TC 0 behind each character it gives DR. Letter
`f` of the suite prints which way a chip behaves.

**Who reads DR does not matter.** With a DMA channel on the receiver, the
channel's read is the second half of a clear a program's read of SR began.
Measured on an STM32F446: a flag that status read saw is gone after the
channel's next read; a flag raised after it survives; and an IDLE cleared this
way takes with it the arming the character had just given the next one, so a
burst of one frame after it raises no IDLE. The receive engine's vector is
built on those three facts.

**The divisor** (25.4.4) is fPCLK / (8 x (2 - OVER8) x baud), a mantissa of
twelve bits and a fraction of four. With sixteen samples a bit the register is
fPCLK / baud, rounded, with no arithmetic on fields. With eight, the fraction
has three bits and bit 3 stays clear (25.6.3): twice the top rate for less
tolerance of the two clocks' difference (25.4.5). A USARTDIV below 1 is
refused, so the tops are fPCLK / 16 and fPCLK / 8. BRR is taken at once,
under a running receiver too: a change breaks a frame in flight and nothing
else.

**M counts the parity bit** (25.4.7): eight data bits with parity are a word
of nine, seven data bits exist only with parity, nine only without. The
received parity bit is the word's top bit in DR (25.6.2), and the driver's
`UartBits` counts data bits.

**The modes exclude each other** (25.4.8 to 25.4.12). LIN wants one stop bit
and no clock, card, one wire or IrDA; IrDA one stop bit and none of the
others; the smartcard sets its clock and its one and a half stop bits itself;
one wire joins TX and RX inside the chip and leaves the RX pad alone. The
manual holds OVER8 at 0 in LIN, IrDA and smartcard modes (25.6.4). Every verb
refuses the company its section forbids - false, and nothing written - rather
than write a combination the hardware does not define.

**One wire is the block's loop-back.** It has no other: with HDSEL the
instance hears each character it sends. The TX pad is let go between frames,
so it is open drain on a pull-up.

**What is measured and not in the manual.** On an STM32F446: LBD rises on a
long enough break with LIN mode off as well as on; the receiver muted by RWU
on a line already idle reads back awake at once (25.6.4's note says to receive
a character first); on one wire the character a transmitter hears back is told
a fraction of a bit after its own TC.

## Types and verbs

- `UartFormat{bits, parity, stop}` - `UartBits` seven, eight or nine data
  bits, `UartParity`, `UartStop` with all four codes; 8N1 by default.
  `uart_format_valid()`, and `uart_data_mask()`, the data bits of a word.
- `usart_brr(hz, baud)` and `usart_brr_over8()` - the divisor, or nothing when
  the rate is out of reach; `usart_actual_baud()` and its twin, the rate a
  divisor gives; `usart_min_hz()` and its twin, the slowest bus a rate needs.
- `Usart<n>` (`UsartV2<Chip, n>`) - the instance, refused where the part has
  none. The registers through `regs()`; `bus_clock()`, `reset()`; `enable()`,
  `transmitter()`, `receiver()`; `configure(format, divisor)`, `stop_bits()`,
  `set_brr()`, `oversampling8()` (while disabled), `one_bit_sampling()`,
  `actual_baud(bus_hz)`; `mute_mode()`, `mute()`, `unmute()`; `lin()`,
  `send_break()`; `half_duplex()`; `irda()`; `smartcard()`; `synchronous()`
  (while TE and RE are clear); `flow_control(rts, cts)`; an `*_off()` and an
  `*_enabled()` for each mode; `dma_transmit()`, `dma_receive()`; one verb per
  interrupt enable; `status()`, `flag(mask)`, `clear_flags(mask)` for the four
  a written 0 clears, `clear_by_read()` for the others; `read_data()`,
  `read_word()`, `write_data()`, `write_word()`.
- `UsartFlag` - SR's bits, `receive_errors` and `rc_w0`.
- `UartOptions` - what a transport may be told, one trailing template
  argument: `over8`, `one_bit`, `half_duplex`, `single_wire_push_pull`, `rts`
  and `cts` with `rts_pin` and `cts_pin`, `tx_speed`, `rx_priority`, `parity`.
  RTS speaks for DR and not for the receive ring: the handler empties DR, and an
  engine writes on, whatever the ring holds, so a consumer that stops reading
  loses characters while RTS invites more, and `rx_overruns()` counts them.
- `Uart<n, pins, rx_size = 64, tx_size = 256, TxEngine, RxEngine, opts>`
  (`UsartV2Uart`) - the transport:
  - `init(clock, baud, format)`: false, and nothing touched, for a rate out of
    reach, a frame the instance does not accept, nine data bits (the rings
    carry bytes), or parity on a port without the option. `release()`: the
    engines stopped, the pads let go, the block disabled, its clock gated, the
    rings dropped: `rx_pending()` is 0 on a released port, with a receive engine
    too, whose count outlives its stop.
  - `isr()`, and with engines `dma_isr()`: the interrupt bodies. True is the
    receive edge, the moment to tell the consumer.
  - `write_byte()`, `write_bulk()`, `tx_room()`, `tx_capacity()`; `tx_idle()`,
    true when nothing is queued and the last stop bit is off the wire;
    `tx_drained()`, true once each time the ring ran dry, raised in `isr()`,
    with a transmit engine too, and read by the program right after it; `tx_tail_frames`, the two
    frames still to go at that moment.
  - `read_byte()`, `read_bulk()`; `read_span()` with `consume()`, the received
    run in place; `rx_pending()`; `harvest()`, the edge asked for from the main
    context.
  - `rx_overruns()`, `hw_overruns()`, `frame_errors()`, `parity_errors()`,
    `noise_errors()`, `dma_faults()`: eight bits each, stopping at 255;
    `clear_errors()`. `rx_skips()`: the gaps in what the receive ring hands
    out, never cleared, the number `util/line_reader.hpp` watches.
    `rx_parks()`: how often a starved receive engine had its interrupt taken
    down.
  - `set_baud(hz, baud)`, `prepare(hz)`, `commit(hz)`, `fail_over(hz)`: below.
    `actual_baud(bus_hz)`, `can_baud(bus_hz, baud)`, `min_hz_for(baud)`.

`set_baud()`, `prepare()`, `commit()` and `fail_over()` take the program's
clock rate; the last three helpers take the bus rate, which `kernel_hz<Clock>()`
gives.

## How to use it

The console whose lines an active object assembles - `SerialLines` stands for
the program's `LineReader` (`util/line_reader.hpp`):

```cpp
extern "C" void USART2_IRQHandler() {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
```

`isr()` is true when the ring goes from empty to not empty: one event for each
such moment, not one for each byte.

A faster link, and a port on one wire:

```cpp
constexpr brio::UartOptions fast{.over8 = true, .tx_speed = brio::PinSpeed::high};
using Fast = brio::Uart<1, link_pins, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, fast>;

constexpr brio::UartOptions shared{.half_duplex = true};
using OneWire = brio::Uart<6, wire_pins, 64, 64, brio::NoDmaEngine, brio::NoDmaEngine, shared>;
```

A stream received without the CPU. The streams and channels are the STM32F4's
cells for USART6 ([its DMA page](../stm32f4/dma.md)):

```cpp
using Link = brio::Uart<6, link_pins, 256, 256, brio::DmaTxEngine<2, 6, 5>, brio::DmaRxEngine<2, 1, 5>>;

extern "C" void USART6_IRQHandler() {
    if (Link::isr()) { brio::post<LinkLines>(brio::RxActivity{}); }       // an idle line, a first frame
}
extern "C" void DMA2_Stream1_IRQHandler() {
    if (Link::dma_isr()) { brio::post<LinkLines>(brio::RxActivity{}); }   // half and full laps
}
extern "C" void DMA2_Stream6_IRQHandler() { (void)Link::dma_isr(); }      // transmit blocks
```

A port that runs parity says so in its type; without the option the same
`init()` answers false:

```cpp
constexpr brio::UartOptions with_parity{.parity = true};
using Checked = brio::Uart<1, link_pins, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, with_parity>;

const bool up = Checked::init(clock, 115200, {.bits = brio::UartBits::eight, .parity = brio::UartParity::even});
```

A mode beyond the transport - a break on a LIN line, a muted receiver, a card's
clock - goes through `Usart<n>`'s verbs.

## The receive side

**Without an engine** each character is one interrupt. A character with a
framing or a parity error is dropped and counted, since a corrupted byte in a
line of text is worse than a gap; noise alone keeps the byte and counts. Every
loss - a byte refused by a full ring, one dropped, one overrun - is reported to
the ring, and the consumer's next look discards what the ring held and moves
`rx_skips()`, so a reader never joins the two sides of a hole.

**With a receive engine the ring is the channel's.** The engine writes the
whole receive storage lap after lap, is armed once and never between bytes,
and its count is the ring's producer index: a byte is readable the moment it is
stored. What a consumer can lose is a lap it did not keep up with, which
`rx_overruns()` counts. The vectors tell laps by the half and the full mark; a
vector held off past half a lap counts one lap more than the marks prove, so a
missed lap is skipped and never handed out as the stream. The half lap's time
on the wire is therefore the longest hold-off a ring rides without a skip: 2.8
ms for 64 bytes at 115200. The CPU never reads DR while the engine owns it. A
byte with an error is stored like any other, and counted. The engine moves DR a
byte at a time, so an eight-bit character's parity bit is lost with the
transfer: a port with a receive engine runs no parity format.

**The burst edge comes from the block's own vector**, a machine of two states:

| State | Armed | An entry means | Then |
|---|---|---|---|
| waiting for the end of a burst | IDLEIE, PEIE, EIE | an idle line, or an error | count the errors, tell the consumer, wait for a frame |
| waiting for a frame | RXNEIE | a character came, and the engine's read of it finished the clear the last status read began | count what the entry's read of SR showed and what stands now, neither twice; tell the consumer; wait for the end |

Two interrupts a burst, none a byte; and the half and full marks tell a stream
that never falls silent. The consumer is told once from the time it found the
ring empty until it finds it empty again. Four things bound it:

- a sender faster than the receiver, after an idle of about one frame, raises
  no IDLE (ES0298 2.13.1): two bursts are told as one, at the next idle or
  mark;
- a run of errored characters counts every other one, the flag of the second
  being cleared by the engine's read of it; errors with a good character
  between them count each. No byte is lost to this, only the count;
- an errored character that ends in the few accesses with which the vector serves
  the idle line before it is told at once, and its error counted with the
  character after it;
- every read of SR is the first half of the same clear, and only the vector
  counts what it reads. Another read that falls between an error and the
  engine's read of that character takes the error away uncounted: a program's
  `status()` or `flag()`, and the transport's `tx_idle()` with nothing queued,
  which `set_baud()` and `prepare()` ask too. The character is in the ring all
  the same. A program that wants the counts whole waits for `tx_drained()` and
  the tail's time, and asks `tx_idle()` once.

An error the vector itself sees is counted however late the engine comes for
the character: at once if it has not come yet, and not again while the flag
stands.

**An engine that does not move.** While a channel is starved, RXNE stands and
its interrupt would enter without end. Two such entries are let by; the third
takes the interrupt down, tells the consumer and counts `rx_parks()`. The
engine's next mark, or the consumer's next look at the ring, brings it back. An
overrun left standing with no character to take is cleared by the vector.

**A transfer error** stops the channel. The vector counts it in `dma_faults()`
and tells the consumer, whose next look - `harvest()` or any read verb - starts
the ring again, empty, `rx_skips()` moved by one. A transmit block that fails
stays in the ring and goes out again, from its start, with the next write; until
then the count alone tells of it, for a failed block raises no transmit edge.

**A released port and its DMA requests.** `release()` stops both engines and
leaves DMAT and DMAR as they stand, with the block's clock gated. A request that
stood at that moment can stand through the closed gate, and a channel enabled
on that same request then takes one item. The program's side of it is the rule
of [design/dma.md](../design/dma.md): the request belongs to this port, which
alone may arm a channel on it, and whose `init()` pulses the block's reset
before it arms any engine. A program that wants to serve the request by hand
after a `release()` calls `Usart<n>::bus_clock(true)` and `Usart<n>::reset()`
first. A channel given to another peripheral is not concerned: it listens to
that one's request.

### A change of rate

`set_baud(hz, baud)` moves a running port to another rate; a program whose
clock changes lists the port among the clock's users, and `prepare()` and
`commit()` do it. Neither waits. `busy` is the answer while a byte is queued
or on its way out: the program waits for the transmit edge and two frames more.
Received characters are kept, in the ring and in DR. A frame arriving across
the change is broken, and it is the two ends' agreement that avoids it.
`fail_over()`, for a crystal that has failed, does not ask: what was going out
is lost.

## The engine slots

`TxEngine` and `RxEngine` take one of the family's DMA engines each, and
default to `NoDmaEngine`; an empty slot compiles to nothing. The transport
refuses at compile time an engine that does not sit where the instance's
request arrives, two engines on one stream, a receive ring longer than one
block of the channel, and an engine somebody else in the program owns.

The receive engine arms at `UartOptions::rx_priority`, the family's highest
level by default, and the transmit engine a level that waits: DR holds one
character, so a starved receiver loses the next, and a starved transmitter
leaves the line quiet and loses nothing.

A transmit block takes the ring's contiguous run, less the last byte the ring
holds. The critical section covers the choice of the run and the claim of the
engine, and the block starts with interrupts on.

**The ring's last byte is written by the USART's vector**, so that TC tells of
that byte and of nothing earlier. An engine's writes of DR do not clear TC, and
the 0 that 25.4.13 asks for before a block does not settle it: the frame before
can end after that store and ahead of the engine's first write, and an engine
kept waiting inside a block leaves the wire idle for a while. Either way TC
rises early and stands, and `tx_idle()` would be true with a frame on the wire.
A byte the vector writes, TC written 0 behind it, leaves no such gap: a
character is then in DR or on the wire, and the next TC is that character's.

So a run ends with one entry of `isr()`, which writes the byte, clears TC,
frees the engine and raises the transmit edge, or starts the next block if the
program has queued more meanwhile. A ring that holds one byte starts no block.
While that byte waits for TXE, DMAT is down: a request the block had raised
before could stand until the next block, whose first byte would then overwrite
a character still waiting in DR. The engine stays claimed for that time.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/usart_v2_suite.hpp`, over the instruments of
`test/st/usart_v2_tools.hpp`. It is written against the block's description,
the manual's and the registers', and it asks nothing of the core that runs it:
a frame is sent when the one before has been read, a time is known between two
looks at a counter and judged only where the looks are close enough, and what
the core costs is printed and fails nothing. **No board has run it: it has run
on the block's model only.**

Its link is two instances of one chip, crossed: TX on RX each way, and the
first one's CTS on its own RTS. A letter is one group of verdicts, and on a
board one command key of the console:

| Letter | What it judges |
|---|---|
| `a` | the registers after a reset, and the bits each verb writes and takes back |
| `b` | what is refused: a mode beside another, a value the block has not; the divisor's arithmetic |
| `c` | the divisor on the wire, ten settings timed |
| `d` | frames of every length, parity and stop, both ways |
| `e` | parity, framing and overrun errors, each beside its character; a break |
| `f` | one register each way: the overrun, TXE and TC, and what clears them; it prints whether a TC risen behind the last read of SR outlives a write of DR |
| `g` | the idle line |
| `h` | mute mode, left by an idle line and by an address |
| `i` | LIN: the break sent, and detected at both lengths |
| `j` | RTS and CTS |
| `k` | the synchronous master: its clock's pulses, polarity, phase and last bit, read on the pad |
| `l` | IrDA: the pulse's width in normal and low-power mode, and the decoder |
| `m` | a smartcard: the guard time, a NACK each way, its clock |
| `n` | one wire: an instance that hears itself, and lets the wire go |
| `o` | each interrupt by its own flag |
| `p` | the transport: a stream both ways, the transmit edge, `tx_idle()` |
| `q` | the transport in its other shapes: eight samples, one sample, two stop bits, parity, one wire, flow control |
| `r` | what the transport loses and says so: a consumer that stops, a late vector, bad frames |
| `s` | the transport on the DMA engines |
| `t` | `set_baud()` and a change of clock: what is answered while a byte is on its way, a waiting character kept |
| `u` | `release()`: the registers, the pads and the clock it leaves; under a block and a stream; `init()` over DMA requests left standing behind a closed clock gate |
| `v` | a receive engine stopped by a transfer error, and started again by the consumer's look, at the ring's own address |

A letter that needs what a chip or a board has not got says so on the console
and judges nothing. Two verdicts leave the second instance's TX to a pull-up
and expect it high, one in `p` and one in `u`. On the STM32F429I-DISC1 that pad
is PG14, which drives the red LED: the application says so to the suite
(`far_tx_loaded`), and the two are skipped, the reason printed.

**On a PC** the wires, the DMA and the interrupts are simulated too, and the
model of the block (`brio/host/sim_usart_v2.hpp`) puts every bit on the pad and
samples it where 25.4.3 says. It is written from the manual, and from a
measurement where the manual is silent, which it says. The suite runs on it at
six core speeds, from a register access a cycle to one every two hundred, and
the model lists each rule of the manual the driver breaks on the way: one is a
failure, but for the two that letter `u` breaks on purpose. It runs with the
characters told at the end of the stop bit and a sixteenth of a bit later, with
the pads held low while UE is down, with the measured behaviours turned off,
under both rules for the TC that rises before a write of DR, on
an instance without oversampling by 8 and on one without the full class's
modes, and forward, back and each letter twice with no power-on between.
Beside the letters the program stages what no board can: noise inside a bit, a
parity flag that never comes, a character that ends at every instant of the
vector taking the one before it, a DMA channel that fails or is starved, an
error whose character the channel takes up to two hundred cycles late, a byte
written at every cycle around the end of the frame before it, transmit blocks
whose vectors come late, a receive ring whose vectors are late by up to three
laps, a bus divider that changes. What this proves is the driver against the
description, not the silicon.

The suite's own strength was measured by breaking the driver on purpose, one
place at a time: of 137 changes over the whole of it the suite and the staged
cases tell 134, and of 36 more in the ring's last byte and in the error counts
under an engine, 34. Three of the other five change nothing a program meets: a
read of DR right after the enable, with nothing standing so soon after a reset;
the parity interrupt under a receive engine, which runs no parity format; and a
shorter way for an errored character that ends inside the vector, counted with
the next one without it. The last two are in the vector under a receive engine
and show only in a window of a few cycles that no case stages: which of two
flags in one entry was counted already, and an entry whose idle flag is gone
while a byte to send waits.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_usart_v2)
build-cmake/host/test_st_usart_v2
```

**On a board** the suite is the application `test_st_usart_v2` of the family's
project. It wants three jumpers - the first instance's TX to the second's RX,
its RX to the second's TX, its CTS to its own RTS - and leaves the first
instance's CK to itself, read back by the program. On the STM32F446RE they are
the nets `tx_rx`, `rx_tx` and `cts_rts` of the board's table of wires
(`test/st/nets_stm32f4.hpp`). On the STM32F411CE and the STM32F429I-DISC1 the
suite needs pads the board uses itself - the USB connector's and the key's, an
LED's and the display's - so the three jumpers are put in for it and taken out
after it; the same table names them. `brio flash` writes it, and `brio run <board> z` runs every
letter and counts the verdicts. With no wire at all letters `a`, `b` and `c`
pass, and in `n` the instance hears itself.

## The cost

Every option is tested with `if constexpr`, and every engine branch stands
behind the slot: what a program does not name compiles to nothing.

- **Without engines** the vector is entered once for each character sent and
  once for each received, and once more to find the transmit ring dry. A byte
  sent costs one store beyond DR's, TC written 0.
- **With a receive engine**, twice a burst and once each half lap. **With a
  transmit engine**, once a block in the stream's vector, a block being the
  ring's contiguous run, and once in the USART's vector for the ring's last
  byte; a single byte costs that one entry and no block.
- **The option `parity`** adds a word of RAM and the check of each received
  word: four instructions with a format without parity, eleven with one, no
  loop and no call.
- **The mask** covers the claim of the transmit engine; arming TXEIE is one
  store where the core can write a single bit.

The cycles, the listings and the rates, on the STM32F446RE, are on [the
STM32F4's page](../stm32f4/usart.md), "Bench findings".

## Not covered yet

Driver gaps, each with its reason:

- **Nine-bit words through the transport**: the rings carry bytes. The
  resource's `read_word()` and `write_word()` speak them.
- **Parity through a receive engine**: it would take half-word transfers, a
  ring twice the size and a check for each byte in the consumer.
- **Exact error counts under a receive engine**: they would need the CPU's read
  of DR, which is the engine's.
- **A synchronous link's data path**: the clock, its polarity, phase and last
  bit are judged on the pad; the block is a master only, and the data needs
  another kind of peripheral at the far end.
- **The LIN protocol layer** (identifiers, checksums) and **the card's
  protocol**: an application's.
- **A gap told early, under a receive engine**: an overrun is counted when it
  is seen, and the character in DR is still to come ahead of the gap. A
  consumer that looks in between sees `rx_skips()` move at that look and not at
  the run that holds the gap.

Not judged by the suite, and so without a repeatable proof on this driver:

- **A second chip at the far end**: two clocks that part, the widest rate a
  receiver follows, ES0298's items as silicon shows them. The suite's two
  instances share a clock. What was measured with a second chip is on the
  STM32F4's page.
- **The race of ES0298 2.13.2**, the parity flag cleared by a write of DR: the
  model withholds the flag altogether, and the option `parity` then drops and
  counts the character all the same. How often the silicon does it was measured
  once, and is on the STM32F4's page.
- **The receive ring beside other channels of the same controller**: which
  level a ring needs is the DMA's to say.

Implemented and not run on a board in this form: everything, until a board has
run the suite.
