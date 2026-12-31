# USART (CH32V00x)

This document is for a programmer who needs a serial port: the console
a program prints to, a line-oriented link, a byte transport to another
chip, or one of the shapes the peripheral offers (LIN, IrDA, a
single-wire bus, the flow-control pair, and on the CH32V003 a
synchronous clock). It covers the USARTs of RM ch. 14 (two on the
CH32V006, the CH32V003's one under its ch. 12) - the asynchronous frame
in every shape the register description allows, the fractional baud
generator, mute mode with both wakes, LIN's break, single-wire half
duplex, IrDA, the flow-control pair, two DMA requests, every flag and
interrupt - in the two layers every brio serial driver has
([design/serial.md](../design/serial.md)): `Usart<n>`, the resource,
which instance, its clock gate, its vector, its DMA channels and the
chapter's registers as functions, one per register fact; and
`Uart<n, P, ...>`, the task (a task, in brio, is a driver layer with
state of its own, served from its peripheral's interrupt, that an
active object or `print` calls; an active object is a component of a
brio program with its own event queue, served one event at a time by
the kernel, [docs/learn/introduction.md](../learn/introduction.md)):
the interrupt-driven byte transport every brio console is, with a
transmit ring and a receive ring, a DMA engine in either engine parameter, and the
same public surface as the other targets' tasks, which is what lets
`util/line_reader.hpp` and `print()` run here unchanged. Its options
cost nothing when left at their defaults: an image with them is
byte-identical to one without.

The smallest use is the console, as every app has it ("How to use it"
below):

```cpp
using Serial = brio::Uart<1, P>;                 // USART1, PD5/PD6, 8N1
constexpr Serial serial;
Serial::init(clock, 115200);
BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }
```

Line by line: `Serial` names the transport type, `1` the instance, `P`
the platform ([platform.md](platform.md)), which the rings ask whether
a ring index can be shared with a handler without masking interrupts
(the platform's `atomic_width`), and every other template argument at
its default: rings of 64 and 64 bytes, no DMA engines, remap code 0
(a remap code selects a column, the set of pads the instance uses,
[pin.md](pin.md); code 0 is USART1's default column, PD5 and PD6, wired
to the probe's own serial on both bench boards), 8N1, the flash
placement; `serial` is an empty
tag object of that type, the argument `print` takes to pick the port
(`brio::print(serial, "hello", brio::crlf)`; what else `print` takes,
numbers among it, is util/print.hpp's), since the type's functions are
all static and it has no object of its own; `init()` takes the clock task's tag
(`constexpr SysClock clock;`, declared as in [clock.md](clock.md)'s
smallest use) and the baud rate, opens the gate, the pads and the
receive interrupt, and answers false for a rate the clock cannot divide
(a divisor below 16); `BRIO_CH32_VECTOR(usart1_handler)` binds the
interrupt handler, an `extern "C"` function as in C under the startup
code's name for USART1's vector (the one spelling of a vector binding
on this target, [platform.md](platform.md)). `isr()` is the
port's whole interrupt body and returns true when a received byte made
the receive ring non-empty, the edge a program posts as `RxActivity` to
the active object that assembles lines (`SerialLines`, a `LineReader`
of `util/line_reader.hpp`, in a program that has one); the smallest
use, with no such object, discards it. `init()` goes in `main()`
after `SysClock::init()` and before the kernel's `run()`; `print` may
also be called later, from an active object's event handler.

What decides correctness even there: `init()` after the clock task's,
since the baud divisor is computed from the rate the clock type claims
and not read from the hardware, so a port initialized on a chip still
at its 8 MHz reset rate with a 48 MHz clock type speaks at a sixth of
the rate asked until the clock task runs, the same divisor giving the
rate asked once it has, and nothing refuses it; the instance must be
one the part has (USART2 is the CH32V006's alone, and on the
CH32V006K8 its default column is refused at compile time, its TX being
the reset pin PA7: it takes codes 1 to 6); and the instance's vector
must be bound to `isr()` by the program, as above - a port whose vector
is left unbound raises its first interrupt (the first byte it sends or
receives) into the startup code's spin for unbound vectors, and the
program stops there. Three
more things to know before the first `print`: `print` waits until the
transmit ring has taken every byte (taken into the ring, not yet sent:
the wait is one byte time for each byte that does not fit, about 87 us
a byte at 115200), so a long message printed from an active object's
event handler stalls every other active object for that long
([design/serial.md](../design/serial.md)); the transmit ring has
one producer, so `write_byte` and `write_bulk` are called from active
objects and from `main`, never from an interrupt handler, and both
copy, the caller's buffer being free when the call returns; and the
transmit arming masks interrupts around its read-modify-write of CTLR1
only when a receive engine is named, whose vector rewrites that
register's receive enables; the plain console's arming masks nothing.

The page is long because the chapter is. In order: the documents of
record; what the silicon does, the two parts' differences first; the
receive side's offer and what the transport takes of it; the types and
verbs; how to use it, the DMA engines and the placement in SRAM among
the examples; the bench findings, most of the page, with the far chip's
suite and this part as its instrument; and what is not covered.

## Documents of record

The CH32V00X reference manual V1.5 (14.2 for the frame and TE's idle
frame, 14.3 for the baud generator, 14.4 for half duplex, 14.5 for
IrDA, 14.6 for DMA, 14.7 for the interrupts, 14.8 for the registers;
3.4.4 and 3.4.7 for USART2's reset and gate; table 8-2 for the DMA
channels), the CH32V006 datasheet V2.0 (table 2-1-1 for the pads),
AFIO's tables 7-10 and 7-11 (the columns, [pin.md](pin.md)), and for
the CH32V003 its reference manual V1.9 (12.4 for the synchronous mode,
12.6 for the smartcard, 12.10 for its registers). The header is
[brio/ch32v00x/usart.hpp](../../brio/ch32v00x/usart.hpp), the columns
in [afio.hpp](../../brio/ch32v00x/afio.hpp) and the engines in
[dma.hpp](../../brio/ch32v00x/dma.hpp) ([dma.md](dma.md)); the
reference suite is `test_ch32_serial` (a suite's letter, below, is one
command key of its console and the group of verdicts it runs; `z` is
the key that runs the single-board set, `w` the two-board key, below).

## What the silicon does

- **The STM32F1's USART minus two personalities on the CH32V006.**
  14.1 promises synchronous communication and smart cards; the
  register description has no such bits: CTLR2 bits 11:7 are reserved
  where the F1 keeps CLKEN, CPOL, CPHA and LBCL, CTLR3 bits 5:4 where
  it keeps SCEN and NACK, and GPR carries PSC alone, no guard time.
  Measured: written one, all of them read back zero.
  `Usart<n>::has_synchronous` and `has_smartcard` say so at compile
  time - and say the opposite on the CH32V003, whose USART is the
  F1's whole.
- **The CH32V003's synchronous mode** (its 12.4): with CLKEN the
  column's CK pad - PD4 on USART1's default column - carries one clock
  pulse per data bit while the transmitter shifts and at no other
  time; LBCL adds the last data bit's pulse (seven pulses per
  eight-bit frame without it, eight with it - measured), CPOL is the
  clock's idle level on the pad (measured), CPHA the receiver's
  capture edge; the three want TE and RE clear when written. The
  receiver samples on the output clock (12.4): with nothing answering
  on RX it collects one frame of the idle line per clocked byte
  (measured), so a program in this mode reads those frames as the
  full-duplex answer or keeps RE clear while it transmits alone. The
  mode excludes LIN, half duplex, IrDA and the smartcard.
- **USART2's registers answer in the PB1 address space (0x40004400),
  its gate and its reset are PB2's bit 13** (3.4.4, 3.4.7). Gated on
  PB1's bit 17, the F1's USART2EN, the block reads zero in every
  register (measured). USART2 exists on the CH32V005/006/007; on the
  CH32V006K8 its default column puts TX on the reset pin, so it lives
  on columns 1..6. Column 4's CTS is PB6, the I2C's column-3 SDA
  (tables 7-11 and 7-13-1): a port on that column with the flow-control
  pair and the I2C on its column 3 cannot share the part.
- **The frame is a word length plus a parity choice**: M gives 8 or 9
  bits including the parity bit when PCE is set, so seven data bits
  exist only with parity and nine only without; STOP has four codes,
  1, 0.5, 2 and 1.5 bits, and the receiver takes all four (measured
  both ways: the transmitter's low run and stop gap on a timer
  capture, the receiver fed each format from a bit-banged line).
- **A read of STATR arms the receive clear; the next read of DATAR
  performs it on every flag standing at that read** - measured with
  frames banged into USART2's receive pad and channel 7 reading DATAR,
  the CPU never: a break's FE raised after a status read is gone once
  the channel has read the break's own frame, one raised with no status
  read since the last DATAR read stands (FE and IDLE both read 1), and
  clearing IDLE that way forgets the idle the clearing frame armed (one
  frame after an idle that was read raises no IDLE; two frames do). The
  CH32V203's USART answers the same; the STM32F4's, under the same words
  in its manual, clears only what the status read saw. With RXNEIE armed
  beside DMAR the vector is entered once a frame, RXNE already cleared by
  the channel and CNTR moved (measured, eight frames, eight entries).
- **The bit is the divisor.** BRR counts peripheral clocks per
  sixteenth of a bit, so a start bit lasts exactly BRR cycles:
  measured to the cycle at eight rates from 2400 (20000 cycles) to
  3 Mbaud (16), the fractional divisor included (76800 = 39 and 1/16,
  625 cycles). Below 16 the generator has nothing to divide by and
  `configure()` refuses.
- **TE sends an idle frame first** (14.2): a byte written right after
  the enable waits a whole frame in the data register before TXE
  returns. Measured: 1145 us at 9600 for the first byte, 52 us once
  the idle frame is out.
- **Half duplex is a bus, not a loop.** With HDSEL the receiver listens
  on the TX pad through the alternate-function mux - a frame driven
  onto that wire from another pad arrives byte-exact with the pad in
  AF open drain and a pull-up on the line, and is not heard with the
  pad as a plain input - but the instance's own frames never reach
  its receiver: measured six ways (push-pull or open drain, the RX pad
  released, floating, pulled or handed to the function). The
  single-wire loop-back the F1 offers and the STM32G0 stratum uses as
  its suite's instrument is not on this silicon.
- **The receiver samples three times near the middle of the bit**, a
  sixteenth of a bit apart, and the three move together from frame to
  frame by a sixteenth: the start edge is found on a tick of the 16x
  clock, which runs free of the line. Measured by walking glitches of
  chosen widths along bit 2 of a banged frame at 2400 baud, a few
  thousand frames on the HSI's PLL and on the crystal alike: the first
  sample between 46 and 56 128ths of the bit (the spread a sixteenth
  plus the banger's own edges, a spin of the cycle count late), the
  others 8 and 16 128ths after it. A glitch over one sample raises NE
  and the majority keeps the bit, over two it flips the bit and raises
  NE, over all three it flips it in silence - so how many a glitch
  covers is a matter of chance unless it is all three or none: twelve
  128ths from the 53rd raised NE in every frame, the bit flipped in 44 to
  99 per cent of a run of 300 as the phase fell; the 40th to the 84th
  flipped it with no NE in every frame. A glitch exactly two sixteenths wide covers two samples at any
  phase in principle, but the edges' few tens of cycles of play against
  the 1250 of a sixteenth left one sample or three in a few frames in a
  hundred. A frame 3 per cent off the rate is taken clean, 6 per cent
  off raises FE or NE (14.3's floor of 3 per cent holds).
- **The break** SBK sends is ten bits of low, thirteen in LIN mode
  (measured on the capture: 50000 and 65000 cycles at 9600, judged to
  two cycles: both edges come from the generator on HCLK, which the
  capture counts too); the
  detector raises LBD, and its interrupt once, on ten low bits under
  LBDL 0 and eleven under LBDL 1 - one bit short of each is a frame.
- **Mute mode**: with RWU set, frames back to back are not received;
  under WAKE 0 an idle line clears RWU and the next frame is; under
  WAKE 1 a nine-bit frame whose MSB is set and whose low four bits are
  ADD wakes the receiver, which then takes that frame and what
  follows, and sleeps through another node's. 14.8.4's two notes are
  real: a byte must have been received before an idle-line wake
  works, and RWU cannot be set under an address mark while RXNE
  stands (`mute()` refuses).
- **IrDA**: the encoder's pulse is 3/16 of a bit in normal mode (938
  cycles at 9600: three of the generator's sixteenth-bit ticks, judged
  to two cycles) and 48 cycles in low-power mode with PSC 16 - three
  periods of the prescaled clock, as on the F1 lineage, printed and not
  judged since this RM gives that mode no width; the decoder takes a
  bit-banged RZI frame - a zero is a pulse against the idle level -
  with the line idling either way, and with a pulse of 3/16 or of half
  a bit; with the line idling low the break flag rises beside the
  byte, and a change of the idle level needs a frame time before the
  decoder is clean again.
- **The flow-control pair**: CTS high holds the next frame back (TC
  does not come) and low lets it out; RTS is low while the receiver
  can take a frame, high while a received byte waits unread, low
  again once it is read. The CTS flag rises on each edge of the CTS
  input under CTSE, rising and falling, and a written zero clears it;
  CTSIE enters the vector once a toggle (four of four).
- **The flags**: TXE returns within a bit of a write on an idle
  transmitter, TC a frame after the byte moved (18 to 20 us and 1059 to
  1062 us for a 1042 us frame at 9600 on the CH32V006F8U6, timed masked
  right after a tick); TC's clear is a pair, a STATR read then a DATAR write, or a
  zero written (14.8.1), so a DATAR write that no status read preceded
  leaves the TC of the frame before standing, and a wait for TC right
  after it returns at once with the new frame still on the wire
  (measured: a run timed behind such a wait queued behind the rest of
  that frame, 37 thousandths over its wire time at 2400); IDLE rises once after a frame followed by a frame's worth
  of high line; PE once for a bad parity byte, which is still
  delivered; TXE with TXEIE re-enters the vector until it is disarmed,
  which is what the transport's ISR does when its ring runs dry.
- **DMA**: USART1 transmits on channel 4 and receives on 5, USART2 on
  6 and 7 (table 8-2, the channel is the request - [dma.md](dma.md));
  an engine on any other channel is refused at compile time.
- **The reset values** are table 14-3's: STATR 0xC0, the rest zero.
- **The errors are read then cleared**: PE, FE, NE, ORE and IDLE by
  the STATR-then-DATAR read; RXNE, TC, LBD and CTS also by writing
  zero. The transport drops a byte that arrived with an error and
  counts it: from the host side, 64 frames with a parity bit sent into
  an 8N1 console came out as 30 bytes taken and 34 framing errors,
  none lost silently.

## The receive side's offer, and what the transport takes of it

| the chapter's offer | taken? | why |
|---|---|---|
| DATAR, one level: no FIFO | the interrupt receiver takes every byte at RXNE, one entry a byte | nothing deeper to batch |
| DMAR and a circular channel (8.2.1's CIRC, [dma.md](dma.md)) | the receive engine | the bulk path: the channel writes the whole receive storage lap after lap and is never re-armed, util/ring.hpp's `HardwareRing` reading it |
| IDLE and IDLEIE (14.8.1) | the engine's burst edge | one frame after the last stop bit; the channel's read finishes its clear, so the vector waits for the next frame with IDLEIE disarmed |
| RXNEIE beside DMAR | the engine's wait for a frame | the channel still takes the byte and the vector learns one came - the edge of a burst of one frame; ORE raises it too, which is how an overrun with nothing left to take is found and cleared |
| EIE (FE, NE, ORE under DMAR) and PEIE | counted by the engine's vector | an error is counted when it rises, disarmed until the channel's next read clears it |
| the half and full marks of the channel's lap | the engine's edge with no silence, and the laps counted from them (both at one entry: a lap more than they prove, util/ring.hpp's half-and-full rule) | a stream that never pauses is told twice a lap; half a lap's wire time is the longest hold-off of the vector the ring rides without a skip, and the ring is sized for it |
| a receiver time-out | none on this block | |
| the LIN break flag | not taken | the transport carries no LIN; a break is the 0x00 frame with FE it is |
| TC written 0 (14.8.1) | at every transmit block's start | the channel's writes of DATAR run no part of TC's software clear |
| HDSEL | not a loop here | the receiver does not hear its own frames (above): no loop-back on this family, so the suites bang the receive pad |

## Types and verbs

[brio/ch32v00x/usart.hpp](../../brio/ch32v00x/usart.hpp), two strata:

- The vocabulary: `UartBits` (seven, eight, nine DATA bits),
  `UartParity`, `UartStop` (the four codes), `UartFormat` and
  `uart_format_valid()`, `usart_ctlr1_format()`/`usart_ctlr2_stop()`
  (the register fields of a format), `uart_data_mask()`, `MuteWake` +
  `MuteConfig` (+ `mute_valid()`), `LinConfig`, `IrdaConfig` (+
  `irda_valid()`), `usart_divisor(pclk, baud)` and
  `usart_divisor_valid()`; the instance facts `usart_base_for()`,
  `usart_pads_for()`/`usart_column_for()` (TX, RX, CTS, RTS under a
  remap code), `usart_clock_for()`, `usart_irq_for()`,
  `usart_dma_tx_channel()`/`usart_dma_rx_channel()`,
  `usart_remap_valid()`.
- `Usart<n>` is the resource: `bus_clock()`, `reset()`, `remap()`,
  `enable()`/`enabled()`, `transmitter()`, `receiver()`,
  `configure(UartFormat, brr)` (refusing an invalid format or a
  divisor below 16), `stop_bits()` (refusing more than one under
  IrDA), `set_brr()`/`brr()`/`actual_baud()`, `mute_mode()`/`mute()`/
  `unmute()`/`muted()`, `lin()`/`lin_off()`/`lin_enabled()`,
  `send_break()`/`break_pending()`, `half_duplex()` both ways,
  `irda()`/`irda_off()`/`irda_enabled()`/`prescaler()`,
  `flow_control(rts, cts)` + `rts_enabled()`/`cts_enabled()`,
  `dma_transmit()`/`dma_receive()`, the interrupt enables
  (`interrupts(mask)`, `rxne_interrupt()`, `txe_interrupt()`,
  `break_interrupt()`, `cts_interrupt()`, `error_interrupt()`),
  `status()`/`flag()`/`clear_flags()` (the write-zero flags alone)/
  `clear_by_read()`, `tx_empty()`/`tx_complete()`/`rx_ready()`,
  `write_data()`/`write_word()`/`read_data()`/`read_word()`,
  `data_address()`; the constants `irq`, `dma_tx_channel`,
  `dma_rx_channel`, `has_synchronous`, `has_smartcard`; and
  `synchronous(UsartSyncConfig)` / `synchronous_off()` /
  `synchronous_enabled()` - CLKEN with CPOL, CPHA and LBCL, refused
  where the part has not the bits, while another mode is on, or while
  TE or RE is set; the CK pad is the caller's to hand over
  (`afio_usart1_pads(code).ck`). The modes refuse each other's
  company as 14.4 and 14.5 say.
- `Uart<n, P, rx_size, tx_size, TxEngine, RxEngine, remap, opts, Placement>` is
  the transport task, on the resource: `init(clock, baud)`, `isr()`
  (the edge), `write_byte()`/`write_bulk()` (a run: as many as fit,
  its first byte pushed and TXEIE armed before the rest is copied and
  armed again behind it, or with an engine the run queued whole and
  the engine nudged once), `read_byte()`/`read_span()`/
  `consume()` (the receive run in place; with a receive engine
  `consume()` answers whether the run was intact), `rx_pending()`,
  `tx_idle()` (THE WIRE IS IDLE: the ring empty, no block in flight and
  TC set, TC cleared as every transmit block starts), `rx_skips()` (the
  gaps in the stream the receive ring hands out, never cleared -
  util/line_reader.hpp's epoch: without an engine the SkipRing's skips,
  one at the consumer's look after `isr()` dropped a flagged byte or a
  full ring refused one; with one the view's skips plus an overrun and a
  restart after a transfer error), the counters (`rx_overruns()` - a byte a full
  ring refused, or with an engine a lap or a held run the ring skipped -,
  `frame_errors()`, `parity_errors()`, `noise_errors()`, `hw_overruns()`,
  `clear_errors()`), `commit()`, `set_baud(hz, baud)` (the link moved
  with the clock standing still, never waiting: `busy` while a byte is
  on its way out, `unreachable`, `closed`, nothing written but on `done`),
  `tx_tail_frames` (2: DATAR and the shift register behind the transmit
  edge), `can_baud(pclk, baud)`,
  `min_hz_for(baud)`, `release()` (the vector off, the channels stopped,
  CTLR1 cleared, the gate closed, the pads released, no reset: `init()`
  starts from the block's reset line, the one act that withdraws a DMA
  request the block holds (measured, below; [dma.md](dma.md), "A released
  requester"), before it writes a register or arms a channel), the engine
  verbs `dma_isr()` (the ISR body of both channels, the controller's one
  flag register read once; its true is the receive edge, as `isr()`'s),
  `harvest()` (the same edge asked from the consumer's side, and a
  stopped ring started again; it reads neither STATR nor DATAR),
  `dma_faults()`, and `actual_baud()`/`divisor_for()`. `Placement`,
  after `opts`, is where `dma_isr()`'s body runs from - the flags' read,
  the channels' service and the transmit engine's block restart:
  util/placement.hpp's `InFlash` (the default, flattened into the
  channel's vector) or `InRam` (one instance in SRAM, a call from the
  vector), refused on a port without a transmit engine; `isr()` takes no
  placement (Bench findings). `init()` puts the
  block through its reset line first. `write_bulk()` copies a run of 20
  bytes or more with the runtime's memcpy whatever the alignment of its
  two ends, a shorter one with its byte loop: on the CH32V006 at 48 MHz
  the loop is 15 or 18 cycles a byte by where it lies behind the flash's
  two wait states (309 or 363 for 20 bytes, measured in two images),
  `memcpy` 159 to 167 with the two ends aligned alike and 309 to 317
  with the destination a byte past a word, and taken over the four
  offsets the ring's head may have, `memcpy` is ahead from 20 bytes in
  both images and from 16 in one of them.
- `tx_room()` is the bytes `write_bulk()` would take now, the transmit
  ring's free count (util/stream.hpp's `RoomSink`,
  [design/serial.md](../design/serial.md)): it grows a byte at a time as
  the TXE entry hands DATAR the ring's bytes, and a block at a time under
  a transmit engine, whose block holds its run in the ring until its
  completion. `tx_drained()` is the transmit edge (`EdgeSink`), true once
  each time the ring ran dry: raised by `isr()` on the TXE entry that
  finds the ring empty and disarms, the last byte then in the shift
  register, or by `dma_isr()` on the transmit completion that leaves the
  ring empty, and read by the program's glue right after that body, in
  the same vector (the instance's, or the transmit channel's).
- THE RECEIVE ENGINE'S EDGE IS THE USART'S VECTOR'S, and the CPU never
  reads DATAR while the channel owns it: `isr()` runs two states over
  the clear measured above. WAITING FOR THE END (IDLEIE, PEIE, EIE): an
  idle line or an error is counted, its clear armed by that status read,
  the edge reported; then WAITING FOR A FRAME (RXNEIE alone), whose
  entry reads NO STATR (it would arm the clear the next frame's own read
  performs) but CNTR: a moved count turns the vector back and reports
  the edge again - the only edge a burst of one frame gets. A port with
  no transmit engine serves its interrupt transmitter from the same
  vector, so that entry asks CTLR1 whether TXEIE stands and reads STATR
  for TXE only then - the interrupt transmitter's entry is one of the
  status reads that arm the clear (measured, below). A frame the
  channel NEVER takes (a channel a transfer error stopped, or one a held
  request froze) would leave RXNE re-entering the vector for ever: the
  entries that find the count unmoved - with no transmit engine, those
  with TXEIE down - are counted, and the 255th gives the channel up
  (`dma_faults()` counted, RXNEIE down, the edge reported) for the
  consumer's next look to stop and bind again from the storage's first
  element, as after a transfer error. AN OVERRUN WITH NOTHING TO TAKE
  re-enters that wait the same way: a channel starved past a frame time
  leaves ORE up and, once let go, takes the frame DATAR held, so with no
  frame after it RXNE is down and RXNEIE - which ORE raises on its own
  (14.8.4) - re-enters with nothing for the channel to move, until the
  bound gives a live channel up and the restart's EIE re-enters on the
  same ORE. So the wait's second entry with the count unmoved reads
  STATR once and, finding ORE without RXNE, reads DATAR - the clear of
  14.8.1 - and turns back to the wait for the end; with the count
  unmoved no DATAR read has come since the status read that began the
  wait, so the clear it armed is armed still and the two reads count
  nothing twice and lose no count, the overrun counted once (measured,
  below). A frame landing between the two loads loses its error flags
  to the clear, as the frame after any counted error does, but not its
  byte: the request it raised outlives the CPU's read and the channel
  still stores it (measured, below - the CH32V203's and the CH32V303's
  answer too, [../ch32vx03/usart.md](../ch32vx03/usart.md)). The
  channel's half and full marks report it from
  `dma_isr()`. Two
  interrupts a burst, none a byte. WHAT THE CHANNEL'S READ BOUNDS is the
  counts, never the bytes: the frame after one whose error was counted
  loses its own (a run of errored frames counts every other one), so
  does a burst's first frame after an idle the vector saw, and a status
  read anywhere else - `tx_idle()`, the interrupt transmitter's entry -
  arms the clear for the next frame's error. `UartOptions`, the trailing
  parameter: `format` (seven data bits with parity or eight, with or
  without - nine is refused, the rings carry bytes), `half_duplex`
  (the TX pad as AF open drain, the RX pad untouched), `rts` and `cts`
  (the column's pads), and `rx_priority` - the receive engine's level,
  very_high by default ([../design/dma.md](../design/dma.md): DATAR holds
  one frame, and a copy that outranks the ring overruns it), refused on a
  port with no receive engine; the transmit engine arms at high.

## How to use it

The console, as every app has it:

```cpp
using Serial = brio::Uart<1, P>;                 // USART1, PD5/PD6, 8N1
constexpr Serial serial;
Serial::init(clock, 115200);
BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }
```

A second port with a frame and the flow-control pair, on a column:

```cpp
constexpr brio::UartOptions link_opts{
    .format = {.parity = brio::UartParity::even}, .rts = true, .cts = true};
using Link = brio::Uart<2, P, 64, 64, brio::NoDmaEngine, brio::NoDmaEngine, 3, link_opts>;
Link::init(clock, 9600);                          // TX PD2, RX PD3, CTS PA0, RTS PA1
```

A stream received without the CPU, its edge from two vectors:

```cpp
using Link = brio::Uart<2, P, 256, 256, brio::DmaTxEngine<6>, brio::DmaRxEngine<7>, 3>;
BRIO_CH32_VECTOR(usart2_handler) {
    if (Link::isr()) { brio::post<LinkLines>(brio::RxActivity{}); }        // idle line, first frame
}
BRIO_CH32_VECTOR(dma1_channel7_handler) {
    if (Link::dma_isr()) { brio::post<LinkLines>(brio::RxActivity{}); }    // the lap's marks
}
BRIO_CH32_VECTOR(dma1_channel6_handler) { (void)Link::dma_isr(); }
```

The same port with its block restart in SRAM - and, for an
interrupt-driven port, its vector placed by the program instead
([platform.md](platform.md), "A handler in SRAM"):

```cpp
using Fast = brio::Uart<2, P, 256, 256, brio::DmaTxEngine<6>, brio::DmaRxEngine<7>, 3, brio::UartOptions{},
                        brio::InRam>;
using Irq = brio::Uart<2, P, 64, 512, brio::NoDmaEngine, brio::NoDmaEngine, 3>;
extern "C" [[gnu::section(".fast_text")]] void usart2_handler();
BRIO_CH32_VECTOR(usart2_handler) { (void)Irq::isr(); }
```

A one-wire bus (a pull-up on the wire; what this node sends, it does
not hear back):

```cpp
constexpr brio::UartOptions bus_opts{.half_duplex = true};
using Bus = brio::Uart<2, P, 64, 64, brio::NoDmaEngine, brio::NoDmaEngine, 3, bus_opts>;
```

The chapter beyond the transport, on the resource - a LIN break and a
muted receiver waiting for its address:

```cpp
using U = brio::Usart<2>;
U::lin({.break_11bit = true, .break_interrupt = true});
U::send_break();                                  // thirteen bits of low, then the flag on the next one seen

U::mute_mode({.wake = brio::MuteWake::address_mark, .address = 5});
U::mute();                                        // asleep until a 9-bit frame carries 0x105
```

## Bench findings

The reference suite is `test_ch32_serial` (72 verdicts in `z` with the
jumper PD2 to PD4 fitted, which lends TIM2's channel 1 as the ruler to
six of its letters (b, c, e, g, r, t) - 58 without it, those letters
then reporting the checks they could not run as skipped and claiming
nothing -, one host-assisted letter outside `z` driven by `brio
stress`) on the CH32V006K8U6 at 48 MHz, with USART2 on column 3 as the
instrument and the console untouched on USART1; and its TWO-BOARD KEY
`w` (letters 1 to 8, 59 verdicts) on column 4 against the CH32X035's
`usart_peer`. The whole suite does not fit the CH32V006K8's 40 KB, so on
that part it is three images (the build's group axis): `-1` and `-2`
the single-board letters on the HSI's PLL, `-3` the two-board key on
the module's 24 MHz crystal doubled - the reference it calibrates the
far chip by. Every fact above with
a number is its measurement; the shape of the instrument is the
suite's header comment - the RX pad as a bit-banged transmitter paced
on the STK, the capture on the jumper as the ruler, no loop-back. On
the CH32V003F4P6 the suite is one group image of its synchronous-mode
letter alone (6 verdicts): with one USART, the console's, there is no
instrument for the rest, and every letter naming USART2 is compiled
out there.

- **THE RATE ASKED, which a start bit cannot tell** (the capture of
  a start bit is BRR to the cycle - the divisor measuring itself, which
  a divisor computed wrong would pass): letters b, c, i and t time a
  run of frames from the first store to TC on the ticker's cycle count
  against its wire time at the rate ASKED, HCLK over the baud named,
  in thousandths. The ruler and the generator share HCLK, so the window
  is arithmetic, written beside the suite's verdicts: never under the
  divisor's own time (BRR x baud / HCLK) less the two truncations; and,
  for the suite's own loop polling one frame ahead, no more than the
  divisor's time plus the first frame's bit, two poll turns and the
  ticks that starve the line where a frame is shorter than a tick's
  entry and a turn (3 Mbaud's 160 cycles) - 1003 thousandths at 9600,
  1006 at 2400, 1008 at 3 Mbaud. A transport's run starts from the
  transport's own path, and the engine's from a restart at each lap,
  costs nothing written bounds: those runs are judged from below and
  printed above. Each run follows a drained console. The bare resource, polled one frame ahead
  of the shifter, at letter c's eight rates: 1003 thousandths at 2400
  (24 frames), 1000 at 9600, 76800, 115200 and 1.5 Mbaud, 999 at 460800
  and 921600 - the divisor's own 998 there, BRR 104 and 52 for 104.2
  and 52.1, the rounding's largest - and 1003 at 3 Mbaud (1024 frames).
  At 2400 the run is 240 bits, and the first frame's wait for the
  generator's next bit - half a bit at 9600 on letter j's lone frame -
  is most of the three. Every format of letter b, 96 frames at 9600,
  in 1000: 9.5 to 12 bits a frame, the half and the one-and-a-half
  stop and the parity bit inside the word as 14.8.4 spells it. The
  single-wire transport at 9600 in 1000. The transmit engine on
  channel 6: 256 frames at 9600 in 1000, 1024 frames - four laps of
  its ring, the next block started from the channel's vector - in
  1001 at 115200 and 1004 to 1005 at 3 Mbaud. The interrupt transmitter in
  1001 at 115200 and, moved live by `set_baud()`, in 1000 at 9600.
  The console's own USART1 through its transmit engine, on the
  CH32V006K8U6 and the CH32V003F4P6 alike: 272 frames at 115200 in
  1001 (by a program of its own, no suite's letter; BRR 417 for 416.7 is
  0.8 thousandths slow), where the host reading the console would take a divisor a few
  per cent off without a sign. On the CH32V003F4P6 those two engines
  carry the whole of that suite (34 verdicts), every command typed
  arriving through the receive engine's ring.
- **Errors under the receive engine** (letter q, banged frames at
  9600): 64 data bytes with 7 banged breaks between them in a continuous
  stream - all 64 delivered intact and in order, the 7 breaks stored as
  the 0x00 frames they are, FE counted 7: no byte taken by a clear. Two
  breaks back to back count 1, three count 2. The interrupt receiver
  drops each break's frame and counts it (24 of 24, FE 6 for 6). A
  banged break wants its own stop bit before the next start bit: without
  one the receiver missed the next start and framed the rest wrong.
- **`tx_idle()` is the wire's** (letter r, TIM2 capturing the jumper):
  its first true lands 450 to 551 counts after the last stop bit starts
  at 115200 (a bit is 416) and 202 to 310 at 250000 (a bit is 192), on
  the interrupt transmitter and the transmit engine - TC at the stop
  bit's end, the rest the poll's turn on a 48 MHz core with a tick
  landing in it. The letter judges a reading no tick landed in (a ticked
  one is printed and run again, four tries a transport): at least a bit,
  and at most two, a quiet turn being under a bit at both rates. At 1
  Mbaud a bit is 48 cycles, under one turn of the poll, and the letter
  does not judge there.
- **The burst edge from the vector** (letter s, nothing polled): every
  burst of one frame told; a burst of 16 told 52485 to 52749 cycles
  after its last stop bit (1.0 frame at 9600, ten runs on the
  CH32V006F8U6; printed, since this RM gives IDLE no length) with two
  USART interrupts and none a byte; four laps of the 256-byte ring with no silence read whole on the
  lap's marks.
- **An overrun at a burst's tail** (letter u, banged at 115200): a fill
  on channel 1 at the ring's own level, which wins the tie against
  channel 7 (8.2.1), starving the ring under a burst's last three frames,
  the vector held off until the channel had taken the frame DATAR held -
  ORE up, RXNE down, no frame after it. The vector entered THREE times
  (printed: the order it meets the held flags in fixes the count, and
  nothing written fixes the order), no channel was given up, the overrun and the gap were each counted
  once, the four frames before it and the one DATAR held arrived in
  order, and the next burst of eight arrived whole. THE CONTROL, the
  same image with the clear disabled: 256 entries - the overrun's and the
  stall bound's 255 - the live channel given up as a DMA fault, the
  frames before it thrown away by the restart, and the next burst lost
  to the second storm the restart's own entry began.
- **USART2 HOLDS ITS RELEASED REQUESTS** (letter m, ten runs): the
  transmit request (TXE under DMAT) on channel 6 and the receive request
  (a banged frame's RXNE under DMAR) on channel 7, each raised with no
  channel enabled, then let go one way and the channel's next block - a
  request-paced block of four - counted: the request bit cleared 1 stray
  item, UE, TE and RE cleared 1, the gate closed 1, the reset line and
  then the gate 0, and the control with no request ever raised 0. Only the
  reset line withdraws the request, which is why `init()` starts from it,
  and letter l measures that on the port itself ([dma.md](dma.md), "A
  released requester").
- **The same port released with a request standing, then initialized**
  (letter l, ten runs, three stagings each): the ring empty before any frame,
  the next burst of eight whole; with the reset left out the channel moves one
  item with nothing banged ([dma.md](dma.md), "A released requester").
- **The receive ring over a DEAD channel** (letter m): TIM2's channel 2
  compare request held on channel 7 before the ring is armed there - the
  arming takes its one stray item, and the channel then moves nothing. A
  frame banged into the pad: THE STALL BOUND holds - the idle line's
  entry, then 255 entries of the wait for a frame with the count unmoved,
  the 255th giving the channel up (a DMA fault): 256 entries, and the
  thread runs on. The consumer's look binds the ring again over the same
  dead channel, which takes no second stray, and the vector gives it up
  again after another 256. TIM2's reset line frees the channel, which -
  still enabled from that look - takes the frame DATAR held into the lap
  the next look throws away, counted as a skip; a burst of eight after it
  arrives whole and in order.
- **A frame's request outlives the CPU's read of DATAR** (letter n, ten
  runs): channel 7 one-shot from DATAR, starved by a fill on channel 1 at
  the same very_high (the tie the lower number wins), one frame banged in
  at 115200 and STATR (RXNE up) and DATAR (the byte) read by the CPU while
  the fill still ran - the channel, once the fill ended, still moved one
  item and stored that same byte; the control, with no CPU read, moved
  one. So the overrun probe's reads (above) cost a frame landing between
  them its error flags and never its byte.
- **The flow-control options as a port** (letter o, ten runs): the
  transport with `rts` and `cts` on column 3, its own `init()` setting
  RTSE and CTSE and the pads: 64 frames at 115200 in 1002 to 1003
  thousandths of their wire time with CTS low; with CTS high four queued
  bytes held 2 ms - six frame times - and let out once it fell; RTS low
  idle, HIGH while a banged frame waited with the vector held off, low
  once the vector took it, the byte delivered.
- **The rate verbs** (letter t): `can_baud()` yes at 3 Mbaud and no at
  3.2 from 48 MHz, yes at 733 baud and no at 732; `set_baud(9600)` on a
  live port gives a start bit of exactly 5000 cycles where 115200 gave
  417, a rate of 4 Mbaud is refused with the divisor left alone, and
  `release()` leaves CTLR1 at zero.
- **The cost** (`bench_ch32` letter u: USART2's transmit, the console's
  receive fed by `brio stress`): the interrupt receiver is one entry a
  byte, 247 cycles each between the stamps; the receive engine takes one
  interrupt a burst of 16 (the idle line, 295 cycles) where the BEFORE
  took none and the line reader's poll a tick, and its edge comes 4630 cycles
  after the last byte landed at 115200 and 1315 at 460800 (1.1 and 1.2
  frames, the byte landing about half a stop bit before the line's end)
  where the poll's came anywhere in its millisecond. Transmit through
  the engine is wire-bound at 115200, 1 and 3 Mbaud (x 1.00 for 4096
  bytes); the interrupt transmitter is wire-bound at 115200, 1.08 at
  1 Mbaud and 1.40 at 3 Mbaud, its entry of about 133 cycles a byte
  longer than the 160-cycle frame leaves room for beside the tick.
- **Where the hot paths run from** (`bench_ch32` letter u, each port's
  vector metered alone, the stamps' 46 cycles inside): the transmit
  engine's block boundary - the channel's vector, the flags' read, the
  ring's consume, the next run read and launched, flattened into it -
  takes 238 to 248 cycles from the flash, with the image's layout (290
  with the run's start a call out of the vector), and 196 to 197 as
  `dma_isr()`'s whole body in SRAM behind
  the same vector, 268 bytes of SRAM (207 to 210 and 212 bytes with the
  restart alone placed, the flags' read and service left in the flash);
  with the vector itself placed by the program, 141. THE RESTART'S WINDOW
  (`uart.tx.restart`: one restart alone - 100 frames, then 100 queued
  behind them - timed against 200 sent as one block, nine times, the
  thread spinning or asleep): at 3 Mbaud the median gap is within a bit
  of none from either placement, before and after the whole body moved,
  so the restart reaches its window; its margin, read by cycles spent in
  the vector ahead of the body: 40 open a median gap of 52 to 78 cycles
  from the flash and of 0 to 25 from SRAM, 80 one of 105 to 128 and of 63
  to 69 (with the restart alone in SRAM, the flags' read and service in
  the flash, 8 to 38 and 78 to 85) - the bench's own stamp and the
  probe's test inside every figure. The 4096-byte
  line through the bench's producer exceeds its wire by some 2100 cycles
  from the flash and 1200 to 1450 from SRAM at 3 Mbaud, but by some 4700
  at 1 Mbaud, where the window is three times longer: that excess is not
  the restart's. At the thousandths of letter i (1024 frames, four laps
  of a 256-byte ring) the engine reads 1004 from the flash. The interrupt
  transmitter's `isr()` is 135 to 136 cycles an entry inline in a vector
  in the flash and 76 in a vector the program placed, which takes it
  from 1.07 times the wire at 1 Mbaud and 1.42 at 3 Mbaud to 1.00 and
  1.08; the same body as an instance in SRAM behind a vector in the
  flash took 145 - the call and the return into the flash cost it more
  than SRAM saves - so `isr()` takes no placement, and `InRam` is
  refused on a port without a transmit engine
  ([platform.md](platform.md), "A handler in SRAM").
- **Measured once while the round was written** (`bench_ch32`, before
  the transport's `init()` put the block through its reset line): a
  receive engine's session started after the plain console's on the
  same USART1 lost the first frame of the next burst, the channel
  counting 255 transfers of a 256-byte burst with no flag raised; with
  the reset at `init()` every later session took every frame.
- **The synchronous mode, with no wire** (CH32V003): the console's
  own USART1 with CLKEN, its CK pad PD4 read by TIM2's channel 1 off
  the same pad - sixteen bytes printed give 224 transitions (seven
  pulses a byte) without LBCL and 256 with it, CK idling low under
  CPOL clear and high under CPOL set, CPHA landing with the count
  unchanged, and no transition once the mode is off; the verb refuses
  with the transmitter live. On the CH32V006 the same letter proves
  the refusal and CTLR2 untouched.

- **Column 4 on a wire to a second chip** (TX PB0, RX PB1, the desk's
  link to a CH32X035, this part running `usart_peer` on its 24 MHz
  crystal doubled, the far chip's `test_x035_usart` the judge: 83
  verdicts in its two-board set): every 8N1 rate from 115200 to 3
  Mbaud echoed byte for byte, every format - 7 and 8 bits with either
  parity, 9 bits, two, half and one-and-a-half stop bits - echoed, 4000
  gapless frames counted and timed at 1 Mbaud, an address mark, IrDA's
  SIR frames between two WCH codecs, breaks of 9 to 20 bits, a
  stand-off acked and kept (deaf to a ping inside it, answering again
  304 ms after the ack of a 300 ms one). The polled receive loop
  serving it is 34 instructions a character with the echo in the
  release listing, no call, four accesses to the instance (STATR,
  DATAR, STATR for TXE, the DATAR store), DATAR read six instructions
  after the status load and the first and the last frame's stamps -
  the only calls of a run - after it, so no frame can complete between
  the two reads of the clear sequence while a stamp is taken; under the
  160-cycle frame at 3 Mbaud, where the echo held.
- **Column 4 as the DUT, against a second chip** (the two-board key `w`,
  59 verdicts, the far chip a CH32X035 on its RC oscillator running
  `usart_peer`): the peer calibrated by this crystal first - its HSI found
  at -2718 to -3154 ppm at its trim's centre over two sessions, moved one
  step and ADOPTED, every run after that reading this crystal within 250
  ppm of the rate it kept - then every 8N1 rate from 9600 to 3 Mbaud
  echoed byte for byte and a gapless run at each timed by the far
  receiver, against a 1 Mbaud run back to back: within 200 ppm of HCLK
  over BRR at every rate (BRR 417 at 115200 read -945 to -997 ppm
  against the divisor's -799, BRR 52 at 921600 +1533 to +1698 against
  +1602) - the residuals and these spans printed, not judged, since no
  data sheet bounds the RCs' wander between two runs; nine formats
  echoed, the half and the one-and-a-half stop timed as frames of 19
  and 21 half bits (within 320 ppm, judged within half a half bit); odd parity into even raising PE six times in six; 0x00
  frames from the calibrated peer's edge engine clean from -4 to +5 per
  cent off - 14.3's 3 per cent and then some - breaking from -5 per cent
  as FE, and on the fast side flagged NE at +6 per cent and received
  wrong (0x80) at +8, never FE: a fast sender's stop bit lands in the idle
  after it; low pulses on the idle line: 6 to 1250
  ticks of 24 MHz no start bit, 1875 one with NE, a whole bit one with
  FE; ORE on a run read late, DATAR keeping the first frame; LIN's break
  detection at both lengths from the far engine; one stretched bit cell
  breaking the frame from +50 per cent whether the far engine stretches
  it or this end's pull-banger on the same wire does; the receive engine
  on channel 7 under the far chip's blast - 100000, 200000 and 300000
  frames at 1, 2 and 3 Mbaud, about a second each, every byte in
  sequence, no overrun, no fault; both mute wakes; IrDA's SIR frames
  between two WCH codecs.
- **A RUN OF ERRORED FRAMES under the ring, from the far chip** (key
  letter 6, ten runs): eight frames of 0x35 from the far engine at
  115200, each with its last data cell stretched a whole bit over the
  stop bit's sample - a framing error carrying its byte - four bit times
  apart, into `LinkRing` (the receive engine on channel 7, no transmit
  engine): all eight stored, FE counted FOUR, the every-other-one of the
  header's rule, eight USART entries. A STATUS READ ON THE WAIT COSTS
  THE COUNT WHOLE: the same ring reading STATR after the wait for a
  frame - for the interrupt transmitter's TXE, with TXEIE down - counted
  FE 1 of 8 (three of three runs, measured with that read in place),
  which is why the wait asks CTLR1 for TXEIE and reads STATR only when
  the interrupt transmitter is live.
- **A ONE-WIRE BUS WITH A SECOND NODE** (letter 7): HDSEL on PB0, the pad
  an alternate-function open drain with its transmitter off, hears the
  four 0x5A frames the far chip drives onto that wire from its own RX
  pad, at 9600 and at 115200; and the wire is a real wired AND - this
  end's 0xF0 sent with the far chip pulling 0x3C into it as an emulated
  open drain, the far receiver reads 0x30 off the wire.
- **The crystal's pads are column 3's RTS**: on the CH32V006K8U6 module
  the 24 MHz crystal sits on PA1 and PA2, and PA1 is USART2's RTS on
  column 3. Letter h drove it with the crystal running HCLK: the
  oscillator stopped, the core froze mid-print and the debug port
  answered "failed to connect" until the supply was cycled. The
  single-board image runs on the HSI's PLL and letter h refuses to run
  on the crystal; a program that wants the crystal gives up column 3's
  flow control.
- **A TX pad the block drives while it is reset or just enabled shows
  the far receiver a LOW PULSE** (measured across that wire): with the
  pad left on the function through the instance's reset and
  reconfiguration, a framing-error frame followed every action; parked
  as a GPIO output high across the reset it was gone, and a 0xE0 frame
  at 1 Mbaud - some five microseconds low - remained, the pad handed back
  the moment TE rose; handed back two bit times and 20 us later, none.
  A program that reconfigures a live port on a wire parks the pad
  first.

## Not covered yet

Driver gaps, each with its reason:

- The smartcard (SCEN, NACK, the guard time): the CH32V003 has the
  bits and the CH32V006 has not; declined - no card and no reader on
  the desk, and the verbs are born with a card.
- The synchronous mode's receiver: it samples on the output clock
  (measured, above), but what it decodes wants a synchronous peer
  answering on RX; and the mode on a column other than the console's,
  whose CK pad would need a wire to a counter.
- USART2 on columns 1, 2, 5 and 6 and USART1 on any but the console's:
  each column is a wire to a peer on its pads (column 3 is the suite's
  instrument, column 4 the desk's link).
- Exact error counts under the receive engine: bounded, not exact
  (above) - an exact count would need the CPU's read of DATAR, which the
  engine's rule forbids; declined.

Implemented but not bench-verified, each with what would measure it:

- **A seven-bit frame's byte without its parity bit.** With a parity bit
  the last bit of the word is that bit (14.2, the CH32V003's 12.2), so a
  7E1 or 7O1 frame's byte carries it as bit 7: the interrupt receiver
  hands on the format's data bits alone, and a port with a receive engine,
  whose channel moves the byte whole, refuses a seven-bit format at
  compile time. Key letter `0`'s last leg sends 7E1 frames whose parity
  bit is a one, polled raw (the word judged 0xDB) and into a 7E1
  transport (every byte judged as sent); its
  runs against the CH32X035 peer would measure it.
- **A parity error in full duplex.** The interrupt receiver judges a
  frame's parity by the PE of its one status read and writes DATAR after
  it; whether a write clears PE as a read does is not in the chapter
  (14.8.1 names the read). Key letter `0` sends the peer's odd-parity
  frames into an even receiver while this end transmits - the write held
  40 us after a status read that found no frame, which a clearing write
  would turn into some four frames in ten lost every run, and the
  transport itself - and its runs would measure it. (The same staging on
  the CH32V203C8T6 and the CH32V303CBT6 found PE standing on every frame:
  [the CH32V203/CH32V303 USART page](../ch32vx03/usart.md).)

- **The receive ring counted by its marks**: the transport arms the ring's
  half and full marks and counts both found at one entry as a lap more than
  they prove (`count_marks()`, util/ring.hpp's half-and-full rule), so a
  vector held past a lap reads as a skip and never as a stream with a hole -
  measured on the CH32V203C8T6 over the same transport design, where one
  flag standing for two wraps lost 512 bytes uncounted ([the CH32V203
  USART page](../ch32vx03/usart.md)). A letter of `test_ch32_serial` holding every
  interrupt a lap and a half from just before a wrap, every gap judged a
  counted skip by content, would measure it here.

- **A ring given up, released and initialized again with no look
  between**: `init()` clears the give-up's mark with the vector's state,
  so the consumer's first look after it does not restart the ring under
  the first burst. Measured on the CH32V203C8T6 over the same transport
  design (with the mark left standing the first burst of sixteen was
  thrown away and one skip counted; [the CH32V203 USART
  page](../ch32vx03/usart.md)); letter m's dead channel given up, TIM2's
  reset pulsed, then `release()`, `init()` and a burst banged with no read
  between, judged whole with no skip, would measure it here.
- **`tx_room()` and `tx_drained()` on this silicon**, on both parts: the
  same ring and the same dry branch are judged on the host over the
  simulated PL011 (test/test_pl011) and measured on the STM32F4's
  silicon ([the STM32F4 USART page](../stm32f4/usart.md), letter h); a
  letter that writes a run with interrupts masked, reads the room under
  the mask and the edge after the wire time would measure them here.
- The run verbs, `write_bulk()` and `read_span()`/`consume()`, on the
  CH32V003: compiled and counted; one run of the console on that part
  would measure them.
