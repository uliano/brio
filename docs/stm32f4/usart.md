# USART - the serial ports (STM32F4)

This document is for a programmer who needs a serial port on an STM32F4:
the console a program prints to, a line-oriented link, a byte transport
to another chip, or one of the protocol shapes the peripheral offers
(LIN, IrDA, smartcard, a synchronous master, mute mode). `Usart<n>` is
the instance, one function per register fact, for a program that drives
the block by hand. `Uart<n, pins, ...>` is the task over it (a task, in
brio, is a driver layer with state of its own, served from its
peripheral's interrupt, that an active object or `print` calls; an
active object is a component of a brio program with its own event
queue, served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)): a byte
transport with a transmit ring and a receive ring, both served from the
instance's interrupt, with the surface `util/line_reader.hpp` and
`print()` are written against (`util/stream.hpp`'s `ByteTransport`), so
both run here unchanged ([design/serial.md](../design/serial.md) is the
stack above it). Two optional DMA engines move the bytes without the
CPU ([dma.md](dma.md)).

The smallest use, the console on USART1's PA9/PA10 (the STM32F429I-DISC1
and the black pill), the opening of "How to use it" below:

```cpp
constexpr brio::UartPins console_pins{
    .tx = {'A', 9, brio::PinFunction::af7},    // USART1_TX (the datasheet's AF table)
    .rx = {'A', 10, brio::PinFunction::af7},   // USART1_RX
};
using Serial = brio::Uart<1, console_pins>;
constexpr Serial serial;

extern "C" void USART1_IRQHandler() {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}

Serial::init(clock, 115200);                       // false: the rate is unreachable
brio::print(serial, "hello", brio::crlf);
```

Line by line: `console_pins` names the two pads with the
alternate-function number the datasheet gives USART1 on them (AF7 for
USART1..3, AF8 for the rest), which nothing in the code can check;
`Serial` names the transport type (`1` the instance, the pads, and every
other template argument at its default: a 64-byte receive ring, a
256-byte transmit ring, no DMA engines, the default options); `serial`
is an empty tag object of that type, the argument `print` takes to pick
the port, since the type's functions are all static and it has no
object of its own; the `extern "C"` function is the interrupt handler,
as in C, under the vector's name in ST's startup code; `isr()` returns
true when a received byte made the receive ring non-empty (one true per
empty-to-non-empty transition, not one per byte; under a receive engine
the same edge is gated once per idle-to-busy transition of the consumer,
"Types and verbs" below), the edge on which the handler posts
`RxActivity` to `SerialLines`, which stands for the program's
`LineReader` active object, the one that assembles lines
(`util/line_reader.hpp`; how it is declared, and that the active object
receiving its lines comes before it in the `Tenuto` list, is
[design/serial.md](../design/serial.md)'s); `init()` takes the clock
task's tag (`constexpr SysClock clock;`, [clock.md](clock.md)) and the
baud rate, enables the instance's receive interrupt and its NVIC line,
and answers false when that rate cannot be produced from the instance's
bus clock, when the format asks for nine bits, or when the resource
refuses the frame; `brio::crlf` is the line ending. The excerpt is not a
program: `Serial::init()` runs in `main()` after `SysClock::init()` and
before `brio::enable_interrupts()`, and the `print` belongs to an active
object's handler or to `main()` once interrupts are on.

What decides correctness even there: `init()` after the clock task's
(`SysClock::init()`, [clock.md](clock.md)). The divisor is computed from the rate of the instance's own APB clock
(PCLK2 for USART1 and USART6, PCLK1 for the rest) as the clock type
claims it, not from the hardware, so a port initialized while the chip
still runs every bus at its 16 MHz reset rate, under a 180 MHz clock
type whose PCLK2 is 90 MHz, divides 16 MHz by the divisor meant for
90 MHz and speaks at 16/90 of the rate asked - about 20 kbaud for
115200 - until the clock task raises the bus (derived from the divisor
arithmetic; the platform page's bench notes record the same wrong baud
when the clock task failed, [platform.md](platform.md)); nothing
refuses it. Then the two pads' numbers; and the instance's interrupt
vector, bound to `isr()` by the program: every instance has a vector of
its own on this family, and a vector left unbound is the crt's weak
alias of `Default_Handler`, a silent spin, where the port's first
receive or transmit interrupt stops the program. Three more things to
know before the first `print`: `print` waits until the ring has taken
every byte, so a long message printed from an active object's handler
stalls every other active object for that long
([design/serial.md](../design/serial.md)), and a `print` that does not
fit the ring's room waits for ever where nothing drains the ring -
before `init()` and `enable_interrupts()`, or inside an interrupt
handler, which the transmit interrupt cannot interrupt
(`util/print.hpp`, "Delivery policy"); the transmit ring has one
producer, the main context (`main()` and every active object's handler
run there, one at a time, so together they are one producer), so
`write_byte`, `write_bulk` and `print` are called from active objects
and from `main`, never from an interrupt handler, and both write
functions copy, the caller's buffer being free when the call returns;
and the instances
are not alike (UART4, UART5, UART7 and UART8 have no synchronous mode,
smartcard, flow control or half stop bits, and which instances a part
has is a per-part fact, "What the silicon does" below).

The page is long because the chapter is. In order: the documents of
record; what the silicon does; the types and verbs, with the receive
engine's rules; how to use it; the bench findings, most of the page,
with the measurements against a far board and the rendezvous's bound;
the peer firmware a far board's suite drives; what is not covered.

## Documents of record

RM0090 Rev 22 ch. 30 (RM0390 Rev 6 ch. 25 and
RM0383 Rev 4 ch. 19 are its twins: one register description, three
manuals), the datasheets' alternate-function tables for the pads, and
the errata's USART items - ES0206 2.11.x, ES0298 2.13.x, ES0287 2.10.x:
"idle frame is not detected if the receiver clock speed is deviated",
"break frame is transmitted regardless of CTS", "guard time not
respected when data are sent on TXE events", "RTS is active while RE
or UE = 0", and their siblings. Two reach the transport: the first,
because the receive engine's burst edge is the line's IDLE (below) and
the erratum has no workaround, and the full-duplex parity item, the same
text in every F4 sheet under its own number - "the Parity Error (PE)
flag can be cleared by writing to the data register" (ES0182 2.11.2,
ES0206 2.11.2, ES0287 2.10.2, ES0298 2.13.2, ES0299 2.10.2, ES0321
2.13.2, ES0372 2.13.2; [vendor/README.md](vendor/README.md)) - because
the task counts parity errors while it may be transmitting. Both are
staged from a foreign sender on the STM32F446RE ("Against a far board":
the first seen on the desk's die in its own case, one idle frame from a
faster sender, and read entry for entry the same on the far STM32G0,
whose sheet lists no such item, the receive engine then telling the two
bursts as one; the second, ES0298 2.13.2 there, seen in the erratum's
order, and about one parity error in 10000 frames missed by SR.PE in
the workaround's order too - which is why a port that runs a parity
format carries `UartOptions::parity`, whose interrupt receiver judges
parity from the received word as well, below).
ES0298 2.13.3
(no PE for an address with a parity error that ends mute mode) is staged
too, and showed after a software mute alone. What each erratum does on
the die is printed by the suite, not judged: one board of the part is on
the desk, and an erratum that must reproduce is a behaviour of the die;
the stages' controls and the task's own order are the verdicts. The rest
shape nothing in it (no break, no smartcard and no flow control in the
transport), each of which the mode's future user meets. Driver:
`stm32f4/usart.hpp` (`Usart<n>` the resource, `Uart<n, pins, rx_size,
tx_size, TxEngine, RxEngine, opts>` the task, the vocabulary
`UartFormat`, `UartOptions`, `UartPins`, `MuteConfig`, `LinConfig`,
`IrdaConfig`, `SmartcardConfig`, `UsartSyncConfig`, `UsartFlag`, the
divisor arithmetic), over the reserve's instance facts
(`stm32f4/device_tables.hpp`, the table of what each part has, read
off the device header), with the engine parameters filled from
[dma.md](dma.md) (`stm32f4/dma_engine.hpp` the empty parameter's tag). The
family fixture is `test/family_stm32f4/usart.cpp` with the negatives
that refuse an absent instance, flow control on a UART, an engine off
the instance's cells of the request mapping, an engine on a part class
whose manual was not read, a receive ring longer than one lap of the
stream's count, a receive level on a port with no receive engine, the
parity option on a port with a receive engine, and one pad twice. Bench: the console apps
and the platform suite on the four boards, the engined console in
`test_stm32f4_dma`, the transport on USART6's single-wire loop in
`test_stm32f4_serial` (the Nucleo-F446RE; a letter of a suite is one
command key of its console and the group of verdicts it runs, `z` the
key that runs them all) - and, under its second all-key `t`, USART1
against an STM32G0B1RE running `usart_peer`
("Against a far board" below) - its cost in `bench_stm32f4` letter u.
The instrument for a far board's suite is this stratum's `usart_peer`
("The peer" below).

## What the silicon does

**The classic STM32 USART**: SR/DR/BRR/CR1/CR2/CR3/GTPR - the block the
CH32V00x stratum drives under WCH's names, and not the STM32G0's. The
flags are cleared by read sequences and not by a clear register (30.6.1):
PE, FE, NE, ORE and IDLE by reading SR then DR; TC by reading SR then
writing DR, or by writing 0; RXNE by reading DR; LBD and CTS by writing
0 to SR. The interrupt receiver's handler is written around those
sequences: it reads SR once, decides from that copy, and lets the DR read
do the clearing - which is also why an overrun without a byte still reads
DR.

**What a status read begins, the stream's read of DR finishes** - and
only for what that status read saw. Measured on the F446 with the
receive stream running and no read of DR by the CPU, the facts behind
`test_stm32f4_serial`'s letters d and f: a break's FE, seen by a read of SR, is gone
after the stream reads the next frame; a FE raised after a status read
survives the stream's read of its own frame; a FE seen by a status read
and raised again by the next frame is cleared by that frame's read - the
same bit; and an IDLE cleared this way also forgets the idle the clearing
frame armed, so a burst of one frame after it raises no IDLE (two frames
do). The RM's own ORE note says the same of a frame arriving between the
two reads (25.4.3). Every rule of the receive engine's vector below comes
from those four measurements.

**The receive side's offer, and what the transport takes of it:**

| the chapter's offer | taken? | why |
|---|---|---|
| RDR, one level (25.4.3): no FIFO | the interrupt receiver takes every byte at RXNE, one entry a byte | the block has nothing deeper to batch; at 5.625 Mbaud a byte is 320 cycles and the interrupt receiver keeps up with the console's and the tick's handlers beside it, an overrun counted when a longer one holds it off |
| the received parity bit, DR's most significant bit with PCE (25.6.2: bit 8 with M = 1, bit 7 with M = 0) | under `UartOptions::parity`, the interrupt receiver checks each word's parity itself, a mismatch counted and dropped as SR.PE is, once for either; not the receive engine, which runs no parity format | every F4 sheet's full-duplex parity item: PE can be cleared while the port transmits, and measured on the STM32F446RE it is, in the vector's own order, about one frame in 10000 with the word whole ("Against a far board", `5`); the option costs four instructions a frame with a format without parity and eleven with one, nothing on a port without it (the cost below); the stream moves DR a byte at a time, so an eight-bit frame's parity bit never reaches the engine's ring |
| DMAR and a circular stream (25.4.13, dma.md) | the receive engine | the bulk path: no entry a byte, no re-arm between laps |
| IDLE and IDLEIE: an idle frame after a frame (25.6.1) | the engine's burst edge | the end of a burst one frame after its last stop bit; the stream's read finishes its clear, so the vector waits for the next frame with IDLEIE disarmed |
| RXNEIE beside DMAR | the engine's wait for a frame | RXNE is the stream's request and the interrupt both: the stream still takes the byte and the vector learns one came - the only way to know the clear finished, and the edge of a burst of one frame; taken down over a stream that does not move |
| RXNE's clear by a written zero (25.6.1, "recommended only for multibuffer communication") | declined | it would quiet the vector over a starved stream, and the next frame would then overwrite DR with no ORE: a byte lost unreported |
| EIE (FE, NE, ORE under DMAR) and PEIE | counted by the engine's vector | an error is counted when it rises, then disarmed until the stream's next read finishes its clear |
| the half and full marks of the stream's lap (dma.md) | the engine's edge with no silence | a stream that never pauses is told twice a lap |
| a receiver time-out | none on this block | the STM32G0's RTOF is a later generation's |
| LBD, the LIN break flag | not taken | the transport carries no LIN; a break reaches the receiver as the 0x00 frame with FE it is, and LBD rises beside it whether or not LIN is on (measured) |
| HDSEL, single-wire half duplex | the loop of every suite letter | the receiver hears its own transmitter; this block has no loop-back bit |
| the bit-band alias of CR1 (RM0390 2.2.5, PM0214 2.2.5) | the single-bit interrupt enables | one store, atomic against a handler that rewrites CR1's other bits - the engine's vector does |
| TC, written 0 to clear (25.4.13 step 6) | at every transmit block's start | the stream's writes of DR do not run TC's software sequence; tx_idle() must not answer from the frame before the block |

**Ten instances at most, and the name says what an instance has.**
USART1, USART2 and USART6 on every part but the F410Tx (no USART6),
USART3 and UART4/5 from the F405 class, UART7/8 on the F42x/F43x, F413
and F469 classes, UART9/10 on the F413 alone. Table 148 (RM0090 30.5):
UART4, UART5, UART7, UART8 have no synchronous mode, no smartcard, no
hardware flow control - and 30.6.5 adds that the 0.5 and 1.5 stop bits
are not theirs. USART1, USART6 and the F413's UART9/10 sit on APB2,
every other instance on APB1: the divisor divides its bus's clock, and
on this family the two buses differ from HCLK at every rate above their
ceilings ([clock.md](clock.md)) - 45 vs 90 MHz at 180.

**The baud divisor** (30.3.4): USARTDIV = fCK / (8 x (2 - OVER8) x
baud), a 12-bit mantissa and a 4-bit fraction in BRR. At OVER8 = 0 the
register value is fCK / baud in sixteenths with no field arithmetic; at
OVER8 = 1 fCK / baud is USARTDIV in eighths, the fraction three bits and
bit 3 clear (30.6.3), for twice the reachable rate at half the
receiver's tolerance - the manual's own example, 8 MHz and 9600 baud,
is BRR 0x681, pinned in the family fixture. A USARTDIV below 1 - 16
sixteenths, 8 eighths - is refused: fCK / 16 and fCK / 8 are the tops.

**Every instance has a vector of its own** on this family - USART1_IRQn
and so on - no sharing to sort out in a handler.

**The frame**: M selects 8 or 9 bits with the parity bit counted in,
so seven data bits exist only with parity and nine only without; STOP
gives 1, 0.5, 2 and 1.5 stop bits, the halves the full instances'.

**The modes exclude each other** the way 30.3.8 .. 30.3.11 say: LIN
wants CLKEN, STOP, SCEN, HDSEL and IREN clear; IrDA wants one stop bit
and neither LIN nor half duplex nor smartcard; the smartcard wants the
clock and 1.5 stop bits, which its verb sets itself; half duplex joins
TX and RX inside the chip and leaves the RX pad alone.

## Types and verbs

- `UartFormat{bits (seven|eight|nine), parity (none|even|odd), stop
  (one|half|two|one_and_half)}`, `uart_format_valid`,
  `usart_cr1_format`, `usart_cr2_stop`, `uart_data_mask`; the divisor
  pair `usart_brr(hz, baud)` / `usart_brr_over8` (optional: none when
  unreachable), `usart_actual_baud` / `_over8`, `usart_min_hz` /
  `_over8`.
- `Usart<n>` (monostate, refused for an absent instance) - `number`,
  `on_apb2`, `is_full`, `irq`, `regs()`; `bus_clock(on)`/`bus_clock()`,
  `reset()`; `enable`, `enabled`, `transmitter`, `receiver`;
  `configure(format, brr)` (the frame into CR1/CR2, the divisor into
  BRR; refused for an invalid frame, a half stop on a UART, a divisor
  below 16), `stop_bits`, `set_brr`/`brr`, `oversampling8(on)` (UE
  clear only)/`oversampling8()`, `actual_baud(fck)` in the register's
  oversampling, `one_bit_sampling`; `mute_mode(MuteConfig)`, `mute()`
  (refused under an address-mark wake while RXNE stands), `unmute`,
  `muted`; `lin(LinConfig)`/`lin_off`/`lin_enabled`, `send_break`,
  `break_pending`; `half_duplex(on)`/`half_duplex()`;
  `irda(IrdaConfig)` (normal mode at PSC 1 alone, `irda_valid` - GTPR's
  25.6.7)/`irda_off`/`irda_enabled`;
  `smartcard(SmartcardConfig)`/`smartcard_off`/`smartcard_enabled` (a
  FULL instance's, false elsewhere); `synchronous(UsartSyncConfig)`
  (TE and RE clear, a FULL instance's)/`synchronous_off`/
  `synchronous_enabled`; `flow_control(rts, cts)` (a FULL instance's),
  `rts_enabled`, `cts_enabled`; `dma_transmit`, `dma_receive`; the
  interrupt enables `interrupts(mask, on)`, `rxne_interrupt`,
  `txe_interrupt` (get and set), `tc_interrupt`, `idle_interrupt`,
  `parity_interrupt`, `break_interrupt`, `cts_interrupt`,
  `error_interrupt`; `status`, `flag(mask)`, `clear_flags(mask)` (the
  rc_w0 four), `clear_by_read`; `tx_empty`, `tx_complete`, `rx_ready`,
  `write_data`/`write_word`, `read_data`/`read_word`, `data_address`.
  `UsartFlag` spells SR's bits, `receive_errors` and `rc_w0`.
- `UartPins{tx, rx}` as `PinSel`s, `UartOptions{over8, one_bit,
  half_duplex, rts, cts, rts_pin, cts_pin, tx_speed,
  single_wire_push_pull}` - the defaults are the console's. In half
  duplex the TX pad is open drain on its pull-up unless
  `single_wire_push_pull`, which drives it push-pull while a frame goes
  out (the transmitter releases the pad between frames, 25.4.10, and the
  pull-up holds it): for a line with no other driver, because the open
  drain rises on the pull-up alone (letter a) - `rx_priority`, the
  receive engine's level in its controller's arbitration, `very_high` by
  default (below), refused at compile time on a port with no receive
  engine - and `parity`, false by default: the port may be initialized
  with a parity format, and its interrupt receiver then judges each
  word's parity as well as SR.PE ("What the silicon does"). Without it
  `init()` refuses a parity format; a port with a receive engine refuses
  the option at compile time, because the stream moves DR a byte at a
  time and an eight-bit frame's parity bit dies in the transfer (keeping
  it would take half-word transfers, a ring twice the size, and a check
  per byte in the consumer). A port with a transmit engine alone may
  carry it: the transmitter makes the parity bit.
- `Uart<n, pins, rx_size = 64, tx_size = 256, TxEngine = NoDmaEngine,
  RxEngine = NoDmaEngine, opts = {}>` - `init(clock, baud, format = 8N1)`
  (the divisor from `apb_hz(clock, on_apb2)`, false when unreachable,
  for nine data bits, or for a parity format on a port without
  `UartOptions::parity`, a refusal touching nothing), `isr()` (the vector's body: the RX edge as its
  return), `write_byte`, `write_bulk`, `read_byte`, `read_bulk`,
  `read_span` and `consume` (the receive run in place), `rx_pending`,
  `tx_idle` (THE WIRE IS IDLE: the ring empty - an engine's block holds
  its run there until its completion - and SR.TC set, cleared as every
  transmit block starts), `rx_skips` (the gaps in the stream the receive
  ring hands out, never cleared - util/line_reader.hpp's epoch: without
  an engine the SkipRing's skips, one at the consumer's look after
  `isr()` reported a byte refused by a full ring, dropped for FE or PE,
  or an overrun; with one the view's skips plus an ORE and a restart
  after a transfer error, an FE frame being stored), `rx_parks` (the times the wait
  for a frame was taken down over a stream that did not move),
  the counters `rx_overruns`,
  `frame_errors`, `parity_errors`, `noise_errors`, `hw_overruns` - each
  SATURATING at 255, so a storm of errors never reads as a few -
  `clear_errors`, `serves`/`prepare(hz)`/`commit(hz)` (the ClockUser
  verbs: `hz` is SYSCLK and the bus rate is DERIVED from it with
  `apb_hz_at`, never read back from the RCC, which still holds the old
  prescalers at `prepare()`; busy while a byte is on its way out),
  `set_baud(hz, baud)` (never waiting: `busy`, `unreachable`, `closed`
  or `done`), `tx_tail_frames` (2), `divisor_for`,
  `min_hz_for`, `can_baud`, `actual_baud(fck)`, `kernel_hz<Clock>()`,
  `release()` (the streams stopped, the interrupts off, UE clear, the
  clock gated, no reset pulse: a raised request is held through a gated
  clock on this family, and `init()` starts from the block's RCC reset,
  which withdraws it before the streams are armed - the release contract,
  [dma.md](dma.md)); with engines, `dma_isr()` (the streams' vectors' body,
  whose true is the receive edge as `isr()`'s), `harvest()` (the same
  edge asked from the consumer's side, below) and `dma_faults()`. Refused at compile time: invalid or coincident pads,
  an engine off the instance's request cells, flow control on a UART, a
  flow pad missing, and with a receive engine a ring above 32768 bytes
  or `UartOptions::parity`.
- `tx_room()` is the bytes `write_bulk()` would take now, the transmit
  ring's free count (util/stream.hpp's `RoomSink`,
  [design/serial.md](../design/serial.md)): it grows a byte at a time as
  the handler hands DR the ring's bytes, and a block at a time under a
  transmit engine, whose block holds its run in the ring until its
  completion. `tx_drained()` is the transmit edge (`EdgeSink`), true once
  each time the ring ran dry: raised by `isr()` on the TXE entry that
  finds the ring empty and disarms, the last byte then in the shift
  register, or by `dma_isr()` on the transmit completion that leaves the
  ring empty, and read by the program's glue right after that body, in
  the same vector (the instance's, or the transmit stream's).
  `tx_capacity()` is the ring's capacity, the largest room `tx_room()`
  can answer, a constant. In a debug build (no `NDEBUG`) `write_byte()`
  and `write_bulk()` first check that the transport has no LineWriter or
  that the caller is it (util/stream.hpp's `check_one_writer`); a
  release build compiles nothing of it.
- THE RECEIVE ENGINE ARMS AT `rx_priority`, `very_high` by default, and
  the transmit engine at `high` (docs/design/dma.md's rule): DR holds one
  character, so a starved receive stream overruns, and a starved transmit
  one leaves the line idle a while. On this controller the level decides
  correctness: a ring armed low beside three copies at very_high on its
  own DMA2 lost all but a few frames of what came, the default ring nothing beside
  four ([dma.md](dma.md), `test_stm32f4_serial` letter g).
- WITH A TRANSMIT ENGINE THE MASK COVERS THE CLAIM AND NOTHING ELSE. Two
  contexts start blocks - a print in the loop and the completion handler
  starting the ring's next run - so the decision is masked: the ring's
  run read and the engine's test-and-set, twelve instructions in the
  listing. The block start (four stores and one read of the stream,
  dma.md) runs with interrupts on, because a stream the run-time `claim()`
  took is not running and cannot complete under it.
- WITH A RECEIVE ENGINE THE RECEIVE RING IS THE STREAM'S. The engine
  runs in its circular shape over the whole receive storage, bound once
  at `init()` and never re-armed (dma.md), and the consumer verbs -
  `read_span`/`consume`, `read_byte`, `read_bulk`, `rx_pending` - read it
  through util/ring.hpp's `HardwareRing`, whose producer index is the
  stream's SxNDTR and the lap count its vector keeps. So the ring is a
  power of two and one lap of SxNDTR, 32768 bytes at most. A byte is in
  the ring the moment the stream has stored it, whoever asked; what the
  consumer can lose is a LAP it did not keep up with, which the view
  counts in `rx_overruns()` - one count a lap, up to a ring's worth of
  bytes skipped - and a consumer looking once a millisecond keeps up when
  the ring holds a millisecond of the line (92 bytes at 921600). A vector
  held off past half a lap - a masked section, a longer handler - finds
  both of the stream's marks at one entry, and the engine counts a lap
  more than they prove (util/ring.hpp's `ring_laps_of_marks()`, dma.md),
  so a lap it missed is counted and skipped as well, never handed out as
  the stream; the half lap's wire time is therefore the longest hold-off
  the ring rides without a skip, 2.8 ms for a 64-byte ring at 115200, and
  the ring is sized for it. The ring
  must be read from one context, the consumer's. It runs no parity
  format: the stream's byte transfers drop an eight-bit frame's parity
  bit, so no word is left to judge against the errata's full-duplex
  parity item, and `init()` refuses the format (`UartOptions::parity`
  above).
- THE RECEIVE ENGINE'S BURST EDGE IS THE USART'S VECTOR'S - and the
  CPU never reads DR while the stream owns it. `isr()` runs a two-state
  machine over the clears (the header's text, the measurements above):
  waiting for the END of a burst with IDLEIE, PEIE and EIE armed, an
  idle line or an error is counted, its clear begun by that status read,
  the edge reported, and the vector turns to waiting for a FRAME -
  those three disarmed, RXNEIE armed; the next entry that finds SxNDTR
  moved knows the stream's read finished the clear, counts what stands
  as a later frame's error, and turns back, reporting the edge again -
  the edge of a burst of one frame, which raises no idle of its own. The
  stream's half and full marks report it from `dma_isr()`. Two USART
  interrupts a burst, none a byte; the edge one frame after the last
  stop bit. The gate is the interrupt receiver's: true once per
  idle-to-busy transition of the consumer, re-opened by a look that
  finds the ring empty (and looks again, so a byte landing between is
  in the run or raises the edge).
- AN OVERRUN WITH NOTHING TO TAKE IS CLEARED BY THE VECTOR. A starved
  stream that reads DR at last before any status read saw the ORE leaves
  ORE up with RXNE down, and RXNEIE, which ORE raises on its own (RM0390
  25.6.4), re-enters the wait for a frame back to back with nothing for
  the stream to move - measured: the core held by the vector until the
  next frame, at a message's tail for ever (SR 0xD8, RXNEIE armed, the
  board stopped). So an entry that finds the stream unmoved and its status
  read showing ORE without RXNE reads DR - the clear that read began, no
  byte the stream was owed - counts the overrun unless the entry that
  began the wait did, and turns back to waiting for the end: one compare
  more on the unmoved entry. A frame completing between the two loads is
  the one the DR read takes, inside an overrun already.
- A STREAM THAT DOES NOT MOVE TAKES THE WAIT DOWN. RXNE stands under
  RXNEIE until the stream reads DR and only the stream may, so an entry
  over a starved stream cannot clear what raised it and left armed would
  keep the thread out for as long as the stream is starved. Two such entries
  are let by; the third takes RXNEIE down (IDLE stands unread too, its clear
  being the same read, so IDLEIE stays down) and reports the edge ahead of
  the byte, and `rx_parks()` counts it. No interrupt of this peripheral marks
  a stream's read, so what brings RXNEIE back is the stream's half or full
  mark, or a look at the ring: `read_byte`, `read_bulk`,
  `read_span` or `harvest`. So a consumer told by the edge comes, finds
  nothing and asks again, one entry a look for as long as the stream stays starved,
  the kernel running between them. A program with no look pending has one
  entry at each mark. An overrun is counted at the first entry that sees it,
  since the stream's read then takes the flag down, and a look runs that entry
  before it reads the ring. A consumer's priority is
  what that asking competes at: active objects below it wait for as long as the
  starvation lasts and it keeps asking.
- WHAT THE CHANNEL'S READ BOUNDS. A frame whose error rises while its
  flag from the frame before stands (seen, not yet cleared) is cleared by
  its own read unseen: a run of errored frames counts every other one,
  errors separated by a clean frame count each (letter d). And A STATUS
  READ ANYWHERE ELSE is the first half of the same clear: one landing
  between an errored frame's flag and the stream's read of that frame -
  a few cycles - clears it before the vector counts it, which a thread
  polling SR in a tight loop does to three breaks in ten (letter d).
  `tx_idle()` reads SR only once the ring is empty. No byte is ever
  lost to either: they bound the COUNTS.
- `harvest()` IS THE SAME GATE FROM THE CONSUMER'S SIDE: true when the
  ring holds bytes and the consumer has found it empty since the last
  true, from a vector or from here - so a program that still asks is told
  nothing twice. It reads neither SR nor DR, and it binds again a stream
  a transfer error stopped (as every read verb does: the restart is the
  consumer's, the view being its).
- `write_bulk()` COPIES WITH memcpy where it pays: a run of 12 bytes or
  more takes the runtime's `memcpy` whatever the alignment of its two
  ends - on this core one leaf that reads the source at any offset
  ([design/runtime.md](../design/runtime.md), "The copy across
  alignments") - and a shorter one the four-instruction byte loop. On
  the STM32F446RE at 180 MHz the loop is 6 cycles a byte, 49 for 8
  bytes, 73 for 12 and 97 for 16; `memcpy` takes 56, 56 and 64 with the
  two ends aligned alike, 55, 62 and 64 with the destination a byte past
  a word: from 12 bytes it is ahead at either alignment, and at 8 the
  loop still is, by 6 and 7 cycles. The leaf's dearest case, the source
  a byte past a word with the destination on one, is not in that table;
  letter m's rows put it 8 cycles over the destination's case at 16
  bytes (72 against 64), which carried to 12 leaves `memcpy` some 3
  cycles ahead of the loop there.

## How to use it

```cpp
constexpr brio::UartPins console_pins{
    .tx = {'A', 9, brio::PinFunction::af7},    // USART1_TX (the datasheet's AF table)
    .rx = {'A', 10, brio::PinFunction::af7},   // USART1_RX
};
using Serial = brio::Uart<1, console_pins>;
constexpr Serial serial;

extern "C" void USART1_IRQHandler() {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}

Serial::init(clock, 115200);                       // false: the rate is unreachable
brio::print(serial, "hello", brio::crlf);
const uint32_t real = Serial::actual_baud(Serial::kernel_hz<SysClock>());
```

A faster link: `constexpr brio::UartOptions fast{.over8 = true, .tx_speed
= brio::PinSpeed::high};` then `brio::Uart<1, pins, 64, 256,
brio::NoDmaEngine, brio::NoDmaEngine, fast>`. A stream received without
the CPU, its edge from three vectors - the USART's and the two streams'
(dma.md's example has the cells):

```cpp
using Link = brio::Uart<6, link_pins, 256, 256, brio::DmaTxEngine<2, 6, 5>,
                        brio::DmaRxEngine<2, 1, 5>>;
extern "C" void USART6_IRQHandler() {
    if (Link::isr()) { brio::post<LinkLines>(brio::RxActivity{}); }       // idle line, first frame
}
extern "C" void DMA2_Stream1_IRQHandler() {
    if (Link::dma_isr()) { brio::post<LinkLines>(brio::RxActivity{}); }   // the lap's marks
}
extern "C" void DMA2_Stream6_IRQHandler() { (void)Link::dma_isr(); }      // transmit blocks
```

A port that runs a parity format says so in its type, and its interrupt
receiver then judges each received word's parity as well as SR.PE (the
offer table above says why, "The cost" below what it costs). An excerpt,
`link_pins` the program's pads, `clock` its clock task's tag and
`Link::isr()` bound to USART1's vector as above:

```cpp
constexpr brio::UartOptions with_parity{.parity = true};
using Link = brio::Uart<1, link_pins, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, with_parity>;

if (!Link::init(clock, 115200, {.bits = brio::UartBits::eight, .parity = brio::UartParity::even})) {
    return false;                                  // the rate is unreachable
}
```

Without the option the same `init()` answers false for that format,
and with a receive engine in the slot the type does not compile.

A console whose lines go through a writer
([design/serial.md](../design/serial.md), "LineWriter": one writer of
the port, for a program whose printers preempt one another) needs no
glue of its own in the vector: the writer asks the transport for its
room and nothing else. An excerpt, `Log` the program's
`brio::LineWriter<Serial, P>` and `Lines` its `LineReader`:

```cpp
extern "C" void USART1_IRQHandler() {
    if (Serial::isr()) { brio::post<Lines>(brio::RxActivity{}); }
}
brio::print(Log{}, "hello", brio::crlf);           // through the writer
```

`tx_capacity()` is the transmit ring's capacity (255 bytes for the
default ring of 256): a writer whose stage is longer does not compile,
since a line that must wait for its room could never find it.

A mode beyond the
transport - a LIN break, a muted receiver - through `brio::Usart<1>`'s
verbs on the same instance.

## Bench findings

- The console runs byte-exact on the four boards at 115200 8N1:
  USART2 on PCLK1 45 MHz with BRR 391 (115089 baud) on the
  Nucleo-F446RE, USART1 on PCLK2 90 MHz with BRR 781 (115236) on the
  DISC1, USART1 on PCLK2 100 MHz with BRR 868 (115207) on the black
  pill, USART3 on PCLK1 45 MHz with BRR 391 (115089) on the
  32F469IDISCOVERY - the `ERR` verb reporting every counter zero after
  the platform suite's 36 verdicts and the console session.
- The error counters count: a host sweeping other baud rates against
  the Nucleo's console left 36 frame errors and 2 noise flags on the
  receiver, no hardware overrun, and the bytes DROPPED (the line
  assembler saw none of them).
- The TX ring drains through TXE and disarms when dry (CR1 read back
  0x202C - UE, TE, RE, RXNEIE, TXEIE clear - with the ring's indices
  equal after the banner); the RX path fills the ring and the edge
  posts (the ring's indices consumed by `LineReader`). A DR poked by
  the debugger reached the host, which is how a stalled-looking console
  was told apart from a dead transmitter during the bring-up: the
  transmitter was fine and the host had sent `\r` where the line
  assembler wants `\n`.
- The black pill's RX pad, unconnected before the bridge's wires were
  crossed right, read idle under its pull-up: an empty RX ring and no
  framing noise, which is what pointed at the wiring.
- `commit(hz)` carries the console across a whole rate ladder: six
  rates from 180 MHz down to the 16 MHz HSI and back, the bus divider
  changing from /4 to /1 under it, every line legible
  ([clock.md](clock.md), `test_stm32f4_power` letter f).
- The engined console (`test_stm32f4_dma` letters l, m, n and u, the
  F446's USART2 on DMA1 streams 6 and 5): 575 bytes leave through the
  transmit stream in 50 ms where the line's own time is 49, no block
  thrown away. A block start masks the run-time `claim()` alone - from the `cpsid` to
  the `msr PRIMASK` twelve instructions, the ring's indices, the engine's
  flag and its store - where the whole stream start ran masked before,
  some 650 cycles of interrupt latency on the first byte of every run.
- The receive side over the circular stream takes every byte the host
  sends, at every rate the ST-LINK's bridge carries: `brio stress`
  pumping its xorshift into a ring of 256 bytes for a second, the
  consumer looking once a millisecond, 10688 bytes of 10688 at 115200,
  30820 of 30820 at 460800 and 32200 of 32200 at 921600 - no gap, no lap
  missed, no ORE. The same receive as a run re-armed by `harvest()` lost
  386, 3453 and 3495 of them in 73, 203 and 217 gaps, one ORE each - the
  bytes that arrived while a filled run waited for the next look
  ([dma.md](dma.md)). On the half-duplex echo the circular ring returns
  128 of 128 where the run returned 127, with no flag for the missing one.
- `harvest()` costs 57 core cycles with nothing new and 84 with bytes
  waiting: the restart flag, one look of the view and the gate, no
  register of the USART. The vectors' edge is measured both ways in
  `test_stm32f4_dma` letter n: the first bytes reported, not again to a
  consumer that has not drained, `harvest()` asked after them answering
  false, and the next bytes reported once the consumer has drained; a
  consumer asleep for three laps is told once, finds one overrun counted
  at its first look, nothing offered, and the bytes after it whole. And
  `brio stress` (letter u) with the consumer looking at most once a
  millisecond and only after an edge reads every byte at 115200, 460800
  and 921600: 10688, 30820 and 32200 of as many.

**The single-wire loop** (`test_stm32f4_serial`, USART6 on PC6): 256
bytes back whole and in order through both receivers at 115200, 1 Mbaud
and 5.625 Mbaud (APB2 / 16), and through the engine at 11.25 Mbaud
(OVER8 with ONEBIT, APB2 / 8 - BRR 0x10), 1024 frames leaving in their
wire time; 8N1 and 8N2 byte-exact through the receive engine at 1
Mbaud, which refuses the four parity formats at `init()`; 8E1, 8O1, 7E1
and 7O1 byte-exact through the interrupt receiver with
`UartOptions::parity`, a seven-bit frame's eighth bit being its parity
bit as that receiver hands it on (DR's MSB, 25.6.2), its check of the
word counting no parity error at either position of the parity bit, and
the four refused by the same port without the option; the open drain on the internal pull-up alone whole at
1 Mbaud and 31 of 64 at 2.8125, and whole at 2.8125 where the pad carries
the bench's 2.2 kOhm I2C pull-up besides. The letter judges the internal
pull-up only where it reads PC6 free of a pull-up of its own (the pad
driven low, then read with no pull 2 us later); on the bench's 2.2 kOhm it
prints the two rates and skips that verdict.

**A loop cannot tell a wrong rate**: both ends share the divisor, so a
divisor twice too large is a loop twice too slow and every byte still
comes back. Letters a and c therefore time 1024 frames out through the
transmit engine against their wire time - 10 x 1024 bit times - on the
cycle counter, which runs off the same PLL as the USART: the crystal's
error cancels, and a run at the divisor asked reads 1000 thousandths and
its fixed cost (some 1700 cycles), never less. The window is derived up
to the figure the next divisor would read, one kernel cycle longer a bit:
1125 at 11.25 Mbaud (a bit of 8 kernel cycles), 1022 at 2 Mbaud (45), so
a neighbouring divisor on either side fails it. Measured 1006 and 1001,
sixteen runs alike. The OVER8 arithmetic is also pinned against the
manual's example at compile time.

**Errors under the engine** (letter d): 120 data bytes with 14 breaks
between them, each followed by a clean frame - all 120 delivered intact
and in order, the 14 breaks stored as the 0x00 frames they are, FE
counted 14: no byte taken by a clear. Two breaks back to back count 1,
three count 2. Ten breaks under a thread polling SR as fast as it can:
7 counted. The interrupt receiver drops each break's frame and counts
it (40 of 40 data bytes, FE 10 for 10).

**The ring against copies on its own controller** (letter g, DMA2, fifteen runs on the
STM32F446RE): the default ring loses nothing beside four copies at very_high at 5.625 and 11.25
Mbaud; armed low (`rx_priority`), it loses nothing alone - judged, the control that makes a loss
beside the copies theirs, the level arbitrating only between requests (RM0390 9.3.5). Beside
two it lost nothing in any leg on the desk, and beside three or four, the copies started by the thread
that feeds the line, 1 to 5 of 4096 frames reach it, with an overrun reported. What two and
three leave it is printed, and the starving four are the stage's control, judged because the
verdicts on a starved ring need it - neither is a promise: 9.3.5 grants the higher level first
while its request stands, and whether the copies leave the ring a turn within a frame is this
controller's timing (letter `8`'s the same, with a wire as the sender). The vector is quiet after every starved leg (the overrun with nothing to
take, above). Inside such a leg it takes 4 entries, the wait for a frame down after the
third, the thread at most 2661 cycles late. With RXNEIE left armed the same legs took 31000 to 137000
entries and the thread up to 28300 cycles late, which is also what kept its copies from starting.
The letter holds every leg to a bound from the vector's states: one for the port coming up, five
a stream mark, four a burst, the line falling idle (a store seven bits late), two a look.

The same copies as a load that does not end, started from a timer's vector so the thread cannot
end it by being held out: the thread feeds its 4096 frames and ends the load, every run.
Read at the end, 4 to 6 entries a leg, against 68000 to 71000 left armed, where only
the handler's own bound of a tenth of a second ended the load. With a consumer told by the edge, one entry a look
while the ring stays starved: 5540 to 5815 entries over 3993 to 4103 looks, the
thread at most 3308 cycles late, 563 to 751 frames delivered and the rest behind counted overruns.

**`tx_idle()` is the wire's** (letter e): never before the last stop
bit's end, the contract the letter judges (TC rises there, 25.6.1). Its
first true lands 22..52 and 27..52 cycles past that end at 115200 (a bit
is 1562) - interrupt transmitter and transmit engine - and 154..174 and
46..52 at 1 Mbaud (a bit is 180), over sixteen runs, the edge's EXTI
latency taken off. The lag is printed and not judged: it is the polling
thread's - a turn of its wait, the EXTI handler that stamps the edge,
and under the interrupt receiver the echo's receive vector, entered at
the stop bit's middle sample and still running at the stop bit's end at
1 Mbaud - and no document bounds those handlers' cycles. The latency is
the MEDIAN of seven software triggers of the same line, 34 or 35 cycles
(34..41): one trigger alone met the SysTick's entry or a flash line's
fill now and then and read the interrupt transmitter bimodal run to run,
and the console is drained first (its transmit interrupt, entered as the
stop bit rises, once read the edge 22 cycles early). The pad's edge
reaches EXTI through an input synchronizer the software trigger skips,
which reads the figure a few cycles small, against the smallest excess
of 22.

**The burst edge from the vector** (letter f, nothing polled): every
burst of one frame told; a burst of 16 at 1 Mbaud told 1954 cycles after
its last stop bit (1.0 frame) with two USART interrupts and none a byte;
four laps of a 64-byte ring with no silence read whole on the lap's
marks, nine stream interrupts.

**The transmit room and edge are exact** (letter h, at 1 Mbaud, ten runs
alike): a run of 48 written with interrupts masked leaves `tx_room()` at
463 of the 512-byte ring's 511 under both transmitters - under the mask
neither the TXE handler nor the transmit stream's completion can release
a byte, so the figure is exact and no bound is derived - and at 511 again
once `tx_idle()` turns true (within its bound of 10 ms, twenty times the
run's 480 us on the wire), the 48 frames heard back whole on the loop.
`tx_drained()` reads false after `init()`, false under the mask, true
once after the wire time and false on the read after it, on both. Read
in the USART6 vector's glue instead, three masked writes gave three
edges there and none left for the letter's body. The platform's
`in_handler()` read true in that vector and false in the letter's body
and under a critical section, where PRIMASK is set and IPSR still zero.

**The cost** (`bench_stm32f4` letter u on the same loop; each line raw,
the instrument's 4 cycles a stamp pair in every isr): the receive engine
takes 2 USART interrupts a burst and 1 stream interrupt a half lap; a
16-byte burst at 115200 costs 1702 busy cycles (the BEFORE, a poll a tick, 1716 and the edge 0.51 ms after the last stop bit), the
edge comes 15904 cycles after it (1.0 frame), 2000 at 1 Mbaud (1.1),
508 at 5.625 Mbaud (1.6, the handler's 197 cycles six tenths of a frame
there). The interrupt receiver is one entry a byte, 95 cycles each
between the stamps at 115200 and about 100 at 1 Mbaud, six runs alike.
`UartOptions::parity` adds the check of the word's parity: in the release
listing four instructions a frame with a format without parity - the
stored check's address from the literal pool, its load, a compare and a
taken branch - and seven more with a parity format (a mask, two
shift-and-XORs, a nibble mask, the table's shift, the bit's test), no
call; the clean frame's receive branch is 23 instructions without the
option, 27 and 34 with it. Measured with a format without parity, the
same vector with the check takes about 105 cycles an entry: the
listing's four cycles at zero wait measure ten, which fits a literal and
branch targets fetched through the flash's wait states (inferred, not
isolated); with a parity format it is not measured. At 5.625 Mbaud (320
cycles a frame) the interrupt receiver keeps up in the suite's unmetered
loop, and in the bench app, whose metered handlers sit beside it, takes
a hardware overrun - one byte of 256 - in three runs of six without the
option (in every run of six with the check). Each
of the engine's two entries is about 197 cycles between the bench's
stamps, the app's glue included: the idle-line one about 60 instructions
and seven register accesses (SR, SxNDTR twice, CR1 and CR3 read and
written), the first-frame one about 45 and eight. Transmit through the engine is wire-bound (x 1.00 at 115200
and 1 Mbaud, 1.01 at 5.625 Mbaud for 4096 bytes, a block's completion
and restart a frame's gap every 255 bytes), at 0.6 per cent of the core
at 1 Mbaud (busy 46048 of 7.38 M cycles for 4096 bytes) against 11.6 per
cent through the interrupt transmitter (858022).

**Against the vendor** (ST's HAL v1.8.5, `HAL_UARTEx_ReceiveToIdle_DMA`
in circular mode on the same loop and bursts, a scratch program): the
edge at the same frame after the last stop bit (15881, 1985 and 497
cycles at the three rates against brio's 15904, 2000 and 508), ONE USART
interrupt a burst against brio's two, 188 cycles for its idle-line
handler and callback against brio's two entries of about 197 each -
brio pays one interrupt more a burst. The difference is the read the HAL
makes and brio does not: `__HAL_UART_CLEAR_IDLEFLAG` reads SR then DR
while DMAR is set, and a frame completing between the two reads is taken
by the CPU and lost to the stream without a flag; the HAL also treats any
receive error under DMA as fatal and aborts the reception. A gap above a
fifth, named: the price of never reading DR.

**A frame over a stopped stream, DR then read with DMAR up: a stray beat, which the transport
never reaches** ([dma.md](dma.md), "A clear ahead of a beat"; `test_stm32f4_serial` letter `i`,
fifteen runs, USART6's loop at 5.625 and 1 Mbaud, DMA2 stream 1). In a masked section a byte goes
into DR, EN's clear lands 0 to two frames later a few core cycles at a step, and the frame is let
end. Then the next block starts on the same stream, DMAR up, and a burst of eight is sent into it:

| after the stop | stops | the frame left in DR | the next block's count moved by itself | its first cell the left frame's, the burst one cell on |
|---|---|---|---|---|
| DR read with DMAR up | 254400 | 98839 | 98839 | 98839 |
| DMAR down, DR read, DMAR up | 254400 | 98559 | 0 | 0 |
| DR not read | 254400 | 98835 | 98835 | 98835 |

**Every clear ahead of the frame's end leaves it**, at both rates, not a clear in some narrow
window: the frame simply arrives over a stopped stream. With the read under DMAR the next block's
count falls with nothing sent, and a program sees one wrong leading byte, the frame it already
read once more, and a run one short, the last byte of the burst left standing in DR for the run
after. Unread, the same frame is a real byte the next block takes, and nothing is wrong
but the program's expectation. With DMAR down ahead of the read, nothing moves, every stop.

**The transport does not reach it.** Read to its end in `usart.hpp`, the stream stops in two places:
`release()`, which gates the block with DR unread, `init()` then starting from the reset; and a
transfer error, which stops it in hardware (`dma_isr()`, `abandon()`, then the consumer's look
through `arm_rx()`), with DR unread again, so the ring takes what stands as a real byte.
`commit()` and `set_baud()` stop nothing: they write BRR under a running stream. The vector's
one read of DR under the engine, the overrun with nothing to take (`rx_vector()`), is on a stream
that has not stopped: a transfer error there is the one way to reach it, and the frame then stands with
RXNE up, which that branch does not take. A transfer error needs a ring no DMA master can reach, which
is not a correct program. What can reach it is a program of its own on the resource, stopping an
engine and calling `clear_by_read()` or `read_data()` with DMAR standing: that is what
`clear_by_read()`'s own comment forbids, and DMAR down first is the order.

### Against a far board: the STM32G0B1RE's `usart_peer` (the second all-key `t`)

Measured with the Nucleo-F446RE's USART1 wired to an STM32G0B1RE's,
CROSSED - PA9 (AF7) to its PA10, PA10 from its PA9 - the far board
running the stm32g0 `usart_peer` (firmware 0x0301), driven IN BAND with
the protocol every architecture on the link compiles
(`avrxt/src/apps/usart_link.hpp`). Letters `1` to `9`, `0`, `r`, `s` and
`u` of `test_stm32f4_serial` run under the second all-key `t` and never under
`z`, which runs with the far board on its dark console. The far peer's
core is an HSI16 it TRACKS against its LSE crystal (docs/stm32g0/
clock.md, "The core against the LSE, tracked"), so every rate it times
is crystal against crystal - and every rate it SENDS it states (a
`send` or `blast` Report's aux16: its divisor on its tracked core). The
letters hold 147 verdicts, and four checks skipped with their reasons: the
three frames this USART has no word for and RS-485 (no driver enable).

- **The rendezvous and the refusal path** (`1`): ping, IDENT (kind 0x03,
  another die, a crystal-referenced time base), a bad checksum NAKed, a
  desync recovered, a synchronous client refused and the peer at once in
  command mode again.
- **Two crystals**: three gapless runs of 40000 frames at 1 Mbaud (90
  MHz / 90, exact) timed by the far chip, judged to agree within 10 ppm
  - a bound DERIVED below, "The rendezvous's bound" - and measured
  within 2: 75 figures over 25 runs between -9 and -6 ppm, the ST-LINK's
  8 MHz against the far LSE. How far apart the two crystals sit is
  printed and not judged: UM1724 states no tolerance for the ST-LINK's
  crystal, and an untracked HSI16 may read anywhere in DS13560's range,
  zero included, so no bound tells the two apart - the IDENT's crystal
  flag and the 10 ppm agreement are the verdicts on the time base. The
  far chip's own 1 Mbaud blast on this DWT is judged within 70 ppm of the
  rate it states (64 of its 64.2 MHz core) less the clocks' figure - a
  bound derived in the suite (`blast_ppm`: this end's stamps, its
  receiver's start sampling, the far tracker's conversion, the clocks'
  figure and three whole-ppm roundings over the 40 ms run) - and measured
  within 7 over six runs (+2216 against +2201 less -8).
- **The baud matrix** (`2`) on the two dividers' COMMON ladder: this
  USART divides 90 MHz by any whole k from 8 (OVER8's three-bit fraction
  counts eighths), the far one 64 MHz by a whole n (its OVER8 adds no
  resolution), and they meet where k / n = 7 / 5 - above 2 Mbaud at
  2.56, 3.2, 4.267 and 6.4 Mbaud, this end 0.45 % above the rate and
  0.15 % from the far end. At 9600, 115200, 921600, 1, 1.5, 2 Mbaud and
  those four: 16 frames echoed by the far chip, every one equal; this
  transmitter's frames counted whole by the far receiver over a thousand
  frames or 25 ms (864 at 9600), its rate printed against its divisor's
  error and the clocks' (-29 to +20 ppm from it over 23 runs, every
  rung); the far blast whole on the polled receiver, its rate printed
  against the far divisor's stated one less the clocks' (-5 to +57 ppm
  from it, the 57 at 9600). The rates are not judged: letter `1`'s
  terms, a time at each end of the span, bound 18 ppm over the 0.9 s of
  the 9600 rung for either, and the desk read -19 and 57 there, so the
  slow rungs carry a term no written figure bounds; and
  1024 frames whole through the interrupt receiver and through the
  receive engine (DMA2 stream 2 channel 4) at every rung - OVER8's task
  above 5.625 Mbaud, the interrupt receiver keeping up at 6.4 Mbaud, 281
  cycles a frame.
- **The frame matrix** (`3`) at 115200: 8N1, 8E1, 8O1, 7E1, 7O1, 9N1,
  8N2, 8N0.5 and 8N1.5 echoed by the far chip; 7N1, 6E1 and 9E1 skipped
  (M counts the parity bit: no word length for them here); the half stop
  bits timed as LENGTHS by the far receiver, 19 and 21 half bits within
  25 ppm of an 8N1 run.
- **The receiver's errors from a foreign sender** (`4`): odd parity into
  an even receiver, PE on each and the data readable; THE FE ONSET with
  the far divisor 0..8 % off 9600, back to back: clean within 4 % either
  way and judged clean to 3 % (25.4.5's table 161, 3.33 % at OVER16 with
  a fraction - this receiver's 9600 is 90 MHz / 16 / 585 15/16), FE from
  +5 % and -6 % and judged at 8 % either way, where the stop bit's vote
  lands in the next start bit (fast) or in data bit 7 (slow), NE rising
  from 4 %; a run of 8 read late - ORE, DR keeping
  the run's first frame, the rest lost (one data register); THE START
  BIT'S VOTE, one low pulse of w ticks on the idle line at 9600 (a
  sixteenth is 156): nothing under 1350, a start with NE from 1350 to
  1500 and a clean start from 1550 with ONEBIT clear, a start from 1350
  and NE at no width with ONEBIT set; a break of 20 bit times one frame
  with FE and data 0x00, and LBD set with LIN mode off as well as on
  (printed, not judged: 25.6.1's description of the bit ties it to no
  mode, and 25.4.8 says nothing of the flag with LINEN clear).
- **THE FULL-DUPLEX PARITY ITEM STAGED** (`5`; ES0298 2.13.2 on this
  part): 64 odd-parity frames into this end at 8E1 while it transmits
  back to back. Polled in the ERRATUM'S ORDER - an SR read and a DR
  write every turn, then the SR read the receive is decided on - PE was
  seen on 9 to 20 of 64 over 51 runs, printed and not judged
  (the control judged: that order reads all 64 frames); in the
  WORKAROUND'S (one SR read, the DR read, then the write), judged by
  SR.PE or the word's parity as the task's vector judges, 64 of 64.
  THROUGH THE TASK with `UartOptions::parity`, transmitting the whole
  time, every one of the 64 counted and none delivered: the vector's one
  SR read decides the receive before the transmit writes DR, which is
  the workaround's order by construction, and it checks the word's
  parity besides. Both are judged. Letter `p` (by name) measures why the
  order alone is not enough: over 18 runs, with 1024-frame legs whose
  arrival phase walks through the transmit period. PE never led RXNE (0
  of 73728 frames, SR polled with nothing written, at the poll's turn).
  The workaround's loop judged by SR.PE alone, with a spin of N cycles
  WIDENED on purpose between its SR read and its write, missed 15 of
  147456 frames at N = 0, 9 of 73728 at 200, 10 at 1000 and 6 at 5000 -
  flat, where a write clearing a flag raised after the read would have
  missed N / 17187 of them (858, 4290 and 21449). The same loop with the
  transmitter IDLE - the same legs, no DR write at all - missed 0 of
  147456 (printed, not judged): what is missed needs the write. The
  converse shows why the order does not help: the erratum's order with
  its write delayed by N kept PE on 58, 983, 4429 and 21576 of 73728
  frames, against 0, 858, 4290 and 21449 for the frames finishing
  between the poll's last read and the write - the write clears only a
  PE an SR read before it SAW. A second SR read just before the write, a
  frame it shows served first, missed 18 of 147456, no fewer. What is
  left fits a race inside the status read itself, a read that meets the
  flags' rise beginning PE's clear without showing PE, which the DR
  write behind it completes - 40 of 368640 frames over the four spins,
  some 1.9 cycles of each 17187-cycle transmit period, about one APB2
  clock: inferred from the numbers, not observable from the core. Every
  frame SR.PE missed (58 captured) read 0x15A, the data whole with its
  odd parity bit in DR's bit 8 (25.6.2) - a wrong parity for this 8E1
  receiver, which the word's check finds. Through the task, whose vector
  checks it, 0 of 72000 frames came out as bytes (judged), where the
  polled loop's SR.PE-alone rate predicts some eight. All of this is the
  STM32F446RE's: no other F4 part has been measured.
- **The far engine's shapes** (`6`), the STM32G0B1RE's TIM1: where a
  start is believed - eight low pulses a width at 115200, nothing under
  half a bit, 5 of 8 taken at 110 ticks (8.4 sixteenths) with NE, every
  one from 117, clean from 130 at OVER16 and 156 at OVER8 - judged: the
  narrowest taken between 104 and 123 ticks (8 to 9.5 sixteenths), a
  pulse being a start exactly when it still stands at sample 9, a
  sixteenth or less after sample 1 reads its edge (25.4.3); the
  operational range of a gapped 0x00 frame - decoded from -50 to +50 per
  mille at 9600 and 115200, broken by FE slow and by 0x80 fast, NE first
  from +-45..50 per mille. Judged: every step inside 25.4.5's 3.33 %
  (table 161 - this receiver's divisor has a fraction at both rates)
  decoded, to 30 per mille both ways; how far past it the frame still
  decodes is the die's, printed. One
  stretched cell of 0x55 at 115200 - 30 % either way decoded, -45 % never
  and +45 % in 5 and 6 runs of 23 for the start and the data cell, the stop
  cell free. Judged: 15 and 30 % decoded, every sample inside its cell at
  any phase from -6/16 to +7/16 of a bit; a data cell at 60 % either way
  not clean, a sample in the neighbouring cell at every phase past -7/16
  and +8/16; the stop cell free.
- **ES0298 2.13.1 STAGED** (`7`): twenty bursts of sixteen frames at
  50000 baud from a far end 0 to 3 % FASTER, gaps of 200 us (one frame),
  300 us and 1 ms: the polled receiver saw IDLE once a burst in every
  leg, and the receive engine's edges were the same 39 for 20 bursts at
  every gap and offset (each burst's first frame and its IDLE, the very
  first frame's merged with the start), no IDLE edge missed. JUDGED at
  300 us and 1 ms, where the idle - fifteen of this receiver's bits and
  more after the stop bit, the far end timing the gap after its TC - holds
  a whole idle frame wherever the receiver starts counting: there THE
  RECEIVE ENGINE'S CONTRACT HOLDS. The one-frame gap is printed and not
  judged: the erratum's case is an idle frame and no more followed at once
  by a fast sender's start bit, and a gap the far peer times in 100 us
  steps reaches one frame and an unstated few microseconds. THE ERRATUM'S
  OWN CASE, drawn by
  the far engine with the gap stated in ITS bit times (the `stage` op):
  sixteen frames, an idle of 9.5 to 11 sender bits after each, the
  sender exact, 1 % and 3 % fast. From the exact sender IDLE follows
  every frame from 10.25 bits, 14 to 16 of 16 at ten and none at 9.75;
  from 1 % fast from 10.25 of its bits, from 3 % fast from 11. Judged: 11
  sender bits up to 3 % fast and 10.25 from the exact sender - the
  receiver counts its idle frame, ten of its bits (25.4.1), from no later
  than the end of its own stop bit, so those idles outlast it by 6 and 4
  of its sixteenths on any die; how much earlier it may start counting
  is not written, and the rows below are printed - ONE IDLE FRAME AND THEN A
  CHARACTER FROM A SENDER 3 % FAST IS NOT TOLD, nor ten and a half of its
  bits (10.2 of this receiver's, past the exact sender's threshold): the
  case ES0298 2.13.1 describes, seen on the desk's die and printed, not
  judged. And the far STM32G0's letter `9` reads THE SAME
  TABLE, entry for entry, where ES0548 lists nothing: the receiver
  counts its idle frame from the stop bit as IT sampled it, which a
  faster sender's frame ends ahead of by the error over the frame -
  every USART's geometry, the F446's sheet the one that names it. The
  receive engine's contract (a burst told within two frames) rests on
  that IDLE, so it holds where the idle is past the erratum's reach (the
  judged gaps above); the stage's trains are played into it below.
  THE RECEIVE ENGINE IN THE ERRATUM'S CASE: the same drawn trains into
  the engine, a consumer that looks only when an edge says a burst was
  told, at idles of 9.5, 10, 10.5 and 11 sender bits, ten runs. Past
  the polled receiver's thresholds (10.5 bits of a sender 1 % fast, 11
  at 3 % fast, 10.5 of the exact one) the engine told every frame on its
  own, one frame a look, 16 edges a train - judged at 11 sender bits up
  to 3 % fast; at exactly ten bits of the exact sender, the threshold
  itself, two frames were told together once in 2 of the 10 runs. Where
  IDLE was withheld it told the
  whole train at one look, sixteen frames of sixteen and one edge, at the
  train's closing idle: the first frame waited the train's length, 6.4
  ms at 50000 baud. One idle frame and a character from a sender 3 %
  fast is that case, printed; every byte reached the ring and every one
  was told, none left untold.
- **The ring under copies, with a real sender** (`8`): letter `g`'s
  arrangement on USART1's receive engine (DMA2 stream 2), 4096 frames
  back to back from the far chip at 4.27 and 6.4 Mbaud: at its default
  level the ring loses nothing beside up to four very-high copies, word
  or byte beats; ranked low it loses nothing alone (judged, the
  control), nothing beside two copies in any leg on the desk and 2 to 8 of
  4096 reach it beside three (printed, letter `g`'s reason) - every loss
  behind an overrun the ring reports, never a corrupt byte (design/dma.md's
  three copies on this arbiter, now with a wire as the sender).
- **Half duplex against a second board** (`9`): this end's HDSEL single
  wire on PA9 (the far PA10) hears the far engine drive it, eight frames
  whole at 9600, 115200 and 1 Mbaud; one open-drain wire between two
  chips - the far G0 swapped onto its PA10 - every frame out heard back as
  itself and answered by the far end at 9600, 115200 and 460800; and the
  wired AND, the far end's 0x00 pulled into this end's 0xFF behind a
  clean trigger frame.
- **LIN both ways** (`0`): the far engine's breaks at 19200 - 9, 10, 11
  and 13 bits with LBDL = 0, 10, 11 and 13 with LBDL = 1 - raise LBD
  from ten and from eleven, never one bit short; and WITH LIN MODE OFF
  the same breaks raise LBD from ten bits on (9: none, 10, 11, 13 and
  20: set, each also a 0x00 frame with FE) - letter `4`'s finding
  staged: 25.4.8 says that with LINEN = 0 the receiver works "without
  taking into account the break detection", and this detector runs
  whatever LINEN says, at LBDL's length - printed, not judged: no
  document says what the flag does with LINEN clear, and brio depends on
  neither answer. THIS END'S BREAK timed by the far receiver, from the
  break to a 0x55 written as SBK clears: 13.99..14.00 bit times in LIN
  mode (thirteen and the one high bit of 25.4.8) and 10.99..11.06 without
  (a frame's ten and the bit of 25.4.1), judged within 0.19 bit of 14 and
  11 - a window derived in the suite from the far receiver's sixteenth-bit
  start detection, letter `1`'s far stamp terms, this end's write behind
  SBK, the crystals and the truncation.
- **IrDA SIR against the far ST ENDEC** (`r`), the far G0's TXINV and
  RXINV supplying the one inversion each direction needs (that chip's
  letter `r` reads them on the pad): THIS ENCODER idles LOW with a HIGH
  pulse a zero, 3507..3521 cycles at 9600 and 285..294 at 115200 over six
  runs (3/16 of the divisor's bit is 3515.6 and 292.9); low power at PSC
  49 (1.84 MHz) a pulse of 285..299 cycles at either rate, three periods
  being 294; each judged within 12 cycles, a window derived from the
  measuring loop's turn (10 cycles, interrupts masked) and the kernel
  clock's grain (2); the far decoder takes 32 frames of 32 in all four
  legs.
  THIS DECODER takes the far encoder's 32 of 32 - normal pulses at 9600
  and 115200, low-power ones (1.69 us) at 115200 and at 9600, where the
  pulse is a sixtieth of a bit, in normal mode and in low-power mode
  alike. The turnaround: the far sender's first frame waits 20 ms past
  the settle; without the wait the first start pulse was missed one leg
  in a few (the first byte read one bit late) - the reading is the far
  half-duplex ENDEC, its receiver still taking this end's UART idle,
  behind its RXINV, for a standing pulse. `irda()` refuses normal mode
  with any prescaler but 1 (25.6.7), and the far chip refuses SIR above
  115200, its chapter's ceiling. This USART has no driver enable (25.3,
  table 148): the pair's RS-485 letter is the far G0's, this board's
  PB13 left an input under its DE.

- **Mute mode from a foreign sender, and ES0298 2.13.3** (`s`): THE
  IDLE-LINE WAKE - RWU set after a burst's first frame drops the rest of
  it, the idle frame wakes the receiver with no IDLE flag, the next two
  bursts whole; RWU written BEFORE any frame does not hold (25.6.4's
  note: on an idle line the bit reads back clear) and all three bursts
  arrive. THE ADDRESS MARK on the far `send_mpcm`, this USART's one width
  of FOUR bits: on an 8-bit word (the mark bit 7) address 5 takes 0x85
  and 0x95 - which the far G0's seven-bit mode tells apart - and on a
  9-bit word (the mark bit 8) every group whose low nibble is 5. ES0298
  2.13.3 STAGED - 8O1 frames into this 8E1 receiver, every one a parity
  error, the control with no mute mode flagging all nine, and the wake
  itself judged (0x85 and 0x95 alone wake the receiver, their data
  flagged): muted by SOFTWARE (RWU written), the first matching address
  woke the receiver with NO PE, the next address with PE; muted by the
  HARDWARE (a non-matching address set RWU), the matching address after
  it woke the receiver WITH PE, every address of the leg flagged, over
  six runs; awake under the address mark, the matching address is
  checked as any frame. The waking addresses' flags are printed, not
  judged: on the desk's die the erratum - and 25.4.7's own note, "the
  receiver does not check the parity of the address data" - is the first
  address after a software mute; the far G0 flags it in every case.
- **`set_baud()` at run time, and two interrupt enables** (`u`, twelve
  runs green): a `Uart` task brought up at 115200 - a rate the far chip
  is not speaking - and moved by `set_baud()` alone, the clock standing
  still, to 9600, 921600 (918367 by the register) and 2 Mbaud receives
  the far `send`'s 64 counting frames whole and in order through its
  ring, and its own frames - 864, 2304 and 5000 of them written into its
  ring as fast as it frees - reach the far receiver gapless and on the
  rate: every one counted, timed within 35 ppm of the divisor's figure
  less the clocks' offset (judged within 200 ppm). TCIE, armed after
  the sixteenth of sixteen gapless frames at 115200, runs its vector once
  173.2..173.8 us after that write - two frame times (173.6 us, 31240
  cycles), the write landing as the fifteenth enters the shifter -
  against a window derived from the listing, the console drained first:
  up to 100 cycles short (the write's stamp a wait's turn and a SysTick
  late) and 150 long (the vector's entry and dispatch to its stamp, and a
  SysTick). LBDIE in LIN mode
  (LBDL eleven bits) takes the far engine's 13-bit break to the vector
  once, the vector's clear leaving no LBD standing.

### The rendezvous's bound

Letter `1`'s three runs are this crystal against the far chip's tracked
core three times over, and two crystals move apart by well under a ppm
in the second the runs take: fitted through EVERY stamp of a run
against the far tracker's captures, the ratio read -7.68..-8.13 ppm over
25 runs of 40000 frames and -6.95..-8.85 over 90 runs of 4000, the
fit's own noise in both. So two figures differ by the far measurement's
error alone, and that error is a TIME at each end of the far span,
whatever the span's length - counted and measured with a scratch build
of the far peer that kept every stamp and the tracker's ring behind it:

| the term, per figure | its time | from |
|---|---|---|
| the far stamps: each frame seen at the next turn of a 20-cycle poll, behind the receiver's 1/16-bit start sampling (4 cycles at 1 Mbaud) and up to 5 cycles of DMA on the bus | +-0.45 us (29 cycles of 64.2 MHz) | measured: the stamps' differences on a 20-cycle grid with 3- and 5-cycle extras, the two ends' delays within 26 cycles of each other over 115 windows |
| the far tracker's conversion: exact for its window's mean, the window starting 0.5 to 0.8 ms ahead of the span and stopping up to an interval short of it, the HSI16 wandering hundreds of ppm over such slivers; with the captures' 8-cycle grain | +-0.47 us | measured: -11.6..+8.0 ppm at 40 ms over 90 windows ([../stm32g0/clock.md](../stm32g0/clock.md), "The core against the LSE, tracked") |
| one SysTick handler on a stamp | +-0.86 us | some 55 cycles: the M0+'s entry, the handler's twelve instructions, the return; never seen in 165 windows (one stamp in some six hundred would be) |

Two figures part by at most twice the sum, 3.56 us, and the report's
whole ppm adds one: over 0.4 s that is **10 ppm**, the verdict's bound,
computed from those three times in the suite (`agree_ppm`). Over the 40
ms of a 4000-frame run the same 3.56 us would be 89 ppm, and measured
90 figures of 4000 frames spread -16..+1 (one run of three in the desk's
history at -5/-4/+21): no bound at that length tells two crystals from
an uncorrected RC, whose HSI16 moves between two runs a median 74 ppm
(18 % of 60 pairs under 30, measured over the same windows). At 0.4 s
the HSI moved a median 62 ppm between runs and 8 % of 50 pairs under 10
- a peer that stopped tracking would pass the 10 ppm bound on both
pairs of a run about one time in a hundred and fifty. The three runs
cost 1.2 s.

## The peer: `usart_peer` (the instrument a far board's suite drives)

This stratum's port of the protocol's instrument
(`stm32f4/src/apps/usart_peer.cpp`, firmware 0x0401, the F446RE): one
polled loop on USART1's PA9/PA10 (APB2, 90 MHz), dark until a frame
checks out, a bounded action after every ack. The engine is this
chapter's:

| the chapter's offer | in the peer |
|---|---|
| one data register and the shifter | the echo and the sink polled a character at a time: SR read once a turn, then DR, THEN the echo's DR write - the order the errata's full-duplex parity item asks (a DR write between the SR and the DR read clears PE in full duplex; ES0298 2.13.2 on the F446, its twins in [vendor/README.md](vendor/README.md)) |
| transmit and receive DMA | DECLINED: the polled loop costs a fraction of a frame (below), and a blast is a TXE poll and a store, gapless at 6.4 Mbaud |
| OVER8 | USED where it is closer to the rate (eighths: 90 MHz / k, k >= 8), and alone under the protocol's clk2x flag; 11.25 Mbaud is the ceiling |
| TIM1_CH2 / TIM1_CH3 on PA9 / PA10 (AF1) | USED: THE WAVEFORM ENGINE - the stm32g0 peer's shape on this chip's parts: TIM1 at 180 MHz (APB2's timer clock), DMA2 stream 6 channel 0 (TIM1_CH1/2/3 share it, table 29, one CCxDE at a time), direct mode on half-words, the absolute compares, the pad sampled and the run timed whole; the `stage` op its widest user - a train of frames drawn cell by cell, a pulse inside each, the gaps in sixteenths of a bit |
| HDSEL | USED for the shared wire: the single wire on PA9 (the far G0 swaps its own onto the same wire), open drain on its pull-up |
| the four stop codes | served on this FULL instance (25.4.3 recommends the halves for smartcard mode and forbids them nowhere else) |
| eight- and nine-bit words | 7+P, 8, 8+P and 9 served; 5, 6 and 7 data bits without parity, 6+P and 9+P REFUSED |
| synchronous master | REFUSED: no slave on this USART (25.4.9) and the CK pad, PA8, reaches the far board only through a strap that is not fitted |
| IrDA SIR | IREN to 115200; normal mode at PSC = 1, the one value 25.6.7 allows there, so a receive filter is REFUSED in it; the low-power pulse from the requested width; no line inversion on this USART - the far G0 supplies both |
| LIN, mute, smartcard | the DUT's subjects |

The time base is the crystal: the ST-LINK's 8 MHz in bypass through the
PLL, a DWT cycle and a TIM1 count each 2/15 of a 24 MHz tick, and a
`send` or `blast` states the rate its divisor gives on it (the Report's
aux16 with `report_rate_stated`: 90 MHz over BRR, or over 8 x mantissa
+ fraction at OVER8, 0 where that is exact). On
the shared wire THE REPLY'S OWN ECHO LANDS AFTER TC: the HDSEL receiver
raises RXNE for the frame it just sent a fraction of a bit after the
transmitter's TC, so a flush at TC left it standing and the loop
answered its own echo inside the DUT's next frame (measured: the DUT's
frames corrupted from their fifth bit, two of every three); the peer
now waits for that echo, two bit times at most, before it flushes. **The
cost**: the echo's clean character is 24 instructions with no call
(release listing) - the SR load and its tests, the DWT stamp, the DR
load, the DR store and the count - some 35 cycles against the 281 of a
6.4 Mbaud frame. The engine's floor: an interval of 8 counts (44 ns)
played, of 6 the compare was written after the counter passed it; 12 is
the floor the peer keeps.

## Not covered yet

Driver gaps:
- Nine-bit words through the TASK (the resource's `write_word`/
  `read_word` speak them; the rings carry bytes) - declined, as on the
  other strata.
- A gap in a run the epoch did not move for. An overrun is counted when it is seen, and the
  frame in DR is still to come ahead of the gap, so a consumer that looks in
  between sees `rx_skips()` move at the first look and not at the run that holds the gap: 45 to
  138 of some 450 gaps a leg under letter `g`'s consumer on the edge, 426 to 649 of 567 to 842
  with RXNEIE left armed, where a thread held out rarely looked in between.
  `util/line_reader.hpp` can then hand a line with that gap in it. Moving the epoch again at
  each look until the stream has passed the gap does not close it (36 and 57 in a run), and why is not known.
- Bytes out of order under a ring armed low: a consumer reading during a starved leg saw them in one
  control leg, on an image before the wait for a frame came down; 0 of 30 such legs on the final image.
  The cause is not known, so that is a rate and not a proof.
- A parity format through the receive engine - declined: the stream
  moves DR a byte at a time, so an eight-bit frame's parity bit never
  reaches the ring and the errata's full-duplex parity item could not be
  answered from the word; keeping it would take half-word transfers, a
  ring twice the size, and a check per byte in the consumer.
- A wake from Stop: this USART has no wake unit (the G0's WUF); the
  power chapter says what a Stop does to a pending receive.
- The receive errors' COUNTS under the engine are bounded, not exact
  (above): exact counts would need the CPU's read of DR, which the
  engine's rule forbids - declined.

Implemented, not bench-verified (every mode of the resource beyond the
transport - each waits for the wire or the peer that measures it): the
smartcard (no card on the
desk), the synchronous clock (a timer capture on CK - the timer
chapter's ruler), CTS/RTS flow control and the CTS interrupt enable (a
peer that asserts CTS, and the link carries no CTS wire: USART1's CTS
pad, PA11, reaches no wire of the link), the instances beyond USART1,
USART2 and USART6 driven on the F446 and the consoles' USART1 and USART3
(UART4/5/7/8 compiled on every header that has them, none driven), the
OVER8 and frame-format legs on the other three boards (the loop's pad is
surveyed on the Nucleo-F446RE alone), `tx_room()`, `tx_drained()`
and `in_handler()` (letter h, run on the Nucleo-F446RE alone), and the
word's parity check against the residual race of the full-duplex parity
item on the F429, F411 and F469 - the race is measured on the
STM32F446RE alone; letter `p` on each of those parts, against a far board's
`usart_peer`, would measure it. The
receive engine's count of a held vector's two marks is in
[dma.md](dma.md)'s list, with the letter that would measure it.

Implemented, not bench-verified: a seven-bit frame's byte without its
parity bit. With UartOptions::parity the interrupt receiver hands on the
format's data bits alone - a 7E1 or 7O1 frame's parity bit is DR's bit 7
(RM0390 25.6.2), taken off with one more shift of the parity check
`init()` keeps; a port without the option refuses a parity format, and a
port with a receive engine cannot carry the option, so no other port
meets a seven-bit frame. Two-board letter `5`'s last leg sends 32 7E1
frames whose parity bit is a one, first into the resource polled with no
mask, judging the raw word 0xDB (the parity bit as bit 7, the fact the
mask stands on), then into the task, judging every byte as sent; its
runs on the STM32F446RE against an STM32G0's `usart_peer` would measure it.

Implemented, not bench-verified, in the peer: the half stop codes as a
SENDER, which no letter judges (its `send_mpcm`, `stage`, `autobaud_tx`,
`brk` and IrDA are the far G0 suite's letters `s`, `5` and `9`, `0` and
`r`).
