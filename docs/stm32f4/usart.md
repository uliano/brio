# USART (STM32F4)

This document is for a programmer who needs a serial port on an STM32F4: the
console a program prints to, a line of commands, a byte stream to another chip,
or one of the protocol shapes the peripheral offers (LIN, IrDA, a smartcard, a
synchronous master, mute mode). `Usart<n>` is the instance, one function per
register fact. `Uart<n, pins, ...>` is the task over it (a task, in brio, is a
driver layer with state of its own, served from its peripheral's interrupt, that
an active object or `print` calls; an active object is a component of a brio
program with its own event queue, served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)): a byte transport with a
transmit ring and a receive ring, the same surface as the other targets', over
which `util/line_reader.hpp` and `print()` run unchanged
([design/serial.md](../design/serial.md) is the stack above it).

The block is version 2 of ST's USART, and its driver and its document are the
version's: **read [../st/usart_v2.md](../st/usart_v2.md) first**, for what the
silicon does, the types and verbs, how the transport is used, the receive side,
the engine slots, the errata and the suite that judges it all. This page holds
what the STM32F4 decides around the block - its instances and what each can do,
its two buses, its vectors, its pads, its DMA cells - and the measurements made
on it.

The smallest use, the console on USART1's PA9/PA10 (the STM32F429I-DISC1 and
the black pill):

```cpp
constexpr brio::UartPins console_pins{
    .tx = {'A', 9, brio::PinFunction::af7},    // USART1_TX (the data sheet's table of functions)
    .rx = {'A', 10, brio::PinFunction::af7},   // USART1_RX
};
using Serial = brio::Uart<1, console_pins>;
constexpr Serial serial;

extern "C" void USART1_IRQHandler() {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}

if (!Serial::init(clock, 115200)) { for (;;) {} }  // after SysClock::init(); false: the rate is out of reach
brio::print(serial, "hello", brio::crlf);
```

`SerialLines` stands for the program's `LineReader` active object, the one that
assembles lines. The version's page says what each line does. What decides
correctness on this family:

- **`init()` after the clock task's** (`SysClock::init()`,
  [clock.md](clock.md)): the divisor is computed from the rate the clock type
  claims for the instance's own bus. A port brought up while the chip still runs
  every bus at its 16 MHz reset rate, under a clock type whose PCLK2 is 90 MHz,
  speaks at 16/90 of the rate asked until the clock task raises the bus. Nothing
  refuses it.
- **The two pads' numbers**, which nothing in the code can check: AF7 for
  USART1 to USART3 and AF8 for the rest, with the exceptions the data sheet's
  table lists.
- **The vector's name.** Every instance has a vector of its own. One left
  unbound is the startup code's weak `Default_Handler`, a silent spin, and the
  port's first interrupt stops the program there.

## Documents of record

RM0090 Rev 22 ch. 30, RM0390 Rev 6 ch. 25, RM0383 Rev 4 ch. 19 and RM0386
Rev 6 ch. 30, one register description in four manuals, whose section numbers
the version's page maps to one another: 25.n here is RM0390's. The data sheets'
alternate-function tables for the pads (DS10693 table 11 for the F446, DS10314
table 9 for the F411, DocID024030 table 12 for the F42x/F43x, DS11189 table 12
for the F469). The errata's nine USART items, the same in ES0206 2.11, ES0298
2.13, ES0287 2.10 and ES0321 2.13, item by item on the version's page; the
sheets of three parts with no board here (ES0182 2.11.2, ES0299 2.10.2, ES0372
2.13.2) carry the full-duplex parity item too ([vendor/README.md](vendor/README.md)).

Code: `stm32f4/usart.hpp`, the family's table of facts and the names, over
`stm32f4/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32f4/usart.cpp` and the units that must
not compile, under `brio check stm32f4`. Test suite: the version's,
`test_st_usart_v2`, which no STM32F4 has run ([../st/usart_v2.md](../st/usart_v2.md),
"The suite"). The instrument for a second board's suite is this stratum's
`usart_peer` ("The peer" below).

## What the STM32F4 decides

**The instances.** USART1, USART2 and USART6 on every part but the F410Tx,
which has no USART6; USART3, UART4 and UART5 from the F405 class on; UART7 and
UART8 on the F42x/F43x, F413 and F469 classes; UART9 and UART10 on the F413
alone. Naming one a part has not got does not compile.

**The name says what an instance has.** A USART has every mode. A UART - UART4,
UART5 and UART7 to UART10 - has no synchronous mode, no smartcard (RM0090 30.5,
table 148) and none of the half stop bits (30.6.5), and no flow control either,
but on the STM32F446, whose UART4 and UART5 have RTS and CTS (RM0390 25.3,
table 148). The verbs and options that need what an instance has not got do not
compile on it. Oversampling by 8 and the one-sample method are every instance's.

**Two buses.** USART1, USART6 and the F413's UART9 and UART10 divide PCLK2,
every other instance PCLK1. The two differ from HCLK at every rate above their
ceilings: 90 and 45 MHz at 180, so the top rate of an instance at 180 MHz is
5.625 or 2.8125 Mbaud with sixteen samples a bit, and twice that with eight.
`set_baud()`, `prepare()` and `commit()` take the program's rate, SYSCLK, and
derive the bus rate: `prepare()` and `commit()` by the clock's own rule for its
prescalers ([clock.md](clock.md)), `set_baud()` from the prescalers in force.

**The DMA's cells.** On this family a request arrives at one or two cells of a
fixed table, controller, stream and channel ([dma.md](dma.md)), and an engine
anywhere else does not compile:

| instance | transmit | receive |
|---|---|---|
| USART1 | DMA2 stream 7 channel 4 | DMA2 stream 2 or 5 channel 4 |
| USART2 | DMA1 stream 6 channel 4 | DMA1 stream 5 channel 4; on the F411 also stream 7 channel 6 |
| USART3 | DMA1 stream 3 channel 4, or stream 4 channel 7 | DMA1 stream 1 channel 4 |
| UART4 | DMA1 stream 4 channel 4 | DMA1 stream 2 channel 4 |
| UART5 | DMA1 stream 7 channel 4 | DMA1 stream 0 channel 4 |
| USART6 | DMA2 stream 6 or 7 channel 5 | DMA2 stream 1 or 2 channel 5 |
| UART7 | DMA1 stream 1 channel 5 | DMA1 stream 3 channel 5 |
| UART8 | DMA1 stream 0 channel 5 | DMA1 stream 6 channel 5 |

A part class whose table was not read (`usart_dma_placements()` in
`stm32f4/device_tables.hpp` says which were) takes no engine at all.

**A request held behind a closed gate.** `release()` leaves DMAT and DMAR as they
stand and gates the clock. Measured on the STM32F446RE ([dma.md](dma.md), "A released
requester"): a stream enabled on the instance's own cell then takes one item with
the clock still off, and one more when it is opened; after a reset pulse, none.
`init()` pulses the reset before it arms a stream, so the port itself never meets
it; what a program that arms such a stream by hand does first is on the
version's page, "The receive side".

**One bit written alone.** The interrupt enables the transport moves one at a
time go through the Cortex-M4's bit-band alias of CR1 (RM0390 2.2.5): one store,
which no handler can split.

## The names

`stm32f4/usart.hpp` gives the version's templates the names a program writes -
`Usart<n>`, `Uart<n, pins, ...>`, `UartOptions`, `UartFormat`, `UartBits`,
`UsartFlag`, `MuteConfig`, `IrdaConfig`, `SmartcardConfig`, `UsartSyncConfig` -
with this family's vocabulary in them: `UartPins` (a `PinSel` per direction),
`PinSpeed`, `DmaPriority` (the stream's PL). The engine slots take
`stm32f4/dma.hpp`'s `DmaTxEngine` and `DmaRxEngine` ([dma.md](dma.md)). A receive
ring under an engine is at most 32768 bytes, the largest power of two a stream's
count holds.

## Bench findings

Measured on the Nucleo-F446RE at 180 MHz unless a line names another board,
on this driver before its registers were described and its suite written; no
STM32F4 has run it since. The transmit engine then sent the ring's last byte
too, and its completion raised the transmit edge; today the USART's vector does
both ([the version's page](../st/usart_v2.md), "The engine slots"), one entry of
it a run that these figures do not hold. They are what the silicon did, and no program of the
tree repeats them but `bench_stm32f4`, `test_stm32f4_power` and `usart_peer`
where a line names one. A figure said to be judged was held by its
program to a bound derived from the clocks and the instrument; one said to be
printed was only shown.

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
  ([clock.md](clock.md), `test_stm32f4_power` letter `f`).
- The engined console (the F446's USART2 on DMA1 streams 6 and 5): 575 bytes leave through the
  transmit stream in 50 ms where the line's own time is 49, no block
  thrown away. A block start masks the run-time `claim()` alone - from the `cpsid` to
  the `msr PRIMASK` fourteen instructions, the ring's indices, the engine's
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
  register of the USART. The vectors' edge was measured both ways:
  the first bytes reported, not again to a
  consumer that has not drained, `harvest()` asked after them answering
  false, and the next bytes reported once the consumer has drained; a
  consumer asleep for three laps is told once, finds one overrun counted
  at its first look, nothing offered, and the bytes after it whole. And
  `brio stress` with the consumer looking at most once a
  millisecond and only after an edge reads every byte at 115200, 460800
  and 921600: 10688, 30820 and 32200 of as many.

**The single-wire loop** (USART6 on PC6, hearing itself): 256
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
the bench's 2.2 kOhm I2C pull-up besides. PC6 was read free of a pull-up of its
own (the pad driven low, then read with no pull 2 us later) before the first of
the two.

**A loop cannot tell a wrong rate**: both ends share the divisor, so a
divisor twice too large is a loop twice too slow and every byte still
comes back. So 1024 frames were timed out through the
transmit engine against their wire time - 10 x 1024 bit times - on the
cycle counter, which runs off the same PLL as the USART: the crystal's
error cancels, and a run at the divisor asked reads 1000 thousandths and
its fixed cost (some 1700 cycles), never less. The window is derived up
to the figure the next divisor would read, one kernel cycle longer a bit:
1125 at 11.25 Mbaud (a bit of 8 kernel cycles), 1022 at 2 Mbaud (45), so
a neighbouring divisor on either side fails it. Measured 1006 and 1001,
sixteen runs alike. The OVER8 arithmetic is also pinned against the
manual's example at compile time.

**Errors under the engine**: 120 data bytes with 14 breaks
between them, each followed by a clean frame - all 120 delivered intact
and in order, the 14 breaks stored as the 0x00 frames they are, FE
counted 14: no byte taken by a clear. Two breaks back to back count 1,
three count 2. Ten breaks under a thread polling SR as fast as it can:
7 counted. The interrupt receiver drops each break's frame and counts
it (40 of 40 data bytes, FE 10 for 10).

**The ring against copies on its own controller** (DMA2, fifteen runs on the
STM32F446RE): the default ring loses nothing beside four copies at very_high at 5.625 and 11.25
Mbaud; armed low (`rx_priority`), it loses nothing alone - judged, the control that makes a loss
beside the copies theirs, the level arbitrating only between requests (RM0390 9.3.5). Beside
two it lost nothing in any leg on the desk, and beside three or four, the copies started by the thread
that feeds the line, 1 to 5 of 4096 frames reach it, with an overrun reported. What two and
three leave it is printed, and the starving four are the stage's control, judged because the
verdicts on a starved ring need it - neither is a promise: 9.3.5 grants the higher level first
while its request stands, and whether the copies leave the ring a turn within a frame is this
controller's timing (the same with a wire as the sender, below). The vector is quiet after every starved leg (the overrun with nothing to
take, above). Inside such a leg it takes 4 entries, the wait for a frame down after the
third, the thread at most 2661 cycles late. With RXNEIE left armed the same legs took 31000 to 137000
entries and the thread up to 28300 cycles late, which is also what kept its copies from starting.
Every leg was held to a bound from the vector's states: one for the port coming up, five
a stream mark, four a burst, the line falling idle (a store seven bits late), two a look.

The same copies as a load that does not end, started from a timer's vector so the thread cannot
end it by being held out: the thread feeds its 4096 frames and ends the load, every run.
Read at the end, 4 to 6 entries a leg, against 68000 to 71000 left armed, where only
the handler's own bound of a tenth of a second ended the load. With a consumer told by the edge, one entry a look
while the ring stays starved: 5540 to 5815 entries over 3993 to 4103 looks, the
thread at most 3308 cycles late, 563 to 751 frames delivered and the rest behind counted overruns.

**`tx_idle()` is the wire's**: never before the last stop
bit's end, its contract (TC rises there, 25.6.1). Its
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

**The burst edge from the vector** (nothing polled): every
burst of one frame told; a burst of 16 at 1 Mbaud told 1954 cycles after
its last stop bit (1.0 frame) with two USART interrupts and none a byte;
four laps of a 64-byte ring with no silence read whole on the lap's
marks, nine stream interrupts.

**The transmit room and edge are exact** (at 1 Mbaud, ten runs
alike): a run of 48 written with interrupts masked leaves `tx_room()` at
463 of the 512-byte ring's 511 under both transmitters - under the mask
neither the TXE handler nor the transmit stream's completion can release
a byte, so the figure is exact and no bound is derived - and at 511 again
once `tx_idle()` turns true (within its bound of 10 ms, twenty times the
run's 480 us on the wire), the 48 frames heard back whole on the loop.
`tx_drained()` reads false after `init()`, false under the mask, true
once after the wire time and false on the read after it, on both. Read
in the USART6 vector's glue instead, three masked writes gave three
edges there and none left for the main context. The platform's
`in_handler()` read true in that vector and false in the main context
and under a critical section, where PRIMASK is set and IPSR still zero.

**The cost** (`bench_stm32f4` letter `u` on the same loop; each line raw,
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
cycles a frame) the interrupt receiver keeps up in an unmetered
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

**`write_bulk()` copies with `memcpy` where it pays** (`copy_crossover`, 12
bytes): a run of 12 bytes or more takes the runtime's `memcpy` whatever the
alignment of its two ends - on this core one leaf that reads the source at any
offset ([design/runtime.md](../design/runtime.md), "The copy across
alignments") - and a shorter one the four-instruction byte loop. At 180 MHz the
loop is 6 cycles a byte, 49 for 8 bytes, 73 for 12 and 97 for 16; `memcpy`
takes 56, 56 and 64 with the two ends aligned alike, 55, 62 and 64 with the
destination a byte past a word: from 12 bytes it is ahead at either alignment,
and at 8 the loop still is, by 6 and 7 cycles.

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
never reaches** ([dma.md](dma.md), "A clear ahead of a beat";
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

**The transport does not reach it.** Read to its end in `st/usart_v2.hpp`, the stream stops in two places:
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

### Against a far board: an STM32G0B1RE's `usart_peer`

Measured with the Nucleo-F446RE's USART1 wired to an STM32G0B1RE's,
CROSSED - PA9 (AF7) to its PA10, PA10 from its PA9 - the far board
running the stm32g0 `usart_peer` (firmware 0x0301), driven IN BAND with
the protocol every architecture on the link compiles
(`avrxt/src/apps/usart_link.hpp`). The far peer's
core is an HSI16 it TRACKS against its LSE crystal (docs/stm32g0/
clock.md, "The core against the LSE, tracked"), so every rate it times
is crystal against crystal - and every rate it SENDS it states (a
`send` or `blast` Report's aux16: its divisor on its tracked core).

- **The rendezvous and the refusal path**: ping, IDENT (kind 0x03,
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
  bound derived from the terms of the measure (this end's stamps, its
  receiver's start sampling, the far tracker's conversion, the clocks'
  figure and three whole-ppm roundings over the 40 ms run) - and measured
  within 7 over six runs (+2216 against +2201 less -8).
- **The baud matrix** on the two dividers' COMMON ladder: this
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
  from it, the 57 at 9600). The rates are not judged: the terms of
  the two crystals' measure, a time at each end of the span, bound 18 ppm over the 0.9 s of
  the 9600 rung for either, and the desk read -19 and 57 there, so the
  slow rungs carry a term no written figure bounds; and
  1024 frames whole through the interrupt receiver and through the
  receive engine (DMA2 stream 2 channel 4) at every rung - OVER8's task
  above 5.625 Mbaud, the interrupt receiver keeping up at 6.4 Mbaud, 281
  cycles a frame.
- **The frame matrix** at 115200: 8N1, 8E1, 8O1, 7E1, 7O1, 9N1,
  8N2, 8N0.5 and 8N1.5 echoed by the far chip; 7N1, 6E1 and 9E1 skipped
  (M counts the parity bit: no word length for them here); the half stop
  bits timed as LENGTHS by the far receiver, 19 and 21 half bits within
  25 ppm of an 8N1 run.
- **The receiver's errors from a foreign sender**: odd parity into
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
- **THE FULL-DUPLEX PARITY ITEM STAGED** (ES0298 2.13.2 on this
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
  parity besides. Both are judged. A measure of its own says why the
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
- **The far engine's shapes**, the STM32G0B1RE's TIM1: where a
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
- **ES0298 2.13.1 STAGED**: twenty bursts of sixteen frames at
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
  judged. And the far STM32G0 reads THE SAME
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
- **The ring under copies, with a real sender** : the arrangement
  above on USART1's receive engine (DMA2 stream 2), 4096 frames
  back to back from the far chip at 4.27 and 6.4 Mbaud: at its default
  level the ring loses nothing beside up to four very-high copies, word
  or byte beats; ranked low it loses nothing alone (judged, the
  control), nothing beside two copies in any leg on the desk and 2 to 8 of
  4096 reach it beside three (printed, for the reason given there) - every loss
  behind an overrun the ring reports, never a corrupt byte (design/dma.md's
  three copies on this arbiter, now with a wire as the sender).
- **Half duplex against a second board**: this end's HDSEL single
  wire on PA9 (the far PA10) hears the far engine drive it, eight frames
  whole at 9600, 115200 and 1 Mbaud; one open-drain wire between two
  chips - the far G0 swapped onto its PA10 - every frame out heard back as
  itself and answered by the far end at 9600, 115200 and 460800; and the
  wired AND, the far end's 0x00 pulled into this end's 0xFF behind a
  clean trigger frame.
- **LIN both ways**: the far engine's breaks at 19200 - 9, 10, 11
  and 13 bits with LBDL = 0, 10, 11 and 13 with LBDL = 1 - raise LBD
  from ten and from eleven, never one bit short; and WITH LIN MODE OFF
  the same breaks raise LBD from ten bits on (9: none, 10, 11, 13 and
  20: set, each also a 0x00 frame with FE) - the finding above
  staged: 25.4.8 says that with LINEN = 0 the receiver works "without
  taking into account the break detection", and this detector runs
  whatever LINEN says, at LBDL's length - printed, not judged: no
  document says what the flag does with LINEN clear, and brio depends on
  neither answer. THIS END'S BREAK timed by the far receiver, from the
  break to a 0x55 written as SBK clears: 13.99..14.00 bit times in LIN
  mode (thirteen and the one high bit of 25.4.8) and 10.99..11.06 without
  (a frame's ten and the bit of 25.4.1), judged within 0.19 bit of 14 and
  11 - a window derived from the far receiver's sixteenth-bit
  start detection, the far stamps' terms, this end's write behind
  SBK, the crystals and the truncation.
- **IrDA SIR against the far ST ENDEC**, the far G0's TXINV and
  RXINV supplying the one inversion each direction needs (read
  on that chip's pad): THIS ENCODER idles LOW with a HIGH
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
  table 148): so the pair has no RS-485 link driven from here.

- **Mute mode from a foreign sender, and ES0298 2.13.3**: THE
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
- **`set_baud()` at run time, and two interrupt enables** (twelve
  runs): a `Uart` task brought up at 115200 - a rate the far chip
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

The three runs of "Two crystals" are this crystal against the far chip's tracked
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
computed from those three times. Over the 40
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

The driver's own gaps are on [the version's page](../st/usart_v2.md). On this
family:

- **This driver's present form**: "Bench findings" was measured before the
  registers were described and the suite written; no STM32F4 has run it since.
- **The suite on the STM32F469NI**: its application states no pads for the
  32F469IDISCOVERY. Its near instance wants the full class with RTS, CTS and CK
  reachable, and which pads of that board are free is not settled.
- **The instances no board has driven**: UART4, UART5, UART7 and UART8, and the
  STM32F413's UART9 and UART10, compile on every header that has them.
- **The race of ES0298 2.13.2 on the other parts**: measured on the STM32F446RE
  alone, and read in the sheets of the others. The option `parity` answers it on
  every part.
- **A smartcard**, for want of a card.
- **A wake from Stop**: this block has no wake unit.
- Bytes out of order under a ring armed `low`: a consumer reading while the ring
  was starved, its wait for a frame left armed, saw them once; with the wait
  taken down, as the driver does, 0 runs of 30. The cause is not known, so that is
  a rate and not a proof.
- A gap told early under a receive engine (the version's page): 45 to 138 of
  some 450 gaps a leg, under a consumer on the edge beside four copies at
  `very_high`.
- In the peer, the half stop codes as a SENDER, which nothing has judged.
