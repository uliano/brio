# SPI and I2S, version 1 of WCH's block

This document is for a programmer who talks to a device over SPI from a CH32 -
a display, a converter, a flash memory, several of them sharing the wires - or
who makes the chip a client that another host clocks. It covers the block the
CH32V003, the CH32V006, the CH32V203, the CH32V303 and the CH32X035 carry:
frames of 8 or 16 bits, one buffer each way, no FIFO, a hardware checksum, and
on some parts of the CH32V303 the I2S audio interface over the same registers.
What a family decides around the block, and every figure measured on one of its
chips, is on the family's page: [CH32V00x](../ch32v00x/spi.md),
[CH32V203 and CH32V303](../ch32vx03/spi.md), [CH32X035](../ch32x035/spi.md).

A program includes its family's header and writes the family's names. The
smallest use, a device that owns its bus:

```cpp
#include "ch32v00x/spi.hpp"              // or ch32vx03/spi.hpp, ch32x035/spi.hpp

using Bus = brio::SpiHost<1>;            // SPI1 on its first column of pads
using Cs  = brio::Pin<'C', 1>;

Cs::output(true);                        // the select, parked high
(void)Bus::init(clock);                  // no ceiling asked: nothing to refuse

const uint8_t cmd[1] = {0x9F};
uint8_t id[3] = {};
Bus::Request r{};
r.cs      = Cs::ref();
r.cmd     = brio::lend<brio::Lease::reply>(cmd);
r.cmd_len = 1;
r.rx      = brio::lend<brio::Lease::reply>(id);
r.len     = 3;
r.mode    = brio::SpiMode::mode0;
r.clock   = brio::SpiClock::div16;
r.engine  = brio::SpiEngine::polled;
(void)Bus::start(r);                     // a polled request has ended on return
if (Bus::status() == brio::spi_ok) { /* id holds the answer */ }
```

`clock` is the program's clock object, whose own `init()` has run. `init()`
opens the block's clock gate, resets it, hands it the pads and leaves it
enabled as a host. The request names its device's select pin, which the host
pulls low for the transaction and releases after it, a command phase and a data
phase, the mode, the rate - a division of the block's bus clock - and the
engine that is to run it. What decides whether this works: the select driven
high before anything else, the mode and the rate the device's data sheet wants,
which nothing here can check, and `status()` read before the buffer is.

A bus that several active objects share is a `SpiBus` (util/spi_bus.hpp) over
the same host: a client posts the request and gets an `SpiDone` back ("How to
use it" below, [design/spi-bus.md](../design/spi-bus.md)).

## Documents of record

Four reference manuals describe the block, in the same words but where this
page says so. A section cited by number alone is the first one's:

| Manual | Chapter | Parts |
|---|---|---|
| CH32FV2x_V3xRM V2.3 | 20 (20.2 the SPI, 20.3 the I2S, 20.4 the registers) | CH32V203, CH32V303 |
| CH32V00XRM V1.5 | 16 (16.2, 16.3) | CH32V006 |
| CH32V003RM V1.9 | 14 (14.2, 14.3) | CH32V003 |
| CH32X035RM V1.8 | 16 (16.2, 16.3) | CH32X035 |

20.4.1 is 16.3.1 and 14.3.1 in the others, and so on up to 20.4.7.

Code: the driver [brio/wch/spi_v1.hpp](../../brio/wch/spi_v1.hpp), the
registers' description
[brio/wch/regs/spi_v1.hpp](../../brio/wch/regs/spi_v1.hpp), the names a program
uses [brio/wch/spi_names.hpp](../../brio/wch/spi_names.hpp), and a table for
each family, its `spi.hpp`. The register map is the one the STM32F1 has, with
one register more and one bit more; the flags are not cleared the same way, and
nothing here was tried on an STM32.

**This form of the driver has not run on silicon.** The measurements this page
and the families' quote were made on the same sequences with 16-bit accesses to
the registers; the driver reaches them as 32-bit words, the upper half
reserved. No manual forbids it.

## What the silicon does

- **One buffer each way** (20.2.1). A frame written while another shifts
  follows it with no gap. The receive buffer holds one frame: a frame that ends
  while the one before it stands unread is lost, and OVR says so (20.2.7).
- **RXNE rises after the last clock edge**, in all four modes, on all five
  parts (measured). So when a frame has been read the wire is at rest, and the
  host waits for nothing before it raises the select.
- **TXE says that the buffer has moved into the shifter**: at the write for a
  host at rest, and for a client at the frame's first sampling edge.
- **BSY** is high from a host's first frame to the end of its last. On the
  CH32X035F8U6 it falls a few cycles before that last frame is in the data
  register; on the CH32V006F8U6, the CH32V203C8T6 and the CH32V303CBT6 it does
  not; on the CH32V003 it was not measured. A host that only receives clocks for as
  long as it is enabled, so there BSY never falls. An I2S host that receives
  keeps it low throughout (20.3.6.1). `Spi<n>::disable()` knows the second case
  and `I2s<n>::disable()` the third.
- **A receive-only host starts at the enable** and stops at the disable; the
  frame under way completes (20.2.4).

**Three flags do not fall the same way on every chip:**

| Flag | The manual (20.2.7) | What was measured |
|---|---|---|
| OVR | a DATAR read, then a STATR read | so on the CH32V203C8T6, CH32V303CBT6 and VCT6, where that STATR read still shows it, and on the CH32V006K8U6; on the CH32V003F4P6 and the CH32X035F8U6 a DATAR read clears it, after a STATR read that showed it |
| MODF | a STATR access, then a CTLR1 write | on the CH32V203C8T6 only with no other access to CTLR1 or CTLR2 between the two; on the CH32V303CBT6, CH32V006F8U6 and CH32V003F4P6 with one as well |
| CRCERR | a zero written to it | so, on the CH32V203 and the CH32V303 |

`flush_rx()` reads STATR, DATAR and STATR, which is right on all five parts,
and `clear_mode_fault()` puts nothing between the two steps. A mode fault
clears SPE and MSTR: the host is a client, disabled, until it is configured
again.

**The DMA channel is the request.** Each instance's two requests are wired to
two channels, and an engine named on any other does not compile. A request that
rises while its channel is off is held and served when the channel is next
enabled (measured on the CH32V006 and the CH32V203); the block's reset drops
it. So the host programs both channels first and raises the two requests
after them in one store.

**The high-speed read** (HSCR, 20.4.10) samples MISO later, for a client whose
answer reaches the host too late at the top rate. With its bit set the rates
are another ladder, the bus clock over 2, 3, 4 and so on up to 9 (measured on
the CH32X035F8U6; 20.4.1 gives it for some lots of the CH32V30x). The bus clock
over 2 is the one rate both ladders have, so the driver sets the bit at that
rate alone and puts it down before it writes another. In three of the four
manuals the register is write-only: the driver keeps a copy of it.

**The manuals contradict themselves** in two places. They number the four modes
in more than one order; `SpiMode` is Motorola's numbering, CPOL times two plus
CPHA, and the pads were seen to follow it. And they ask CPOL = 1 of a client
that sends, which is so on one part of the five ("The client" below).

## Types and verbs

`SpiMode`, `SpiRole`; `SpiClock`, `div2` to `div256`, with `spi_division()`,
`spi_sck_hz(bus, code)`, and `spi_rate_for(bus, hz)`, the fastest code at or
under a rate, or nothing when even the slowest is faster (`SpiRateOf<bus,
hz>::clock` is the same as a constant); `SpiDataSize`; `SpiNss`, who drives the
select; `SpiDirection`; `SpiConfig`, one configuration of the block, and
`spi_config_valid()`; `SpiFlag`, the flags `status()` and `isr()` answer in;
`SpiPins`, four pads and the column of the pin remap they belong to.

**`Spi<n>` is the resource**: every register and flag as a verb, and it decides
nothing. `configure()` writes a configuration with the block disabled, keeping
the interrupt enables, and answers false for one the block has not: the
checksum outside full duplex or with a zero polynomial, the select as an output
of a client, the high-speed read of a client or at a rate other than `div2`,
open-drain outputs on a part without them. `configure<cfg>()` refuses the same
while the program compiles. `disable()` lets the last frame out before it
clears SPE; it is not for a host that only receives, which `stop_receive_only()`
stops, answering the last frame. Then the data and the flags, `flush_rx()`, the
three errors with their clearing sequences, the checksum (`crc_next()` at once
after the last frame is written), `software_select()`, `half_duplex_output()`,
`high_speed_read()`, `dma_requests()`, the three interrupt enables, and
`isr()`, which answers the flags that are up and enabled and clears nothing.

The verbs that change CTLR2 mask interrupts around one load and one store:
that register holds the enables, and a vector may drop one of its own while the
main context changes another.

**`SpiHost<n, pins, TxEngine, RxEngine, Placement>`** is the engine `SpiBus`
drives. `init(clock, cfg)`, or `init(clock, max_sck_hz)`, answers false when
even the slowest division is over the ceiling, and then no pad is driven.
`start()`, `status()`, `busy()`, `recover()`, `release()`; `dma_isr()`, or
`dma_rx_isr()` and `dma_tx_isr()`, and `error_isr()` for the vectors; `prime()`,
which configures for a request to come; `bit_order()`, `pad_speed()`,
`clock_for()`, `sck_hz()`, `claim_nss_pad()`; `has_dma`, whether engines are
bound.

**`SpiClient<n, pins>`** is the other end: `init()`, `enable()`, the per-frame
verbs `write()`, `writable()`, `poll()`, the runs `answer()`, `exchange()` and
`receive()`, `selected()`, `drive_output()`, `isr()`, `release()`.

**`I2s<n>`** is the resource in its audio face, on the parts that have it.

## The host

### A request in the loop

`SpiEngine::polled` runs the request inside `start()`, at any length and on
every host. It needs no engine and no vector, and interrupts stay enabled.
Under the cooperative kernel every other active object waits for the whole of
it.

- **With nowhere to put what comes back** (`rx` null, and every command phase)
  the loop writes on TXE and reads nothing, so the wire runs without a gap as
  long as the core keeps up. At the end it waits until the wire is at rest and
  empties the receive buffer.
- **With a receive buffer** one frame is in flight at a time. A second one
  written ahead would be lost whenever an interrupt held the loop for longer
  than a frame, and no driver can bound the interrupts of a program. The host
  owns the clock, so here such an interrupt is a pause on the bus and nothing
  more. The price is a few cycles a frame, on each family's page. The loop
  empties the receive buffer before its first frame, three register accesses a
  request: where BSY falls before a write's last frame has landed (above), a
  frame that came behind the write's back would otherwise be read as the first,
  and the request would end `spi_ok` with wrong bytes.

Every wait is a count of polls derived from the rate in force: twice the time
of the request's frames and 256 polls more. When it runs out the request ends
`spi_stalled`.

### A request on the engines

`SpiEngine::dma` runs the request on the two DMA engines the host names, at any
length. `start()` returns with the block under way, and one interrupt, the
receive channel's, ends it. The program binds three vectors and posts the end:

```cpp
using Fast = brio::SpiHost<1, brio::spi1_default_pins,
                           brio::DmaTxEngine<3, uint16_t>, brio::DmaRxEngine<2, uint16_t>>;
using Arb = brio::SpiBus<Fast, Platform, 4>;
static_assert(Fast::has_dma);

BRIO_CH32_VECTOR(dma1_channel2_handler) {            // the receive channel: the end
    if (Fast::dma_isr()) { brio::post<Arb>(brio::TransferDone{Fast::status()}); }
}
BRIO_CH32_VECTOR(dma1_channel3_handler) {            // the transmit channel: an error alone
    if (Fast::dma_isr()) { brio::post<Arb>(brio::TransferDone{Fast::status()}); }
}
BRIO_CH32_VECTOR(spi1_handler) {                     // a frame lost, a mode fault
    if (Fast::error_isr()) { brio::post<Arb>(brio::TransferDone{Fast::status()}); }
}
```

The engines of the CH32V203 and the CH32V303 name their controller first,
`DmaTxEngine<1, 3, uint16_t>`. A vector left unbound is the startup code's spin
loop at its first interrupt; `brio check` looks for it in every image.

- **A command phase in front of a data phase runs in the loop**, inside
  `start()`, and the data on the engines: a command is short, and a block of
  its own would cost a second launch and a second interrupt. A command alone is
  the engines' block.
- **Engines of `uint16_t` carry both widths**; engines of `uint8_t` carry
  frames of 8 bits.
- **The receive channel has the higher priority.** The receive buffer holds one
  frame, so a receive channel that waits too long loses one, where a transmit
  channel that waits only stops the clock. A frame lost that way would leave
  the receive count short for ever; it raises OVR, and the block's error
  interrupt ends the request.
- **The core stays awake while a block runs** wherever Sleep stops or
  slows the DMA, which is every part but the CH32V006: the kernel's `idle()`
  knows it.

### What is refused

A refusal is `spi_rejected` with `start()` answering true at once, nothing on
the wire, no pad touched:

- any request while a block of this host's own is still on the engines. This
  one is in `start()`'s returned value alone: `status()` belongs to the block;
- a request naming the engines on a host that has none;
- frames of 16 bits over engines of `uint8_t`, or in a buffer at an odd
  address;
- on DMA1 of a CH32V303, a buffer that crosses a 64 KB boundary
  ([../ch32vx03/dma.md](../ch32vx03/dma.md));
- a `cs_setup_us` the clock cannot time (below).

A request with no command and no data ends `spi_ok`, and no pad moves.

### How a request ends

When `start()` answers true, or a vector's body does, the last clock edge is
past, the select is high and so is the D/C line - after a failure too.

| `status()` | What happened | What the host has done | What the program does |
|---|---|---|---|
| `spi_ok` | every frame moved | - | reads its buffer |
| `spi_rejected` | one of the refusals above, or the arbiter's queue was full | nothing | changes the request, or posts it again |
| `spi_stalled` | a flag never came within the count of polls | released the select and then reset the block | judges the device; the next request starts clean |
| `spi_dma_fault` | a DMA transfer error, a frame the receive channel lost, a mode fault | released the select, put the channels away; the next request resets the block before anything moves | the same |
| `spi_timeout` | the arbiter's own limit passed | the arbiter has called `recover()` | the same |

After a failure the program calls nothing. `recover()` is for a request that
never ended: it releases the lines, puts the engines away and resets the block.
It answers false when the block's clock gate is closed. A reset does not open a
gate, and the host leaves a block behind a closed one alone; the reset stays
owed.

A program that drives the select itself (`cs` null) calls `prime()` before it
pulls the select low: a change of mode moves the clock's idle level, and a
reset owed is paid there.

### The select's setup time

`cs_setup_us` is the time the device wants between its select and the first
clock edge. The host asks the clock whether it can time it before anything
moves, and refuses the request if not: the kernel's tick not started, a dynamic
clock's rate not settled, or a setup of a whole tick or more. The setup is at
most 255 us and a tick is a millisecond, so the last happens below 256 kHz of
core clock alone.

The question is asked again as the wait begins. The answer differs only when a
clock change falls between the two, which neither the arbiter nor a cooperative
program allows; an active object that calls `start()` itself under the
preemptive kernel is named among the voters of the clock change
([design/spi-bus.md](../design/spi-bus.md)). Refused there, the request has its
select released and nothing was clocked.

### When the clock changes

A host used with a `DynamicClock` is one of the clock's users
([design/clock.md](../design/clock.md)), and `init()` does not compile when it
is not. A request's rate is a division, so it follows the bus by itself; the
host works out again the ceiling's division and the count of polls.

- `prepare()` answers `busy` while a block is on the engines, `cannot` when
  even the bus over 256 would be above the ceiling, and `ready` for a host that
  does not hold the block.
- `commit()` at such a rate leaves the slowest division, never none.
- `fail_over()`, after a crystal has died, ends a block under way and answers
  false when the ceiling could not be kept. `clock_lost()` says that one was
  cut.

## The client

The host sets the pace, and what the client decides is what stands in the data
register when the next clock comes. It is **one frame ahead**: the buffer moves
into the shifter at a frame's first sampling edge, so answer k + 1 is written
during frame k, and the first one before the host pulls the select.

```cpp
using Peer = brio::SpiClient<1>;
Peer::init(clock, {.mode = brio::SpiMode::mode3});     // false: this part does not answer so
const auto run = Peer::exchange(std::span<const uint8_t>(answers),
                                std::span<uint8_t>(heard), spins);
if (run.end == Peer::RunEnd::closed) { /* the host closed after run.count frames */ }
```

**Which client answers** is a fact of each part. A configuration that would
answer wrong is refused; a listener, `drive_output = false`, is served in every
one.

| | answers in | measured on |
|---|---|---|
| CH32V003, CH32V006 | modes 2 and 3 (CPOL = 1, as the manual asks) | CH32V006K8U6: in modes 0 and 1 a window whose first answer bit is 1, opened with MOSI low, came one bit off at both ends |
| CH32V203, CH32V303 | every mode, both bit orders | CH32V203C8T6, CH32V303VCT6 |
| CH32X035 | every mode, most significant bit first | CH32X035F8U6: with the least significant first its MISO never moves |

**The runs** serve a transaction in one polled call: `answer()` writes and
reads nothing, `exchange()` does both, `receive()` reads and answers nothing.
Each raises SPE, waits for the select to fall, and ends `complete`, `closed`
when the host raises the select first, or `stalled` when the budget of polls
the caller gave has run out. The frames are `uint8_t` or `uint16_t`. The runs
are always inline, so the program chooses where they are: from a flash with
wait states the fetch is what bounds them, and each family's page has the rates
they keep.

`receive()` takes a frame already in the buffer as its first, so that a host
quicker than the client loses nothing. One left by a window that went on after
the run before had ended is taken too: when the line is known to be quiet,
`Spi<n>::flush_rx()` before the run drops it. A window shorter than the time an
interrupt holds the core is known to `receive()` and `exchange()` by the frame
it left in the buffer; `answer()` does not see it.

On the CH32V203 and the CH32V303 a run takes the close from two reads in a row
of a high select: on a cable between two boards the pad was seen to read high
for an instant inside a window.

**A client served by interrupts** reads the frame at RXNE, and only then writes
the next answer: on the CH32V006K8U6 a read of the data register in the last
bit of a frame, as the answer moved into the shifter, lost that answer.
`exchange()` keeps its reads in the middle of a frame for the same reason.

**With no select pad** a client uses `SpiNss::software`: `init()` leaves it
selected, and on a bus it shares `select(false)` comes before `enable()`. A run
then ends on its count or its budget, and a select pad its `SpiPins` name all
the same is left to the program, by `init()` and by `release()`. Named with a
hardware select and no pad in its `SpiPins`, it still obeys the pad of its
column, whatever drives that.

## The I2S

`I2s<n>` compiles where the part's data sheet counts an I2S: SPI2 and SPI3 of
the CH32V303RC and VC ([../ch32vx03/spi.md](../ch32vx03/spi.md)). It shares
with `Spi<n>` the clock gate, the reset, the vector, the pads' column and the
two DMA requests. `configure()` takes the block over, whatever face it had.

- Four standards, PCM with a short or a long frame; data of 16 bits in a
  channel of 16 or 32, and of 24 or 32 bits in a channel of 32. A wider datum
  in a channel of 16 is refused, the block making it 32 without saying so
  (20.4.8). A datum over 16 bits is two accesses, the high half first.
- The host divides SYSCLK by the bit clocks of a frame and by 4 to 511 on top:
  `i2s_prescaler_for()` finds the divider
  nearest to a frame rate and `i2s_fs_hz()` says what it makes.
- `isr()` answers the flags of this face, and `underrun()` clears the one it
  reads, a STATR read being its clear (20.3.7.1).
- **A client is enabled with WS at rest**, before its host or between two
  frames: it finds the frame by an edge of WS, and the manual does not promise
  what one that joins inside a channel hears.
- **A receiver is stopped by the program.** `i2s_receive_stop()` says after
  which half-word and how many bit clocks later I2SE may fall (20.3.4.3).
- A transmitter's first word may be written before `enable()`: TXE reads 1
  there and the word is the first on the wire (measured on the CH32V303VCT6;
  20.3.6.2 says TXE is 0).

```cpp
constexpr auto pre = *brio::i2s_prescaler_for(brio::i2s_clock_hz(clock), 48'000, false, false);
using Out = brio::I2s<2>;
Out::bus_clock(true);
Out::reset();
(void)Out::claim_pads<brio::i2s_default_pins<2>>(brio::I2sMode::host_transmit);
(void)Out::configure({.mode = brio::I2sMode::host_transmit, .div = pre.div, .odd = pre.odd});
Out::enable();                           // then Out::data() at each TXE, the left channel first
```

## The pads

The four pads are one column of the pin remap: a program names a whole one
(`spi1_pins_for(code)`, `spi_pins_for(n, code)`), and a pad the package does not
bond, or joins with another where it would be driven, does not compile. MISO may
stay out on a bus that is only written.

On the CH32V203 and the CH32V303 a pad has a slew class, and on a bus of wires
it is a matter of correctness: a fast edge of a data line couples into the clock
beside it, and the far end counts one edge too many. `pad_speed()` names it, on
the host for SCK and MOSI and on the client for MISO. The CH32V00x and the
CH32X035 have one class each. The CH32X035 has an open-drain mode of the block's
own (`Config::open_drain`).

## How to use it

A bus shared through the arbiter, a device that wants 8 MHz at most, the data on
the engines. `Fast` and `Arb` are those of "A request on the engines":

```cpp
if (!Fast::init(clock, 8'000'000)) { /* the slowest division is faster than that */ }

Fast::Request q{};
q.cs      = Cs::ref();
q.cmd     = brio::lend<brio::Lease::reply>(cmd);
q.cmd_len = 1;
q.tx      = brio::lend<brio::Lease::reply>(pixels);
q.len     = 64;
q.clock   = brio::SpiClock::div2;        // clamped to the ceiling
q.reply   = brio::reply_to<MyAo, brio::SpiDone>();
q.engine  = brio::SpiEngine::dma;
brio::post<Arb>(q);                      // returns at once; the buffers stay lent

// In MyAo's dispatch, on the reply:
//     [](const brio::SpiDone& d) { if (d.status == brio::spi_ok) { ... } }
```

`Arb` is in the kernel's list of active objects, `cmd` and `pixels` are static
storage: they are lent until `SpiDone` arrives. A channel that never completes
leaves the bus busy for ever unless the arbiter has a limit,
`brio::SpiBus<Fast, Platform, 4, brio::BusPassThrough, ticks>`.

**Which engine to name.** The loop costs the core the whole of the request, the
engines a fixed time whatever its length. So a few frames at a fast rate cost
the core less in the loop, and everything else less on the engines; each
family's page gives the length at which the two cross, rate by rate. Nothing in
the host reads it. A program whose other active objects must run meanwhile names
the engines whatever the length.

**A display's D/C line** is the request's `dc`: low through the command phase,
high from its last clock edge.

## The suite

One suite judges the driver for every chip that carries the block:
`test/wch/spi_v1_suite.hpp` for the SPI and `test/wch/i2s_v1_suite.hpp` for the
I2S. It is written against the manual and the registers' description. **No board
has run it: it has run on the block's model alone.**

Most of these parts have one SPI, so the SPI's suite asks for one instance and
one wire, MOSI to MISO on the same board. A host hears itself over it, and at
the slowest rate the core reads the pads bit by bit. A client is clocked by the
kernel's tick, which moves the select, the clock and MOSI by turning the pulls
of their pads.

| Letter | What it judges |
|---|---|
| `a` | the reset values, every writable bit, the clock gate; no wire |
| `b` | the bits each verb writes and takes back, `configure()`, what is refused |
| `c` | a host's frame on the pads, in the four modes, both bit orders and both widths |
| `d` | a host's flags, `isr()` under each enable, the overrun and its clear with no look at the flag before it, `disable()` with a frame under way |
| `e` | one line both ways, and a host that only receives; how each stops |
| `f` | the checksum in both widths against a software reference, CRCERR, `configure()` again over a message's sums |
| `g` | the mode fault by both its causes and its clear, the select driven by the block |
| `h` | requests in the loop: every shape, the select, the D/C line and the clock at rest when each ends, nothing left in the receiver by 2048 writes, and a read exact behind a frame left there by hand |
| `i` | a request refused, one with a setup time, one that stalls and the one after it |
| `j` | requests on the engines, what they refuse, and the lines at the end |
| `k` | a frame and an overrun left standing before a block, an address the DMA cannot reach, a frame lost and a mode fault under a block, `recover()` |
| `l` | the ceiling, a clock that changes or falls, the bit order, a second `init()`, `release()` |
| `m` | a client that listens, in the four modes, both orders and both widths; what `release()` leaves |
| `n` | a client's answers, frame by frame, and MISO let go by `release()` |
| `o` | a run the host cuts short, one never selected, a frame already in the buffer, a client with no select pad, one under the software select whose pins name a pad |
| `p` | a client in its interrupt, and its overrun |
| `q` | an enable moved while the vector drops its own |
| `r` | the rates, timed between frames |
| `s` | open-drain outputs, on the CH32X035 |

The I2S's letters want two instances and three wires on one board, CK to CK, WS
to WS and SD to SD: `a` the registers, `b` the pads, `c` and `d` samples from
the host and from the client in every standard and width, `e` the frame rate
timed against 20.3.3, `f` and `g` a client clocked by the program itself, with
its underrun and its overrun, `h` a host's overrun and the way each receiver
stops, `i` both ends in their interrupts, `j` both on the DMA engines.

**On a PC** the wires, the interrupts and the DMA are simulated too, and the
model of the block (`brio/host/sim_wch_spi_v1.hpp`) shifts every frame over the
pads. It follows the manual, and the measurements above where a part does
otherwise, so the suite runs on it as four parts, and it reports every rule of
the manual the driver breaks. The programs there also stage what no board can: a
fault at every beat of a block, a verb interrupted at every access, a closed
clock gate, a select that rings.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_wch_spi_v1 test_wch_i2s_v1)
(cd test && ctest --preset host -R test_wch_)
```

The suites' own strength was measured by breaking the driver on purpose: of 145
changes to it, 111 to the SPI's half and 34 to the I2S's, each a line that a
mistake could leave out or turn round, the suites and the two programs on the PC
tell 139. Four of the other six leave out a wait or a clear that another line of
the same path makes good by the manual's own words: `disable()`'s look at TXE,
in both faces, where BSY stands for as long as the transmit buffer holds
anything; the requests taken down, and the receiver emptied, beside a reset that
does both. The fifth leaves out the wait that ends `stop_receive_only()`, behind
a last frame that is already in: its loss would show on a chip that keeps BSY up
longer than that. The sixth takes the interrupt mask off `fail_over()`, between
the look at a flag in memory and the store behind it: the model takes an
interrupt at a register access alone, so no test on it can fall there.

**On a board** the suites are the applications `test_wch_spi_v1` of the three
families' projects and `test_wch_i2s_v1` of the CH32V303's. Their sources name
the pads, and the two tables below the wires; whatever else stands on a pad the
program drives comes off first, or two outputs fight. `brio flash` writes one and `brio run <board> z` runs every letter and
counts the verdicts.

| The SPI's program on | The wire | The pads it drives | What comes off |
|---|---|---|---|
| CH32V006F8 ([board](../boards/weact-ch32v006f8.md)) | PC6 to PC7 | PC1, PC3, PC4, PC5, PC6, PC7 | the pair's wires on PC5, PC6, PC7 and on PC1, the I2C line with a 1.5 kOhm pull-up |
| CH32V006K8 ([board](../boards/ch32v006k8.md)) | the same | the same | any wire of PC1, PC5, PC6 or PC7 to another board |
| CH32V003F4 ([board](../boards/ch32v003f4.md)) | the same | the same | a jumper from one of them to a LED |
| CH32V203C8 ([board](../boards/weact-ch32v203c8.md)), CH32V303CB ([board](../boards/weact-ch32v303cb.md)) | there already: PA8 to PA6 and PA8 to PA7, PA8 left alone | PA0, PA2, PA4, PA5, PA6, PA7 | nothing; PA2 to PB1 stays on the CH32V203C8. KEY, which ties PA0 to 3.3 V, is not pressed |
| CH32V303VC ([board](../boards/ch32v303-evt.md)) | PA7 to PA6 | the same | the jumper PA6 to PA1, and PA4's wire to the other board's PB12 |
| CH32X035F8 ([board](../boards/weact-ch32x035f8.md), [WCH's](../boards/ch32x035-evt-f8u6.md)) | PA7 to PA6 | PA0, PA1, PA4, PA5, PA6, PA7 | the pair's four SPI wires, PA4 to PA7 |

| The I2S's program on | The wires | What comes off |
|---|---|---|
| CH32V303VC ([board](../boards/ch32v303-evt.md)) | PA15 to PB12, PB3 to PB13, PB5 to PB15: jumpers that stand there | nothing; PB14 to PB4 may stay |

**Printed and not judged**, because the manual does not say or the parts do not
agree: which frame an overrun keeps is judged, and what the next read then gives
is printed; what BSY and the flags read at a frame's end; the last bit received
at rates above the one the desk's wire is asked to be exact at; whether an I2S
client hears its host's first frame, and what one enabled inside a channel hears
before it is switched off and on.

**What it leaves out**: the costs, which each family's page has; a second chip
at the far end; the arbiter, which is judged on its own (`test/test_spi_bus/`);
the slew classes.

## Not covered yet

**Driver gaps:**

- The checksum has no place in a `Request`, nor in the client's runs: it is the
  resource's, driven by hand. A block on the engines with the checksum on is
  followed by it without being asked (measured on the CH32V203C8T6).
- `SpiHost` is full duplex on two lines. A device on one line, or a host that
  only receives, is the resource's.
- The hardware select is not the host's select: SSOE holds the pad low from the
  first frame to the disable (measured), which is no transaction's length.
- The rates of the second ladder - the bus clock over 3, 5 and so on - cannot be
  asked for.
- `SpiClient` has no DMA engines; a program that wants them programs the
  channels itself, as the family's `spi_peer` does.
- There is no audio task over `I2s<n>`, and no extension for full duplex: two
  instances make it, one each way.
- Two `SpiHost` types on one instance under a dynamic clock: the one that is not
  running is taken for the other when both are hosts, and a ceiling it holds can
  refuse a change of rate. A program lists one host type per instance.
- A client's budget of polls is the caller's to size: its clock is another
  chip's.

**Implemented, not run on silicon in this form:** all of it. The suites above
are what would measure it, on a CH32V003 and a CH32V006, which clear the overrun
differently, on a CH32X035, and on a CH32V303RC or VC for the I2S. The master
clock on its pad has been written and read back and never heard by a codec.
