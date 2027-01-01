# SPI / I2S, version 3 of ST's block

This page is for a programmer who needs a device on an SPI bus - a
display, a flash chip, a converter, several of them sharing the four
wires through the bus arbiter ([design/spi-bus.md](../design/spi-bus.md)
is the model) - or whose chip answers on such a bus as a client; the same
block is an I2S audio interface. The block is version 3 of ST's SPI: 4-
to 16-bit frames, 32-bit transmit and receive FIFOs, a hardware CRC. The
STM32G0 and the STM32G4 carry it, and one driver, `brio/st/spi_v3.hpp`,
serves both ([README.md](README.md) says what a version is and how its
description is proven). Section numbers 35.n on this page are RM0444's,
the STM32G0's manual; section 42.n of RM0440, the STM32G4's, is the same
section word for word, bar the implementation table (35.4, 42.4), which
lists each family's own instances.

What a chip decides around the block - which instances it has, their
addresses, clock gates, interrupt lines, DMA requests, I2S clocks and
pads - is on the family's page: [the STM32G0's](../stm32g0/spi.md) and
[the STM32G4's](../stm32g4/spi.md).

A program includes its family's `spi.hpp` and writes the names that
header gives: `Spi<n>` is the instance, one function per register fact;
`SpiHost<n, pins, ...>` the host engine `util/spi_bus.hpp` drives, whose
Request carries every target's fields by name; `SpiClient<n, pins>` the
client role; `SpiPins` the four pads. They are aliases of this driver's
`SpiV3`, `SpiV3Host` and `SpiV3Client` over the family's table of facts,
and a program names neither the classes nor the table.

The smallest use, a device on a bus through the arbiter, the chip
select a GPIO the engine owns for the transaction (the pads and the
vectors' names are the STM32G0B1's):

```cpp
constexpr brio::SpiPins bus_pins{
    .sck  = {'B', 3, brio::PinFunction::af0},   // SPI1_SCK  (DS13560 table 15)
    .miso = {'B', 4, brio::PinFunction::af0},   // SPI1_MISO
    .mosi = {'B', 5, brio::PinFunction::af0},   // SPI1_MOSI
    .nss  = {},                                 // software: the select is a GPIO
};
using Bus = brio::SpiHost<1, bus_pins,
                          brio::DmaTxEngine<1, 1, uint16_t>,   // DMA1 channel 1 out
                          brio::DmaRxEngine<1, 2, uint16_t>>;  // DMA1 channel 2 in
using Arb = brio::SpiBus<Bus, P, 4>;
using Cs  = brio::Pin<'A', 15>;

Cs::output(true);                 // deasserted
(void)Bus::init(clock, 8'000'000);   // 8 MHz ceiling for the whole bus

Bus::Request r{};
r.cs      = Cs::ref();
r.cmd     = brio::lend<brio::Lease::reply>(cmd);
r.cmd_len = 2;
r.rx      = brio::lend<brio::Lease::reply>(rx);
r.len     = 8;
r.clock   = brio::SpiClock::div8;
r.mode    = brio::SpiMode::mode0;
r.reply   = brio::reply_to<Device, brio::SpiDone>();
r.engine  = brio::SpiEngine::dma;
brio::post<Arb>(r);               // returns at once; `cmd` and `rx` stay lent

extern "C" void DMA1_Channel1_IRQHandler() {
    if (Bus::dma_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
extern "C" void DMA1_Channel2_3_IRQHandler() {
    if (Bus::dma_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
extern "C" void SPI1_IRQHandler() {
    if (Bus::error_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
```

An excerpt: `cmd` and `rx` are the device's buffers, `Device` its active
object, `P` the platform. The request names the DMA engines (its `engine` is
`SpiEngine::dma`), and runs on them at any length: the host names its two
engines and the program binds their channels' vectors to `dma_isr()` and the
instance's own vector to `error_isr()` (where a block that lost a frame ends,
"The host's two ways" below), the completion posted to the bus active object.
Here the two command frames run in the loop inside `start()` and the eight
data frames ride the engines after them, the one fixed rule for a command
before data. The request runs on the engine it names and on no other: which
costs the core less at a length and a rate is guidance below ("Which engine
costs the core less"). The post returns at once whichever engine the request
names; the outcome comes in the reply, `SpiDone`'s field `status`
([design/spi-bus.md, "What follows each
code"](../design/spi-bus.md#what-follows-each-code-and-who-acts) says who acts
on each). What decides correctness even there: the three pads named with the
alternate-function numbers the datasheet gives for that instance, which
nothing in the code can check; the chip select as a GPIO (the block's hardware
select frames the peripheral's lifetime and not a transaction); `init()` after
the clock task's; the engines named in the host's type, or a request naming
them is refused (`spi_rejected`, nothing on the wire); a bus timeout on
`SpiBus` where a channel that never completes must not leave the bus busy for
ever, the default being none. The request's buffers are lent until `SpiDone`
arrives ([design/kernel.md](../design/kernel.md), the loans). On long or
jumpered wires the slew class of the driven pads is a correctness parameter,
set once in the configuration `init()` takes. And this silicon enforces none
of the chapter's configuration rule, so the driver's refusals are the only
protection there is.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0444 Rev 6, chapter 35 (STM32G0) | the block; the section numbers of this page |
| RM0440 Rev 9, chapter 42 (STM32G4) | the same chapter |
| ES0548 Rev 3, 2.12.1 and 2.12.2 (STM32G0B1/C1) | BSY may stay high when the SPI is disabled; BSY may stay high at the end of a transfer in slave mode |
| ES0430 Rev 10, 2.18.1 and 2.18.2 (STM32G471/473/474/483/484) | the same two items |

Driver: `brio/st/spi_v3.hpp`, over the register description
`brio/st/regs/spi_v3.hpp`; the family's names in `stm32g0/spi.hpp` and
in the STM32G4's `spi.hpp`. The bus vocabulary above it is `util/spi_bus.hpp` over
`util/bus_master.hpp`.

Test suite: `test/st/spi_v3_suite.hpp`, one for every chip that carries
the block ("The suite" below). `bench_stm32` measures the costs on the
STM32G0B1, `bench_stm32_ram` the same from SRAM.

## What the silicon does

One block that is an SPI **or** an I2S depending on one bit
(`I2SCFGR.I2SMOD`), with 32-bit transmit and receive FIFOs, 4-to-16-bit
frames, a hardware CRC and the enhanced NSSP and TI modes. Whether an
instance has the I2S half is the chip's to say (`has_i2s_mode`).

Five facts shape the driver.

**35.5.7 is a with-SPE-clear procedure, and the silicon does not enforce it.**
"Configuration of SPI" writes CR1 and CR2 with the peripheral disabled; four
fields say so in their own register description (CRCEN, CRCL, FRF, NSSP, plus
LDMA_TX/LDMA_RX), four more are gated by the softer "should not be changed
when communication is ongoing" (BR, MSTR, LSBFIRST, CPOL/CPHA - and 35.5.6's
Note hardens the last pair into "the SPI must be disabled by resetting the SPE
bit"). Measured on the STM32G0B1 and the STM32G031: **a raw write with SPE set
lands on every one of seventeen configuration fields** - CPOL, CPHA, BR, MSTR,
LSBFIRST, CRCEN, CRCL, SSM, RXONLY, BIDIMODE, DS, FRXTH, FRF, NSSP, SSOE,
LDMA_TX and LDMA_RX - those whose register description says "only when SPI is
disabled" included. So the driver refuses all of them while enabled - one rule
instead of two, so no caller has to remember which sentence a field got - and
that refusal is the only thing standing between a program and a mid-transfer
reconfiguration.

**The disable is a procedure, and it is the only way this driver turns the
peripheral off.** 35.5.9: wait `FTLVL = 00`, wait `BSY = 0`, clear SPE, read
DR until `FRLVL = 00`. That makes the first BSY erratum's workaround (ES0548
2.12.1, ES0430 2.18.1) structural for the case it names, and the case it does
not - a receive-only master, whose clock stops only when SPE does - has its
own verb whose contract is the erratum's own advice (ignore BSY there).

**BSY is not a witness on the client side.** The second BSY erratum (ES0548
2.12.2, ES0430 2.18.2) says it may sporadically stay high at the end of a
slave transfer and names RXNE and the NSS pin as the measures to use instead.
Nothing on the client half of the driver waits on BSY. Every wait of a
transaction and of a client run is bounded and reports; a rate, mode or width
change's disable has bounded waits of its own, outside the transaction's
budget, and the host drops their answer.

**The FIFO is the host's write-ahead, and RXNE paces its receive
loop.** TXE means "the transmit FIFO has room", which is true well
before a frame is on the wire and true again immediately after; RXNE
means "a frame has been shifted in", which on a full-duplex bus is
exactly "one frame moved, both ways" - and reading DR is both the
capture and the acknowledgement. The receive loop keeps the TXFIFO's
worth of frames in flight - three byte frames or two half-words, the
capacity 35.5.9 gives the TXFIFO under its own TXE rule - reads one back
on RXNE and writes the next, so the clock runs continuously while the
loop keeps up and the transfer ends when the last frame has come back,
which is the only edge that means the wire is idle (the DMA engines end
a block on the same edge, the receive channel's last beat). A phase that reads nothing back
takes the chapter's transmit-only arrangement instead: frames in as TXE
says, the unread echoes left to raise OVR, the tail waiting for FTLVL
and BSY and then clearing the flag by 35.5.11's sequence. No frame in
flight is ever lost to an overrun under any interrupt, because what is
in flight never exceeds the RXFIFO's own capacity. **FRLVL cannot count
three byte frames**: its two bits read 01, 10 and 11 for one, two or
three, and four bytes (measured), so the level is a witness of empty and
full and the loop reads on RXNE, frame by frame.

**The FIFO access width is part of the frame size.** Figure 363: with
DS <= 8 a frame is right-aligned in a byte and DR must be accessed a
byte at a time, or the silicon packs two frames into one 16-bit access;
with DS > 8 a frame is right-aligned in a half-word. FRXTH must agree
with the read width. Every read and write verb comes in both flavours
and `data(size, v)` picks for the caller.

## Types and verbs

### The resource

`Spi<n>` - the resource. `regs()`, `irq()`, `bus_clock()`, `reset()`,
`dma_rx_request()` / `dma_tx_request()` / `data_address()` (the DMAMUX pair
and the address an engine is armed on), `i2s_kernel_clock()`, `has_i2s_mode`
(whether this instance has the I2S half, a constant from the chip's table).

`enable()` and `disable()` are not a pair: the first is a store, the
second is 35.5.9's procedure and returns false when a bounded wait ran
out. `disable_receive_only()` is the chapter's other procedure, for a host
that clocks as long as it is enabled: the frame it is called in ends on the
wire and stays in the RXFIFO for the program to read. `flush_rx()` throws
away what the RXFIFO holds.

Configuration is `configure(SpiConfig)` - CR1, CR2 and CRCPR in three stores -
or the individual verbs `role`, `mode`, `clock`, `bit_order`, `data_size`,
`direction`, `nss`, `frame_format`, `crc`, `crc_polynomial`, `dma_transmit`,
`dma_receive`, `last_dma_transmit_odd`, `last_dma_receive_odd`, each of which
**refuses while SPE is set and writes nothing**. Four verbs stay open under a
running SPI because they must: `software_select` (SSI - a software client
selects itself with it and a program stages a mode fault with it), `crc_next`
(35.9.1 has it written as the last data is), `bidi_output` (BIDIOE turns the
single data line round), and `rx_threshold` (35.5.9's note moves FRXTH
mid-transfer to read the last odd frame of a packed reception).

`SpiConfig` carries the whole option space and `spi_config_valid()`
refuses what the chapter forbids and no register checks: a CRC on a
frame size that is neither 8 nor 16 bits, an even polynomial, NSS pulse
mode with CPHA = 1 or in TI mode or on a client, hardware NSS output on
a client, and an LDMA bit without its DMA enable or with a frame wider
than a byte.

The vocabulary: `SpiMode` (mode0..mode3, bit 1 CPOL and bit 0 CPHA - spelled
the same way on every target), `SpiClock` (div2..div256, the eight BR codes
named by their division), `SpiDataSize` (bits4.. bits16), `SpiNss` (software /
hardware_input / hardware_output / hardware_pulse - a reading of SSM, SSI and
SSOE that makes the four legal arrangements nameable), `SpiDirection`,
`SpiFrameFormat`, `SpiCrcLength`, `SpiRxThreshold`, `SpiFlag`, `SpiInterrupt`.
`spi_rate_for(pclk_hz, max_sck_hz)` picks the fastest code at or below a
ceiling and refuses one the prescaler cannot reach.

### The host

`SpiHost<n, pins, TxEngine, RxEngine, Placement>` - the transfer engine
`util/spi_bus.hpp` drives. Its `Request` carries every target's fields by name
(cs and dc `PinRef`s, `cs_setup_us`, a command phase and a full-duplex data
phase with `Borrowed<..., Lease::reply>` loans, `len`, `reply`, `engine`, and
the per-transaction bus configuration) with the rate as a `SpiClock`, the mode
as a `SpiMode` and the frame size as a `SpiDataSize` defaulting to eight - so
an 8-bit request looks exactly like the other targets'. The order is this
driver's: the two pins, the three buffers and the reply first, the lengths and
the bytes last - forty bytes with no padding, and a designated initializer
follows it. A request is read through the reference and copied nowhere (the
arbiter lends it for the call), but for the select and the D/C of one on the
engines, the two pads its completion moves. `init(clock, max_sck_hz = 0)` (the
shared surface) and `init(clock, Config)` - `Config` being `max_sck_hz`,
`sck_speed` and `mosi_speed`, the classes of the two pads a host drives ("The
pads") -, `sck_speed()` and `mosi_speed()` (each moving its class between
transactions), `start(req)` (true = ended inside start: a polled request, the
empty one, a refused one, one whose command loop stalled; false = on the
engines, `dma_isr()` posts `TransferDone`), `dma_isr()` (the channels'
interrupt body), `error_isr()` (the instance's own vector's body, on which a
block that lost a frame ends `spi_dma_fault`), `status()` (`spi_ok`;
`spi_rejected`, a request while this host's own block is on the engines, one
naming the engines on a host with none or one they cannot carry, or one whose
select setup the wait cannot serve ("The select's setup"); `spi_dma_fault`,
both channels put away and the select and the D/C raised in the vector, which
does no more, the peripheral's reset left to the next `start()`; or
`spi_stalled` when a polled wait ran out of its budget, no frame back within
it, the select and the D/C raised and then the peripheral reset and
reconfigured, inside `start()`; "After a stall or a transfer error" says what
follows both), `prime()`, `bit_order()`, `recover()`, `commit(hz)`,
`clock_for(hz)`, `sck_hz(code)`, `release()`. The constants state the engine's
numbers: `has_dma` (whether engines are bound: a request naming them needs
them, `static_assert(Bus::has_dma)`), `ahead_bytes` / `ahead_halfwords` (3 and
2, the frames the receiving polled loop keeps in flight), and
`packed_min_frames` (6, the byte phase from which the polled receive packs two
frames an access). `Placement` is util/placement.hpp's tag, `InFlash` by
default: under `InRam` the polled transaction runs as one instance in SRAM,
`placed_in_ram` says so, and the polled loop's figures follow it ("The host's
placement").

**`len` is a frame count.** With the default 8-bit frames a frame is a byte
and `len` is a byte count. With `bits` above eight a frame occupies two bytes
of the caller's buffer, low byte first, and `len` still counts frames. Below
eight bits a frame is still one byte, right-aligned, with the unused top bits
ignored on the way out and read back as zero.

### After a stall or a transfer error

**After `spi_stalled` and `spi_dma_fault` the program calls nothing.** The next request
starts on a clean block whoever calls it, in direct use or behind the arbiter, which goes
on to the next waiting request before the requester has run. The write-ahead makes the
reset the cure and not a courtesy: frames written to the TXFIFO stand there when the block
does not clock, and they would go out in front of the next request. After a stall the reset
runs inside `start()`, the select released first, because this block drives SCK only while
SPE is set: the reset leaves the pad to whatever else holds the wire and the enable after it
drives the pad again, an edge a device still selected would count. After a transfer error the
channels' vector decides and does not work, and until the next `start()` tests its flag
and pays the reset, frames can stand in the FIFOs and be on the wire. A request with a null
`cs` has its select in the program's hands, so the host cannot release it and the reset
happens under it; `prime()` pays an owed reset too, so a program framing the select itself
primes first, as it must for a mode change. `recover()` remains, for the arbiter on
`spi_timeout`, its one use there, and for a program with the bus idle; it waits for nothing,
and answers false when the block did not come back.

**What the reset cannot do: open a closed clock gate.** With the gate closed
the next request stalls too, on its own budget, and `recover()` answers false.
The first request after the gate reopens finds the block at its reset values
and stalls as well, its own reset the way back, unless the program calls
`recover()` when it opens the gate.

**The reset, once, cold and out of line.** The stall, the owed reset and
`recover()` call one function in the flash under either placement: the RCC's
reset pulse, the applied configuration written back, the enable, under a
thousand cycles. It declines 35.5.9's disable procedure: that lets a last
frame out, behind a released select nobody wants it, and with frames standing
and SPE down it waits out its budget on FTLVL - 18 725 turns, some 2.6 ms on
an STM32G0 at 64 MHz, at the listing's 9 cycles a turn - and leaves them
there. On a host with engines `start()` pays for it a literal load, a byte
load, a compare and a branch a request (the release listing), the call only
when a reset is owed; on a host without engines the test compiles away.

### The select's setup

`cs_setup_us`, 0..255 microseconds, is a wait on the clock `init()` bound,
timed by SysTick, and `start()` asks before the select moves whether that wait
can serve it. A setup it cannot serve is refused - `spi_rejected`, nothing on
the wire, neither the select nor the D/C moved (an owed reset may have been
paid) - in three cases: SysTick not running, a dynamic clock's rate not
settled (a switch in progress, a Stop's wake before `restore()`), and a setup
as long as one SysTick period or longer. The last is reached only below 500
kHz, an STM32G0's slowest internal rates: the setup's cycles are its
microseconds times the rate's cycles per microsecond rounded up, and the
period is the rate divided by the ticker's ticks a second (1000 at the most,
so a period of a millisecond or longer). With a 1 ms tick, at 125 kHz (one
cycle a microsecond, a period of 125 cycles) a setup of 125 us or more is
refused; at 250 kHz, one of 250 us or more; at 500 kHz and above, none (255
cycles against a period of 500; from 1 MHz up the setup's cycles are about a
quarter of the period at most). A program that needs a long setup at those
rates gives the bus a faster rate for the transaction, or frames the select
itself: a null `cs`, the select lowered by the program, the time waited, then
the request. Time waited before a call that lowers the select is not setup
time.

The wait asks the same question again when it begins, after the select
has fallen. A request run by `SpiBus` cannot get another answer there,
nor can any request of a cooperative program; an active object that calls
`start()` itself under the preemptive kernel can, when a clock round
preempts it and lands on 125 or 250 kHz. The select and the D/C are then
released, nothing clocked, and the answer is `spi_rejected`. Such an
object is named among the power manager's voters, which also keeps SCK
from moving under its frames ([design/spi-bus.md](../design/spi-bus.md),
"Chip-select setup time is a device parameter").

Measured on the STM32G0B1CB (`test_stm32_wait`, twenty runs): with
SysTick stopped `start()` answers `spi_rejected` inside the call, the
select never falls, SCK never rises and the receive buffer keeps its
bytes.

### The client

`SpiClient<n, pins>` - the other end: the polled runs and, as their
degenerate case, the per-frame verbs. `init(clock, Config)` (the
`SpiConfig` fields a client can be told, `drive_output`, and
`miso_speed`, the class of the one pad a client drives), `enable()`
(SPE up, the FIFO left for a run to fill) and `enable(first, second)`
(SPE up with the first two answers already in the FIFO),
`answer(out, spins)`, `exchange(out, in, spins)`, `receive(in, spins)` -
each returning a `Run` (`count`, and a `RunEnd`: `complete`, `closed`,
`stalled`) over `uint8_t` frames of 4..8 bits, moved two to an access,
or `uint16_t` frames of 9..16, a wider element refused at compile
time - `frames_ahead` (two, the FIFO's own number: how many answers a
client answering frame by frame must keep queued ahead of the host's clock), `write`,
`poll`, `selected()` (a live read of the NSS pad - the peripheral
publishes no such status bit), `drive_output` (the dark listener), the
error accessors, `isr()`, `disable()`, `release()`.

## The host's two ways

A request runs on the engine it names
([design/spi-bus.md](../design/spi-bus.md), "Two ways to run a request"):
`SpiEngine::polled`, a loop inside `start()` that arms no interrupt, or the
DMA engines. A request naming `SpiEngine::dma` rides the host's two engines at
any length: `start()` keeps the select and the D/C, starts both channels and
returns false; the receive channel's completion is the one interrupt a
request, and `dma_isr()` answering true is the edge the program's glue posts
`TransferDone` on. A host with engines enables the instance's NVIC line at
`init()` (and `release()` disables it) and raises the block's error interrupt,
ERRIE, for each block on the engines, dropping it at the block's end: a
receive channel not served while the TXFIFO's four frames and the one in the
shifter cross finds the 32-bit RXFIFO full, OVR (35.5.11), the frame and every
one after it lost and the block's count short for ever, and `error_isr()`, the
body the program binds to the instance's vector, ends the block
`spi_dma_fault`, as a transfer error leaves it (a mode fault the same way).
Two instances may share one line (SPI2 and SPI3 on an STM32G0B1), and a client
on the other instance then shares the vector with the host's body. **A shared
line is enabled while any task needs it and never disabled under another**:
every host with engines and every client holds the line from its `init()` to
its `release()` through `StLine` (`brio/st/chip.hpp`), a count kept per line;
the line is enabled by the first hold and disabled by the last release, and an
`init()` repeated without a `release()` counts once. A refused client `init()`
leaves the count as the other tasks hold it. The program's glue for a shared
vector calls the body of each task it holds there (the host's `error_isr()`,
the client's `isr()`). `start()` decides in this order:

- The one busy check, first of all and the same for a polled request: while
  this host's own block is still on the engines, `start()` returns true at
  once with `spi_rejected`, before the select, the D/C or the block moves -
  the only busy check there is, no other owner holding the channels
  (docs/design/dma.md, "The ownership rule"). Measured on the
  STM32G0B1CB: the refused request's select never falls and the block in
  flight ends as it would have. The refusal is in `start()`'s returned value
  alone (util/spi_bus.hpp's `SpiStart`, its `status`): `status()` is the word
  the transfer in flight's interrupt writes, and a refusal stored there could
  be overwritten before the caller read it
  ([design/spi-bus.md](../design/spi-bus.md), "One busy check, before anything
  moves").
- A host with no engines refuses it: `start()` returns true at once with
  `spi_rejected`, before the block, the select or the D/C is touched, and
  `has_dma` says so at compile time.
- A reset a transfer error left owed is paid next, on a host with engines: the
  block alone, before any of the tests below.
- An empty request completes on the spot, `spi_ok`.
- What the engines cannot carry is refused the same way, before the select,
  the D/C or the wire moves: a 9- to 16-bit frame on byte engines, or one
  whose buffer, out or in, is not half-word aligned (10.4.3's note). Every
  case is measured: nothing moves and the next request is exact.
- A command phase followed by a data phase runs in the transmit-only loop
  inside `start()`, then the data phase on the engines: one fixed rule, no
  arithmetic - a command is short by nature, and a block of its own would cost
  a second launch and a second interrupt. D/C rises on a wire at rest between
  the two (measured). A stall in that loop ends the request as a
  polled one's does: `start()` true, `spi_stalled`, the select and the D/C
  released, the block reset.
- A command with no data phase is the block, the whole request on the engines.
- The channels then take the block: neither can refuse it, the busy check
  having left none of this host's in flight, the refusals above covering the
  run, and no other owner holding them.

The engines take a frame of either width when their element is
`uint16_t`: a byte access to DR for eight bits or fewer, a half-word one
above (35.5.9). The transmit engine is armed for its errors alone: the
receive block's completion proves the transmit block's, so a block takes
one interrupt; the transmit channel's vector is still bound, for an
error. **The receive channel arms at `very_high` and the transmit one at
`high`** ([design/dma.md](../design/dma.md)): the host clocks a frame out
whenever the transmit channel fills the TXFIFO, and a receive channel it
outran would lose frames, where a transmit channel that waits only stops
the clock between two frames.

`release()`, on the host and on the client, disables the block and gates
its clock, with no reset pulse; `init()` starts from the reset line,
before it configures the block or arms a channel: a DMA enable a release
left set raises its request again when the clock returns, and the reset
takes it away.

**At its end, ok or failed, a request leaves the select and the D/C high**
(docs/design/spi-bus.md, "When a request ends"): a polled stall, a stall in
the command phase ahead of an engines' block, and a transfer error met in the
vector all release both, as a clean end does (measured).

**When a request ends, the wire has ended.** The select rises, and `start()`
or `dma_isr()` answers true, after the last SCK edge - also for a caller that
frames the select itself (`cs` null), whichever engine the request named. The
receive shapes end on their last RXNE, and in the CPHA = 0 modes (0 and 2)
that comes half a bit before the frame's last edge (measured on the STM32G0B1:
after the last RXNE at PCLK/256 the SCK pad still reads the active
level, every time). Nothing of the block marks that edge for a full-duplex
master, so the tail waits for the SCK pad's own input to read the mode's idle
level - the pad is sampled into IDR every AHB clock in its alternate function
(RM0444 7.3.12, RM0440 9.3.11) - once a request, on the transaction's budget.
The transmit-only tail needs nothing more: FTLVL and then BSY already put it
after the edge (never early in any mode, measured at PCLK/256, the rate where
an early end shows). The engines' completion is the same last RXNE, so the
vector looks at the pad too before it lets the select go. Half a bit is at most
128 core cycles (PCLK is HCLK, /256 the slowest code); on the STM32G0B1 the
vector's own body from entry to `dma_isr()`'s answer is longer (258 to 260
cycles), and there one read of the pad finds it idle, two loads and a compare a
request; a quicker core waits for what is left of the half bit. The wait is
bounded at that half bit and 16 reads more, and one that runs out ends the
request `spi_stalled`, the block's reset owed.

## The client run

A client's unit is the run: the answers to a transaction, or what it
brings, in one polled call. What this block offers a run, each item used
or declined:

- **The 32-bit TXFIFO under its half-full TXE** (35.5.9: TXE "triggered when
  the TXFIFO level is less than or equal to half of its capacity", three 8-bit
  frames, or four in two half-word accesses) - used: the run fills it with
  four answers while the select is still high (35.5.8: "the data register of
  the slave must already contain data to be sent before starting communication
  with the master"), and writes on TXE, which rises with two frames still
  queued behind the one shifting - a write has three frames of window.
- **Data packing** (35.5.9: "used automatically when any read or write 16-bit
  access is performed" with a frame of a byte or less, the low half leaving
  first) - used: two 8-bit frames a write and two a read, one turn for two
  frames. The caller's run need not be aligned (two byte loads make the pair;
  a Cortex-M0+ takes no unaligned access).
- **FRXTH** - used: the half threshold (RXNE at two frames) for the pairs, the
  quarter for the odd last frame, moved when one frame is left (35.5.9's
  note); the run leaves the quarter, where `poll()` reads.
- **The 32-bit RXFIFO**, four frames - used: the reads trail the writes by the
  TXFIFO's four and the RXFIFO holds four, so the steady state never overruns.
  FRLVL drains what a close or a stall left.
- **No end-of-transaction flag on a slave, BSY no witness** (the second BSY
  erratum) - BSY declined: the NSS pad is the window. A run reads the pad once
  every four polls of the flag, waits for it to fall before a high pad means
  the close, and ends on its count or budget where no pad frames the window:
  none named, the software select, TI mode. A window shorter than the time an
  interrupt holds the core is known to `exchange()` and `receive()` by the
  frames it left in the FIFO; `answer()` does not see it.
- **The TXE and RXNE interrupts** - declined for the runs: a run is a polled
  loop; the ISR body stays for a program that wants an interrupt client.
- **The DMA requests** - declined in the driver: `SpiClient` has no engine
  slots ("Not covered yet"); a program binds the channels raw.
- **The overrun** (35.5.11) - `answer()` reads nothing, so OVR rises after
  four frames; its tail drains the RXFIFO, whose last read is the sequence's
  DR read, and reads SR (35.5.11) - no read of an empty FIFO.
- **The CRC unit** (35.5.14) - not in the runs: a run has no CRC phase ("Not
  covered yet"). A client can serve one over the resource two ways, both
  measured against an STM32F446RE host: on DMA channels with the chapter's own
  "CRC transfer managed by DMA" - the transmit channel counting the data
  frames alone, the receive channel the host's CRC frame too, CRCNEXT never
  written - and with a polled run, CRCNEXT the store after the last answer
  ("as soon as the last data is written", 35.9.1) and a frame read an access,
  the reception buffer being "a single 16-bit buffer used to receive only one
  data frame at a time" in CRC mode (35.5.14).
- **TI frames** - the runs carry them, on the count alone: the pad pulses with
  every frame (35.5.13) and its level says nothing of the window.
- **NSS pulse** - not in the runs.

Cost, counted in the STM32G0's release listing: the block's base held in a
register by an empty asm, so SR, both views of DR and CR2 are offsets from one
base (folded to constants, each address was a literal-pool load in the turn);
`answer()`'s steady state is twelve instructions a pair - the TXE poll that
hits, two byte loads combined, one half-word store, the loop test - and
`exchange()`'s twenty-one a pair, four peripheral accesses (the two flag reads
that hit, the store, the half-word read) and one stack load, no call in either
loop. The vendor's slave loop (HAL v1.4.7 `HAL_SPI_TransmitReceive`, 8-bit)
moves a frame an access with one queued and calls `HAL_GetTick()` on every
pass. The runs are always inline and the program places their caller: in the
flash, or in SRAM.

Measured by an STM32F446RE host against the STM32G0B1RE's
client: `exchange()` byte-exact both ways at every code up to the F446's
PCLK1/2 = 22.5 MHz - the host's own ceiling, the wire's fastest between those
two boards. The rest of the surface is exact at every code to 22.5 MHz too:
`exchange()` over `uint16_t` frames, 32 a window; `receive()` with the answer
line dark at 7 and 33 frames in both widths - the pairs under the half
threshold and the odd last frame under the quarter one - and `exchange()` at 7
and 33 byte frames, the odd last frame read under the moved threshold.

## The pads

The SPI's pads are GPIO pads in an alternate function, and what the
silicon offers there that bears on a wire is the output stage's slew
class: OSPEEDR, four classes (RM0444 7.5.3, RM0440 9.4.3), brio's
`PinSpeed` `low`, `medium`, `high` and `very_high`. What rate each class
reaches at which load is the data sheet's, on the family's page. Each
item used or declined:

- **The class of every driven pad, as configuration** - used.
  `SpiHost::Config` names `sck_speed` and `mosi_speed`, `SpiClient::Config`
  names `miso_speed`. `init()` writes each with its pad's alternate function,
  once; the client's `drive_output(true)` re-applies its class wherever it
  hands the answer line back; no transaction touches OSPEEDR. The host's
  `sck_speed()` and `mosi_speed()` move a class between transactions for a
  program that weighs it, and the next `init()` writes the `Config`'s again.
- **The default, `medium` on all three** - the class of the bus a development
  desk has, which is wires (below). A program that needs a rate above that
  class's reach names `very_high` for a bus that can carry it, a short one.
  Nothing checks a rate against the class: the program names the class its
  wire can carry.
- **An input's class** - none to give: OSPEEDR acts on the output stage, so a
  host's MISO and a client's SCK, MOSI and NSS have no field, and a class
  named for one does not compile.
- **The select as a hardware output** - `claim_nss_pad()` hands it at SCK's
  class and has no field of its own, and a later `sck_speed()` moves a claimed
  select with SCK: its edges are timed in SCK periods (NSSP's pulse is one,
  RM0444 35.5.12) and it runs beside SCK on the same wires.

Cost, read in the STM32G0's release listings: `init()` stores each class in
the task's state (one byte store) and hands it to the pad's read-modify-write;
`drive_output()` loads the client's once; `start()`, the polled loops, the
engines and the runs contain no GPIO access but the select's BSRR store.

**On a bus of wires the class is a correctness parameter of every pad**,
and which class is the bus's: a fast edge on SCK is seen twice at a far
client, a fast edge on MOSI or MISO couples into the clock beside it, and
either puts the far client's stream one bit out of place from that frame
on. It is the edge and not the rate: the double clocking below comes at the
slowest code. Measured with an STM32G0B1 at one end:

| wires | pad and class | what happens |
|---|---|---|
| 11 cm of breadboard to an STM32H523CE | host's SCK at `very_high`, 250 kHz | the far client double-clocks in modes 1 and 2, every run |
| the same | host's SCK at `high`, 250 kHz | the same in mode 2, five runs of five |
| the same | host's SCK and MOSI at `medium` | none, twenty runs of twenty; every code to PCLK/2 = 32 MHz exact both ways |
| the same | client's MISO at `very_high`, 4 MHz | 3 answer windows of 48 broken; at `medium` none of 144 |
| jumpers to an STM32F446RE | host's MOSI at `very_high` | 9 and 10 bursts of 40 slip in two runs, all in modes 0 and 3, which sample on the rising edge |
| the same | host's MOSI at `high`, `medium` or `low` | 0 of 40, SCK at `very_high` |
| the same, the F446 the host | client's MISO at `very_high` or `high` | 8 to 11 of 40, all in modes 1 and 2 |
| the same | client's MISO at `medium` or `low` | 0 of 40 |
| the same | the F446's SCK at `very_high` | the STM32G0B1's client sees an edge twice, 5 runs of 5; at `high` 1 of 3; at `medium` none of 10 |

**The top rates ask for the fast edge.** As a client of that F446 host at
22.5 MHz, in mode 0, the STM32G0B1's answer line at `very_high` is exact
in 8-bit and 16-bit frames; at `high` 8-bit windows hold and 16 to 20 of
20 16-bit ones read wrong; at `medium` every window is wrong. So on those
wires a client answers at `very_high` in modes 0 and 3 and at `medium` in
modes 1 and 2.

**Route the select apart from SCK and MOSI.** Bundled with them, a select
line held low by the far host picked up their edges - 4 to 19 edges a
burst where 2 were sent, the pad's pull-up changing nothing - and a client
that takes NSS from the pad is deselected mid-frame: it loses a frame or
slips a bit, in 65 to 79 bursts of 100. Routed apart the select counts
exactly 2 edges a burst. A slower clock is no remedy, the edges are the
same. A client under the software select is exact through the same
glitches.

## How to use it

**A device on a bus, through the arbiter.** The chip select is a GPIO the
engine owns for the transaction's duration, and the opening example is
the whole of it. A host with no DMA engines is the same program with the
two engine parameters and the three vectors left out, and the request
naming the polled loop:

```cpp
using Bus = brio::SpiHost<1, bus_pins>;
// ... the opening example's Arb, Cs, init() and request, and:
r.engine = brio::SpiEngine::polled;   // the loop, in the arbiter's dispatch
```

On this engineless host every request runs `SpiEngine::polled`: one naming
`SpiEngine::dma` would be refused (`spi_rejected`, `has_dma` false). **A polled request
needs no interrupt vector, on any host**: it runs an explicit loop at every
length, on a host with engines too, and arms no interrupt of the block or
of a channel.

**The pads' class.** `init(clock, hz)` drives SCK and MOSI at `medium`.
A short bus at a rate above that class's reach names another:

```cpp
(void)Bus::init(clock, {.max_sck_hz = 32'000'000,
                        .sck_speed = brio::PinSpeed::very_high,
                        .mosi_speed = brio::PinSpeed::very_high});
```

**The DMA engines.** Name both engine parameters and bind three vectors:
the two channels' and the instance's own.

```cpp
using Tx = brio::DmaTxEngine<1, 1, uint16_t>;
using Rx = brio::DmaRxEngine<1, 2, uint16_t>;
using Bus = brio::SpiHost<1, bus_pins, Tx, Rx>;
static_assert(Bus::has_dma);      // a request naming the engines needs them
(void)Bus::init(clock);            // arms both engines: the gate, the requests, DR
extern "C" void DMA1_Channel1_IRQHandler()   { if (Bus::dma_isr()) { /* post */ } }
extern "C" void DMA1_Channel2_3_IRQHandler() { if (Bus::dma_isr()) { /* post */ } }
extern "C" void SPI1_IRQHandler()            { if (Bus::error_isr()) { /* post */ } }
```

**The host's hot path in SRAM.** The placement is the last template argument;
the vectors stay as they are:

```cpp
using Display = brio::SpiHost<1, bus_pins, brio::NoDmaEngine, brio::NoDmaEngine, brio::InRam>;
```

Every request that runs polled calls its transaction there ("The host's
placement" below gives the cost and the gain); the polled command phase ahead
of an engined block stays in the flash under either placement.

**A client that answers.** Load the first two answers before the host's
clock can arrive and write the next-plus-one on every received frame -
the client runs one ahead:

```cpp
using Peer = brio::SpiClient<1, peer_pins>;
(void)Peer::init(clock, {.mode = brio::SpiMode::mode0});
Peer::rxne_interrupt(true);
Peer::enable(answers[0], answers[1]);

extern "C" void SPI1_IRQHandler() {
    if ((Peer::isr() & brio::SpiFlag::rxne) != 0u) {
        if (const auto in = Peer::poll()) {
            take_frame(*in);          // the program's: it may run in a handler
        }
        Peer::write(next_answer());
    }
}
```

**An I2S transmitter.** The instance must have the I2S half
(`has_i2s_mode`): SPI1 on an STM32G0, SPI2 or SPI3 on an STM32G4. The
kernel clock must be at least PCLK (35.7.4's warning), which at the top
rate means SYSCLK:

```cpp
(void)brio::Spi<1>::i2s_kernel_clock(brio::I2sClock::sysclk);
(void)brio::Spi<1>::i2s_configure({.mode = brio::I2sMode::master_transmit,
                                   .standard = brio::I2sStandard::philips,
                                   .divider = 21});
(void)brio::Spi<1>::i2s_enable();
brio::Spi<1>::data_halfword(sample);
...
(void)brio::Spi<1>::i2s_stop_transmit();   // TXE = 1 then BSY = 0, then I2SE down
```

`i2s_sampling_hz()` and `i2s_prescaler_for()` are 35.7.4's four formulas
and their inverse.

## The suite

One suite judges the driver for every chip that carries the block, in two
files: `test/st/spi_v3_suite.hpp` for the SPI and
`test/st/spi_v3_i2s_suite.hpp` for the I2S. It is written against the
block's description, the manual's and the registers', and it asks nothing of
the core that runs it, which may be slower than the wire: a burst is loaded
into the FIFOs before the clock starts, a time is taken as the difference of
two runs, and a letter this core is too slow for is skipped with its reason.
**No board has run it: it has run on the block's model only.**

Its link is two instances of one chip on four wires, the first the host and
the second the client. A letter is one group of verdicts, and on a board one
command key of the console:

| Letter | What it judges |
|---|---|
| `a` | every instance, no wire: the reset values, every writable bit at one and at zero, the unused codes of DS, the clock gate |
| `b` | the bits each verb writes and takes back, `configure()` read back by the getters, what the chapter forbids refused, every configuring verb refused while SPE is set, the four that stay open |
| `c` | the four modes and both bit orders at every frame size from 4 to 16 bits, both ways; ends that disagree on the order; the bits above a short frame |
| `d` | the eight rates, a burst timed against its bit times and its frames exact |
| `e` | the client's select input, the mode fault from the pad and from SSI and the way back, NSS as an output, NSS pulse mode |
| `f` | the checksum driven by the core: 8 and 16 bits, both registers at both ends and the frame on the wire against a software reference, CRCERR with two polynomials, `restart_crc()`, `configure()` again over a message's sums |
| `g` | TI mode: five frame sizes, one frame and a run without pause, at every rate; the frame error, its interrupt and its clearing; the checksum, and the clock's two bits it asks for |
| `h` | the overrun at both ends, what the FIFO keeps and the clearing sequence; `flush_rx()`; `disable()` with four frames in the FIFO, and on a client nobody clocks |
| `i` | the four DMA requests: blocks of 33 frames in both widths, packed frames with LDMA_TX and LDMA_RX, the checksum on the engines |
| `j` | `SpiHost`: a write, a read, both, neither and a command ahead of a read, in every mode, polled and on the engines, with the select, the D/C line and SCK at rest when each ends; the refusals; the select's setup; a stall and the request after it |
| `k` | `SpiClient`: `exchange()`, `receive()` and `answer()`, the three ways a run ends, and what a run leaves for the next; the runs in TI mode and under the software select, an NSS pad named, which the software select leaves to the program |
| `l` | the receive-only host and `disable_receive_only()`, the single line out at either end, the receive-only client |
| `m` | `SpiHost` between requests: the ceiling, a clock that changes and one the ceiling refuses, the bit order, a second `init()`, `release()` |
| `n` | the interrupt line under each of the three enables, for TXE, RXNE, OVR, MODF and CRCERR |
| `o` | the I2S's registers: eight configurations against the two registers' codes, `i2s_configure()` read back, what is refused, an instance that has no I2S |
| `p` | the I2S's samples: the five standards, the four data and channel lengths and both CKPOL levels, a transmitter at either end, every half-word on its channel; the last sample whole after `i2s_stop_transmit()` |
| `q` | the sampling rate, timed against 35.7.4's formulas, an even and an odd divider, with and without the master clock |
| `r` | TXE, UDR, RXNE, OVR and FRE one by one, the master being the program itself, moving CK and WS by hand: what raises each, what clears it, its interrupt; the two ways a slave starts; both ends in their interrupts |
| `s` | a block on the engines cut short, by an overrun, a mode fault, `recover()`, `fail_over()`, `init()` and `release()`, and the request after each |
| `t` | `SpiClient`'s verbs frame by frame, and its answer line |

The letters `o` to `r` are there where both instances have an I2S; elsewhere
the console says they are not.

**On a PC** the wires, the DMA and the interrupts are simulated too, and the
model of the block (`brio/host/sim_spi_v3.hpp`) shifts every frame bit by bit
over the pads. It is written from the manual, and from the findings below
where the manual is silent. The suite runs on it at six core speeds, from a
register access a cycle to one every two hundred, and the model lists each
rule of the manual the driver breaks on the way: one is a failure. Beside the
letters the program stages what no board can: an engine's channel that fails
or is starved, a closed clock gate, an interrupt at every instant of a race.
What this proves is the driver against the description, not the silicon.

The suite's own strength was measured by breaking the driver on purpose: of 160
changes to its SPI half, each in a place a person gets wrong, the suite and
those cases tell 154, and the other six make no difference on a chip whose APB
runs at the core's clock.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_spi_v3)
build-cmake/host/test_st_spi_v3
```

**On a board** the suite is the application `test_st_spi_v3` of the family's
project. It wants four jumpers between two instances of the chip - SCK to
SCK, MISO to MISO, MOSI to MOSI, NSS to NSS - and one pad left free, which
the host drives as its D/C line and the suite reads back; letter `a` needs no
wire. The I2S runs on the same jumpers: CK on SCK's, WS on NSS's, SD on
MOSI's. The jumpers are the nets `sck`, `miso`, `mosi` and `nss` of the board's
table of wires (`test/st/nets_<family>.hpp`), which has their pads; the
application names the slew class and the fastest rate its wires are asked for. `brio flash` writes it, and `brio run <board>
z` runs every letter and counts the verdicts.

On the PC a second program, `test/test_st_spi_v3_i2s/`, judges what no letter
can see from inside a chip: the I2S's waveforms edge by edge against the
manual's figures, and the master clock on its pad.

**What it leaves out**: the costs, which `bench_stm32` measures; a second chip
at the far end, which `test_stm32_rubato_link` gives this host on the
STM32G0B1, under the preemptive kernel, and the SPI suites of the STM32F4 and
the STM32H5 give this client, run by the STM32G0's `spi_peer`; the arbiter,
which is judged on its own (`test/test_spi_bus/`); the slew classes; the
errata; a transfer error; a dynamic clock; the core's sleep. "Not covered yet"
lists the findings no test repeats.

## Bench findings

Measured at 64 MHz on the STM32G0B1 unless a line names another chip. No
figure here is an STM32G4's, and none comes from the suite above, which no
board has run. The self-link is SPI1 as the host and SPI2 as the client of
one chip, joined by four jumpers.

### The registers and the flags

**The reset CR2 is the one misaligned combination the chapter warns
about.** Every register comes out of an RCC reset at table 209's value
(CR1 0, CR2 0x0700, SR 0x0002, CRCPR 0x0007, I2SCFGR 0, I2SPR 0x0002),
and CR2's is DS = 0111 (8-bit) with FRXTH clear: a byte frame with a
half-word read threshold.

**A "Not used" DS code is forced to 0111 and not ignored** (35.9.2):
`DS = 0010` written reads back `DS = 0111`, which is why the driver
refuses the code rather than trusting a readback.

**A pad that is not in an alternate function reads low at the
peripheral's NSS input.** Clearing SSM on a master whose NSS pin is an
ordinary GPIO output raises MODF at once, and the silicon then clears SPE
and MSTR and blocks their return until MODF is cleared (35.5.11). It is
why the host's boot configuration is `SpiNss::software` and why
`SpiHost::init()` never claims the NSS pad.

**The mode fault's clearing sequence.** The SR read followed by the CR1
write clears a fresh MODF, the first SR read after the write already
finding it down, and a write raising MSTR, SSI and SPE takes after it. A
CR1 read, a CR2 read or a second SR read between the two steps changes
nothing. `clear_mode_fault()` answers true.

**Frames on the wire.** All four CPOL/CPHA combinations and both bit orders
byte-exact, a bit-order mismatch producing an exact two-way bit reversal.
**Every frame size from 4 to 16 bits crosses exact in both directions** with a
pattern that uses every bit, which is also the proof of figure 363's access
rule; the unused top bits of a short frame come back zero (a 4-bit frame
carrying 0xFF reads 0x0F at both ends).

**A polled burst loop erases the evidence of its own overrun.** 35.5.11
clears OVR by a read of DR followed by a read of SR, exactly what a loop
that reads the frame and then polls TXE or RXNE does every turn. A loop
that loses a frame finds OVR clear afterwards, and the only witness left
is that the frames do not add up.

**NSS, all four ways.** The client's hardware NSS input is the transaction:
four frames clocked with NSS high reach it not at all, and the next four with
the select low all arrive. **Hardware NSS output is literal in 35.5.5, read
from the far end of the wire**: it falls when SPE is set - measured at 77 CPU
cycles after the CR1 store, so a program that read the level in the next
instruction would read the old one - stays low across every frame of a burst,
and rises only when the peripheral is disabled. It frames the peripheral's
lifetime, not a transaction. **NSS pulse mode frames a data frame**: eight
frames raise the far pad eight times, which is what a latching slave wants and
the opposite of what a device driver's chip select needs. Between them they
are why the host's select is a GPIO.

**The CRC is the arithmetic.** Over six 8-bit frames with the reset polynomial
the host's TXCRCR is 0x5A and so is a bitwise software loop over the same
polynomial; the client's RXCRCR over the same six frames is the same number;
the other direction likewise, and the frame the host reads back where the
checksum belongs is the client's own TXCRCR. A 16-bit CRC matches the software
reference too, over 8-bit frames and over 16-bit ones. **The checksum frame is
the one neither side writes**: after CRCNEXT the shifter is fed from the CRC
register and a store there is one more data frame instead, at whichever end
makes it. 35.5.14's arithmetic confirmed: a 16-bit CRC over 8-bit frames costs
two extra frames on the wire, a matched pair costs one. A client given a
different polynomial raises CRCERR, and 35.9.3's rc_w0 (a write of zero, not
of one) clears it.

**TI mode** carries eight frames byte-exact in both directions with FRF set at
both ends, the polarity and phase forced by the protocol. An 8-bit master
against a 16-bit TI slave did not raise FRE: the slave resynchronized on the
next pulse.

**The disable procedure leaves nothing behind.** Three frames in the
transmit FIFO disabled through 35.5.9's procedure leave BSY low and both
FIFOs empty, the first BSY erratum's workaround. The second erratum did
not show in 32 rounds, which proves nothing about a sporadic coincidence
of two clocks; RXNE, the witness it names, rose on every one.

**The overrun is literal.** Six frames into a client nothing drains fill a
four-frame RXFIFO and raise OVR, and "the newly received value does not
overwrite the previous one" means the FIFO keeps the first four.

**LDMA_TX (35.9.2):** three 16-bit DMA accesses to an 8-bit frame size carry
six frames with the bit clear and five with it set, the odd count told to the
silicon being what stops the dummy half of the last access reaching the wire.

**RXDMAEN stays up under polled frames, and the block behind them is whole**
on this block. An engined host keeps the request's enable up from `init()` on,
so a polled frame or a command's echo raises a DMA request the channel is not
there to serve, and the core reads DR over it. The STM32G0's I2C remembers
such a request and takes a stray beat at the channel's next start ([the
STM32G0's I2C page](../stm32g0/i2c.md), "A DMA request a stopped channel never
served is remembered"); this block's does not. Eight polled frames ahead of a
block on the engines - a read, a write, a command in the loop, after a
transfer error, after another block - leave every block exact, 300 windows of
300 a case, at PCLK/256 and PCLK/32. A frame left unread in the RXFIFO does
show: the block's count comes short and its first cell holds that frame, 300
of 300.

**An SPI interrupt returns the core from a WFI in Sleep mode**, the
implementation table's last row (35.4), in eight rounds of eight.

### The rate on the wire

**Every code is its wire.** 35.5.9 keeps the clock continuous while the
TXFIFO holds a frame, so a frame inside a block is its SCK periods alone,
on the engines and on the polled transmit-only loop, PCLK/2 included
(the frame timed from the difference of two blocks of 2048
and 256 frames, in permille of its SCK periods at the rate asked):

| run | STM32G0B1RE | STM32G071RB |
|---|---|---|
| the engines, 8-bit frames, PCLK/2 .. PCLK/256 | 999 1000 1000 1000 1000 1000 999 1000 | 999 1000 1000 999 1000 1000 1000 1000 |
| the polled transmit-only loop, PCLK/2 .. PCLK/256 | 1000 1000 1000 1000 1000 999 999 1000 | 999 1000 1000 1000 999 1000 1000 1000 |
| the engines, 16-bit frames, PCLK/2 and PCLK/16 | 999, 999 | 999, 999 |
| a 1 MHz ceiling on the engines at a 16 and a 2 MHz core | 1000, 1000 | 1000, 1000 |

With a stated 1 MHz ceiling under a dynamic clock the BR code is resolved
again at every rate - PCLK/64 at 64 MHz, PCLK/16 at 16 MHz, PCLK/2 at
2 MHz - and the link is byte-exact at every one, in both directions. A rate at
which not even PCLK/256 stays under the ceiling is refused: `prepare()` answers
`cannot`, as `init()` answers false there. A change forced by a crystal's
failure cannot be refused: `fail_over()` then answers false, and requests are
held to no ceiling until the program gives the host another `init()`.

**How fast the other end can answer.** On the self-link, with the host's
polled loop pacing the wire, all eight codes are byte-exact in both
directions, up to PCLK/2 = 32 MHz. With both ends on DMA channels, the
clock never pausing, the link is byte-exact to PCLK/4 = 16 MHz and slips
at PCLK/2: a client on engines sustains frames a client answering from
its interrupt cannot. That client, on the same core as the host, holds a
burst to a frame every 320 cycles or so; it hears every frame, and what
slips is its answer.

### What a transaction costs

**A transaction on the engines** (`bench_stm32`: nothing on the wire, engines
of `uint16_t`, the completion awaited on the idle path;
[../design/benchmark.md](../design/benchmark.md)'s grammar, n in bytes, the
wire SCK/8 bytes a second):

| op | n | PCLK/ | wall | busy | irq | isr | wire cycles | rest |
|---|---|---|---|---|---|---|---|---|
| spi.dma (8-bit) | 64 | 2 | 2018 | 934 | 1 | 255 | 1024 | 994 |
| spi.dma (8-bit) | 256 | 2 | 5090 | 934 | 1 | 255 | 4096 | 994 |
| spi.dma (8-bit) | 64 | 8 | 5087 | 934 | 1 | 255 | 4096 | 991 |
| spi.dma (8-bit) | 256 | 8 | 17375 | 934 | 1 | 255 | 16384 | 991 |
| spi.dma.w16 | 128 | 2 | 3064 | 954 | 1 | 255 | 2048 | 1016 |
| spi.dma.w16 | 512 | 2 | 9208 | 954 | 1 | 255 | 8192 | 1016 |
| spi.dma.w16 | 128 | 8 | 9205 | 953 | 1 | 255 | 8192 | 1013 |
| spi.dma.w16 | 512 | 8 | 33781 | 953 | 1 | 255 | 32768 | 1013 |

Every frame beyond the first costs exactly the wire's time - 16.0 HCLK cycles
a byte at PCLK/2, 64.0 at PCLK/8, either width - so the engines keep the FIFO
fed at the top rate and the per-byte time is the wire's. What a transaction
adds is a constant 991 to 1016 cycles of wall: `start()`, one completion
interrupt whose handler is 255 cycles with the meter's stamps, and the idle
path's wake with the bench's own reads; of it the core is busy 934 to 954. The
figure is one for both placements, none of the engines' path being placed.

**The polled loops** (`bench_stm32`: 256 frames, MISO floating, the best
of 8 runs of `start()` alone; the write shape reads nothing back, the
`.rx` one reads every frame into a buffer). x is the wall over the
wire's, so larger is slower:

| op | PCLK/ | `InFlash`: wall, x | `InRam`: wall, x | the vendor's loop |
|---|---|---|---|---|
| spi.poll (8-bit write) | 2 | 4639, 1.13 | 4445, 1.08 | 44709, 10.91 |
| spi.poll | 4 | 8541, 1.04 | 8541, 1.04 | 44775, 5.46 |
| spi.poll | 16 | 33116, 1.01 | 33099, 1.01 | 60398, 1.84 |
| spi.poll.rx (8-bit read) | 2 | 6480, 1.58 | 6185, 1.51 | 44709, 10.91 |
| spi.poll.rx | 4 | 8623, 1.05 | 8531, 1.04 | 44775, 5.46 |
| spi.poll.rx | 16 | 33117, 1.01 | 33095, 1.00 | 60398, 1.84 |
| spi.poll16 (16-bit write) | 2 | 8499, 1.03 | 8493, 1.03 | 48589, 5.93 |
| spi.poll16 | 4 | 16688, 1.01 | 16688, 1.01 | 48589, 2.96 |
| spi.poll16 | 16 | 65829, 1.00 | 65832, 1.00 | 103121, 1.57 |
| spi.poll16.rx | 2 | 11313, 1.38 | 10025, 1.22 | 48589, 5.93 |
| spi.poll16.rx | 4 | 16769, 1.02 | 16694, 1.01 | 48589, 2.96 |
| spi.poll16.rx | 16 | 65851, 1.00 | 65838, 1.00 | 103121, 1.57 |

The write shape is the chapter's transmit-only loop (frames in on TXE, two
byte frames an access, the unread echoes' overrun cleared at the tail), at the
wire's rate at PCLK/4 and slower at both widths and within an eighth of it at
PCLK/2; the receive shape keeps three frames in flight frame by frame below
six and packs above it (two frames an access each way, two pairs in flight,
the odd last one by a byte with FRXTH moved for it and back) - 24.0 cycles a
frame against the wire's 16 at PCLK/2, byte frames from the flash running over
the wire at PCLK/4 too, and at the wire at PCLK/16 and slower; its PCLK/2 and
/4 figures from the flash move with where the image places the transaction:
two other images read 6463 and 6867 cycles at PCLK/2, 8602 and 9235 at /4.
From the difference of the 256- and 16-frame walls at PCLK/2, the loop's frame
is 16.8 cycles written, 24.0 read, 32.0 and 43.0 in half-words (16.0, 23.0,
31.95 and 38.0 from SRAM).

The vendor's loop is ST's HAL v1.4.7 `HAL_SPI_TransmitReceive`, measured with
the same ruler on the same pads: one frame in flight (a `txallowed` flag
alternates a TXE-gated store with an RXNE-gated load) and a `HAL_GetTick()`
test per turn, 175 cycles a frame in byte frames and 190 in half-words at
PCLK/4 - it does not pack in its polled path (the packing is its interrupt
receiver's). So brio's loops take 4.8 to 5.2 times less of the time at PCLK/4
in bytes and 2.9 in half-words, and at PCLK/16, where brio's are the wire's,
the vendor's stays 1.84 of it in bytes and 1.57 in half-words. Its fixed cost
at PCLK/16 is 788 and 1063 cycles above the wire for a request of one and
three frames, against brio's 310 and 394 (below).

A two-byte phase packed costs 35 cycles more than frame by frame: the two
accesses to CR2 for the threshold moved and moved back outweigh the two
accesses to DR a pair saves, which is where `packed_min_frames` comes
from.

**A request's fixed cost** - the price of a DCS command - from the same
program: a polled command of one byte and 0, 2 and 15 bytes of data,
write-only, a select and a D/C line, at PCLK/16:

| op | n | `InFlash`: wall, rest | `InRam`: wall, rest |
|---|---|---|---|
| spi.req | 1 | 438, 310 | 413, 285 |
| spi.req | 3 | 778, 394 | 745, 361 |
| spi.req | 16 | 2481, 433 | 2456, 408 |

"Rest" is wall minus the wire's cycles, the ruler's 62 or so inside it.
The 3-byte request's some 332 net cycles (299 under `InRam`) are some 180
instructions and 14 APB accesses, and the silicon's own latencies at each
phase's two ends, about 50 cycles.

**The host's placement**: `SpiHost<..., InRam>` runs the polled transaction
as one flattened instance in SRAM - 1736 bytes on an STM32G0, both widths
and every shape, on an engineless host and an engined one alike - behind
the `start()` that stays in the flash. The engines' path takes no
placement (once a block), nor does `SpiClient` (its runs are inline in
their caller, which the program places). Against a flash at two wait
states it takes 5 % off the receive loop at PCLK/2 in byte frames, 11 % in
half-words, 25 to 33 cycles off a short request, and nothing that matters
at PCLK/4 and slower, where the wire is the bound.

**Which engine costs the core less** - guidance for the program that names
one, from figures measured on the STM32G0B1; the host reads none of it. On the
engines a request costs the core a fixed E - `start()`, the two channels
programmed, the completion's vector - whatever its length; polled, a fixed
part F and each frame's time: max(W, the receive loop's turn) for a frame
read, max(W, the transmit-only loop's turn) for a frame written, W the frame's
PCLK cycles at the code and size (bits x the division) - the FIFO keeps frames
in flight on both loops, so no frame pays an idle bus. So the engines cost the
core less from N = (E - F) / frame frames, rounded up. Measured - **E 851 for
a read and 863 for a write, F 429 and 400, E - F 422 and 463** from the flash
at 64 MHz, 467 and 474 from SRAM. Other layouts of the image read E - F up to
448 and 486, which moves a cell of the table by up to one. The loops' turns:
**24.0 cycles a frame read in byte frames, 43.0 in half-words, 16.75 a frame
written** (the wire's 16 and 32), 23.0, 38.0 and 16.0 from SRAM; at PCLK/4,
byte frames read from the flash run at 32.25 against the wire's 32. What that
gives, from the flash:

| the engines cost the core less from | /2 | /4 | /8 | /16 | /32 | /64 | /128 and slower |
|---|---|---|---|---|---|---|---|
| 8-bit frames read | 18 | 14 | 7 | 4 | 2 | 1 | 1 |
| 8-bit frames written | 28 | 15 | 8 | 4 | 2 | 1 | 1 |
| 16-bit frames read | 10 | 7 | 4 | 2 | 1 | 1 | 1 |

In words: a single frame already costs the core more polled than on the
engines at PCLK/64 and slower, at PCLK/32 for 16-bit frames read; at PCLK/2 a
request under eighteen byte frames read, or twenty-eight written, costs it
less in the loop. These are cycle counts at 64 MHz: at a slower clock the same
code takes fewer cycles and the edge sits a little lower. Through the arbiter
the engines pay its second dispatch besides, which this arithmetic does not
count. A request's length is the program's to know; the choice is its own.

**The longest handler in the image** bounds nothing here but the bus's
continuity: what is in flight on the receive shapes - written and not yet read
back - never exceeds the RXFIFO's capacity, the TXFIFO drains into it and the
clock stops, so a handler of any length delays the loop and loses no frame.
Measured: with the tick's handler stretched to some 1500 cycles (four byte
frames at PCLK/2 are 64), a hundred receive runs of 256 bytes each at PCLK/2,
PCLK/4 and PCLK/16 polled, and at PCLK/4 on the engines, all complete.

### The I2S

Measured from I2S1, master transmitter, to I2S2, slave receiver, on three
of the self-link's wires.

Sixteen 16-bit samples cross value for value, CHSIDE alternating left and
right frame by frame. 35.7.4's formula, timed: I2SDIV 21 with ODD clear
predicts 47619 Hz, and eight stereo frames timed whole gave 44172 to 45133 Hz.
The same divider with the master clock out divides by 256 instead of 32, an
eightfold drop (5952 Hz predicted, 5891 measured); the link still carries
every sample. The three stereo standards - Philips, MSB-justified,
LSB-justified - each carry eight samples value-exact; all three data lengths
do in a 32-bit channel frame, with the 24-bit length's second packet judged on
the eight bits that are really on the wire because the other eight are padding
the receiver zeroes. **The underrun (35.7.8) is gone by the next read.** A
slave transmitter whose data register was never written raises UDR when the
master's clock asks for a sample it has not got, and reading the flag clears
it: a poll loop that asks whether UDR is set is the thing that clears it.

### Against a second board

The host on SPI1 against an STM32F446RE's client (its SPI2) and against
an STM32H523CE's (its SPI1); the far board reports what it heard.

**Modes and bit orders.** All four modes and both bit orders are
byte-exact between the two chips, and a bit-order mismatch is an exact
two-way bit reversal.

**The rates.** Against the F446 every code is byte-exact both ways from
PCLK/256 to PCLK/4 = 16 MHz; PCLK/2 = 32 MHz is outside that client's
specification (22.5 MHz, DS10693 table 63), and there it hears every frame
and its answers are read wrong. Long windows find PCLK/4 marginal on those
wires: thirty-two frames on the engines, or sixteen 16-bit frames on any
path, slip in up to one window in ten; nothing slipped at PCLK/8. Against
the H523, on 11 cm of wire, every code is exact both ways to PCLK/2.

**16-bit frames**, thirty-two a window, are byte-exact both ways
at every code to 16 MHz from the polled loop and from half-word engines, a
frame taking its sixteen SCK periods and no more on both, at PCLK/16 and at
PCLK/4.

**The transmit-only shapes**: 33 frames, 8- and 16-bit, through
the polled transmit-only loop and the engines' held sink, every one heard
exact by the F446 listening with its answer line dark, at every code to 32
MHz: a client that only listens holds above the ceiling its answers break at.
Odd counts, 7 and 33 byte frames, are exact both ways.

**The CRC against another chip's unit**, driven by hand on the
resource, sixteen data frames a window, CRC-8 0x07 on 8-bit frames and CRC-16
0x1021 on 16-bit ones: at every code to 16 MHz this end's TXCRCR is the
bitwise arithmetic of what it sent and its RXCRCR of what came, the CRC frame
it reads is the arithmetic of the F446's stream, CRCERR stands at neither end.
A CRC frame sent as data with its last bit flipped raises CRCERR at the far
end, and one from the F446 raises it here, in both widths, every data frame
still exact.

**The CRCNEXT window**: with one frame in flight - each written
into an idle shifter - a CRCNEXT store landing 16 to 26 core cycles before the
last data frame's RXNE (as a poll of about ten cycles a turn first sees it)
corrupts both calculators: the transmit one shifts once more, so the CRC frame
sent is the right CRC moved up a bit (0xD3 went out as 0xA6), and the receive
one is not frozen, the CRC frame summed into it (RXCRCR 0x00); CRCERR stands
at both ends, every data frame exact. A store before the window is clean. A
store after the frame has ended is never acted on: no CRC frame is clocked at
all - CRCNEXT stays set, TXE stays low, the far client waits out the select
for a frame that never comes and reports nothing wrong. That region is the one
RM0444 35.5.14's rule ("The CRCNEXT bit must be set before the end of the last
data frame transaction") excludes; the window before the end is what it does
not, and ES0548 lists nothing. The window is in core cycles, not in bits - the
same 16 to 26 before RXNE for 8- and 16-bit frames from PCLK/4 to PCLK/16 -
and 6 to 12 cycles wide, and where a store lands against it moves with the
code's placement. At 8-bit PCLK/2, a frame of 16 core cycles, one frame in
flight cannot set the bit in time at all. **So write the last two data frames
as one burst into the TXFIFO and CRCNEXT right after them**: the bit lands
while the second-to-last frame is still in the shifter, a whole frame and more
before the window, and the CRC holds at every code.

ST's HAL (v1.4.7, `HAL_SPI_TransmitReceive` with its CRC) meets the same
window on the same board, with the same corrupted values: built at -O0
its CRCNEXT store lands inside it at 8-bit PCLK/8 in every window, and at
8-bit PCLK/4, at any optimisation level, it comes after the last frame has
ended, no CRC frame is clocked and the call returns HAL_TIMEOUT. The
window is the silicon's.

**The simplex lines, the software select and `prime()`** (every
window judged at the far end by the F446):

- **A client with no select pad** (`SpiClient` over pads whose `nss` is empty,
  `SpiNss::software`) is deaf with SSI high: twelve frames clocked at 1.406
  MHz, not one arrives and the run ends `stalled` on its budget. Selected by
  `select(true)` once the program has seen the far select fall (the pad read
  as a plain input), both streams are byte-exact from the first frame and the
  run ends `complete` on its count - the one end a run without a pad has.
- **The host's single line out** (BIDIMODE + BIDIOE, through the resource:
  `direction()`, TXE-paced writes, `disable()`): 32 frames heard exact by the
  far end's receive-only run at PCLK/64 and PCLK/16, the RXFIFO empty after
  every window - with BIDIOE set the receiver takes nothing.
- **The host's receive-only clock** (RXONLY): sixteen frames of the far answer
  run read exact at both rates; `disable_receive_only()` at the sixteenth RXNE
  stops the clock inside the seventeenth frame and BSY falls.
- **The client's single line out** (BIDIMODE + BIDIOE on MISO, `answer()`):
  twelve answers read exact by the far host from the first frame, the run
  `closed` on the select. **The client's receive-only run** (RXONLY,
  `drive_output = false`, `receive()`): twelve frames exact, `complete`. Both
  take NSS from the pad, so the select's wire decides ("The pads").
- **`prime()`, by its absence**, over every ordered pair of modes (the host
  left at the first with the select high, the select then falling before
  `start()` applies the second): a pair that keeps CPOL moves no edge; a pair
  that flips it slips exactly one bit from the first frame. Which flips count
  is the client's silicon: the F446's slips only on a flip that lands in CPHA
  = 0, the H523's on every flip. So the verb is for every caller that frames
  the select by hand. Primed, the pairs that slipped are exact.

**Two host types on one instance do not share it.** Each `init()` resets
the block, its DMA requests with it, and the vectors' glue belongs to one
type at a time: a program that uses an engineless host and an engined one
on the same instance runs the engined one's `init()` again before its next
request, or that request's completion never comes.

### After a stall or a transfer error, measured

**The next request is exact** (against the F446, `recover()` never
called). A stall is staged with SPE taken down under the host, which leaves
the frames written standing in the TXFIFO: a polled write, a polled read, and
the command phase of a request naming the engines. Each ends `spi_stalled`
with the select high, and the next window, 32 frames at PCLK/32, polled or on
the engines, exact at both ends; with no reset the same windows are wrong in
all 32 frames. **How long a dead bus holds `start()`**: the budget, the
request's frames and two more at the applied rate, counted in polls of 11 to
34 cycles. A nine-frame write at PCLK/32 is 2816 polls, 1.07 ms at 64 MHz, the
same read 1.47 ms, a one-frame command phase 136 us. A poll takes at least a
cycle, so a wait never gives up before the wire could have ended, and a
handler landing on the loop costs a poll at most. At the slowest rate the same
arithmetic holds a dead bus longest: 2048 frames of 16 bits at PCLK/256 are
8.4 million polls, some 3 s at 24 cycles a poll, by arithmetic. `recover()`
over three frames standing in the TXFIFO with SPE down measures 1010 cycles
(15 us).

**The select is released before the reset, and the pad shows why.** This block
drives SCK only while SPE is set: with the pad's pull-down on in mode 3 it
falls when SPE falls and rises on the enable, and with no pull it held its
level through the reset and no edge came within 1 ms on these wires. On a bus
with such a pull the reset's edges all come with the select high.

**A transfer error.** A buffer in reserved address space gives the DMA's
transfer error (RM0444 10.4.7, RM0440 12.4.7) and no fault of the core. A
transmit buffer there stops the channel on its first beat, no frame clocked; a
receive buffer there stops the receive channel on the first frame back, the
transmit channel ahead of it, and three frames stand in the RXFIFO behind it
every run. `dma_isr()` answers true once, `status()` is `spi_dma_fault` and
the select the request named is high. The next window, polled or on the
engines, is exact at both ends with no `recover()`; with the reset taken out,
the window on the engines reads the frames standing in front of it, all 32
frames out of place.

**Through the arbiter**, two requests posted from one dispatch, the first
bound to fail: the replies come in order, `spi_stalled` then `spi_ok` and
`spi_dma_fault` then `spi_ok`, the second's window exact at both ends,
polled and on the engines.

**The clock gate closed under the host** is the reset's limit. A polled write
stalls after its budget, the next one too, and `recover()` answers false; the
gate opened and `recover()` called, it answers true and the next window is
exact. With the gate opened and no `recover()`, CR1 reads 0x0000 (the pulse
reached the block through the closed gate), one more request stalls and its
own reset is the way back, the next window exact.

## Not covered yet

**Driver gaps** - a program that wants one of these reaches the resource
or the registers itself:

- **the disable procedure's waits are bounded for the slowest rate, not the
  applied one.** `Spi<n>::disable()`, `disable_receive_only()` and
  `i2s_stop_transmit()` derive their budgets from the slowest frame or slot
  the block can make at the widest APB ratio (the header's arithmetic: on an
  STM32G0 18 725 and 9 363 turns for FTLVL and BSY, 149 504 for each I2S
  wait), a resource verb below the host, which has no rate of its own and
  whose answer the host drops. A rate change behind a stalled block pays them
  once; a bound at the applied rate means handing the resource that rate. A
  client's FIFO empties at its host's clock, which no budget here can know:
  the derived one covers a host no slower than this chip's slowest rung.
- **no half-duplex or receive-only task.** `SpiDirection` and its verbs are on
  the resource and `spi_config_valid()` knows the rules, but `SpiHost`'s
  Request is full-duplex only: a bidirectional device wants a direction turn
  in the middle of a transaction, which is a second Request shape and belongs
  with its first real user.
- **no DMA engine parameters on `SpiClient`.** Left for a device-shaped user;
  a program drives the client's channels raw.
- **no CRC phase in `SpiHost`'s Request or in `SpiClient`'s runs.** The unit
  is the resource's (`crc`, `crc_polynomial`, `crc_next`, the two
  accumulators, CRCERR), measured on the wire by hand from both ends; a CRC
  phase in the tasks - the last two frames in one burst and CRCNEXT after
  them, or the engines' own "CRC transfer managed by DMA" - is born with the
  first device that checksums its frames.
- **no check that a pad can take the class asked.** Which pads lack the upper
  classes is the data sheet's pin table, which no device header carries ([the
  STM32G0's page](../stm32g0/spi.md), "The pads").
- **packed 8-bit DMA is the resource's and not the task's.** LDMA_TX and
  LDMA_RX are verbs and the rule is measured, but the task never packs:
  packing needs the caller's own buffer layout.
- **`SpiClient` has no address-recognition or wake feature** because this
  peripheral has none. The implementation table's "wake-up capability from
  Low-power Sleep" (35.4) is the plain interrupt.
- **the I2S receiver's shutdown sequence is the caller's.** 35.7.5 gives three
  sequences keyed by DATLEN, CHLEN and I2SSTD, each of them a wait for the
  last RXNE or the one before it and then for a number of I2S clock cycles in
  a software loop - and how long an I2S clock cycle is depends on a prescaler
  the slave side does not own. `i2s_disable()` clears I2SE and says so; a
  driver that guessed would be stating a fact it cannot enforce.
- **no I2S task.** The chapter's own DMA note (35.7.9: "the DMA works in
  exactly the same way as it does in SPI mode") makes a streaming I2S a
  `util/block_stream.hpp` user, and that is born with its first real audio
  device.

**Implemented but not bench-verified** - it compiles for every part, but
no silicon has run it:

- **the suite, on any board** ("The suite" above): its letters have run on
  the model of the block alone. On a chip they would also judge what no
  measurement above does: LDMA_RX, the checksum on the engines at both ends
  at once, and TI mode at every rate the wires carry.
- **the STM32G4.** Every figure on this page is another chip's.
- **the select's setup refused after the select fell** ("The select's
  setup" says which program reaches it): nothing stages it.
- **`error_isr()` ending a block that lost a frame.** Requests on the
  engines beside three memory copies on the same controller all ended and
  lost no frame, so the ending has not been met. Two copies at the receive
  channel's level on lower channel numbers would stage it.
- **the engined host's shapes on the self-link, and the transmit-only
  loop's tail against a select and a D/C the host moves**: judged against a
  second board that framed its windows with 30 us of hold on each side, and
  by what the block holds after a request with no wire. The suite's letter
  `j` judges both, the D/C under every frame included.
- **the single line receiving (BIDIMODE, BIDIOE clear), in either role.**
  The far end must drive the pad this end listens on; a three-wire device
  (a sensor with one SDIO line) would measure it. The single line out is
  measured both ways.
- **the I2S asynchronous start (ASTRTEN)** and the PCM long-frame
  synchronization: the suite's letters `p` and `r` judge both, on the model
  alone so far.
- **the I2S master clock's own frequency**: 256 x Fs, about 12 MHz, needs
  a counter on the pad. Its effect on the sampling rate is measured.
- **PCM's frame count**: with I2SSTD = 11 WS is a frame synchronization
  pulse, and a slave collects one sample fewer in the same window than
  under the stereo standards; those that arrive are exact. On the model the
  missing one is the first, lost by a slave that starts on the transition of
  WS (ASTRTEN clear) with CK low at rest; a slave that starts on the level
  hears them all. The suite's letter `p` judges the second and prints what the
  first hears.
- **the TI frame error (FRE)**: the one staging a single board affords, a
  frame-size mismatch, does not raise it.
- **BSY standing after a raw SPE clear** with the transmit FIFO full, the
  first BSY erratum itself: the driver has no raw clear, and nothing
  judges what BSY reads after one.

**Measured, and repeated by no test** - the bench findings above state
them; neither the suite nor another program of the tree stages them again:

- a raw write with SPE set landing on all seventeen configuration fields (the
  suite judges the driver's refusal of each, not what the silicon would do);
- the mode fault's clearing sequence with other reads between its two steps,
  and an NSS pad out of its alternate function reading low;
- the second BSY erratum, and what a polled burst does to its own OVR;
- a frame left unread in the RXFIFO ahead of a block on the engines;
- the wake of the core from Sleep by an SPI interrupt;
- a stated ceiling resolved again at each rate of a dynamic clock;
- the refusal of a frame the engines cannot carry (a wide one on byte
  engines, or from an odd address);
- a transfer error on either channel and the request after it, a stall of a
  read or in the command phase ahead of an engined block, two queued requests
  of which the first fails, the clock gate closed under the host, `recover()`;
- the CRCNEXT window, and this host's CRC against another chip's unit;
- `prime()` by its absence, and a client under the software select, deaf with
  SSI high;
- the slew classes on a bus of wires: the class is a choice each board makes
  for its own wires, and the suite takes it from the program that runs it.

**Findings left open, with what would settle them:**

- **the CRCNEXT window's cause**: a store 16 to 26 core cycles before the last
  data frame's RXNE corrupts both calculators, in core cycles at every rate
  measured, where RM0444 asks only that the bit be set before the frame's end.
  What the block does there - when it samples CRCNEXT against the last frame's
  end, and why a store a few cycles early shifts the transmit calculator once
  more and leaves the receive one running - is ST's to describe, and that
  description would settle it.
- **the 16 MHz rung against the STM32F446RE**: one fitting of the same
  four wires slipped a frame in four runs of ten where another ran ten of
  ten. Walking the MOSI pad's class on both fittings would separate the
  wires from the pads.
- **the packed receive at PCLK/2 runs at 24.0 cycles a frame against the
  wire's 16** (x 1.58 on 256 frames; 23.0 and x 1.51 from SRAM): a loop turn
  of some 26 instructions with four taken branches and three APB accesses per
  pair. What would move it: the pairs-only loop unrolled by two. The write
  shape is on the wire's time.
- **why the receive loop's flash figures move with where the image places
  it**: the flash's 64-bit lines behind the prefetch are the candidate; an
  alignment attribute on the transaction, measured, would say.
