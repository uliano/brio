# SPI / I2S, version 2 of ST's block

This page is for a programmer who needs an SPI bus - a sensor, a display
controller, a memory or another chip on three or four wires, with this chip as
the host that drives the clock or as the client that answers it - or an I2S
audio stream, which the same block carries. The block is version 2 of ST's
SPI: frames of 8 or 16 bits, one buffer each way and no FIFO, a hardware CRC.
The STM32F4 carries it, and its driver is `brio/st/spi_v2.hpp`
([README.md](README.md) says what a version is and how its description is
proven).

What a chip decides around the block - which instances it has, their
addresses, clock gates, interrupt lines and DMA streams, the clocks of the two
faces, the pads and the slew class an erratum asks of them - is on the
family's page, with every figure measured on a chip: [the
STM32F4's](../stm32f4/spi.md).

A program includes its family's `spi.hpp` and writes the names that header
gives. `Spi<n>` is the instance in its SPI face, one function per register
fact, and `I2s<n>` the same block in its audio face. `SpiHost<n, pins, ...>`,
the host engine, runs one transaction at a time - a chip select, an optional
command phase, a data phase - either polled inside the call or on its DMA
engines (the plural always means the two DMA streams bound to the host), and
it is what the shared SPI bus of [design/spi-bus.md](../design/spi-bus.md)
drives. That bus is an arbiter: an active object (AO: a component of a brio
program with its own event queue, served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)) that takes the
requests of the active objects sharing the wire, runs them one after another
on the engine and replies to each when its transaction is done. `SpiClient<n,
pins>` is the other end of the wire, a polled surface. They are aliases of
this driver's `SpiV2`, `I2sV2`, `SpiV2Host` and `SpiV2Client` over the
family's table of facts, and a program names neither the classes nor the
table.

```cpp
constexpr brio::SpiPins spi5{.sck  = {'F', 7, brio::PinFunction::af5},
                             .miso = {'F', 8, brio::PinFunction::af5},
                             .mosi = {'F', 9, brio::PinFunction::af5}};
using Bus = brio::SpiHost<5, spi5>;
using Cs  = brio::Pin<'C', 1>;

Cs::output(true);                       // the select, parked high
(void)Bus::init(clock);                 // no ceiling: nothing for it to refuse

const uint8_t cmd[1] = {0x8F};          // read, register 0x0F
uint8_t who = 0;
Bus::Request r{};
r.cs      = Cs::ref();
r.cmd     = brio::lend<brio::Lease::reply>(cmd);
r.cmd_len = 1;
r.rx      = brio::lend<brio::Lease::reply>(&who);
r.len     = 1;
r.mode    = brio::SpiMode::mode3;
r.clock   = brio::SpiClock::div16;
r.engine  = brio::SpiEngine::polled;
(void)Bus::start(r);                    // a polled request is always done on return
const bool good = Bus::status() == brio::spi_ok;   // only then is `who` the device's
```

Line by line: `spi5` names the three pads with the alternate function the data
sheet gives SPI5 on them (AF5), which nothing in the code can check; `Bus` is
the engine over SPI5 on those pads, with no DMA engines; `init()` takes the
clock type's tag (`constexpr SysClock clock;`) and, with no ceiling named,
accepts every rate. The `Request` describes the transaction: `cs` the select
pad as a `PinRef` (a port and a mask the engine drives low around the
transaction), `cmd` and `cmd_len` the command phase, `rx` and `len` the data
phase's input buffer and its length in frames (no `tx`: the data phase clocks
out 0xFF), `mode` the SPI mode, `clock` the rate as a division of the
instance's own bus clock and `engine` the way to run it.
`brio::lend<brio::Lease::reply>` marks each buffer as lent to the engine until
the transaction ends ([design/kernel.md, "Payloads: what travels inside the
event"](../design/kernel.md#4-payloads-what-travels-inside-the-event-kernelborrowedhpp)).
A polled request runs inside `start()`, which returns true because the
transaction has ended when it returns: that it ended, not how, which is what
`status()` says.

What decides correctness even there. The select pad must already be an output
parked high: `start()` only sets and clears it, so a pad still in its reset
state, an input, never selects the device. `init()` after the clock's: it
reads the bus rate from the clock type and not from the hardware, and the
ceiling is computed from that rate. A nonzero `cs_setup_us` is a wait on the
clock itself, read at the moment it runs, and needs SysTick's counter running:
`init()` binds the setup's wait to the clock (`delay_bound()`,
`cortexm/delay.hpp`) and `start()` judges it before the select moves. A setup
the counter cannot time - SysTick stopped, or a dynamic clock's rate not
settled - is refused, `start()` answering `spi_rejected` with neither the
select nor the D/C moved and nothing on the wire (an owed reset may have been
paid). Under a crystal's fall the wait starts again in full at the rate the
fall left. And "it is done" is not "it succeeded": `start()` returns true on a
polled request that stalled too (a flag the loop waited for never rose within
its budget), with the select and the D/C released, the peripheral reset and
`status()` answering `spi_stalled` instead of `spi_ok`, so a program that must
trust `who` reads `status()`, as the block does, and calls nothing else: the
next request starts on a clean block.

One more decides correctness before the first frame. **On a bus of wires the
slew class of every driven pad is a correctness parameter**: `init()` puts the
pads at `medium`, and SCK at the class an erratum asks for at the instance's
bus clock, which a bus of wires may not bear ("The pads"); the `Config`
`init()` takes names another class.

A polled request runs an explicit loop at every length, on a host with DMA
engines too: it arms no interrupt, of the instance or of a stream, so **it
needs no interrupt vector bound**, and its loop waits with interrupts enabled;
the buffers are read and written inside `start()` and are the caller's again
when it returns. **It holds the core for its whole wire time**: under the
cooperative kernel (`Tenuto`) every other active object waits with it, only
handlers running, and a stall holds them for the budget. The budget is one
poll for each core cycle of the request's wire time and two frames more; a
poll takes several cycles, so a stall lasts several times the wire's time (the
family's page has it measured). Through the arbiter a request is posted
instead (the block "The same bus shared, through the arbiter" below): the post
returns at once, the loop runs later in the arbiter's dispatch, and the
buffers are lent from the post until the `SpiDone` reply arrives, untouched
and in scope until then, which nothing checks.

A request naming `SpiEngine::dma` runs on the DMA engines at any length. Three
things make that work. The host's type names its two DMA engines. The host's
`init()` arms both streams, which opens the controller's clock gate and their
NVIC lines, and enables the instance's own NVIC line. The program binds the
two streams' vectors to `Bus::dma_isr()` and the instance's vector
(`SPI1_IRQHandler` ... `SPI6_IRQHandler`) to `Bus::error_isr()`; a true answer
from either is the edge the glue posts `TransferDone` on. The instance's
vector is where a frame the receive stream lost ends the block ("The engines"
below), and an image that leaves it unbound is refused at its link
(`util/vector_need.hpp`). What the engines cannot carry - on a host with none,
everything - is refused with `spi_rejected` before the select falls, and so is
any request while this host's own block is still on the streams, the one busy
check ("The engines" below). **The request runs on the engine it names and on
no other**: name the engines when the other objects must run through the
transfer or a long read wants the wire's rate, and the loop otherwise; "Which
engine costs the core less" on the family's page gives the lengths, as
guidance, and nothing in the host reads them. **When a request ends, the wire
has ended**, on both engines: the select rises and the answer comes after the
last SCK edge ("When a request ends" below).

## Documents of record

| Document | What it gives here |
|---|---|
| RM0090 Rev 22, chapter 28 (STM32F405 to STM32F439) | the block; the section numbers 28.n of this page |
| RM0390 Rev 6, chapter 26 (STM32F446) | the same registers; the section numbers 26.n of this page |
| RM0383 Rev 4, chapter 20 (STM32F411) | the same registers |
| ES0182 2.12, ES0206 2.12, ES0287 2.11, ES0298 2.14, ES0321 2.14 | the errata of the block: five on every part, others on some ("What the silicon does") |

The registers are one description in the three manuals but for one bit: RM0390
26.7.8 gives I2SCFGR an ASTREN, bit 12, that the other two do not have ("Not
covered yet").

Driver: `brio/st/spi_v2.hpp`, over the register description
`brio/st/regs/spi_v2.hpp` and the words every version of the block shares,
`brio/st/spi_words.hpp`; the family's names in its `spi.hpp`. The bus
vocabulary above it is `util/spi_bus.hpp` over `util/bus_master.hpp`.

Test suite: `test/st/spi_v2_suite.hpp` and `test/st/spi_v2_i2s_suite.hpp`, one
for every chip that carries the block ("The suite" below).

## What the silicon does

**Nine registers, no FIFO.** CR1/CR2/SR/DR/CRCPR/RXCRCR/TXCRCR/ I2SCFGR/I2SPR,
and no frame size beyond eight or sixteen bits: one transmit buffer, one
receive buffer, one shift register (26.3.9). TXE means "the buffer moved into
the shifter" - at the first bit of the frame, so the next frame can be stored
behind it and the stream is continuous (figure 311) - and RXNE "a frame has
been shifted BOTH ways", on the last sampling edge. An overrun (26.3.13)
leaves the receive buffer holding the frame before it and loses every frame
received after it, the transmit side going on regardless; its clearing
sequence is a DR read and then an SR read. The host's loops are written on
those facts: "The host above the wire", below.

**The bus decides the rate.** BR[2:0] divides the clock of the bus the
instance sits on, by a power of two from 2 to 256, and not the core's: on a
chip whose two APB buses differ, two instances at the same code run at two
rates. The driver asks the chip's table for the bus's.

**Enable-protected and not.** DFF and CRCEN "should be written only when SPE
is 0" (28.5.1), and BR, CPOL, CPHA, LSBFIRST and MSTR "should not be changed
when communication is ongoing" - so a request that changes the frame size, the
mode or the rate costs a disable/enable pair, and one that changes nothing
costs nothing. BIDIOE is the exception the chapter allows while the block
runs, which is what makes a three-wire turnaround possible at all.

**Three chip-select arrangements** (28.3.1). SSM with SSI is the software one,
and it leaves the NSS pad free - which is what a bus AO's GPIO select needs; a
host under it must hold SSI high, because a low SSI on a master is the mode
fault. SSOE drives the pad low while SPE is set and gives up multi-master. The
hardware input is the multi-master arrangement, where another master pulling
NSS low demotes this one.

**The flags are cleared by sequences, not by a clear register** (28.3.10): the
overrun by reading DR and then SR - the DR read alone does not do it; the mode
fault by an SR access while MODF stands and then a CR1 write; the CRC error by
writing a zero into it, the one rc_w0 bit of the register; the TI framing
error and the I2S desynchronization by reading SR; the I2S underrun by reading
SR.

**Five errata stand on every part whose sheet was read** (the numbers are
ES0206's), and the driver answers them:
- *BSY may stay high when the SPI is disabled* (2.12.1). The disable procedure
  waits for TXE and then for BSY in the transmitting configurations, and in
  master receive-only - RXONLY, or bidirectional with the output off - it does
  not look at BSY at all, the errata's own instruction. With RXONLY the flag
  "is always read at 1" while the clock runs (28.3.5), and on the bidirectional
  line it "is kept low during reception" (28.3.7): neither tells an end.
- *Anticipated communication upon a transit from slave receiver to master*
  (2.12.2): the clock starts on the MSTR write even with SPE clear.
  `configure()` pulses the RCC reset line before writing a host configuration
  over a client receive-only one - the errata's first workaround, free on the
  ordinary path.
- *A wrong CRC when the polynomial is even* (2.12.3): an even polynomial is
  refused, so the unit is never armed with a divisor that computes nonsense.
  The reset value 0x0007 is odd.
- *The last received bit may be wrong when the SCK feedback is slow* (2.12.4).
  The internal loop back from the SCK pad must return inside two bus clock
  periods, so the errata's table bounds the bus clock by the pad's slew class.
  It is a pad fact and not a rate fact: the SPI's own bit rate does not enter
  it. The chip's table holds the figures and picks the class a host's SCK
  takes, unless its `Config` names one ("The pads").
- *BSY may stay high at the end of a transfer in slave mode* (2.12.5): nothing
  on the client's side waits on BSY to decide that a transaction ended.
  `Spi<n>::disable()` does look at it, bounded, and answers false.

**Three more stand on some parts only**, and no code can answer them for the
program:
- *An I2S slave enabled at the wrong moment stays out of step* (ES0182 2.12.6,
  ES0206 2.12.6, ES0287 2.11.6: the STM32F405 and F42x classes and the
  STM32F411). Enabled while the master's clock runs and WS is at its active
  level - low in the Philips standard, high in the justified ones - it starts
  at once, and the two are out of step "throughout the whole communication". A
  program enables a client with WS at its rest level, which is 28.4.8's rule on
  every part, and one that finds itself out of step disables it and enables it
  again there.
- *An I2S slave in PCM's short frame may be one bit off* (ES0298 2.14.3, ES0321
  2.14.3: the STM32F446 and the F469 class), when its master does not hold WS
  long enough after the clock and ASTREN is 0, the only setting this driver
  has. The sheets' way out is ASTREN = 1 ("Not covered yet").
- *The checksum under DMA in full duplex* (ES0321 2.14.7, the F469 class) may
  freeze in a later transfer when the receive stream's count includes the
  checksum's frame and the transmit stream's does not. A program gives both
  streams the count of the data and reads the received checksum from DR itself,
  as the suite's letter `i` does.

**The audio face is one bit of I2SCFGR.** Every instance has the registers;
which have the function behind them is the manual's memory map and not the
device header, so the chip's table says it (`has_i2s`). Full duplex is a
second block on the chips that have one (I2Sext: always a slave, on the
instance's own clock and word select, sharing its gate, its reset and its
vector) and two whole instances paired where there is none. The I2S divides a
clock of its own, which the chip selects and makes outside this block, and not
its bus's.

**The clock generator's arithmetic** (28.4.4): the whole divisor is `2 x
I2SDIV + ODD`, and a frame is two channels of 16 or 32 bits - except with the
master clock out, where the divisor becomes 256 x that whatever the channel
width, which is the MCK = 256 x FS rule. I2SDIV 0 and 1 are forbidden. A
channel is 32 bits by hardware whenever the data is wider than 16, whatever
CHLEN was written with.

## Types and verbs

`Spi<n>` - the resource, one instance in its SPI face. Facts: `number`,
`on_apb2`, `irq`, `has_i2s`. The gate and the reset: `bus_clock`, `reset`. The
configuration: `configure` (the whole `SpiConfig` with SPE clear, refusing
what `spi_config_valid` refuses), `enable`, `enabled`, `disable` (the
errata-aware drain), `master_receive_only`, `bidirectional_output`,
`bidirectional`. The data: `data` in both directions, `data8`, `data_address`,
`rx_ready`, `tx_empty`, `busy`, `status`, `flag`, `flush_rx`. The errors:
`overrun`/`clear_overrun`, `mode_fault`/`clear_mode_fault`,
`crc_error`/`clear_crc_error`, `frame_error`/`clear_frame_error`. The CRC
unit: `crc_polynomial` both ways, `crc_enable`, `crc_enabled`, `crc_next`,
`crc_next_pending`, `rx_crc`, `tx_crc`. The select: `software_select`,
`software_selected`, `nss_output`. DMA and interrupts: `dma_requests`,
`engine_requests` (both and ERRIE in one store), `dma_transmit`,
`dma_receive`, `rxne_interrupt`, `txe_interrupt`, `error_interrupt`, and the
ISR body `isr()` which reports the raised-and-enabled sources and consumes
nothing. A handler drops its own enable in CR2, so the verbs that change that
register - `nss_output`, the requests and the enables - hold interrupts masked
over their one load and one store, on the audio face too.

The configuration knobs (`SpiConfig`): `role` (host, client - default host),
`mode` (the four Motorola modes, default 0), `clock` (`SpiClock` div2..div256,
default div16), `bits` (8 or 16, default 8), `lsb_first` (default false),
`nss` (software, hardware_output, hardware_input - default software),
`direction` (full_duplex, receive_only, half_duplex_out, half_duplex_in -
default full duplex), `frame_format` (motorola, ti - default motorola), `crc`
with `crc_polynomial` (default off, 0x0007), `dma_transmit` and `dma_receive`
(default off). The refusals: an even polynomial, SSOE on a client, TI mode
beside a software select or LSB-first, and TI mode at all on a chip whose
block has none.

The arithmetic, all constexpr: `spi_sck_hz(pclk, code)`, `spi_rate_for(pclk,
max_hz)` (the coarsest code at or below a limit, nothing when even PCLK/256 is
too fast), `spi_frame_is_halfword`, `spi_data_bits`, `spi_frame_mask`,
`spi_mode_cpol`, `spi_mode_cpha`, `spi_cr1_of`, `spi_cr2_of`,
`spi_master_receive_only`; the errata's table of SCK's classes as functions is
the family's.

`I2s<n>` and `I2sExt<n>` - the same block in its audio face, the second being
the full-duplex extension where the part has one. `configure` (the whole
`I2sConfig` with I2SE clear, a master mode refused on an extension block),
`select_spi_mode`, `enable`, `enabled`, `disable`, `mode`,
`i2s_mode_selected`, the generator (`prescaler`, `prescaler_div`,
`prescaler_odd`, `master_clock_out`), the data (`data`, `data_address`), the
flags (`tx_empty`, `rx_ready`, `busy`, `status`, `right_channel`, `underrun`,
`overrun`, `frame_error` with their clearing verbs), the DMA and interrupt
enables, and `isr()`.

The audio knobs (`I2sConfig`): `mode` (client/host x transmit/receive),
`standard` (philips, msb_justified, lsb_justified, pcm), `pcm_long_frame`
(only under PCM), `data` (16, 24, 32 bits), `channel` (16 or 32, forced to 32
by hardware above 16-bit data), `clock_idle_high`, `master_clock_out`, `div`
(2..255) and `odd`, and the two DMA enables. The arithmetic:
`i2s_frame_factor`, `i2s_fs_hz`, `i2s_prescaler_for`, `i2s_channel_is_32`,
`i2s_config_valid`, `i2s_i2scfgr_of`, `i2s_i2spr_of`.

`SpiHost<n, pins, TxEngine, RxEngine>` - the engine [the shared SPI
bus](../design/spi-bus.md) drives, with the fields of the shared `Request` by
name (that page's "Realizations") and the rate and frame size in this
version's types, in this version's order: `cs`, `dc`, `cmd`, `tx`, `rx`,
`len`, `cmd_len`, `bits`, `engine`, `cs_setup_us`, `clock`, `mode`, `reply` -
in that order (a designated initializer follows it), 40 bytes with no padding.
Of these a request on the engines keeps two, `cs` and `dc`, for its tenure
(its time on the bus): the completion moves those pads.

The verbs: `init(clock, max_sck_hz)` (the shared surface) and `init(clock,
Config)` - `Config` being `max_sck_hz`, `sck_speed` and `mosi_speed`, the
classes of the two pads a host drives ("The pads") - the clock-user verbs
`serves`, `prepare`, `commit` and `fail_over` (How to use it, "The clock
round"), `clock_for`, `sck_hz`, `max_sck_hz`, `ceiling_clock`, `reference_hz`
(the instance's bus clock), `prime`, `bit_order`, `lsb_first`, `start`,
`dma_isr` (the streams' interrupt body), `error_isr` (the instance's own
vector's body, on which a block that lost a frame ends), `status`, `recover`,
`release`, `claim_nss_pad`. The constant a program reads: `has_dma` (whether
engines are bound: a request naming them needs them,
`static_assert(Bus::has_dma)`).

`status` answers one of four, and each has what follows it
([design/spi-bus.md, "What follows each
code"](../design/spi-bus.md#what-follows-each-code-and-who-acts)): `spi_ok`;
`spi_rejected`, a request naming the engines on a host with none or one they
cannot carry (the list under "The engines" below), nothing on the wire and
nothing to do but change the program - or one whose `cs_setup_us` the wait
cannot time, SysTick not started or a dynamic clock's rate not settled, the
same request served once it is - or any request while this host's own block is
on the streams, the busy check, the block in flight going on untouched;
`spi_stalled`, the select and the D/C released and then the peripheral reset
and reconfigured, inside `start()` - or, on the engines, the vector's wait for
the wire's end run out, the select and the D/C released and the reset left to
the next `start()`; `spi_dma_fault`, the DMA requests dropped, both streams
put away and the select and the D/C released in the streams' vector - or in
the instance's, for a frame the receive stream lost - which does no more: the
peripheral's reset is left to the next `start()`, which tests a flag first and
pays it before anything else, so until then a frame can still be on the wire
and another stand in the receive buffer.

**After `spi_stalled` and `spi_dma_fault` the program calls nothing** - but
for a closed clock gate (the paragraph after next). The next request starts on
a clean block whoever calls it, in direct use or behind the arbiter, which
goes on to the next waiting request before the requester has run. The select
goes first because this block drives SCK only while SPE is set: the reset
leaves the pad to whatever else holds the wire and the enable after it drives
the pad again, an edge a device still selected would count. A request with a
null `cs` has its select in the program's hands, so the host cannot release it
and the reset happens under it; `prime()` pays an owed reset too, so a program
framing the select itself primes first, as it must for a mode change.
`recover()` remains, for the arbiter on `spi_timeout`, its one use there, and
for a program with the bus idle; it waits for nothing, and answers false when
the block did not come back - its clock gate closed: the program opens the
gate and calls `recover()` again, which then answers true.

**What the reset cannot do: open a closed clock gate.** With the gate closed
the next request stalls too, on its own budget, and `recover()` answers false.
The first request after the gate reopens finds the block at its reset values
and stalls as well, its own reset the way back, unless the program calls
`recover()` when it opens the gate.

With engines, the transmit stream is armed for its errors alone and the
receive block's completion is the DMA block's one interrupt. **The receive
stream takes the controller's priority `very_high` and the transmit stream
`high`** (DMA arbitration priorities, not pad slew classes;
docs/design/dma.md's rule): the receive buffer holds one frame, and a receive
stream the transmit one outran finds it full - OVR, "all other subsequently
transmitted bytes are lost" (RM0090 28.3.10) - where a waiting transmit only
stops the clock between two frames. The priority is not a guarantee: a stream
of the same level on a lower number of the same controller wins every tie
(RM0383 9.3.4), and copies at that level can hold the bus for longer than two
frames at the top rate (the STM32F4's page has it measured). So a block on the
engines raises the instance's error interrupt (ERRIE) with its two DMA
requests, in one store of CR2, and drops all three at its end; a frame the
receive stream lost raises OVR, whose count can then never complete, and
`error_isr()` ends the block `spi_dma_fault` there, as a transfer error leaves
it. A mode fault ends it the same way, and a CRCERR the program left standing
from its own use of the resource is cleared and the guard kept. `release()`
stops both streams, disables the peripheral and gates its clock, no reset
pulse; `init()` starts from the RCC reset, which withdraws a DMA request held
through the gated clock before the streams are armed - the release contract
([design/dma.md](../design/dma.md)).

Three verbs answer the erratum and the wires: `sck_speed`, and
`errata_apb_ceiling_hz`/`within_errata_ceiling`, because the SCK pad's slew
class is a correctness parameter here and not a taste, and `mosi_speed`,
because on a bus of wires the data pad's edge is one too and no erratum speaks
for it. Each speed verb moves between transactions the class `init()` wrote
from the `Config`.

`SpiClient<n, pins>` - the polled RUNS and, as their degenerate case, the
per-frame verbs, with an ISR body: `init(clock, Config)` (the `SpiConfig`
fields a client can be told, `drive_output`, and `miso_speed`, the class of
the one pad a client drives), `enable()` (SPE up, the transmit buffer left
empty for a run) and `enable(first)` (SPE up with the first answer written),
`answer(out, spins)`, `exchange(out, in, spins)`, `receive(in, spins)` - each
returning a `Run` (`count`, and a `RunEnd`: `complete`, `closed`, `stalled`)
over `uint8_t` or `uint16_t` frames, a wider element refused at compile time -
`disable`, `write`, `writable`, `poll`, `selected`, `select`, `drive_output`
(the dark listener), the error verbs, `isr()`, `release` (the block disabled
and its clock gated, no reset pulse, `init` starting from the reset, as the
host's), and `frames_ahead` = 1, this block's answer to the one number a
portable client would need.

`SpiPins` and `I2sPins` name the pads with the alternate function the
DATASHEET gives each signal there; the device header carries no pin table, so
nothing can check an AF and the bench is the check.

## The host above the wire

What a transaction costs beyond its frames is the host's own, and each piece
of it is written from the chapter; what each costs on an STM32F4 is on that
family's page.

**The request is lent for the call** (util/bus_master.hpp's contract), so it
is read through the reference and copied nowhere, but for the select and the
D/C of a request on the engines, the two pads its completion moves: two inline
stores of two words. The rest is spent before `start()` returns.

**`apply()` is one compare.** CR1's CPOL and CPHA are the mode's two bits in
the mode's own order, BR the rate's three at bit 3 and DFF the width's at bit
11 (26.7.1), so the request's three fields fold into the CR1 word with two
shifts and two ors and are compared with the word applied, and only a change
pays 26.3.10's disable (TXE, then BSY) and the enable, DFF being
enable-protected and BR, CPOL and CPHA "not to be changed when communication
is ongoing".

**The select and D/C edges are one BSRR store each**, the null D/C a
predictable branch, inline through the family's own `PinRef::set()` and
`clear()`. The setup time is tested before any call. **The receive buffer is
not flushed per request**: the receive loop and the receive stream read every
frame they clock and the transmit-only loop clears what stands at its tail, so
nothing stands in it when a transaction ends well. A stall, `spi_dma_fault`,
`recover()` and `init()` reset the block, which empties it.

**Two polled shapes, by the request's fields.** A request naming
`SpiEngine::polled` runs one of them at every length and on every host, and
never the DMA engines. A handler can land on a polled loop at any instruction,
and no interrupt nests here, so every handler in the image is a window the
loop cannot see through and under the preemptive kernel so is every dispatch
above the caller. That decides the shapes:

- *Transmit-only* (`rx` null: every command phase, a display's pixels): paced
  on TXE, the answers never read; at the tail the last frame is let out of the
  shifter - TXE, then BSY, 26.3.10 - and the receive side cleared by DR then
  SR, the overrun the unread answers raised included (26.3.13: the transmit
  side is untouched); then the SCK pad's idle level, because BSY falls half a
  bit early ("When a request ends"). Nothing is waited for on the receive
  side, so a handler delays the loop and loses nothing.
- *Receive* (`rx` set): one frame in flight at every rate. Nothing is queued
  behind the frame shifting, so nothing can be lost: this host owns the clock,
  the clock waits for the read, and a handler or a preemption is a gap on the
  bus. The turnaround is the minimum - the next frame fetched inside the wire
  time and pinned there with an empty asm (the compiler would sink the load
  past the volatile poll), then the DR read and the DR write adjacent; after
  the last frame, the SCK pad's idle level.

One budget bounds the whole transaction's spins, a count of polls derived from
the clocks and not one chosen by hand: the request's frames and two more at
the applied rate, a frame being the division times its bits in PCLK cycles and
log2(HCLK/PCLK) more in core cycles, in polls of at least a cycle each, so a
wait ends no sooner than the wire could have (the shift is worked out wherever
the rate, the width or the clock changes, and a request pays one load, an add
and a shift). When it runs out the select and the D/C are released, the
peripheral reset and reconfigured and the transaction ends with `spi_stalled`.
A request that changes the rate, the mode or the width runs the disable of
26.3.10 first, with bounded waits of its own outside that budget and an answer
the host drops: the budget of the transaction that follows shows what it left
as a stall of its own.

**The reset, once, cold and out of line.** The stall, the owed reset and
`recover()` call one function: the RCC's pulse, the applied configuration
written back, the enable. It declines 26.3.10's disable: that procedure lets a
last frame out, behind a released select nobody wants it, and on a block with
SPE down or its gate closed it returns at once anyway. On a host with engines
`start()` pays for it one byte load and one branch a request, the call only
when a reset is owed; on a host without engines the test compiles away.

**The transmit buffer's write-ahead (26.3.9, figure 311) is used by the
transmit-only shape and declined by the receive shape.** Storing the next
frame while the previous one shifts keeps the wire continuous, and the
transmit-only shape does it because it reads nothing. A receive shape doing it
would put two frames in flight, and it would overrun the receive buffer
whenever anything held the loop from reading frame k for longer than one frame
time after its RXNE (26.3.13); no bound on the image's handlers, or on the
dispatches above a preempted one, can be enforced here. The price of declining
it is the turn between two frames read, which the family's page has measured.
A read that wants the wire's own rate names the engines, and the streams keep
it.

The D/C boundary needs nothing more: the first data frame is written only
after the last command frame came back, because a frame queued in the transmit
buffer goes out the moment the one before it ends.

**The engines** ([design/spi-bus.md](../design/spi-bus.md), "Two ways to run a
request"). A request naming `SpiEngine::dma` rides the host's two engines at
any length: `start()` keeps the select and the D/C, starts both streams and
raises both DMA requests in one CR2 store, and returns false; the receive
stream's completion is the one interrupt a request, and `dma_isr()` answering
true is the edge the program's glue posts `TransferDone` on. A host with
engines enables the instance's NVIC line at `init()` (`release()` disables it)
and arms the block's error interrupt for each block on the engines, where
`error_isr()` ends a block that lost a frame (below); an engineless host
leaves the line as it finds it. In this order:

- THE ONE BUSY CHECK, first of all and the same for a polled request: while
  this host's own block is still on the streams, `start()` returns true at
  once with `spi_rejected`, before the select, the D/C or the block moves -
  the only busy check there is, no other owner holding the streams
  (docs/design/dma.md, "The ownership rule"). The block in flight goes on
  untouched. The refusal is in `start()`'s returned value alone
  (util/spi_bus.hpp's `SpiStart`, its `status`): `status()` is the word the
  transfer in flight's interrupt writes, and a refusal stored there could be
  overwritten before the caller read it
  ([design/spi-bus.md](../design/spi-bus.md), "One busy check, before anything
  moves").
- A host with no engines REFUSES it: `start()` returns true at once with
  `spi_rejected`, before the block, the select or the D/C is touched, and
  `has_dma` says so at compile time.
- A reset a transfer error left owed is paid next, on a host with engines: the
  block alone, before any of the tests below.
- An empty request (no command and no data) completes on the spot, `spi_ok`.
- What the engines cannot carry is refused the same way, before the select,
  the D/C or the wire moves: 16-bit frames on byte engines; a 16-bit frame
  whose buffer, out or in, is off a half-word (a half-word memory address must
  sit on a half-word, RM0390 9.3.7); and a buffer in memory the chip's DMA
  does not reach, which its table answers (`dma_reaches`).
- A command phase followed by a data phase runs in the transmit-only loop
  inside `start()`, then the data phase on the streams: one fixed rule, no
  arithmetic - a command is short by nature, and a block of its own would cost
  a second launch and a second interrupt. D/C rises after the command's last
  SCK edge and before the data's first. A stall in that loop ends the request
  as a polled one's does: `start()` true, `spi_stalled`, the select and the
  D/C released, the block reset.
- A command with no data phase is the block, the whole request on the streams.
- The streams then take the block: neither can refuse it, the busy check
  having left none of this host's running, the refusals above covering the
  run, and no other owner holding them.

**At its end, ok or failed, a request leaves the select and the D/C high**
(docs/design/spi-bus.md, "When a request ends"): a polled stall, a stall in
the command phase ahead of a streams' block, a transfer error and a wait for
the wire's end that ran out in the vector all release both, as a clean end
does.

**When a request ends, the wire has ended.** The select rises, and `start()`
or `dma_isr()` answers true, after the last SCK edge - also for a caller that
frames the select itself (`cs` null), whichever engine the request named. RXNE
rises on the last sampling edge (26.3.9), which in the CPHA = 0 modes (0 and
2) is half a bit before the frame's last edge, and **BSY falls with it**
(measured on the STM32F446RE in all four modes at every rate: BSY is low in
the same poll as the first RXNE). So neither flag marks the end, and no
interrupt does. The SCK pad's own input does: in its alternate function the
pad is sampled into IDR every AHB1 cycle (RM0390 7.3.11), and the edge that
ends the frame is the one that brings it back to the mode's idle level. Each
polled phase's tail, after its last RXNE or its TXE-then-BSY, waits for that
level - once a phase, never a frame - on the transaction's budget; the receive
stream's completion waits for it in the vector, on a bound counted in polls.
Half a bit at the applied rate is 2^code PCLK cycles, which is 2^(code +
log2(HCLK/PCLK)) core cycles; the bound is that many polls of IDR, plus 16 for
the pad's climb, and since a poll takes at least one core cycle the bound is
never shorter than the half bit. When the edge comes the wait ends at it,
within the half bit; when it never comes the vector spends the whole count,
each poll an IDR load, a compare, a count and a branch, so several times the
half bit. Then the request ends `spi_stalled`, the select released and the
reset owed to the next `start()`, the D/C high with it. A transfer error does
not wait: the vector drops the requests, puts the streams away, releases the
select and the D/C and marks the reset owed, which the next `start()` pays.
The wait holds every other interrupt off for at most half a bit; the family's
page has the cost by rate.

**Which engine costs the core less** is a question of the chip's clocks and of
the request's length, and nothing in the host reads the answer. On the engines
a request costs the core a fixed time, whatever its length; polled, a smaller
fixed time and each frame's. So a short request at a fast rate - a display
command and its few parameters, a register read - costs the core less in the
loop, and everything else on the engines. The STM32F4's page gives the lengths
at which the two cross, rate by rate.

## The client run

A client's unit is the run: the answers to a transaction, or what it brings,
in one polled call. What this block offers a run, each item used or declined:

- **One transmit buffer in front of one shifter** (26.3.9) - USED, and it
  fixes the shape. The buffer moves into the shifter at a frame's first bit
  and TXE rises then (ES0298 2.14.6: "once the second bit transaction is
  ongoing"), so the next answer may be written at any moment from that TXE to
  the next frame's first bit: SEVEN BITS of window. The runs write on TXE -
  the buffer refilled as soon as the shifter takes it - where an answer
  written at the RXNE of the frame before has half a bit.
- **RXNE on the last sampling edge, a receive buffer one frame deep**
  (26.3.9) - USED: `exchange()` reads each frame on its RXNE, one turn of two
  polls, a store and a read inside the next frame.
- **No FIFO, no frame packing** - the chapter has none: the run's beat is the
  frame, 8 or 16 bits (DFF), its element type.
- **No end-of-transaction flag on a slave, BSY no witness** (ES0298 2.14.6) -
  DECLINED BSY: the NSS PAD is the window. A run reads the pad once every four
  polls of the flag, waits for it to fall before a high pad means the close,
  and ends on its count or budget where no pad frames the window: none named,
  the software select, TI mode. A window shorter than the time an interrupt
  holds the core is known to `exchange()` and `receive()` by the frame it left
  in the buffer; `answer()` does not see it.
- **The TXE and RXNE interrupts** - DECLINED for the runs: a run is a polled
  loop and the ISR body stays for a program that wants an interrupt client -
  one that answers on TXEIE alone through the resource's `isr()` is measured
  on the STM32F446RE.
- **The DMA requests** (28.3.9) - DECLINED in the driver: SpiClient has no
  engine parameters (the gap list); a program binds the streams raw, as the
  stm32f4 `spi_peer`'s exchange does, started before SPE in 26.3.11's order so
  the transmit stream's first beat is the preload.
- **The overrun** (26.3.13) - `answer()` reads nothing, so OVR rises from the
  second frame; its tail runs the DR-then-SR sequence. `exchange()` and the
  start of a run clear it the same way.
- **The CRC unit** (26.4.2) - NOT in the runs: a run has no CRC phase (the gap
  list). The stm32f4 `spi_peer` serves spi_link's CRC beside them two ways: on
  its streams with the chapter's own "CRC transfer managed by DMA" - both
  streams counting the data frames, the block appending its CRC after the
  transmit stream's last and checking the host's, CRCNEXT never written, the
  received CRC frame then read from DR, where it "is always loaded" - and with
  a run of its own over the resource in the runs' shape, CRCNEXT written "as
  soon as the last data is written" (26.7.1), so the bit lands while the frame
  before the last is still shifting.
- **TI frames** - the runs carry them, on the count alone: the pad pulses with
  every frame (28.3.1) and its level says nothing of the window.

A run cut short by the host leaves its last answer in the buffer, and a window
closed in the middle of a frame leaves the frame's bits in the shifter: a
client starts again from `init()` for its next window, as the suite's letter
`w` shows.

The runs are always inline and the program places their caller. What a turn
costs, counted and measured on an STM32F4, is on that family's page.

## The pads

The SPI's pads are GPIO pads in an alternate function, and what the silicon
offers there that bears on a wire is the output stage's SLEW CLASS
(`PinSpeed`: `low`, `medium`, `high`, `very_high`), whose reach in MHz is the
data sheet's. Each item used or declined:

- **The class of every DRIVEN pad, as configuration** - USED.
  `SpiHost::Config` names `sck_speed` and `mosi_speed`, `SpiClient::Config`
  names `miso_speed`. `init()` writes each with its pad's alternate function,
  once; the client's `drive_output(true)` re-applies its class wherever it
  hands the answer line back; no transaction touches OSPEEDR. The host's
  `sck_speed()` and `mosi_speed()` move a class between transactions for a
  program that weighs it, and the next `init()` writes the `Config`'s again.
- **The default class** - `medium` on all three pads, and on SCK the class the
  clock asks for (the chip's table): a bus of wires needs the slower edge, and
  only SCK's pad has an erratum asking for a faster one.
- **An input's class** - none to give: OSPEEDR acts on the output stage, so a
  host's MISO and a client's SCK, MOSI and NSS have no field, and a class
  named for one does not compile (two negative TUs).
- **The select as a hardware output** - `claim_nss_pad()` hands it at `medium`
  and has no field; SSOE is the resource's (`nss_output()`,
  `SpiNss::hardware_output`), and never the engine's select, which is a GPIO
  the Request carries so one host serves many devices.
- **The erratum's table** - `errata_apb_ceiling_hz()` and
  `within_errata_ceiling()`: `init()` accepts a class below the erratum's for
  its bus clock, as the verb does, and the predicate answers.

**The default class.** A `Config` that names no `sck_speed` leaves the choice
to the clock type `init()` is given: the chip's table picks the class for the
instance's bus clock, and under a `DynamicClock` for the fastest one of the
pack, so the class holds at every rate and a clock round never moves it. The
choice is made when the program is compiled. To name a class, write it in the
`Config` ("How to use it" below shows both pads); a named class is taken as it
is, slower than the erratum's included.

**On a bus of wires the class is a correctness parameter of every pad**, and
which class is the BUS's: a fast edge on SCK is seen twice at a far client, a
fast edge on MOSI or MISO couples into the clock beside it, and either puts
the far client's stream one bit out of place from that frame on. The STM32F4's
page has it measured.

## How to use it

A bus with one device on it, no arbiter, polled - the shape a device that owns
its bus wants:

```cpp
constexpr brio::SpiPins spi5{.sck  = {'F', 7, brio::PinFunction::af5},
                             .miso = {'F', 8, brio::PinFunction::af5},
                             .mosi = {'F', 9, brio::PinFunction::af5}};
using Bus = brio::SpiHost<5, spi5>;
using Cs  = brio::Pin<'C', 1>;

Cs::output(true);                       // the select, parked high
(void)Bus::init(clock);                 // no ceiling: nothing for it to refuse

const uint8_t cmd[1] = {0x8F};          // read, register 0x0F
uint8_t who = 0;
Bus::Request r{};
r.cs      = Cs::ref();
r.cmd     = brio::lend<brio::Lease::reply>(cmd);
r.cmd_len = 1;
r.rx      = brio::lend<brio::Lease::reply>(&who);
r.len     = 1;
r.mode    = brio::SpiMode::mode3;
r.clock   = brio::SpiClock::div16;
r.engine  = brio::SpiEngine::polled;
(void)Bus::start(r);                    // a polled request is always done on return
const bool good = Bus::status() == brio::spi_ok;   // only then is `who` the device's
```

The same bus with the classes of its two driven pads named - the wire's
property, written once at `init()` - and a ceiling. False means the ceiling
cannot be made at this clock, and the bus is not up:

```cpp
const bool up = Bus::init(clock, {.max_sck_hz = 10'000'000,
                                  .sck_speed = brio::PinSpeed::medium,
                                  .mosi_speed = brio::PinSpeed::medium});
```

and a client's answer line the same way. This shows the class alone: a client
must also be selected, so its pins name an `nss` pad, or it takes
`SpiNss::software`, under which `init()` leaves it selected and `select(false)`
makes it deaf:

```cpp
using Peer = brio::SpiClient<5, spi5>;
const bool up = Peer::init(clock, {.mode = brio::SpiMode::mode0,
                                   .miso_speed = brio::PinSpeed::low});
```

**The clock round.** Under a `DynamicClock` the host must be one of the
clock's users - `init()` does not compile otherwise - and it then follows
every clock round ([design/clock.md](../design/clock.md)). A request's `clock`
is a division of the instance's bus clock and scales by itself; what follows
the rate is the ceiling's division and the ratio the wait for the wire's end
counts in, both from the bus rate derived from the new core rate, never read
back from the RCC. The select's setup time is not recomputed: its wait reads
the clock's own record when it runs.

- `serves()` is true at every rate: the ceiling is `init()`'s run-time figure.
- `prepare()` answers `busy` while a request of this host is on the engines -
  its own flag, whatever the block reads - which lasts as long as the request:
  one that never ends makes the round fail at its deadline. Otherwise a host
  that does not hold the block answers `ready`, and one that does answers
  `cannot` where a ceiling was named and not even the slowest division, APB /
  256, stays under it at the new rate - `spi_rate_for()`, the solver `init()`
  refuses on - so the round is refused and nothing moves, and `ready` else.
  Holding it is read from the block: the bus clock open, CR1 the word this
  host last applied with SPE set, and on a host with engines its error line
  enabled at the NVIC - so a released host, or one whose instance a sibling
  host type has since taken, does not veto (the one case it cannot tell is in
  "Not covered yet").
- `commit()` derives the three figures for the new rate - statics, no
  register, so a host brought up once keeps them true even released. Two
  callers reach it with no `prepare()` - the forced commit after a crystal's
  failure, through `fail_over()`, and the landing on the HSI after a switch
  that failed - so it can meet a rate at which no division honours the
  ceiling: it then clamps every request to APB / 256, the slowest division,
  which is the nearest this rate has to the ceiling - never the old division,
  too fast once the clock has risen, and never no ceiling at all.
- `fail_over()` ends a request on the engines (owed `clock_lost_status`),
  commits, and answers false where the ceiling was not honoured - the clamp
  then holds and the clock's `follow_failure()` answers failed.

The same bus with its two DMA engines - the streams are the request mapping's
and the chip's table checks them at compile time; an element of `uint16_t`
(DR's width) lets the engines carry 16-bit frames too, and with `uint8_t` a
16-bit request naming them is refused (`spi_rejected`):

```cpp
using Tx = brio::DmaTxEngine<2, 4, 2, uint16_t>;   // SPI5_TX: DMA2 stream 4, channel 2
using Rx = brio::DmaRxEngine<2, 3, 2, uint16_t>;   // SPI5_RX: DMA2 stream 3, channel 2
using FastBus = brio::SpiHost<5, spi5, Tx, Rx>;
brio::Dma<2>::init();
(void)FastBus::init(clock);             // no ceiling: nothing for it to refuse
```

and shared, through the arbiter - the client posts and gets a `SpiDone` back;
a request naming `SpiEngine::dma` runs on the engines, which must be bound
(`has_dma`), and the app's ISR glue on the two streams' vectors is the one
vendor line. An excerpt. `Platform` is the program's platform type
(`brio::Stm32f4Platform<brio::Ticker>`, say), `MyAo` the client's active
object; `Arb` goes in the list of active objects given to the kernel; `cmd`
and `block` are the client's static storage, since the loan runs past the
function that posts:

```cpp
static_assert(FastBus::has_dma);   // a request naming the engines needs them
using Arb = brio::SpiBus<FastBus, Platform, 4>;
extern "C" void DMA2_Stream4_IRQHandler() {
    if (FastBus::dma_isr()) { brio::post<Arb>(brio::TransferDone{FastBus::status()}); }
}
extern "C" void DMA2_Stream3_IRQHandler() {
    if (FastBus::dma_isr()) { brio::post<Arb>(brio::TransferDone{FastBus::status()}); }
}

static const uint8_t cmd[1] = {0xE8};   // read from 0x28, auto-incrementing
static uint8_t block[6];

FastBus::Request a{};
a.cs      = Cs::ref();
a.cmd     = brio::lend<brio::Lease::reply>(cmd);
a.cmd_len = 1;
a.rx      = brio::lend<brio::Lease::reply>(block);
a.len     = sizeof block;
a.mode    = brio::SpiMode::mode3;
a.clock   = brio::SpiClock::div16;
a.reply   = brio::reply_to<MyAo, brio::SpiDone>();
a.engine  = brio::SpiEngine::dma;
brio::post<Arb>(a);                // returns at once; `block` stays lent

// In MyAo's dispatch, on the reply:
//     [](const brio::SpiDone& d) { if (d.status == brio::spi_ok) { /* read `block` */ } }
```

This request names the engines: its one command frame runs in the loop inside
`start()`, then the six data frames go on the streams, one interrupt at their
end. With `timeout_ticks` left at its default a channel that never completes
leaves the bus busy for ever: on a bus that must survive it,
`brio::SpiBus<FastBus, Platform, 4, brio::BusPassThrough, ticks>` answers
`spi_timeout` at the limit ([design/spi-bus.md](../design/spi-bus.md), "The
per-bus timeout").

A three-wire device, whose answer comes back on the pad the command went out
on. The pad must be let go for the receive window and taken back after - the
peripheral does not do it:

```cpp
brio::Spi<5>::configure({.mode = brio::SpiMode::mode3,
                         .direction = brio::SpiDirection::half_duplex_out});
brio::Spi<5>::enable();
cs.clear();
brio::Spi<5>::data(0xCF);                       // the command, one line out
while (!brio::Spi<5>::tx_empty()) {}
while (brio::Spi<5>::busy()) {}
Mosi::function(brio::PinFunction::af5,          // let the output stage go
               {.pull = brio::PinPull::up, .open_drain = true});
brio::Spi<5>::bidirectional_output(false);      // the clock starts here
// ... 28.3.8's stop: drop SPE after the second-to-last frame
```

The audio face, as a master transmitter at 48 kHz:

```cpp
constexpr auto pll = brio::plli2s_config_for(8'000'000, 76'800'000, SysClock::pll.m);
brio::Rcc::plli2s_configure(pll);
brio::Rcc::plli2s_enable(true);
brio::Rcc::plli2s_wait(true);
brio::Rcc::i2s_source(brio::I2sSource::plli2s_r);

constexpr auto pre = brio::i2s_prescaler_for(76'800'000, 48'000, false, false);
brio::I2s<3>::bus_clock(true);
brio::I2s<3>::configure({.mode = brio::I2sMode::host_transmit,
                         .standard = brio::I2sStandard::philips,
                         .div = pre->div, .odd = pre->odd});
Ck::function(brio::PinFunction::af6);
Ws::function(brio::PinFunction::af6);
Sd::function(brio::PinFunction::af6);
brio::I2s<3>::enable();
brio::I2s<3>::data(sample);          // and one per TXE from there
```

## The suite

One suite judges the driver for every chip that carries the block, in two
files: `test/st/spi_v2_suite.hpp` for the SPI and
`test/st/spi_v2_i2s_suite.hpp` for the I2S. It is written against the block's
description, the manual's and the registers', and it asks nothing of the core
that runs it, which may be slower than the wire: an exchange in step is as
slow as one likes at any rate, a pair of frames without a pause runs at a rate
chosen from the polling loop's measured cost, and a letter this core is too
slow for is skipped with its reason. **No board has run it: it has run on the
block's model only.**

Its link is two instances of one chip on four wires, the first the host and
the second the client. A letter is one group of verdicts, and on a board one
command key of the console:

| Letter | What it judges |
|---|---|
| `a` | every instance, no wire: the reset values, every writable bit at one and at zero, the clock gate |
| `b` | the bits each verb writes and takes back, `configure()` read back, what is refused, and that a host made of a receiving client starts no clock before its time |
| `c` | the four modes, both bit orders and both frame sizes, both ways |
| `d` | the eight rates, timed between frames |
| `e` | the client's select input, the mode fault from the pad and from SSI and the way back, NSS as an output |
| `f` | the checksum driven by the core: 8 and 16 bits, both registers at both ends and the frame on the wire against a software reference, CRCERR with two polynomials, `configure()` again over a message's sums |
| `g` | TI mode: both frame sizes, one frame and a run, at every rate the wires carry; the frame error; the checksum, and the clock's two bits it asks for |
| `h` | the overrun at both ends, what the buffer keeps and the clearing sequence; `disable()` with a frame under way, and on a client nobody clocks |
| `i` | the four DMA requests: blocks in both widths at every rate the engines keep, the checksum on the engines |
| `j` | `SpiHost`: a write, a read, both, neither and a command ahead of a read, in every mode, polled and on the engines, with the select, the D/C line and SCK at rest when each ends; the refusals; the select's setup; a stall and the request after it |
| `k` | `SpiClient`: `exchange()`, `receive()` and `answer()`, the three ways a run ends, and what a run leaves for the next; the client that names no select pad, deaf with SSI high and exact with SSI low; the runs in TI mode and under the software select, an NSS pad named, which the software select leaves to the program |
| `l` | the receive-only host and client, and the single line at either end |
| `m` | `SpiHost` between requests: the ceiling, a clock that changes, the bit order, a second `init()`, `release()` |
| `n` | the interrupt line under each of the three enables, source by source |
| `o` | the I2S's registers: configurations against the two registers' codes, what is refused |
| `p` | the I2S's samples: the standards, the data and channel lengths and both CKPOL levels, a transmitter at either end, every half-word on its channel |
| `q` | the sampling rate, timed against 28.4.4's formulas, an even and an odd divider, with and without the master clock |
| `r` | the I2S's flags one by one, the master being the program itself, moving CK and WS by hand: what raises each, what clears it, its interrupt; a slave enabled inside a channel, brought back in step |
| `s` | a block on the engines cut short, by an overrun, a mode fault, `recover()`, `fail_over()`, `init()` and `release()`, and the request after each |
| `t` | `SpiClient`'s verbs frame by frame, and its answer line |
| `u` | the I2S on the DMA engines, both ends |
| `w` | a window cut in the middle of a frame, and the client's way back |
| `x` | the engines in trouble: an address the controller cannot reach, a receive engine starved until a frame is lost, copies on other streams, whose console line says what they share with the engines |
| `y` | the I2S in full duplex, through the extension blocks |

The letters `o` to `r` and `u` are there where both instances have an I2S, and
`y` where both have an extension block; elsewhere the console says that they
are not.

**On a PC** the wires, the DMA and the interrupts are simulated too, and the
model of the block (`brio/host/sim_spi_v2.hpp`, its I2S in
`brio/host/sim_i2s_v2.hpp`) shifts every frame bit by bit over the pads. It is
written from the manual, and from what was measured on an STM32F4 where the
manual is silent. The suite runs on it at six core speeds, from a register
access a cycle to one every two hundred, with a resistor on the select's wire
and without, and the model lists each rule of the manual the driver breaks on
the way: one is a failure. Beside the letters the program stages what no board
can: an engine's stream that fails at any beat, a closed clock gate, an
interrupt at every instant of a race, a client's BSY that stays high. What
this proves is the driver against the description, not the silicon.

The suite's own strength was measured by breaking the driver on purpose: of
125 changes to it, each a line that a mistake could leave out or turn round,
the suite and the two programs on the PC tell 117. Seven of the other eight
make no difference that the manual lets anyone see (a reset paid twice, a
buffer emptied that the reset had emptied). The eighth takes the interrupt
mask off `fail_over()`, between the look at a flag in memory and the store
behind it: the model takes an interrupt at a register access alone, so no test
on it can fall there.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_spi_v2)
build-cmake/host/test_st_spi_v2
```

**On a board** the suite is the application `test_st_spi_v2` of the family's
project. It wants four jumpers between two instances of the chip - SCK to SCK,
MISO to MISO, MOSI to MOSI, NSS to NSS - and one pad left free, which the host
drives as its D/C line and the suite reads back; letter `a` needs no wire. The
I2S runs on the same jumpers: CK on SCK's, WS on NSS's, SD on MOSI's, and a
full duplex's way back on MISO's. The jumpers are the nets `sck`, `miso`, `mosi`
and `nss` of the board's table of wires (`test/st/nets_stm32f4.hpp`), which has
their pads; the application names the slew class and the fastest rate its wires
are asked for: the class is the one
the family's page found its wires to bear, since a pad too fast for its wire
reads as a driver's defect in most letters. `brio flash` writes
it, and `brio run <board> z` runs every letter and counts the verdicts.

On the PC a second program, `test/test_st_spi_v2_i2s/`, judges what no letter
can see from inside a chip: the I2S's waveforms edge by edge against the
manual's figures, the master clock on its pad, and the order in which each of
the four modes is stopped.

**What it leaves out**: the costs, which a family's benchmark measures; a
second chip at the far end; the arbiter, which is judged on its own
(`test/test_spi_bus/`); the slew classes and the erratum they answer; the
core's sleep.

**Printed and not judged**, because the manual does not say:
- whether an I2S slave starts on the level of WS or on its transition, and so
  whether it hears the master's first frame, and what one enabled inside a
  channel hears until it is disabled;
- whether a receive buffer read while OVR stands takes the next half-word;
- how long a PCM frame lasts, the formulas of 28.4.4 being for two channels
  where PCM has one (`i2s_frame_factor()` gives the two-channel figure for it
  too).

The model has a switch for each of the first two, and the suite passes with
either answer.

**One bit is excused where the errata excuse it.** Where the host's bus clock
is above the I2S row of the SCK feedback's table for the pads' class (the
chip's table answers `i2s_pclk_ceiling_hz()`), a half-word the host's side
receives may keep the last bit of the one before. The letters `p`, `r`, `u`
and `y` then accept a difference in that one bit, print how many half-words
had it, and fail on any other; below the row they fail on that bit too. A
stream one whole bit out of place in `p`'s PCM with the short sync, on a chip
whose errata have that item, would be the item and not the driver.

## Not covered yet

**Driver gaps** - a program that wants one of these reaches the resource or
the registers itself:

- **The I2S asynchronous start** (ASTREN, I2SCFGR bit 12, RM0390 26.7.8): the
  driver never writes it, so it keeps its reset value.
- **The resource's own waits are bounded for the slowest rate, not the applied
  one.** `Spi<n>::disable()` bounds each of its two waits at one 16-bit frame
  at the /256 prescaler and the widest bus ratio (`frame_spins`),
  `I2s<n>::disable()` at one channel slot at I2SDIV 255 with the master clock
  out and the slowest kernel clock the chip's table states (`slot_spins`; an
  external clock below that is the caller's to wait out), each a verb below
  the host, which has no rate of its own and whose answer the host drops. A
  rate change behind a stalled block pays it once; a bound at the applied rate
  means handing the resource that rate. A client's frame is its host's, which
  no budget here can know.
- No CRC phase in `SpiHost`'s Request or in `SpiClient`'s runs: the unit is
  the resource's (`crc_polynomial`, `crc_enable`, `crc_next`, the two
  accumulators, CRCERR), driven by hand from both ends (the suite's letters
  `f` and `i`, the stm32f4 `spi_peer`); a CRC phase in the host or the
  client - the last data frame queued behind the one before and CRCNEXT after
  it, or the streams' own "CRC transfer managed by DMA" - is born with the
  first device that checksums its frames.
- **No receive-only or half-duplex task.** `SpiDirection` and its verbs are on
  the resource; `SpiHost`'s transactions are full duplex by construction and
  its Request has no such field. A bidirectional device wants the line turned
  round in the middle of a transaction, a second shape of Request, born with
  its first user.
- **No DMA engine parameters on `SpiClient`**: a program that wants its client
  on the streams binds them raw (the stm32f4 `spi_peer` does, "The client
  run"); a pair is born with a device-shaped client.
- **No I2S task.** `I2s<n>` is the resource: the receiver's shutdown sequences
  of 28.4.5, which count I2S clock cycles after the last or the last but one
  RXNE, are the caller's, `disable()` clearing I2SE and no more for a
  receiver; a streaming task is born with its first audio device.
- Two `SpiHost` types on one instance (another set of statics over the same
  block: an engined and an engineless host, say) whose last applied CR1 words
  agree: a released one, or one without engines, then reads the other's block
  as its own, and a ceiling it stored can refuse a round the holder could
  follow. Nothing refuses such a pair; a program that lists both keeps their
  configurations apart or names no ceiling on the one it does not run. A mark
  only one engine writes would close it; none exists on this block.

**Implemented but not bench-verified:**

- **The suite, on any board** ("The suite" above): its letters have run on the
  block's model alone. The STM32F4's page says which of the block's facts were
  measured on a chip by a program for that family.
- **TI mode, the receive-only roles, the I2S's slaves and receivers, the
  extension blocks, the I2S on the engines and the frame errors**: on the
  model alone; the suite's letters `g`, `l`, `p`, `r`, `u` and `y` would
  measure them on a chip.
- **The select's setup refused after the select fell**: nothing stages it on a
  chip, and no correct program reaches it.
