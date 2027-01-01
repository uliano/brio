# SPI, version 5 of ST's block

This page is for a programmer who needs a device on an SPI bus - a
display, a flash chip, a converter, several of them sharing the wires
through the bus arbiter ([design/spi-bus.md](../design/spi-bus.md) is the
model) - or whose chip answers on such a bus as a client. The block is
version 5 of ST's SPI: the hardware counts the frames of a transfer and
ends it by itself, the FIFOs are 16 or 8 bytes deep, a client can tell its
host to wait (the RDY pad), and a host can be told to idle between frames.
The STM32H5 carries it, and one driver, `brio/st/spi_v5.hpp`, serves it
([README.md](README.md) says what a version is and how its description is
proven). Section, table and figure numbers on this page are RM0481's, the
STM32H5's manual, where no other document is named. The block is an I2S
audio interface too, on some instances; that half is not driven ("Not
covered yet").

What a chip decides around the block - which instances it has, their
addresses, clock gates, interrupt lines, DMA requests, kernel clocks and
pads - is on the family's page, [the STM32H5's](../stm32h5/spi.md).

A program includes its family's `spi.hpp` and writes the names that header
gives: `Spi<n>` is the instance, one function per register fact;
`SpiHost<n, pins, TxEngine, RxEngine, kernel>` the host engine
`util/spi_bus.hpp` drives, whose Request carries every target's fields by
name; `SpiClient<n, pins, kernel>` the client role; `SpiPins` the five
pads. They are aliases of this driver's `SpiV5`, `SpiV5Host` and
`SpiV5Client` over the family's table of facts, and a program names
neither the classes nor the table.

The smallest use, a device behind the arbiter, the chip select a GPIO the
host drives around each transaction (an excerpt: `P` is the platform,
`clock` the board's clock after its `init()`, `Device` the device's active
object - the kernel's unit of code, [design/kernel.md](../design/kernel.md) -
and `cmd` and `rx` its buffers; the pads and the vectors' names are the
STM32H562's):

```cpp
constexpr brio::SpiPins bus_pins{
    .sck  = {'A', 5, brio::PinFunction::af5},   // SPI1_SCK  (DS14258 table 15)
    .miso = {'A', 6, brio::PinFunction::af5},   // SPI1_MISO
    .mosi = {'A', 7, brio::PinFunction::af5},   // SPI1_MOSI
};
using Bus = brio::SpiHost<1, bus_pins,
                          brio::DmaTxEngine<1, 0, uint16_t>,   // GPDMA1 channel 0 out
                          brio::DmaRxEngine<1, 1, uint16_t>>;  // GPDMA1 channel 1 in
using Arb = brio::SpiBus<Bus, P>;
using Cs  = brio::Pin<'A', 4>;

Cs::output(true);                         // parked high: deasserted
if (!Bus::init(clock, 4'000'000)) { ... } // a 4 MHz ceiling for the whole bus

Bus::Request r{};
r.cs      = Cs::ref();
r.cmd     = brio::lend<brio::Lease::reply>(cmd);
r.cmd_len = 1;
r.rx      = brio::lend<brio::Lease::reply>(rx);   // no tx: all-ones sent
r.len     = 64;
r.clock   = brio::SpiClock::div8;         // a 32 MHz kernel clock / 8 = 4 MHz
r.reply   = brio::reply_to<Device, brio::SpiDone>();
r.engine  = brio::SpiEngine::dma;
brio::post<Arb>(r);                       // returns at once; cmd and rx stay lent

extern "C" void GPDMA1_Channel0_IRQHandler() {
    if (Bus::dma_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
extern "C" void GPDMA1_Channel1_IRQHandler() {
    if (Bus::dma_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
```

The request names the engines, so the command frame runs in the polled loop
inside `start()` and the 64 data frames ride the two DMA channels; `init()`
enables both channels' interrupt lines, and the completion is posted to the
arbiter from the receive channel's vector, one interrupt a request. With no
`tx` the transmit channel sends all-ones from a cell of its own; with no `rx`
the receive channel drops what comes back. The engines' element type,
`uint16_t` here, is the widest frame they carry: a frame moves at its own
access (a byte up to 8 bits, a half-word up to 16, a word above), so these
engines carry 4..16-bit frames and the example's 8-bit frames move a byte
each. A request naming `SpiEngine::polled` (the default) runs whole inside
`start()` and needs no channel and no vector.

What decides correctness even there:

- **The kernel clock.** The rate a request names divides the instance's
  kernel clock, not the core's. Which source that is, and its rate, is the
  family's page; a source the program's clock task does not run, or one above
  the data sheet's ceiling, does not compile.
- **The pads**, named with the alternate function the data sheet gives the
  signal there. Where the family's table holds the data sheet's map a wrong
  one does not compile; elsewhere the number is the program's word. Their
  slew class is the connection's: `SpiPins::speed`, medium by default, the
  class for flying wires ("The pads").
- **The select**, a GPIO the program configures as an output parked high
  before the first request; the block's hardware select is not used by the
  host, for a reason in "What the silicon does".
- **The kernel's tick running**, for a request with a `cs_setup_us`: the
  setup is a wait on its counter. Without it, or while a dynamic clock's rate
  is not settled, `start()` refuses the request, `spi_rejected`.
- **A bus timeout** on `SpiBus` (its `timeout_ticks`; the default is none)
  where a channel that never completes must not leave the bus busy for ever.
  On a host whose pins name a RDY pad and whose requests use the engines it
  is required: a client that never says ready holds such a request, and the
  bus, until the arbiter's timeout calls `recover()`.
- **The buffers are lent** until `SpiDone` arrives
  ([design/kernel.md](../design/kernel.md), the loans).

What decides correctness for a client (`SpiClient`, "A client's window"):

- **The window is armed with the select inactive** and with its count:
  `arm(n)`, or a run that arms itself, before the host's select falls, `n`
  the frames the host will clock.
- **The select's pull**: `init()` gives the NSS pad a pull toward its
  inactive level (`Config::nss_pull`, on by default), so the select does not
  float while no host drives it.
- **RDY**, on a client whose pins name it: driven in every window, and with a
  count (TSIZE 0 can leave the host suspended mid-frame, 58.4.8).
- **The client's APB clock** above the limit of ES0565 2.18.1 while it drives
  RDY ("What the silicon does", the errata).
- **A run's spin budget** sized in core cycles ("A client's window").

## Documents of record

| Document | What it gives here |
|---|---|
| RM0481 Rev 5, chapter 58 (STM32H5) | the block: 58.3, table 645 (the two classes); 58.4.7 (the select); 58.4.8 (RDY); 58.4.9 to 58.4.14 (the frame formats, the configuration, the enable, the procedures, the disable and the I/Os, the DMA); 58.5.1 (TI); 58.5.2 (the error flags, figure 826's under-run); 58.5.3 (the CRC); 58.11 (the registers) |
| ES0565 Rev 9, 2.18.1 to 2.18.4 (STM32H562/H563/H573) | a client's RDY when SCK passes a multiple of its APB clock; the outputs truncated by a disable right after EOT; TIFRE in the I2S/PCM slave modes, twice |
| ES0621 Rev 3, 2.17.1 to 2.17.4 (STM32H523/H533) | the same four items |
| ST's HAL v1.7.0, `stm32h5xx_hal_spi.c` | read as the reference for shape and cost, never copied ("The engine against the chapter") |

Driver: `brio/st/spi_v5.hpp`, over the register description
`brio/st/regs/spi_v5.hpp`; the words it shares with the other versions of
the block are `brio/st/spi_words.hpp`; the names a program writes are in
`stm32h5/spi.hpp`. The bus vocabulary above it is `util/spi_bus.hpp` over
`util/bus_master.hpp`.

Test suite: `test/st/spi_v5_suite.hpp`, one for every chip that carries the
block ("The suite" below).

## What the silicon does

"Measured" below means on an STM32H562 ("Bench findings").

- **Two classes** (table 645). An instance of the larger class takes frames
  and CRCs of 4 to 32 bits and has FIFOs of 16 bytes each way; one of the
  smaller takes 4 to 16 bits over 8-byte FIFOs. A frame occupies one byte of
  a FIFO up to 8 bits, two up to 16, three up to 24, four above. Table 645
  calls both classes "full-featured", so 58.11's notes on "limited" instances
  (DSIZE[2:0] fixed, FTHLV[3:2] and TSIZE[15:10] reserved, no CTSIZE)
  describe neither. `Spi<n>::max_bits` and `fifo_bytes` say which class an
  instance is.
- **The run is counted.** A transfer here is a RUN: TSIZE (CR2) holds its
  frames; a master clocks exactly that many, raises TXTF when the last is
  written and EOT when the last is received, and discards writes past the
  run. EOT comes when the last bit is sampled, half an SCK period before the
  frame's last edge in the CPHA = 0 modes (ES0565 2.18.2). TSIZE 0 is an
  endless run that stops only by a suspension.
- **TXTF outlives its run and shuts the transmit FIFO.** IFCR alone clears it
  (58.11.6): neither the end of the run nor SPE does. While it stands every
  frame written to TXDR goes nowhere, and clearing it afterwards does not bring
  the frame back: a host never starts its clock, a client answers with its
  under-run. A DMA channel waits instead, and its frames go once TXTF is
  cleared (all measured). `Spi<n>::enable()` clears it, and so do the client's
  `arm()` and every phase of the host; a program that sets SPE itself clears it
  before it writes.
- **TXP is room, not count.** It stays up after the run's last frame is written,
  as long as a packet fits (measured), so a loop that writes while TXP stands
  counts its frames or stops at TXTF; `SpiClient::writable()` is TXP. TXPIE and
  DXPIE do fall with TXTF.
- **A host hears its own clock through the SCK pad.** It sends by the kernel
  clock, and receives by the SCK that the pad reads back: with no pad handed to
  SCK the transmit FIFO drains, CTSIZE stops at 1, and EOT never rises
  (measured). `SpiHost` refuses to compile without an SCK pad; a program on the
  resource hands one over before CSTART.
- **Configuration only with SPE clear.** CFG1, CFG2, CRCPOLY, UDRDR and
  IOLOCK are protected while SPE is set and the silicon ignores writes to
  them there. TSIZE is to be written with SPE clear (58.11.2), but the silicon
  accepts a write with SPE set (measured), so `Spi<n>::size()` refuses it.
  With the CRC on, TSIZE cannot be 0xFFFF (58.5.3); `size()` and the client's
  `arm()` refuse it. Clearing SPE flushes both FIFOs, resets the state
  machine, initializes the CRC and clears EOT and TXC, and 58.4.12 recommends
  a disable and an enable before every transfer.
- **A run starts about five SCK periods after CSTART** (measured at /256 on
  the hardware select: inactive for four to five periods after CSTART, the
  first edge one period after it falls). Every polled request carries that
  latency.
- **AFCNTR** (CFG2) keeps a disabled master's outputs driven at their
  configured idle state - SCK at CPOL, NSS inactive - where without it the
  disabled block lets the pads go to their pulls. It "must not be set" in
  slave mode (58.11.4).
- **The select** (58.4.7). SSM with SSI drives the internal select from
  software; with SSM clear the NSS pad is the select input: a client's, or a
  master's multimaster guard. A master whose input goes active raises MODF,
  loses MASTER and SPE, and SPE cannot be set again until MODFC; MODF rises as
  soon as the master is configured with the input active, SPE still clear.
  The internal select is active when SSI, or the pad, equals SSIOP. With SSOE
  a master drives NSS itself: inactive until CSTART, active from about four
  periods after it to EOT. With SSOM and a MIDI of two or more, NSS goes
  inactive between frames for MIDI - 1 periods. MSSI adds that many periods
  between NSS's fall and the first edge. Tied to CSTART and EOT, the hardware
  select rises between a command phase and its data phase, which have a count
  each - the reason the host keeps a GPIO select.
- **MIDI**, the master's idle SCK periods between frames (0..15), is the
  hardware's own way of giving a client time between frames: each period
  adds one SCK period to the gap.
- **RDY** (58.4.8). A client with RDIOM drives the RDY pad not ready when its
  transmit FIFO runs "nearly empty" or its receive FIFO "nearly full" during
  a frame (the manual gives no count; measured, two frames short), and a host
  with RDIOM stops its clock while the pad says so, mid-frame if need be, and
  resumes when it says ready: a slow client is correct without a gap sized on
  the host's side. The pessimistic logic is lifted only at the end of a
  counted run, so a client with TSIZE 0 can leave its host suspended
  mid-frame. RDIOM must stay clear below 8-bit frames.
- **The client's under-run** (58.5.2, figure 826). A client whose transmit
  FIFO is empty when a frame starts sends, with UDRCFG = 0, one accidental
  frame and then UDRDR's pattern; with UDRCFG = 1 the frames it received, one
  frame behind. UDR is the flag. The standard transmission resumes once the
  software clears UDR; a disable and an enable restart the under-run logic,
  which 58.5.2's note recommends between sessions so the next one starts with
  valid data.
- **MASRX** suspends a master on a full receive FIFO before it overruns;
  without it the clock runs on and OVR rises. 58.11.1 calls it unreliable
  below 8-bit frames or on a heavily loaded SCK and asks for MIDI of four or
  more to rely on it, and says the transfer resumes "after software clearing
  of the SUSP bit": a DMA channel that empties the FIFO again does not start
  the clock (measured).
- **An overrun and the DMA.** OVR loses every later frame until it is
  cleared, but the receive channel's block still completes (measured), so a
  completion proves nothing about the frames and the driver reads OVR there.
- **The CRC** (58.5.3). The polynomial's length is CRCPOLY's highest set bit
  plus one, up to 33 bits (17 on the smaller class), or the class's full 33
  or 17 with CRC33_17. After the run CRCSIZE bits of it are sent and compared
  at the receiver, CRCE on a mismatch.
- **Errata** (ES0565 Rev 9, none with a fix): 2.18.1, a client's RDY fails
  when SCK exceeds twice its APB clock with 8..15-bit frames, six times it
  with 16..23, fourteen times it with 24..32; 2.18.2, a disable right after
  EOT truncates the outputs (reproduced: a last SCK pulse of 32 core cycles
  where the half period is 1000); 2.18.3 and 2.18.4 concern the I2S/PCM slave
  modes, not driven here.

## The silicon's offer, and what this driver takes

| What the chapter offers | Here | Why |
|---|---|---|
| TSIZE, EOT and TXTF: the hardware counts the run and ends it | used | every phase of the host writes its frames' count with SPE clear and ends on EOT; the client's runs arm their count the same way |
| The FIFOs (16 or 8 bytes) | used as the write-ahead | the polled loop keeps as many frames in flight as the receive FIFO holds, so no frame is lost to an overrun however late the loop is, and the clock runs back to back while it keeps up |
| FTHLV, a packet of up to 16 frames, and data packing (one access for two or four frames) | the resource's | measured, the loop of one frame a turn keeps the wire at every code down to the bypass at 32 MHz; a packet would add the partial last packet's handling (EOT instead of RXP) for no cycle won. The engines take single beats of the frame's width |
| TXP, RXP and DXP | RXP and TXP used, DXP declined | a phase that reads waits on RXP and writes one frame behind it; a phase that only writes waits on TXP; DXP is RXP and TXP together, which the loop already tests in one read of SR |
| AFCNTR | used on every host | SCK held at the polarity while the block is disabled between phases and between requests, so the select can fall and a phase can be armed with no glitch; refused on a client (58.11.4) |
| RDY (RDIOM, RDIOP) | used | a host whose pins name the pad waits for a client that is not ready (its polled bound adds `Config::ready_wait_min_us`); a client whose pins name it drives it |
| MIDI | used (`SpiHost::Config::frame_gap`) | the idle periods between frames for a client that needs them; the resource's too |
| MSSI, SSOE, SSOM, SSIOP | the resource's; SSIOP the client's too | the host's select is a GPIO; the request's `cs_setup_us` is the host's lead |
| The under-run (UDRCFG, UDRDR) | used on the client | `Config::underrun`, `underrun_pattern` |
| MASRX | declined for the host; the resource's | the polled loop never has more frames in flight than the receive FIFO holds; on the engines a suspended master did not resume when the channel read the FIFO again, so the host reads OVR at every completion instead and answers `spi_overrun` |
| CSUSP | the resource's | a host ends every phase on TSIZE's EOT |
| The DMA requests | used | the host's two engines; TXDMAEN and RXDMAEN are set once at `init()`, which departs from 58.4.14's order (RXDMAEN, the channels, TXDMAEN, SPE): that order keeps a request from reaching a channel not yet armed, and with SPE clear the block raises none - every block here is launched with SPE clear |
| The CRC | the resource's and the client's | the host's Request has no CRC phase (the shared Request's shape); a program frames one with the resource |
| The kernel clock | a source named at compile time | the family's table says which an instance reaches ([the STM32H5's page](../stm32h5/spi.md)) |
| COMM: simplex and half duplex, IOSWP | the resource's; COMM the client's too | every phase of the host is full duplex; a transmit-only phase reads nothing and leaves the echoes to the next disable, which flushes them and clears OVR |
| TI mode | the resource's and the client's | `Config::format` |
| DRDS (MISO sampled half an SCK period later) | `SpiHost::Config::sample_late`, off by default; the resource's too | for a line whose round trip - cable, isolator, the client's output - is longer than the half period; the bit is then taken as it ends, so a short link stays without it. It exists on the STM32H543 and the STM32H553 among the parts driven here (table 645's note takes it from the H523/H533 and the H562/H563/H573), and `init()` answers false elsewhere. No board has measured it |
| IOLOCK | the resource's (`lock()`) | it freezes CFG2 until a reset, which the host rewrites at every change of mode |
| The interrupts | not armed by the host | the host's completion is its receive channel's; the client's `isr()` hands the flags back for a program that wants them |

The host writes CFG1 and CFG2 only when a request's mode, rate or frame size
differs from the last request's (one compare a request); a change costs CFG1
and CFG2, in the window the count needs SPE clear for anyway.

## Types and verbs

### The resource

`Spi<n>`: `regs()`, `irq()`, `instance_class`, `max_bits`, `fifo_bytes`,
`has_i2s`, `dma_rx_request()`/`dma_tx_request()`,
`tx_address()`/`rx_address()` (for a DMA channel of the program's own),
`bus_clock()`, `reset()`, `kernel_clock()`; `enable()` (refused while MODF
stands), `disable()` (SPE cleared at once: the caution of 58.4.12 applies),
`finish(spins)` (58.4.13's procedure, the receive FIFO read at the frame's
access); `configure(SpiConfig)` and `configure<SpiConfig>()` (checked at
compile time), `size()`, `lock()`, `software_select_level()`; `start()`
(CSTART), `suspend()` (CSUSP), `status()`, `clear()`, `remaining()` (CTSIZE),
`rx_frames_hint()` (four meaning four or more); the data registers at each
width; `tx_crc()`, `rx_crc()`; `interrupts()`, `pending()`. Setup verbs,
plain register accesses with no guard: two contexts configuring one instance
race. `finish()` returns once the run has ended; in the CPHA = 0 modes the
block is then disabled half a period before the last SCK edge, ES0565
2.18.2's case.

`SpiConfig` is everything CFG1, CFG2, CRCPOLY, UDRDR and CR1's configuring
bits hold; `spi_config_valid(n, c)` is the chapter's rules (the class's
sizes, a packet within half the FIFO, a CRC of the frame's
length or a multiple of it and no wider than the class, a polynomial longer
than the frame, AFCNTR, SSOE and MASRX refused on a client, RDY below 8
bits, SSOM without a gap of two, MSSI without SSOE).

`SpiPins` names `sck`, `miso`, `mosi`, `nss` and `rdy` (each a `PinSel`, left
default to leave it out) and `speed`, the class of the pads this end drives.
A pad the instance does not reach, or one named twice, does not compile.

### The host

`SpiHost<n, pins, TxEngine = NoDmaEngine, RxEngine = NoDmaEngine, kernel>`:

- `Request` - `cs`, `dc`, `cmd`, `tx`, `rx`, `reply`, `len`, `cmd_len`,
  `cs_setup_us` (microseconds from the select's fall to the first edge),
  `clock` (`SpiClock::div2..div256` or `bypass`, `div16` by default), `mode`,
  `bits` (`SpiDataSize::bits4..bits32`), `engine`. A command phase of
  `cmd_len` frames with D/C low, then a data phase of `len` frames with D/C
  high, in one select window; a null `cs` or `dc` is not driven (the caller
  frames the select itself), a null `tx` sends all-ones, a null `rx`
  discards. A frame occupies one byte of a buffer up to 8 bits, two (low byte
  first) up to 16, four above; `len` and `cmd_len` count frames.
- `init(clock, Config)` / `init(clock, max_sck_hz)` - main context, after the
  clock task; false when the ceiling cannot be made, when the RDY wait is
  past 0x7FFF'FFFF polls, when `sample_late` is asked of an instance without
  it, or when the kernel clock's selector is not where the chip's table needs
  it. `Config` holds the program's ceiling, `frame_gap` (MIDI), `sample_late`
  (DRDS), `ready_wait_min_us` and `ready_active_low` (with a RDY pad).
- `start(r)` - the arbiter's call. True when the request ended inside it
  (polled, empty, refused, stalled); false when the engines have it. Polled,
  it runs with interrupts enabled and masks nothing.
- `dma_isr()` - the two channels' interrupt body; true on the request's end.
  In the CPHA = 0 modes it first waits, inside the interrupt, for the SCK
  pad's idle level: half an SCK period and 16 pad reads at most.
- `status()` - `spi_ok`, `spi_rejected`, `spi_stalled`, `spi_dma_fault`,
  `spi_overrun` (a request on the engines whose receive FIFO overran: frames
  lost, the reset owed to the next request).
- `prime(mode, clock, bits)` (for a caller that frames the select: SCK at the
  new idle level before the select falls), `bit_order(lsb)`, `clock_for(hz)`,
  `sck_hz(c)`, `max_sck_hz()`, `ceiling_clock()`, `reference_hz()` (the
  kernel clock), `recover()` (the arbiter's verb after its timeout; false
  when the configuration does not read back), `release()`, `has_dma`,
  `has_ready`. `prime()`, `bit_order()`, `recover()` and `release()` want an
  idle bus; nothing checks it.
- `prepare(hz)`, `commit(hz)`, `clock_lost()`, `fail_over(hz)` - the verbs a
  dynamic clock calls on its users ("Under a dynamic clock").

The ceiling: a request naming a code faster than the host's ceiling runs at
the ceiling, with no error (`sck_hz(c)` says what it gets). The ceiling is
the lower of the program's `max_sck_hz` and the SCK pad's own, from the
chip's table.

The refusals before anything moves (`spi_rejected`, neither the select nor
the D/C moved): a request while this host's own request is on the engines
(the one busy check); a request naming the engines on a host with none; frames
past 16 bits on the smaller class; frames under 8 bits on a host with RDY; a
polled request whose bound passes 32 bits (some 45 000 frames of 32 bits at
/256 with a gap of 15); for the engines, a frame whose access is wider than
their element, a buffer not aligned to the frame's access width, or a block
past what the DMA's count holds; a `cs_setup_us` the wait cannot time. An owed
reset may have been paid before any of them but the first. Every refusal is
in `start()`'s returned value, and all but the first in `status()` too: the
busy check's is in the returned value alone, because `status()` is then the
word the transfer in flight's interrupt writes, and a refusal stored there
could be overwritten before the caller read it
([design/spi-bus.md](../design/spi-bus.md), "One busy check, before anything
moves").

### The client

`SpiClient<n, pins, kernel>`: `Config` (mode, bits, bit order, the select's
arrangement, its polarity `nss_active_high` and its pull `nss_pull`,
communication, format, the CRC, the under-run and its pattern, RDY's
polarity, `drive_output`); `init(clock, Config)` and `init<Config>(clock)`;
`arm(frames)` (a window: SPE cleared, TSIZE, SPE set, the flags cleared; with
the select inactive; false for 0xFFFF frames with the CRC on); `write()`,
`writable()`, `poll()`, `read()`, `standing()`; `selected()` (the pad at the
configured polarity), `select()` (the software select); `status()`,
`clear()`, `overrun()`, `underrun()`, `crc_error()`, `ended()`; the runs
`exchange()`, `receive()`, `answer()` (each arms its own count, fills the
FIFO with the select inactive, ends `complete` when its count is whole,
`closed` when the select goes inactive before that, `stalled` when its spin
budget runs out, `refused` when the window could not be armed; the count of a
`closed` run is TSIZE less CTSIZE, and the manual does not say whether a frame
cut in its middle is in it: letter `w` prints it); `isr()`,
`drive_output()`, `release()`; `frames_ahead` (two). Where no pad frames the
window - none named, the software select, which leaves a named pad to the
program, or TI mode, where the pad pulses with every frame (58.5.1) - a run
ends on its count or its budget. A window that closes while an interrupt holds
the core is known to the run that waited for it by the frames it left.

## The engine against the chapter

The figures are core cycles of an STM32H562 at 250 MHz with a 32 MHz kernel
clock, for 8-bit frames.

**A polled phase**, its stores counted in the release listing (mode, rate and
frame size as the last request's): CR1 with SPE clear, CR2 with the count,
CR1 with SPE, IFCR, the first frames into TXDR, then on the first phase the
select's store to the GPIO, then CR1 with CSTART - five stores to the block,
one to the GPIO and the prefill. The loop of a phase that reads and writes is
thirteen instructions a frame with three accesses to the block (SR, RXDR,
TXDR), the counts in registers, no call; a phase that only reads is twelve,
and a turn that finds nothing nine. A change of mode, rate or frame size adds
CR1, CFG1 and CFG2, in the same SPE-clear window.

**The engines.** `start()` takes 314 cycles for a 256-frame request, the
receive channel's vector 162 to 163 cycles of body and some 33 more of the
exception's entry and exit, one interrupt a request.

**The vendor's library**: `HAL_SPI_TransmitReceive` writes TSIZE, sets SPE
and CSTART per transfer as here, then loops on TXP with a limit on the frames
in flight (the FIFO's depth over the frame's) and on RXP, falling back to
RXWNE and RXPLVL for the last frames, calling `HAL_GetTick()` on every turn
that finds nothing, and ends with `SPI_CloseTransfer`. Its 8-bit turn that
moves one frame each way is about forty instructions with five accesses to
the block and its counts kept in the handle in memory (the 1.7.0 source built
at -Os for the Cortex-M33, counted in the listing; not run here). On the DMA,
`HAL_SPI_TransmitReceive_DMA` clears and sets the DMA enables in CFG1 around
the channels' starts, and ends a transfer in two interrupts: the receive
channel's completion arms EOTIE, and the SPI's EOT interrupt closes the
transfer. Here the enables are set once, the loop reads SR once a turn and
decrements a poll count only on a turn that finds nothing, and a request on
the engines ends in one interrupt.

**Where the request ends.** On both engines, the select rises after the last
SCK edge: EOT is the end in the CPHA = 1 modes, and in the CPHA = 0 modes the
polled tail and the vector wait for the SCK pad to read its idle level, half
an SCK period at most - the polled tail spending what is left of the
request's bound, the vector in reads of the pad bounded by that half period
and 16 cycles. At a request's end the block is left enabled, and it is
disabled at the next one's start, the previous select already high, so ES0565
2.18.2's truncation cannot reach a selected device there. Between a command
phase and its data phase the host does disable the block with the select low:
in the CPHA = 0 modes after the pad reads idle, the last pulse whole; in the
CPHA = 1 modes right after EOT, which there follows the last sampling edge.
58.4.13 warns that MOSI may then change at once; the last bit's hold after its
sampling edge is the time from the read of SR that sees EOT to CR1's store,
about fifteen instructions in the release listing, the D/C's store to the
GPIO among them (it moves some ten instructions after EOT).

**Which engine costs the core less** (design/spi-bus.md's E and F, 8-bit
frames): E, the engines' fixed cost to the core, is `start()`, the vector's
body and the exception's entry and exit, 510 cycles at most. F, a polled
request's fixed part including its one frame, is at most 386 cycles at the
bypass, 488 at /2, 692 at /4, 1916 at /16 and 26 287 at /256 (the start's
five-period latency in it), and each frame after the first costs the wire's
frame, 62.5 cycles at the bypass and 125 at /2. The engines cost the core
less from the smallest N with F + (N - 1) x frame >= E: at the bypass 386 +
2 x 62.5 = 511 against 510, three frames - a tie within the figures' cycles,
so three or four; at /2 488 + 125 = 613, two frames; at /4 and slower every
request. F moves by some twenty cycles with whether the caller inlines the
end of `start()`. Through the arbiter a request on the engines pays one
dispatch more.

## Under a dynamic clock

A host a `DynamicClock` drives is one of its listed users, or its `init()`
does not compile. What moves at a switch depends on the kernel clock the
host's type names:

- on a source that does not move with the core, SCK keeps its rate through
  every switch; `prepare()` answers busy only while a request is on the
  engines, and `commit()` records the core rate (the polled loops' bounds,
  the RDY wait's polls) and writes no register;
- on the bus clock, the kernel clock is the core's rate: the data sheet's
  ceiling is checked at `init()` for every rate of the clock's list, a rate
  at which even `/256` would exceed the host's own ceiling is answered
  `cannot` by `prepare()` (the round refused, nothing moved), and at the
  commit the host's ceiling code is solved again for the new kernel clock,
  `/256` when none honours it.

A host that does not hold its instance (never brought up, released, or the
instance a client's) answers ready and is left alone. Nothing slows SCK to
the core: at a slow rate a host on a fast kernel clock keeps its SCK while
the bus and the DMA that feed it slow down. The polled loop keeps no more
frames in flight than the receive FIFO holds, so it only runs slower; a
request on the engines may fall behind, and it then answers `spi_overrun` -
the receive FIFO overran because the bus, not the wire, fell behind. Choose
the division for the slowest rate the request may run at.

## The pads

The slew class of the pads an end drives - SCK and MOSI for a host, MISO and
RDY for a client - is `SpiPins::speed`, medium by default. A host's RDY pad
is pulled toward not ready, so a pad nobody drives does not let it run, unless
the board holds the pad itself with a part stronger than the pull ([the
STM32H5's page](../stm32h5/spi.md), "The pads", has one). A
client's NSS pad is pulled toward its inactive level by `init()`, over any
pull the program set before. The master's SCK ceiling is the data sheet's for
the pad, from the chip's table; a slave transmitter's ceiling is set by the
far host's rate and not checked here ([the STM32H5's
page](../stm32h5/spi.md), "The pads").

## How to use it

### A device polled, the arbiter in front

A request with no `engine` runs polled inside `start()`; a host with no
engine parameters needs no channel and no vector:

```cpp
using Bus = brio::SpiHost<1, bus_pins>;
using Arb = brio::SpiBus<Bus, P>;
Bus::Request r{};
r.cs = Cs::ref();
r.tx = brio::lend<brio::Lease::reply>(out);
r.len = 4;
r.clock = brio::SpiClock::div16;
r.reply = brio::reply_to<Device, brio::SpiDone>();
brio::post<Arb>(r);
```

An excerpt with the smallest use's setup (`Bus::init()` and the parked
select); the arbiter's dispatch holds for the request's wire time and the
fixed part above.

### A slow client and RDY

A host whose pins name the RDY pad stops when the client says not ready; the
client's pins name the same pad on its side. On the STM32H562's SPI1 with
PA8:

```cpp
constexpr brio::SpiPins host_pins{
    .sck = {'A', 5, brio::PinFunction::af5}, .miso = {'A', 6, brio::PinFunction::af5},
    .mosi = {'A', 7, brio::PinFunction::af5}, .rdy = {'A', 8, brio::PinFunction::af5}};
using Host = brio::SpiHost<1, host_pins>;
if (!Host::init(clock, Host::Config{.ready_wait_min_us = 10'000})) { ... }
```

A polled request then waits at least `ready_wait_min_us` beyond its wire time
for a client that is not ready before it ends `spi_stalled`. The bound is a
count of polls, one read of SR each, taken as one core cycle a poll; measured
at 17.0 to 17.1 cycles a poll, a client that never says ready holds the
request, and the arbiter's dispatch, some seventeen times longer - 170 ms for
these 10 ms - plus any interrupt that lands in it. On the engines the host
has no bound of its own: the wait is the arbiter's timeout, required there.
The client arms each window with its count (`arm()`, or a run that arms
itself), which is what lifts RDY's pessimistic logic at the window's end.

### A client's window

```cpp
using Client = brio::SpiClient<1, client_pins>;   // NSS on its pad, pulled up by init()
if (!Client::init(clock, {.mode = brio::SpiMode::mode0})) { ... }
// with the select inactive:
const auto run = Client::exchange(std::span<const uint8_t>(answers, n),
                                  std::span<uint8_t>(received, n), budget);
// run.count frames received; run.end complete, closed, stalled or refused
```

An excerpt: `answers` and `received` are the program's, `n` the frames the
host will clock, `budget` the spins the run may spend - one spin per poll that
found nothing, waiting for the select included, each at least a core cycle,
so a budget of the core cycles of the longest wait the program allows never
ends sooner than that. The run arms its count, fills the FIFO with the first
answers, writes one on each TXP and reads one on each RXP until its count is
whole. Called with the select already active, the run arms the window under a
host that may already be clocking: the first frames are then unpredictable
(58.5.2), which is why the window is armed with the select inactive.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/spi_v5_suite.hpp`. It is written against the block's description, the
manual's and the registers', and it asks nothing of the core that runs it,
which may be slower than the wire: a burst is loaded into the FIFOs before the
clock starts, a time is taken as the difference of two runs, and a part this
core is too slow for is skipped with its reason. **It passes on the
block's model and on an STM32H562.**

Its link is two instances of one chip on four wires, the first the host and
the second the client, and a fifth for RDY where the desk has it. The two are
of one class; where a chip has both, a second host of the smaller class runs
the letters that move frames against the same client (letter `y`). A letter is
one group of verdicts, and on a board one command key of the console:

| Letter | What it judges |
|---|---|
| `a` | every instance, no wire: the reset values, every writable bit at one and at zero, what SPE and IOLOCK protect, the kernel clock's selector, the clock gate; where the manual gives the instance no sampling delay, how CFG1's bit 24 reads is printed and judges nothing |
| `b` | the bits each verb writes and takes back, `configure()` read back, what the chapter forbids refused, every configuring verb refused while SPE is set |
| `c` | the four modes and both bit orders at the frame sizes of the class, both ways; the packed accesses |
| `d` | the rates, the idle periods between frames (MIDI) and the select's lead (MSSI), timed against the kernel clock |
| `e` | the client's select input, the mode fault and the way back, the hardware select from CSTART to EOT and its pulses |
| `f` | the checksum at every length, both ends, against a software reference, and a wrong one |
| `g` | TI mode: the frame sizes, a run without pause, the frame error |
| `h` | the overrun, what the FIFO keeps and the clearing; `finish()`; `suspend()` |
| `i` | the DMA requests at both ends, packed beats, the checksum on the engines |
| `j` | `SpiHost`: a write, a read, both, neither and a command ahead of a read, in every mode, polled and on the engines, with the select, the D/C line and SCK at rest when each ends; the refusals; the select's setup; a stall and the request after it |
| `k` | `SpiClient`: `exchange()`, `receive()` and `answer()`, how a run ends, and what it leaves for the next; the runs in TI mode and under the software select, an NSS pad named, which the software select leaves to the program |
| `l` | the one-way links, the single line turned round, IOSWP |
| `m` | `SpiHost` between requests: the ceiling, the bit order, a core clock that changes, a second `init()`, `release()` |
| `n` | the interrupt line under each enable, source by source |
| `o` | a counted run: TSIZE, writes past it, TXTF left standing under the next run and `enable()` after it, the FIFOs' depth, the packet's flags |
| `p` | the under-run: the pattern, the frame repeated, the flag and the restart |
| `q` | RDY, at both levels: a host whose client never says ready; and with the fifth wire a client that sleeps in the middle of a run, the host polled and on the engines, the wire standing until it wakes and every frame exact, beside the same sleep with a host that does not listen to RDY, which loses frames |
| `r` | MASRX: a host that suspends itself on a full receive FIFO, and the way on |
| `s` | a request on the engines cut short, and the request after it |
| `t` | `SpiClient`'s verbs frame by frame, and its answer line |
| `u` | the kernel clock: a second source where the desk has one; none, which stalls; a selector ahead of the instance's own moved off the source, which `init()` refuses at both ends |
| `v` | the wire's end: the last SCK pulse whole, and SCK held at rest by a disabled host |
| `w` | a client's window cut in the middle of a frame: each run ends `closed` and never `complete`, and the next window is exact; CTSIZE in the middle of the frame and after the cut is printed |
| `x` | the engines in trouble: a source and a destination the controller cannot reach, a receive channel held until frames are lost, each told once with the lines let go and the next requests exact; and both ends on the engines, then the host's requests, beside copies on the other channels, every byte judged and the times printed |
| `y` | an instance of the smaller class as the host, where the chip has one: letters `b`, `c`, `i`, `j`, `o`, `r` and the second source of `u`, at that class's widths and depth |

**On a PC** the wires, the DMA and the interrupts are simulated too, and the
model of the block (`brio/host/sim_spi_v5.hpp`) shifts every frame bit by bit
over the pads. It is written from the manual, and from the findings below
where the manual is silent. The suite runs on it at six core speeds, from a
register access a cycle to one every two hundred, on two instances of the
larger class and on one of each, at two speeds on two of the smaller, and once
more with a resistor on the select's wire and one on a RDY pad, as a board may
have them; the model lists each rule of the manual the driver breaks on the
way, and one is a failure. Beside the letters the program stages what the
desk's boards cannot: an engine's channel that fails at any beat of a block, a
CTSIZE that counts a frame at its first bit or at its last, which the manual
does not say, a closed clock gate, an SCK that never rests,
a MISO line so long that only a late sample reads it, the end of a block met
by `fail_over()` at every instant. What this proves is the driver against the
description, not the silicon.

The suite's own strength was measured by breaking the driver on purpose: of 100
changes, each in a place a person gets wrong, the suite and those cases tell
92, and the other eight make no difference: what each one takes away the block
does by itself, or another line does again.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_spi_v5)
build-cmake/host/test_st_spi_v5
```

**On a board** the suite is the application `test_st_spi_v5` of the family's
project. It wants four jumpers between two instances of the chip - SCK to SCK,
MISO to MISO, MOSI to MOSI, NSS to NSS -, a fifth between their RDY pads where
both have one bonded, and one pad left free, which the host drives as its D/C
line and the suite reads back; letter `a` needs no wire. With the fifth wire a
third instance times letter `q`'s sleep, its SCK on one more free pad, without
which its run would never end. A resistor on one of
the wires changes no verdict: letters `q` and `t` skip the level it does not let
a pad's pull reach. The jumpers are the nets `sck`, `miso`, `mosi`, `nss` and
`rdy` of the board's table of wires (`test/st/nets_stm32h5.hpp`), which has
their pads; the application names the engines and the fastest rate its wires and
pads are asked for. `brio flash` writes it, and `brio run <board> z` runs every letter
and counts the verdicts.

**What it leaves out**: the costs the core pays; a second chip at the far end;
the arbiter, which is judged on its own (`test/test_spi_bus/`); the slew
classes; ES0565 2.18.1; the core's sleep.

## Bench findings

Measured with this driver's register sequences on two STM32H562 boards, each
in turn the host with the other its client, core at 250 MHz, kernel clock 32
MHz. The findings that belong to the chip and its boards - the kernel clocks,
the pads, the exchanges with another chip - are on [the STM32H5's
page](../stm32h5/spi.md).

- **The two classes**: every instance reads 58.11's reset values; SPI1 keeps
  every bit written to CFG1's sizes, CRCPOLY and UDRDR; SPI6 drops DSIZE[4],
  CRCSIZE[4] and the top halves of the other two; both take the whole TSIZE
  and FTHLV.
- **The FIFO's depth**: TXP stays set for 16 one-byte frames on SPI1, 8 on
  SPI6; with a packet of four, three fewer. A run of 3 with 6 frames written
  receives 3; the re-enable clears EOT, TXC and the FIFO, TXTF stays until
  TXTFC. With 3 of 3 written SR reads 0x30012, TXTF and TXP both set; with 16
  of 16, 0x100010. A client's FIFO takes 16 answers too, selected or not: the
  first keeps its place until its frame begins.
- **TXTF left standing** (STM32H562RG): a run of 3 finished, SPE cleared and
  set, 3 frames written and CSTART: SR stays 0x30012 and CR1 0x1201, CTSIZE 3,
  nothing on the wire; TXTF cleared then, still nothing. Cleared before the
  writes, SPE up or down, the run is exact. A client enabled the same way
  sends a frame of the run before, then the under-run's pattern, UDR set. A
  transmit channel armed under it delivers all its 8 frames when TXTF is
  cleared 250 cycles after SPE.
- **A host with no SCK pad** (STM32H562RG): SPI1, SPI3 and SPI6, and SPI3 as a
  transmit-only host too, stand with CSTART set and CTSIZE 1 for as long as they
  were watched, SPI3 260 us for a run that lasts 32; SPI6 with its SCK on a bare pad raises EOT
  after 4339 cycles, 69.4 periods of 62.5 for 64 bits and the start's five.
- **The highest clean SCK** (STM32H562RG, SPI1 the host and SPI2 the client on
  10 to 20 cm of flying wire, 2000 bursts of 16 frames a rate, modes 0 and 1,
  both pads' classes the same): 20 MHz both ways with the client's MISO, PB14,
  at `medium` or `very_high`, and 10 MHz at `low` or `high`; the next rates
  tried, 40 and 16 MHz, read wrong in every burst. What fails is the way back:
  the host reads each bit one place late, a MISO later than half a period, while
  the client still hears 40 MHz exact from a host at `medium` or faster. PB14
  has two speeds and not four ([the STM32H5's page](../stm32h5/spi.md)). Its
  data sheet promises 6 MHz there, so these are what one pair of wires did and
  no rate to design for; the suite asks for 4 MHz.
- **The sampling delay**: on each of the six instances of an STM32H562RG CFG1's
  bit 24, DRDS where a part has it, written 1 reads 0. `Config::sample_late`,
  which would take a late MISO half a period later, is refused there, and a
  lower rate or a faster class on the client's MISO is the way.
- **A starved receive channel on the engines**: 1024 bytes at the bypass
  rate, the receive channel suspended for 100 us right behind `start()` (400
  frames of 8 bits against a FIFO of 16 or 8 bytes). With neither MASRX nor a
  read of OVR every request ended within its bound (66 151 to 71 545 cycles
  for a bound of some 91 000) with OVR set and frames missing: the receive
  block completes after the frames the overrun discarded, so a count run out
  is not the wire. With MASRX set the master suspended (SUSP set, OVR clear)
  and never resumed when the channel read the FIFO again. So the host leaves
  MASRX clear and reads OVR at the completion: every starved request ends
  `spi_overrun` in 66 294 to 71 854 cycles, none ends `spi_ok` over a lost
  frame, and the request after it runs exact.
- **The CRC**: TXCRC and RXCRC equal to the software computation at 8, 16 and
  32 bits on SPI1 (the 32 with CRC33_17) and at 8 and 16 on SPI6 (the 16 with
  CRC33_17).
- **The hardware select**: inactive through its configuration and until
  CSTART, active from four to five SCK periods after CSTART to EOT; SSOM's
  three pulses among four frames; the first edge (MSSI + 1) periods after the
  fall (MSSI 6 adds 1489 to 1512 cycles against 6 x 250 = 1500; seen from the
  far chip, 231 to 265, 1239 to 1257 and 2481 to 2509 of its cycles for MSSI
  0, 4 and 9 at 250 cycles a period, its poll 19 cycles); MIDI 3 and 7 add
  738 to 756 and 1728 to 1764 cycles to the gap between frames (750 and 1750
  nominal). With one of the two boards hosting, the other also saw the select
  fall once more 61 us before the run's fall, earlier than any step of the
  configuration; with the roles swapped it saw none in sixty runs. Where it
  comes from is not established.
- **The polled loop** keeps the clock running at every code from /256 to the
  bypass, reading or writing: per extra frame 62.68 to 62.93 cycles at the
  bypass, 125.00 to 125.43 at /2, 249.56 to 250.43 at /4 against the nominal
  wire's 62.5, 125 and 250. Against each board's own oscillator the excess is
  0.1 to 0.7 cycle a frame, and as large at /4, where the loop has 250 cycles
  for a frame, as at the bypass: not the loop falling behind the wire.
- **The engines** at 256 frames and /4 take 64 490 to 64 690 cycles against
  the wire's 64 000 at a nominal kernel clock: `start()` and the vector, some
  480 cycles, CSTART's latency of five SCK periods, 156 at /4, the
  exception's entry, and the oscillator's own error.
- **Failures**: a DMA source the channel cannot read ends the request
  `spi_dma_fault`, the next one exact. The kernel clock disabled stalls a
  polled request, `spi_stalled` after 307 499 to 307 558 cycles for a bound
  of 18 000 polls, 17.1 cycles a poll; the next request after the clock's
  return is exact. A request on the engines that never ends holds the host
  busy (the next `start()` refused, the select low) until `recover()`, after
  which the next request runs exact with no `init()`. A receive channel left
  enabled behind the host makes the next request end `spi_rejected` inside
  `start()`, the select never lowered, or `spi_dma_fault` inside `start()`
  after a command phase, the select raised; the request after either runs
  exact.
- **RDY**: the client stopping 2 ms after frame 24 of 64 at /16, the host's
  request lasts 2234 to 2236 us, polled and on the engines, every frame
  intact, no overrun or under-run at the client, which had 14 frames received
  and unread when its pause ended, two short of its FIFO, and two answers left
  in the other; the two conditions are symmetric there, which cannot tell
  which one moved the pad. The same without RDY overruns the client (24 frames
  wrong). A host on SPI3 whose pad sits at its pull ends `spi_stalled` after
  4 562 744 to 4 563 000 cycles for a bound of 268 000 polls (17.0 cycles a
  poll), at either ready level; pulled to the ready level, the next request
  runs.
- **The under-run**: UDRCFG 0 sends the four answers, one 0x00, then UDRDR;
  UDRCFG 1 sends the host's frames one frame behind, from the frame after the
  last answer.
- **ES0565 2.18.2**: SPE cleared as soon as EOT reads set cuts the last SCK
  pulse to 32 cycles where the half period is 1000 (mode 0, /256); the host's
  own end leaves it at 984 to 1004, the half period as the far chip's polls of
  19 cycles measure it. A request of two command frames and two data frames at
  /256 keeps every pulse within a poll of the half period (the shortest 984
  cycles) in the four modes, polled and on the engines.
- **The Request's paths**: a command phase of 4 frames and 60 of data in one
  select window, every frame both ways and D/C low through the command and
  high through the data as the far chip reads it, in the four modes, polled
  and on the engines; the engines with no `tx`, with no `rx`, and a command
  alone; `Config::frame_gap` = 7 adding 1746 to 1764 cycles between the host's
  frames (7 periods of 250).
- **Under contention**: ten exchanges of 256 frames at /8 on the engines with
  twelve copy engines running back to back on the other channels: every frame
  both ways, `spi_ok`, one interrupt a request, the copies exact.

## Not covered yet

**Driver gaps** - a program that wants one of these reaches the resource or
the registers itself:

- **the I2S half.** An instance's table says whether it has one
  (`Spi<n>::has_i2s`), and the register description holds its register; no
  verb drives it. Born with its first user, an audio codec.
- **no hardware select (SSOE, SSOM, MSSI) and no CRC phase in the host's
  Request**: the shared Request has neither; the resource offers both.
- **no simplex or half-duplex phase in the host**: every host phase is full
  duplex; born with a device on a bidirectional data line.
- **no DMA engine on `SpiClient`**: its runs are polled; born with a client
  whose windows outrun its loop.
- **no bound of its own for a RDY host on the engines**: the host has no
  timer; the arbiter's timeout is the bound, and this page requires it.
- **`finish()` and the last edge.** It returns with the block disabled at EOT,
  so in the CPHA = 0 modes the last SCK pulse is cut short; a program that
  frames a run with the resource waits for the pad before it, as the host does.
- **ES0565 2.18.1 is not checked**: a client does not compare its APB clock
  with the host's SCK, which it cannot know.

**Implemented but not bench-verified:**

- **DRDS, `Config::sample_late`**: judged on the model, over a MISO line three
  quarters of a period long; no board here has the bit.
- **RDY with frames of 16 bits or more**: the suite's letter `q` uses frames of
  8.
- **the select's setup refused after the select fell**, and a transmit channel
  that fails while `start()` is still at work, at each beat it could: cases of
  the PC's program stage them. On a board letter `x` fails the first beat alone.
- **the smaller class's checksum, TI mode, under-run, RDY and hardware select**:
  the suite judges them on two such instances, on the model alone. On a board
  letter `y` has one wired, as the host, and runs what moves frames.
- **a receive channel starved at the undivided rate, or on the smaller class,
  with this suite**: letter `x` holds it at the rate the core can follow, with
  frames of 8 bits; the figures above are the other cases'.
- **`frames_ahead` (two)** is inferred: every window measured here fills the
  FIFO before the select falls; a client answering frame by frame after RXP
  would measure it.
- **an enabled idle host's current in Stop** (the host leaves SPE set between
  requests): a meter.
