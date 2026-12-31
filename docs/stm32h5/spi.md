# SPI (STM32H5)

This document is for a programmer who needs a device on an SPI bus - a
display, a flash chip, a converter, several of them sharing the wires
through the bus arbiter ([design/spi-bus.md](../design/spi-bus.md) is the
model) - or this chip answering on such a bus as a client. The STM32H5's
SPI is a generation of its own: the hardware counts the frames of a
transfer and ends it by itself, the FIFOs are 16 or 8 bytes deep, a client
can tell its host to wait (the RDY pad), and a host can be told to idle
between frames. `brio/stm32h5/spi.hpp` holds it in three layers:
`Spi<n>`, the resource (the instance's registers, one verb per register
fact); `SpiHost<n, pins, TxEngine, RxEngine, kernel>`, the host engine the
arbiter `util/spi_bus.hpp` drives, taking the same Request every brio SPI
host takes; and `SpiClient<n, pins, kernel>`, the client. The I2S
personality of SPI1..3 is not driven here ("Not covered yet").

The smallest use, a device behind the arbiter, the chip select a GPIO the
host drives around each transaction (an excerpt: `P` is the platform,
`clock` the board's clock type, `board::Clock` on the boards here, after
its `init()`, `Device` the device's active object - the kernel's unit of
code, [design/kernel.md](../design/kernel.md) - and `cmd` and `rx` its
buffers):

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
r.clock   = brio::SpiClock::div8;         // 32 MHz / 8 = 4 MHz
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

The request names the engines, so the command frame runs in the polled
loop inside `start()` and the 64 data frames ride the two GPDMA channels;
`init()` enables both channels' interrupt lines, and the completion is
posted to the arbiter from the receive channel's vector (one interrupt a
request). With no `tx` the transmit channel sends all-ones from a cell of
its own; with no `rx` the receive channel would drop what comes back. The
engines' element type, `uint16_t` here, is the widest frame they carry: a
frame moves at its own access (a byte up to 8 bits, a half-word up to 16,
a word above), so these engines carry 4..16-bit frames and the example's
8-bit frames move a byte each. Letter v of the suite `test_stm32h5_spi`
runs this shape across the wire ("Bench findings": a letter is one command
of the suite's console and the verdicts it runs). A request naming
`SpiEngine::polled` (the default) runs whole inside `start()` and needs no
channel and no vector.

What decides correctness even there:

- **The kernel clock.** The rate a request names divides the instance's
  kernel clock, not the core's: the HSI at 32 MHz by default, so `/8` is 4
  MHz and `SpiClock::bypass` 32 MHz. (Out of reset SPI1..3 select PLL1's Q
  output, which does not run unless the `Clock` type asks for it; `init()`
  selects the HSI.) SPI1..3 reach the HSI through
  `per_ck`, a clock selector in the RCC that other peripherals share,
  which `init()` finds at its reset selection or refuses (false); SPI4..6
  may name the CSI, the HSE or their bus clock instead, and every
  instance a PLL output (PLL1's Q, PLL2's or PLL3's P on SPI1..3, PLL2's or
  PLL3's Q on SPI4..6), each checked at compile time against the clock
  task (the program's `Clock` type, which sets the system's clocks and
  runs a PLL output only where it names its rate: [clock.md](clock.md))
  and DS14258 table 21's ceiling, 125 MHz at VOS0 and 50 MHz at VOS3 ("The
  kernel clock").
- **The pads**, named with the AF DS14258's tables give the signal there:
  on the STM32H562 and H563 the driver checks each against those tables,
  on the STM32H523 against DS14540's tables 14 and 15, and a wrong
  one does not compile; on other parts the number is the program's word. Their slew class is the connection's: `SpiPins::speed`, medium by
  default, the class for flying wires ("The pads").
- **The select**, a GPIO the program configures as an output parked high
  before the first request; the block's hardware select is not used by the
  host, for a reason in "What the silicon does".
- **SysTick running**, for a request with a `cs_setup_us`: the setup is a
  wait on that counter, so the program starts its ticker (or a
  `SysTickCounter`) first. Without it, or while a dynamic clock's rate is
  not settled, `start()` refuses the request, `spi_rejected`.
- **A bus timeout** on `SpiBus` (its `timeout_ticks`; the default is none)
  where a channel that never completes must not leave the bus busy for
  ever. On a host whose pins name a RDY pad and whose requests use the
  engines it is required: a client that never says ready holds such a
  request, and the bus, until the arbiter's timeout calls `recover()`.
- **The buffers are lent** until `SpiDone` arrives ([design/kernel.md](../design/kernel.md),
  the loans).

What decides correctness for a client (`SpiClient`, "A client's window"):

- **The window is armed with the select inactive** and with its count:
  `arm(n)`, or a run that arms itself, before the host's select falls,
  `n` the frames the host will clock ("What the silicon does", the run).
- **The select's pull**: `init()` gives the NSS pad a pull toward its
  inactive level (`Config::nss_pull`, on by default), so the select does
  not float while no host drives it.
- **RDY**, on a client whose pins name it: driven in every window, and
  with a count (TSIZE 0 can leave the host suspended mid-frame, 58.4.8).
- **The client's APB clock** above ES0565 2.18.1's limit while it drives
  RDY: SCK no more than twice the APB clock with 8..15-bit frames, six
  times with 16..23, fourteen times with 24..32. The clock task keeps
  every APB at the core's rate, far above.
- **A run's spin budget** sized in core cycles ("A client's window").

## Documents of record

| Document | What is used |
|---|---|
| RM0481 Rev 6, ch. 58 (SPI/I2S) | 58.3 table 645 (the two classes); 58.4.7 (the select); 58.4.8 (RDY); 58.4.9 (formats, the right-aligned data); 58.4.10..58.4.14 (configuration, enable, the procedures, the disable and the I/Os, the DMA); 58.5.1 (TI); 58.5.2 (the error flags, figure 827's underrun); 58.5.3 (the CRC); 58.11 (the registers) |
| RM0481 Rev 6, ch. 11, 13 and 16 | 11.8.42 (RCC_CCIPR3, SPIxSEL), 11.8.44 (RCC_CCIPR5, CKPERSEL, which the header spells CKERPSEL); 13.3.10 (a pad in its alternate function sampled into IDR); 16.8.12 (BNDT's 16 bits) and table 142's requests ([dma.md](dma.md)) |
| DS14258 Rev 6 | tables 15 and 16 (the alternate functions, extracted cell by cell into `brio/stm32h5/device_tables.hpp`); table 21 (the kernel clock's ceiling by voltage scale); table 45 (the HSI's calibration and drift); table 115 (the SCK ceilings: a master 135 MHz with VDD from 2.7 V, 120 MHz from 1.71 V, 3 MHz on PB13; a slave transmitter 43 MHz from 2.7 V, 41 MHz from 1.71 V, 6 MHz on PB14) |
| ES0565 Rev 9 | 2.18.1 (a client's RDY when SCK passes a multiple of its APB clock), 2.18.2 (outputs truncated by a disable right after EOT), 2.18.3 and 2.18.4 (TIFRE in the I2S/PCM slave modes) |
| DS14540 Rev 3, ES0621 Rev 3 | the STM32H523 (ES0621 the H523/H533's): tables 14 and 15 (the alternate functions, extracted into `brio/stm32h5/device_tables.hpp` beside DS14258's), table 20 (the kernel ceilings) and table 109 (the SCK ceilings), DS14258's figures; ES0621 2.17.1 to 2.17.4 are ES0565's 2.18.1 to 2.18.4, the same text, 2.17.2 with a workaround as on the STM32H562 |
| ST's HAL v1.7.0, `stm32h5xx_hal_spi.c` | read as the oracle of shape and cost, never copied (below, "The engine against the chapter") |

## What the silicon does

- **Two classes** (table 645). SPI1, SPI2 and SPI3 take frames and CRCs of
  4 to 32 bits and have FIFOs of 16 bytes each way; SPI4, SPI5 and SPI6
  take 4 to 16 bits over 8-byte FIFOs. A frame occupies one byte of a FIFO
  up to 8 bits, two up to 16, three up to 24, four above. Table 645 calls
  both classes "full-featured". The notes of 58.11 on "limited" instances
  (DSIZE[2:0] fixed, FTHLV[3:2] and TSIZE[15:10] reserved, no CTSIZE)
  therefore describe no H5 instance: letter a reads the whole TSIZE and
  FTHLV on both classes. On SPI6 DSIZE[4], CRCSIZE[4] and the top halves
  of CRCPOLY and UDRDR read 0. The header declares SPI1..3 on every part,
  SPI4 from the H523/H533 on, SPI5 and SPI6 on the H562/H563/H573 and the
  H5Ex/H5Fx.
- **The run is counted.** A transfer here is a RUN: TSIZE (CR2) holds its
  frames; a master clocks exactly that many, raises TXTF when the last is
  written and EOT when the last is received, and discards writes past the
  run (letter d). EOT comes when the last bit is sampled, half an SCK
  period before the frame's last edge in the CPHA = 0 modes (ES0565
  2.18.2). TSIZE 0 is an endless run that stops only by a suspension.
- **Configuration only with SPE clear.** CFG1, CFG2, CRCPOLY, UDRDR and
  IOLOCK are protected while SPE is set and the silicon ignores writes to
  them there (letter a). TSIZE is to be written with SPE clear (58.11.2),
  but the silicon accepts a write with SPE set (letter a), so
  `Spi<n>::size()` refuses it. With the CRC on, TSIZE cannot be 0xFFFF
  (58.5.3); `size()` and the client's `arm()` refuse it (letters f and m).
  Clearing SPE flushes both FIFOs, resets the state machine, initializes
  the CRC and clears EOT and TXC (letter d), and 58.4.12 recommends a
  disable and an enable before every transfer.
- **A run starts about five SCK periods after CSTART.** Letter i's trace of
  the hardware select at /256 shows it inactive for four to five SCK
  periods after CSTART and the first edge one period after it falls; at
  every rate the fixed part of a polled request carries that latency
  (letter k: a one-frame request takes the frame and about five periods
  more at /256 and /16).
- **AFCNTR** (CFG2) keeps a disabled master's outputs driven at their
  configured idle state - SCK at CPOL, NSS inactive - where without it the
  disabled block lets the pads go to their pulls (letter g). It "must not
  be set" in slave mode (58.11.4).
- **The select** (58.4.7). SSM with SSI drives the internal select from
  software; with SSM clear the NSS pad is the select input (a client's, or a
  master's multimaster guard: a master whose input goes active raises MODF,
  loses MASTER and SPE, and SPE cannot be set again until MODFC - letter h,
  which also finds MODF raised as soon as the master is configured with the
  input active, SPE still clear). The internal select is active when SSI,
  or the pad, equals SSIOP. With SSOE a master drives NSS itself: inactive
  until CSTART, active from about five periods after it to EOT (letter i).
  With SSOM and a MIDI of two or more, NSS goes inactive between frames for
  MIDI - 1 periods. MSSI adds that many periods between NSS's fall and the
  first edge (letters i and t: the first edge comes MSSI + 1 periods after
  the fall). Tied to CSTART and EOT, the hardware select rises between a
  command phase and its data phase, which have a count each - the reason
  the host keeps a GPIO select.
- **MIDI**, the master's idle SCK periods between frames (0..15), is the
  hardware's own way of giving a client time between frames (letters t and
  v: each period adds one SCK period to the gap, measured across the wire).
- **RDY** (58.4.8). A client with RDIOM drives the RDY pad not ready when
  its transmit FIFO runs "nearly empty" or its receive FIFO "nearly full"
  during a frame (the manual gives no count), and a host with RDIOM stops
  its clock while the pad says so, mid-frame if need be, and resumes when
  it says ready: the slow client is correct without a gap sized on the
  host's side. Letter r measures where it stops: a client that stops
  reading and writing had 14 frames received and unread when its 2 ms
  pause ended - two short of its 16-byte receive FIFO, and, its transmit
  FIFO full when the pause began, two answers left there; the two
  conditions are symmetric in that letter, which cannot tell which one
  flipped the pad. The pessimistic logic is lifted only at the end of a
  counted run, so a client with TSIZE 0 can leave its host suspended
  mid-frame (58.4.8's own warning). RDIOM must stay clear below 8-bit
  frames. SPI1's RDY is on PA8, PB2 and PE11 (the LQFP100), SPI3's on PA0
  and PE0, SPI6's on PH4 and PH5 alone, which neither package bonds (the
  other instances' pads: `spi_pads[]` in `brio/stm32h5/device_tables.hpp`).
- **The client's underrun** (58.5.2, figure 827). A client whose transmit
  FIFO is empty when a frame starts sends, with UDRCFG = 0, one accidental
  frame and then UDRDR's pattern (letter u: 0x00 between the last answer
  and the pattern); with UDRCFG = 1 the frames it received, one frame
  behind. UDR is the flag. The standard transmission resumes once the
  software clears UDR (58.5.2); a disable and an enable restart the
  underrun logic, which 58.5.2's note recommends between sessions so the
  next one starts with valid data.
- **MASRX** suspends a master on a full receive FIFO before it overruns
  (letter e); without it the clock runs on and OVR rises. 58.11.1 calls it
  unreliable below 8-bit frames or on a heavily loaded SCK and asks for
  MIDI of four or more to rely on it, and says the transfer resumes
  "after software clearing of the SUSP bit": with the receive channel
  emptying the FIFO again a suspended master stays suspended (letter o).
- **The CRC** (58.5.3). The polynomial's length is CRCPOLY's highest set
  bit plus one, up to 33 bits (17 on SPI4..6), or the class's full 33 or
  17 with CRC33_17. After the run CRCSIZE bits of it are sent and compared
  at the receiver, CRCE on a mismatch. Letter f computes TXCRC and RXCRC
  in software over what was sent and received and finds them equal at 8,
  16 and 32 bits.
- **The kernel clock** (11.8.42, DS14258 table 21): at most 125 MHz at
  VOS0 and 50 MHz at VOS3. SPI1..3 select PLL1's Q output (the reset
  value), PLL2's or PLL3's P output, AUDIOCLK or per_ck; SPI4..6 their bus
  clock (the reset value), PLL2's or PLL3's Q output, the HSI, the CSI or
  the HSE.
- **Errata** (ES0565 Rev 9, all with no fix on revision X): 2.18.1, a
  client's RDY fails when SCK exceeds twice its APB clock with 8..15-bit
  frames, six times it with 16..23, fourteen times it with 24..32; 2.18.2,
  a disable right after EOT truncates the outputs (letter x reproduces it
  from the far side: a last SCK pulse of 32 cycles where the half period
  is 1000); 2.18.3 and 2.18.4 concern the I2S/PCM slave modes, not driven
  here.

## The silicon's offer, and what this driver takes

| What the chapter offers | Here | Why |
|---|---|---|
| TSIZE, EOT and TXTF: the hardware counts the run and ends it | used | every phase of the host writes its frames' count with SPE clear and ends on EOT; the client's runs arm their count the same way |
| The FIFOs (16 or 8 bytes) | used as the write-ahead | the polled loop keeps as many frames in flight as the receive FIFO holds, so no frame is lost to an overrun however late the loop is, and the clock runs back to back while it keeps up |
| FTHLV, a packet of up to 16 frames, and data packing (one access for two or four frames) | declined | measured, the loop of one frame a turn keeps the wire at every code down to the bypass, 32 MHz (letter k: 62.75 to 62.93 cycles a frame against the wire's 62.5); a packet would add the partial last packet's handling (EOT instead of RXP) for no cycle won. The engines take single beats of the frame's width |
| TXP, RXP and DXP | RXP and TXP used, DXP declined | a phase that reads waits on RXP and writes one frame behind it; a phase that only writes waits on TXP; DXP is RXP and TXP together, which the loop already tests in one read of SR |
| AFCNTR | used on every host | SCK held at the polarity while the block is disabled between phases and between requests, so the select can fall and a phase can be armed with no glitch; refused on a client (58.11.4) |
| RDY (RDIOM, RDIOP) | used | a host whose pins name the pad waits for a client that is not ready (its polled bound adds `Config::ready_wait_min_us`); a client whose pins name it drives it |
| MIDI | used (`SpiHost::Config::frame_gap`) | the idle periods between frames for a client that needs them; the resource's too |
| MSSI, SSOE, SSOM, SSIOP | the resource's; SSIOP the client's too | the host's select is a GPIO (the hardware select rises between a command and its data); the request's `cs_setup_us` is the host's lead |
| The underrun (UDRCFG, UDRDR) | used on the client | `Config::underrun`, `underrun_pattern` |
| MASRX | declined for the host; the resource's | the polled loop never has more frames in flight than the receive FIFO holds; on the engines a suspended master did not resume when the channel read the FIFO again (letter o), so the host reads OVR at every completion instead and answers `spi_overrun` |
| CSUSP | the resource's | a host ends every phase on TSIZE's EOT |
| The DMA requests (table 142) | used | the host's two engines on any GPDMA channels, the receive at `high` and the transmit at `low_weight_high` ([dma.md](dma.md)); TXDMAEN and RXDMAEN set once at `init()`, which departs from 58.4.14's order (RXDMAEN, the channels, TXDMAEN, SPE): that order keeps a request from reaching a channel not yet armed, and with SPE clear the block raises none - every block here is launched with SPE clear (letters k, q, v and j run it) |
| The CRC | the resource's and the client's | the host's Request has no CRC phase (the shared Request's shape); a program frames one with the resource |
| The kernel-clock multiplexer | the HSI on every instance; PLL1's Q and PLL2's and PLL3's P on SPI1..3; the CSI, the HSE, the bus clock and PLL2's and PLL3's Q on SPI4..6 | AUDIOCLK (a pad) has no user here; per_ck is a selector shared with other blocks, read and never written, so SPI1..3 reach the CSI or the HSE through it only by the program's own hand |
| COMM: simplex and half duplex, IOSWP | the resource's | every phase of the host is full duplex; a transmit-only phase reads nothing and leaves the echoes to the next disable, which flushes them and clears OVR |
| TI mode | the resource's and the client's | the client's `Config::format`; not bench-verified |
| DRDS (the master's late sampling) | offered where the header declares it, refused elsewhere | table 645's note takes it from the H523/533 and the H562/563/573; the H543's and the H553's headers declare the bit (and the H5Ex/H5Fx's, whose SPI is refused by name), so `SpiConfig::sample_late` is offered there |
| IOLOCK | the resource's (`lock()`) | it freezes CFG2 until a reset, which the host rewrites at every change of mode |
| The interrupts | not armed by the host | the host's completion is its receive channel's; the client's `isr()` hands the flags back for a program that wants them |

The host writes CFG1 and CFG2 only when a request's mode, rate or frame
size differs from the last request's (one compare a request); a change
costs CFG1 and CFG2, in the window the count needs SPE clear for anyway.
Autonomous operation in Stop and its triggers are not on this silicon
(table 645: "No" for both classes); the SPI's security and privilege
attributes are GTZC's (chapter 5), outside this driver.

## Types and verbs

`Spi<n>` (n = 1..6 where the header declares it; refused by name on the
H503 and the H5Ex/H5Fx, whose manuals were not read): `regs()`, `irq()`,
`max_bits`, `fifo_bytes`, `dma_rx_request()`/`dma_tx_request()`,
`bus_clock()`, `reset()`, `kernel_clock()`, `per_ck()`; `enable()` (refused
while MODF stands), `disable()` (SPE cleared at once: the caution of 58.4.12
applies), `finish(spins)` (58.4.13's procedure, the receive FIFO read at the
frame's access); `configure(SpiConfig)` and `configure<SpiConfig>()`
(checked at compile time), `size()`, `lock()`, `software_select_level()`;
`start()` (CSTART), `suspend()` (CSUSP), `status()`, `clear()`,
`remaining()` (CTSIZE), `rx_frames_hint()` (four meaning four or more);
the data registers at each width; `tx_crc()`, `rx_crc()`; `interrupts()`,
`pending()`. Setup verbs, plain register accesses with no guard: two
contexts configuring one instance race.

`SpiConfig` is everything CFG1, CFG2, CRCPOLY, UDRDR and CR1's configuring
bits hold; `spi_config_valid(n, c)` is the chapter's rules (the class's
sizes, a packet within half the FIFO, a CRC no wider than the class and
longer than the frame, AFCNTR, SSOE and MASRX refused on a client, RDY
below 8 bits, SSOM without a gap of two, MSSI without SSOE).

`SpiPins` names `sck`, `miso`, `mosi`, `nss` and `rdy` (each a `PinSel`,
left default to leave it out) and `speed`, the class of the pads this end
drives. `spi_pins_valid(n, p)` checks each named pad against the build's
package and, on the H562/H563, DS14258's cell for that signal, on the
H523 DS14540's. The two sheets differ: SPI1's MOSI on PB15 at AF6
is an STM32H523 cell and not an STM32H562 one, SPI2's RDY on PB11 the
reverse, and each refusal is a negative fixture of `brio check stm32h5`.

`SpiHost<n, pins, TxEngine = NoDmaEngine, RxEngine = NoDmaEngine, kernel =
SpiKernel::hsi>`:

- `Request` - `cs`, `dc`, `cmd`, `tx`, `rx`, `reply`, `len`, `cmd_len`,
  `cs_setup_us` (microseconds from the select's fall to the first edge, on
  SysTick's counter, which must run), `clock` (`SpiClock::div2..div256` or `bypass`, `div16` by
  default), `mode`, `bits` (`SpiDataSize::bits4..bits32`), `engine`; forty
  bytes. A command phase of `cmd_len` frames with D/C low, then a data
  phase of `len` frames with D/C high, in one select window; a null `cs`
  or `dc` is not driven (the caller frames the select itself), a null `tx`
  sends all-ones, a null `rx` discards. A frame occupies one byte of a
  buffer up to 8 bits, two (low byte first) up to 16, four above; `len`
  and `cmd_len` count frames.
- `init(clock, Config)` / `init(clock, max_sck_hz)` - main context, after
  the clock task; false when the ceiling cannot be made, the RDY wait is
  past 0x7FFF'FFFF polls, or SPI1..3's per_ck is off the HSI. `Config`
  holds the program's ceiling, `frame_gap` (MIDI), `ready_wait_min_us` and
  `ready_active_low` (with a RDY pad).
- `start(r)` - the arbiter's call. True when the request ended inside it
  (polled, empty, refused, stalled); false when the engines have it.
  Polled, it runs with interrupts enabled and masks nothing.
- `dma_isr()` - the two channels' interrupt body; true on the request's
  end. In the CPHA = 0 modes it first waits, inside the interrupt, for the
  SCK pad's idle level: up to half an SCK period and 16 pad reads, 4 us at
  /256 from the HSI's 32 MHz.
- `status()` - `spi_ok`, `spi_rejected`, `spi_stalled`, `spi_dma_fault`,
  `spi_overrun` (a request on the engines whose receive FIFO overran:
  frames lost, the reset owed to the next request).
- `prime(mode, clock, bits)` (for a caller that frames the select: SCK at
  the new idle level before the select falls), `bit_order(lsb)`,
  `clock_for(hz)`, `sck_hz(c)`, `max_sck_hz()`, `ceiling_clock()`,
  `reference_hz()` (the kernel clock), `commit(hz)`, `recover()` (the
  arbiter's verb after its timeout; false when the configuration does not
  read back), `release()`, `has_dma`, `has_ready`. `prime()`,
  `bit_order()`, `recover()` and `release()` want an idle bus; nothing
  checks it.

The ceiling: a request naming a code faster than the host's ceiling runs
at the ceiling, with no error (`sck_hz(c)` says what it gets). The ceiling
is the lower of the program's `max_sck_hz` and the SCK pad's own from
DS14258 table 115: 3 MHz on PB13, 120 MHz elsewhere (the 1.71 V row, as the
driver does not know VDD).

The refusals before anything moves (`spi_rejected`, neither the select nor
the D/C moved): a request while this host's own request is on the engines
(the one busy check); a request naming the engines on a host with none;
frames past 16 bits on SPI4..6; frames under 8 bits on a host with RDY; a
polled request whose bound passes 32 bits (some 45 000 frames of 32 bits
at /256 with a gap of 15); for the engines, a frame whose access is wider
than their element, a buffer not aligned to the frame's access width, or
a block past BNDT's 65535 bytes (32768 frames of 9..16 bits, 16384 of
17..32); a `cs_setup_us` the wait cannot time (`test_stm32h5_wait` letter b).
Letter b of `test_stm32h5_spi` runs each of the others but the RDY one,
which is compiled. An owed reset may have been paid before any of them but
the first. Every refusal is in `start()`'s returned value (util/spi_bus.hpp's
`SpiStart`, its `status`), and all but the first in `status()` too: the busy
check's is in the returned value alone, because `status()` is then the word the transfer in flight's interrupt writes,
and a refusal stored there could be overwritten before the caller read it
([design/spi-bus.md](../design/spi-bus.md), "One busy check, before anything
moves").

`SpiClient<n, pins, kernel = SpiKernel::hsi>`: `Config` (mode, bits, bit
order, the select's arrangement, its polarity `nss_active_high` and its
pull `nss_pull`, communication, format, the CRC, the underrun and its
pattern, RDY's polarity, `drive_output`); `init(clock, Config)` and
`init<Config>(clock)`; `arm(frames)` (a window: SPE cleared, TSIZE, SPE
set, the flags cleared; with the select inactive; false for 0xFFFF frames
with the CRC on); `write()`, `writable()`, `poll()`, `read()`,
`standing()`; `selected()` (the pad at the configured polarity),
`select()` (the software select); `status()`, `clear()`, `overrun()`,
`underrun()`, `crc_error()`, `ended()`; the runs `exchange()`, `receive()`,
`answer()` (each arms its own count, fills the FIFO with the select
inactive, ends `complete` on EOT, `closed` when the select goes inactive,
`stalled` when its spin budget runs out, `refused` when the window could
not be armed); `isr()`, `drive_output()`, `release()`; `frames_ahead`
(two).

## The engine against the chapter

The figures are core cycles at the boards' 250 MHz, for 8-bit frames,
from the suite's release image.

**A polled phase**, its stores counted in the release listing of the
suite (mode, rate and frame size as the last request's): CR1 with SPE clear, CR2 with the count, CR1
with SPE, IFCR, the first frames into TXDR, then on the first phase the
select's store to the GPIO's BRR, then CR1 with CSTART - five stores to
the block, one to the GPIO and the prefill. The loop of a phase that reads
and writes is thirteen instructions a frame with three accesses to the
block (SR, RXDR, TXDR), every address one offset from one base register,
the counts in registers, no call; a phase that only reads is twelve, and a
turn that finds nothing nine (the release listing of the suite's
`SpiHost<1, ...>::polled_transaction`). A change of mode, rate or frame
size adds CR1, CFG1 and CFG2, in the same SPE-clear window.

**The engines.** `start()` takes 314 cycles for a 256-frame request
(the receive channel's one-shot start, eight stores and a load; the
transmit channel's, four stores; the block's five), the receive channel's
vector 162 to 163 cycles of body (the suite's own dispatch included, its first
stamp after the prologue) and some 33 more of the exception's entry and
exit (letter k: 18 and 15 on an empty handler, the pend's store and
barriers included), one interrupt a request.

**The vendor's library**, read before this engine was written:
`HAL_SPI_TransmitReceive` writes TSIZE, sets SPE and CSTART per transfer
as here, then loops on TXP with a limit on the frames in flight (the FIFO's
depth over the frame's) and on RXP, falling back to RXWNE and RXPLVL for
the last frames, calling `HAL_GetTick()` on every turn that finds nothing,
and ends with `SPI_CloseTransfer` (EOTC, TXTFC, SPE cleared, the interrupt
enables and both DMA enables cleared, the error flags read and cleared).
Its 8-bit turn that moves one frame each way is about forty instructions
with five accesses to the block (three reads of SR, RXDR, TXDR) and its
counts kept in the handle in memory (the 1.7.0 source built at -Os for the
Cortex-M33, counted in the listing; not run here). On the DMA,
`HAL_SPI_TransmitReceive_DMA` clears and sets the DMA enables in CFG1
around the channels' starts, and ends a transfer in two interrupts: the
receive channel's completion arms EOTIE, and the SPI's EOT interrupt
closes the transfer. Here the enables are set once, the loop reads SR once
a turn and decrements a poll count only on a turn that finds nothing, and
a request on the engines ends in one interrupt.

**Where the request ends.** On both engines, the select rises after the
last SCK edge: EOT is the end in the CPHA = 1 modes, and in the CPHA = 0
modes the polled tail and the vector wait for the SCK pad to read its idle
level, half an SCK period at most - the polled tail spending what is left
of the request's bound, the vector in reads of the pad bounded by that
half period and 16 cycles (letter c reads the pad after every request in
the four modes). At a request's end the block is left enabled, and it is
disabled at the next one's start, the previous select already high, so
ES0565 2.18.2's truncation cannot reach a selected device there (letter x:
the last pulse after the host's own end measures a whole half period).
Between a command phase and its data phase the host does disable the
block with the select low: in the CPHA = 0 modes after the pad reads idle,
the last pulse whole; in the CPHA = 1 modes right after EOT, which there
follows the last sampling edge. RM0481 58.4.13 warns that MOSI may then
change at once; the last bit's hold after its sampling edge is the time
from the read of SR that sees EOT to CR1's store, about fifteen
instructions in the release listing, the D/C's store to the GPIO among
them (it moves some ten instructions after EOT). Letter x finds every SCK
pulse of a command-and-data request whole in the four modes, polled and
on the engines, and letter v every frame of such requests intact at the
far end, the command's last bit included.

**Which engine costs the core less** (design/spi-bus.md's E and F, 8-bit
frames, from letter k): E, the engines' fixed cost to the core, is
`start()`, the vector's body and the exception's entry and exit: 314 + 163
+ 18 + 15 = 510 cycles at most. F, a polled request's fixed part including
its one frame, is at most 386 cycles at the bypass, 488 at /2, 692 at /4,
1916 at /16 and 26 287 at /256 (the start's five-period latency in it), and
each frame after the first costs the wire's frame, 62.5 cycles at the
bypass and 125 at /2. The engines cost the core less from the smallest N
with F + (N - 1) x frame >= E: at the bypass 386 + 2 x 62.5 = 511 against
510, three frames - a tie within the figures' cycles, so three or four; at
/2 488 + 125 = 613, two frames; at /4 and slower every request. F moves by some
twenty cycles with whether the caller inlines the end of `start()` (the
suite's call does not). Through the arbiter a request on the engines pays
one dispatch more.

## The kernel clock

`SpiKernel::hsi` (the default) runs every instance from the HSI after its
divider - 32 MHz, unless the clock task itself runs the HSI divided to
another rate - which the clock task keeps running at every rate: SPI1..3
through per_ck at its reset selection (CKPERSEL 00, read at `init()`),
SPI4..6 by their own code. `csi`, `hse` and `pclk` are SPI4..6's: the
first two only under a clock task that runs that root, the bus clock only
at a rate within table 21's ceiling at the task's scale (50 MHz at VOS3;
125 MHz at VOS0, so not at the boards' 250 MHz); the bus clock is SPI4's
and SPI6's PCLK2 and SPI5's PCLK3. The PLL outputs - `pll1_q`, `pll2_p`
and `pll3_p` on SPI1..3, `pll2_q` and `pll3_q` on SPI4..6 (11.8.42; no
PLL3 on the H543/H553) - run only where the program's `Clock` type names
their rate (`PllOutputs`, [clock.md](clock.md)), and the host's rates
divide that rate exactly: SPI1 on PLL2's P at 80 MHz makes 5 MHz at `/16`.
A PLL output above table 21's ceiling at the scale, 125 MHz at VOS0 and 50
at VOS3 (a system clock of 100 MHz or less), does not compile though the
PLL itself could make it (up to 250 and 100 MHz). A clock
task that runs the HSI undivided, 64 MHz, at VOS3 puts the default above
that scale's 50 MHz: it does not compile, and a PLL output at 50 MHz or
less is SPI1..3's other way. Each rule is a compile error, for the host
and the client alike (`neg/spi_kernel_csi_on_spi1.cpp`,
`spi_kernel_above_ceiling.cpp`, `spi_kernel_hse_not_running.cpp`,
`spi_client_kernel_above_ceiling.cpp`, `spi_kernel_pll_not_run.cpp`,
`spi_kernel_pll_above_ceiling.cpp`, `spi_kernel_pll_wrong_class.cpp`);
per_ck off the HSI is the run-time refusal of both `init()`s on the HSI
kernel (letter m). Measured: SPI1 on PLL1's Q, PLL2's P and PLL3's P and
SPI6 on PLL2's Q and PLL3's Q make 1024 frames in 1024 x 128 kernel
periods to within 14 core cycles (`test_stm32h5_pll` letter d, [clock.md](clock.md));
letter w of this suite runs SPI1 on PLL2's P and SPI6 on PLL3's Q against
the peer ("Bench findings").

**Under a dynamic clock.** A host a `DynamicClock` drives is one of its
listed users, or its `init()` does not compile
(`neg/spi_host_not_listed_by_the_dynamic_clock.cpp`). What moves at a
switch depends on the kernel:

- on the HSI, the CSI, the HSE or a kernel PLL nothing moves: the pack
  holds the HSI's divider and PLL2 and PLL3 still ([clock.md](clock.md),
  "The switch is a sequence of its own"), so SCK keeps its
  rate through every switch; `prepare()` answers busy only while a
  request is on the engines, and `commit()` records the core rate (the
  polled loops' bounds, the RDY wait's polls) and writes no register - the
  select's setup wait reads the clock's own record when it runs;
- on the bus clock, the kernel is the core's rate: the ceiling at
  `init()` is checked at the scale of every rate of the pack, so a pack
  with a rate above 50 MHz at VOS3 or above 125 MHz at VOS0 does not
  compile (`neg/spi_bus_clock_above_the_ceiling_at_a_rate.cpp`) - a
  pack running at 250 MHz keeps its SPIs off the bus clock. Within that,
  a rate at which even `/256` would exceed the host's own ceiling is
  answered `cannot` by `prepare()` (the round refused, nothing moved),
  and at the commit the host's ceiling code is solved again for the new
  kernel, `/256` when none honours it.

A host that does not hold its instance (never brought up, released, or
the instance a client's) answers ready and is left alone. Nothing slows
SCK to the core: at a slow rate of the pack a host on a fast kernel clock
keeps its SCK while the bus and the DMA that feed it slow down. The
polled loop keeps no more frames in flight than the receive FIFO holds,
so it only runs slower; a request on the engines may fall behind, and it
then answers `spi_overrun` - the receive FIFO overran because the bus,
not the wire, fell behind. Choose the division for the slowest rate the
request may run at.

## The pads

The slew class of the pads an end drives - SCK and MOSI for a host, MISO
and RDY for a client - is `SpiPins::speed`, medium by default: on the
bench pair's flying wires (some 20 cm, no ground between the signals)
every exchange of letter q is exact at medium up to /4 (8 MHz). A host's
RDY pad is pulled toward not ready, so a pad nobody drives never lets it
run (letter l). A client's NSS pad is pulled toward its inactive level by
`init()`, over any pull the program set before (letter m; PUPDR holds in
the alternate function, 13.3.10). The master's SCK ceiling of table 115 is
the host's (above); the slave transmitter's, 6 MHz on PB14 as MISO, is set
by the far host's rate and not checked here.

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

A host whose pins name the RDY pad stops when the client says not ready;
the client's pins name the same pad on its side. On SPI1 with PA8:

```cpp
constexpr brio::SpiPins host_pins{
    .sck = {'A', 5, brio::PinFunction::af5}, .miso = {'A', 6, brio::PinFunction::af5},
    .mosi = {'A', 7, brio::PinFunction::af5}, .rdy = {'A', 8, brio::PinFunction::af5}};
using Host = brio::SpiHost<1, host_pins>;
if (!Host::init(clock, Host::Config{.ready_wait_min_us = 10'000})) { ... }
```

A polled request then waits at least `ready_wait_min_us` beyond its wire
time for a client that is not ready before it ends `spi_stalled`. The
bound is a count of polls, one read of SR each, measured at 17.0 to 17.1
cycles a poll (letter l), so a client that never says ready holds the request, and
the arbiter's dispatch, some seventeen times longer - 170 ms for these
10 ms - plus any interrupt that lands in it. On the engines the host has
no bound of its own: the wait is the arbiter's timeout, required there.
The client arms each window with its count (`arm()`, or a run that arms
itself), which is what lifts RDY's pessimistic logic at the window's end.

### A client's window

```cpp
using Client = brio::SpiClient<1, client_pins>;   // NSS on PA4 (AF5), pulled up by init()
if (!Client::init(clock, {.mode = brio::SpiMode::mode0})) { ... }
// with the select inactive:
const auto run = Client::exchange(std::span<const uint8_t>(answers, n),
                                  std::span<uint8_t>(received, n), budget);
// run.count frames received; run.end complete, closed, stalled or refused
```

An excerpt: `answers` and `received` are the program's, `n` the frames the
host will clock, `budget` the spins the run may spend - one spin per poll
that found nothing, waiting for the select included, each at least a core
cycle, so a budget of the core cycles of the longest wait the program
allows never ends sooner than that. The run arms its count, fills the
FIFO with the first answers, writes one on each TXP and reads one on each
RXP until EOT. Called with the select already active, the run arms the
window under a host that may already be clocking: the first frames are
then unpredictable (58.5.2), which is why the window is armed with the
select inactive.

## Bench findings

The figures down to "The select's setup on the STM32H523CE" were measured
with `test_stm32h5_spi` between two STM32H562 boards, each
in turn the host with the other running `spi_peer`; the last section is the
pair the two-board letters run on, an STM32H523CE and an STM32G0B1CB. The suite's keys: `z` the letters one
board judges alone, `y` the letters that need the peer; `z` ten times and
`y` ten times on each board as host, every run green, and with letter w
and its clock type (two PLL outputs beside the board's 250 MHz) `w` twenty
times, `z` and `y` once more on each board as host, green. Figures are the
STM32H562RGT6 host's unless both are named. The suite as it stands - `z`
80 verdicts on the STM32H562RGT6 and 82 on the STM32H562VGT6 (SPI4, which
only the LQFP100 bonds), `y` 35 - ran ten times more on each board as
host, all green; the figures of letter b's leads, of c's SPI2 and SPI4, of
l's channel left enabled, of o and of t's early fall below are those
runs', on both STM32H562 boards.

- **The two classes** (a): all six instances read 58.11's reset values; SPI1
  keeps every bit written to CFG1's sizes, CRCPOLY and UDRDR, SPI6 drops
  DSIZE[4], CRCSIZE[4] and the top halves of the other two; both take the
  whole TSIZE and FTHLV.
- **The refusals** (b): every refusal of "Types and verbs" but RDY's
  returns `spi_rejected` with the select high; after the refused block of
  65536 bytes the next request on the engines runs; the polled bound past
  32 bits is refused in 597 cycles. A request started over a lead on
  SPI6's engines is answered `spi_rejected` inside `start()` or runs once
  the lead has ended - never `spi_ok` with nothing received - over 256
  leads a run, the lead's end landing beside a refused call in 52 to 75
  of them, and every lead whose status could be read ended `spi_ok`.
- **The FIFO's depth** (d): TXP stays set for 16 one-byte frames on SPI1,
  8 on SPI6; with a packet of four, three fewer. A run of 3 with 6 frames
  written receives 3; the re-enable clears EOT, TXC and the FIFO, TXTF
  stays until TXTFC.
- **The host alone** (c): 200 polled runs on SPI1 (4, 8, 12, 16 and 32
  bits) and 160 on SPI6 (4, 8, 12 and 16), four modes, five rates down to
  the bypass, every frame reading MISO's pull, the SCK pad idle when
  `start()` returns; `prime()` puts SCK at the idle level of each mode
  before the caller's select falls, and a request with a null `cs` runs
  exact. The same 200 runs on SPI2 (PB13 to PB15, SCK clamped to 2 MHz
  by DS14258 table 115's 3 MHz on PB13), UCPD1's dead-battery
  pull-downs on PB13 and PB14 released, and 160 on SPI4 (port E, the
  STM32H562VGT6 alone), every frame MISO's pull. SPI5 has no SCK pad
  (PF7, PH6) bonded on either package.
- **MASRX** (e): suspended with the FIFO full and no OVR; without it, OVR.
- **A starved receive channel on the engines** (o): 1024 bytes at the
  bypass rate, the receive channel suspended for 100 us right behind
  `start()` (400 frames of 8 bits against a FIFO of 16 or 8 bytes), on
  SPI1 at 8, 16 and 32 bits and SPI6 at 8 and 16. With neither MASRX nor
  a read of OVR, every case ENDED `spi_ok` within its bound (66 151 to
  71 545 cycles for a bound of some 91 000), OVR set and frames missing
  bytes of the zeroed buffer not the pull's: the receive block completes
  after the frames the overrun discarded, so a count run out is not the
  wire, and a lost frame was reported as success. With MASRX set on the
  same requests the master suspended (SR's SUSP set, OVR clear) and never
  resumed when the channel read the FIFO again: every case did not end
  in 10 ms, and the request after it, behind `recover()`, ran exact. So
  the host leaves MASRX clear and reads OVR at the completion,
  answering `spi_overrun`: every starved request - SPI1 at 4 bits at /2
  and at 8, 16 and 32 bits, SPI6 at 4 bits at /2 and at 8 and 16 - ends
  `spi_overrun` in 66 294 to 71 854 cycles for a bound of some 91 000,
  OVR set, no request ends `spi_ok` over a byte that is not MISO's pull,
  and the request after it runs exact.
- **The CRC** (f): TXCRC and RXCRC equal to the software computation at 8,
  16 and 32 bits on SPI1 (the 32 with CRC33_17) and at 8 and 16 on SPI6
  (the 16 with CRC33_17); TSIZE 0xFFFF refused with the CRC on.
- **AFCNTR** (g) holds SCK at the polarity against the opposite pull; without
  it the pad reads its pull.
- **MODF** (h) is raised as soon as the master is configured with its
  select input active, before SPE; MODFC and the input inactive let it
  enable again.
- **The hardware select** (i, t): inactive through its configuration and
  until CSTART, active from four to five SCK periods after CSTART to EOT;
  SSOM's three pulses among four frames; the first edge (MSSI + 1) periods
  after the fall, measured on the board's own pads (MSSI 6 adds 1489 to
  1512 cycles against 6 x 250 = 1500) and by the peer (231 to 265, 1239 to
  1257 and 2481 to 2509 of the peer's cycles for MSSI 0, 4 and 9 at 250
  cycles a period, its poll 19 cycles); MIDI 3 and 7 add 738 to 756 and
  1728 to 1764 cycles to the gap between frames (750 and 1750 nominal).
  With the STM32H562RGT6 hosting, the watcher on the STM32H562VGT6 also saw
  the select fall once more before the run's fall; with the roles swapped
  it saw none in sixty runs, and the core's own reads of PA15 at the
  configuration see none either. With the request's steps spread apart
  (the pads handed to the block, 12 us, the configuration, 24 us, the
  enable, 12 us, then CSTART), that fall came 61 us before the run's fall
  in all sixty runs, with the peer's end of the line floating or pulled
  up alike: earlier than the window the pads' hand-over gives it (48 to
  58 us), the first of the three steps, so no step the letter spreads
  apart places it. Where it comes from is not established.
- **The cost** (k): the polled loop keeps the clock running at every code
  from /256 to the bypass, reading or writing: per extra frame 62.68 to
  62.93 cycles at the bypass, 125.00 to 125.43 at /2, 249.56 to 250.43 at
  /4 against the nominal wire's 62.5, 125 and 250 (the STM32H562RGT6's
  HSI runs 0.26 to 0.34 % fast, its /256 frame 15 946 to 15 958 cycles for
  16 000; the STM32H562VGT6's is within 0.1 % of nominal). Against each
  board's own wire the excess is 0.1 to 0.7 cycle a frame, under 1 %, and
  as large at /4, where the loop has 250 cycles for a frame, as at the
  bypass: not the loop falling behind the wire. F as above; the engines'
  request of 256 frames at /4 takes 64 490 to 64 529 cycles on the
  STM32H562RGT6 and 64 651 to 64 690 on the STM32H562VGT6 against the
  wire's 64 000 at a nominal HSI: `start()` and the vector, some 480
  cycles, CSTART's latency of five SCK periods, 156 at /4, the exception's
  entry, and the HSI's rate, which DS14258 table 45 bounds at 1.6 % (the
  factory calibration's 0.47 %, the drift over TJ -20..105 C of 1 % and
  over VDD of 0.12 %) - the tolerance every bound of the suite takes.
- **Failures** (l): a GPDMA source in the core's private bus ends the
  request `spi_dma_fault`, the next one exact. The kernel clock disabled
  stalls a polled request: `spi_stalled` after 307 499 to 307 558 cycles,
  the bound 18 000 polls of at least a cycle (18 frames of 1000 cycles at
  /16), so 17.1 cycles a poll; the next request after the clock's return
  is exact. A request on the engines that never ends holds the host busy (the
  next `start()` refused, the select low) until `recover()`, after which
  the next request on the same host runs exact with no `init()`. A receive
  channel left enabled behind the host makes the next request end
  `spi_rejected` inside `start()`, the select never lowered and no vector
  entered, or `spi_dma_fault` inside `start()` after a command phase, the
  select raised; both channels are put away and the request after each
  runs exact on the engines. A RDY
  host on SPI3 whose pad sits at its pull ends `spi_stalled` after
  4 562 744 to 4 563 000 cycles for a bound of 268 000 polls (17.0 cycles a
  poll), at either ready level; pulled to the ready level, the next request
  runs.
- **The client's select** (m): `init()` pulls the select to its inactive
  level over a contrary pull, both polarities; `selected()` and the runs
  read it at the configured polarity (a waiting run ends `closed` when the
  select goes inactive); `select()` writes SSI equal to SSIOP when
  selecting; `arm(0xFFFF)` with the CRC on is refused; with per_ck moved to
  the CSI both `init()`s answer false.
- **Integrity** (q): SPI1 and SPI6 hosts against SPI1 and SPI6 clients, four
  modes, 8 and 16 bits, polled and on the engines, 64 frames at /8: every
  frame both ways; 256 frames at /32, /16 and /8 (judged) and /4 (printed),
  exact.
- **RDY** (r): the client stopping 2 ms after frame 24 of 64 at /16: the
  host's request lasts 2234 to 2236 us (polled and on the engines), every
  frame intact, no overrun or underrun at the client, which had 14 frames
  received and unread when its pause ended; the control without RDY
  overruns the client (24 frames wrong).
- **The underrun** (u): UDRCFG 0 sends the four answers, one 0x00, then
  UDRDR; UDRCFG 1 sends the host's frames one frame behind, from the frame
  after the last answer.
- **ES0565 2.18.2** (x): SPE cleared as soon as EOT reads set cuts the last
  SCK pulse to 32 cycles where the half period is 1000 (mode 0, /256); the
  host's own end leaves it at 984 to 1004, the half period as the peer's
  polls of 19 cycles measure it. A request of two command frames and two
  data frames at /256 keeps every pulse within a poll of the half period
  (the shortest 984 cycles) in the four modes, polled and on the engines.
- **The Request's other paths** (v): a command phase of 4 frames and 60 of
  data in one select window, every frame both ways and D/C low through the
  command and high through the data as the peer reads it, polled in the
  four modes, polled on a host with engines, and with the data on the
  engines in the four modes; the engines with no `tx` (the smallest use's
  shape: one command frame, 64 read) and with no `rx`; a command alone on
  the engines; `Config::frame_gap` = 7 adding 1746 to 1764 cycles between
  the host's frames (7 periods of 250).
- **Under contention** (j, the worst DMA load the chip offers): ten
  exchanges of 256 frames at /8 on the engines with twelve copy engines
  running back to back on the other channels: every frame both ways,
  `spi_ok`, one interrupt a request, the copies exact.
- **The hosts on PLL outputs** (w, twenty times with each board as the host):
  SPI1 on PLL2's P (80 MHz) and SPI6 on PLL3's Q (40 MHz) against the
  peer's SPI1 and SPI6, four modes, 8 and 16 bits, polled and on the
  engines at 2.5 MHz (80 MHz / 32, 40 MHz / 16): 32 exchanges of 32 exact
  at both ends every run; 5 MHz, 256 frames, printed: exact every run.
  SCK at kernel / 256 timed by the peer's pad watcher, the mean of 960
  half periods inside the frames in the peer's own cycles: 399.98 to
  400.09 against 400.00 for SPI1 (17 to 235 ppm), 799.96 to 800.02 against
  800.00 for SPI6 (7 to 47 ppm), inside the derived bounds of 3766 and
  1933 ppm (the two crystals' 100 ppm, and one turn of the peer's 22-cycle
  loop over a frame's fifteen half periods).

### The select's setup on the STM32H523CE

`test_stm32h5_wait`, SPI1 on free pads, twenty runs, no failure. Under a
crystal's fall staged inside a setup of 250 us, from 250 MHz and from the
bare crystal's 8 MHz, both to the HSI's 32 MHz, the select stood low 10 to
13 periods of the 32.768 kHz LSE before SCK's first rise (250 us are at
least 7 whole ones), and after the fall the wait ran again in full: 8206 to
8234 core cycles, where 250 us at 32 MHz are 8000 (a). With SysTick stopped
`start()` answered `spi_rejected` inside the call, the select never fell,
SCK never rose and the receive buffer kept its bytes; the same request with
SysTick running ended `spi_ok` on one fall and eight rises (b).

### The STM32H523CE against an STM32G0B1CB

The STM32H523CE board's partner is an STM32G0B1CB (peer kind 0x03, the
pair header `stm32h5_pair.hpp`'s), running the stm32g0 `spi_peer` on its SPI1
(PB3 SCK, PB4 MISO, PB5 MOSI, PA15 NSS at AF0, PA8 the D/C line), 11 cm
of wire: `y` green twenty runs of twenty with the H523 the host. The
STM32G0's SPI has no RDY output and no underrun
register (RM0444 ch. 35), so letters `r` and `u` are compiled out
against it, each printing its reason, and the part has no SPI6, so those
legs of `q` are out too. The ceiling on this wiring is 10 MHz, the
lower of what the G0's data sheet promises its client and what the pads
that drive the wire are rated to, at the load two pads (CIO 5 pF
each) and 11 cm of breadboard wire fit, taken as some 25 pF and not
measured: the client is specified to 32 MHz in full duplex (DS13560
table 76, at OSPEEDR 11), 28.5 MHz with its 14 ns tv(SO) and this host's
3.5 ns tsu(MI) (1 / (2 x 17.5 ns)), but its MISO answers at `medium`,
which that table does not characterize, and DS13560 table 58 rates that
class 10 MHz at 50 pF; this host's SCK and MOSI at `medium` reach 50 MHz
at 30 pF (DS14540 table 61). The letters judge rates up to 4 MHz, under
that ceiling, and print `/4`, 8 MHz, which runs.

What this partner measures that the STM32H562 peer could not: the host's
timing seen by a CAPTURE TIMER on another clock. The G0 peer stamps the
select and SCK with TIM2's capture channels, each copied by a DMA
channel, one count of its 64 MHz core (15.6 ns) where the H562 peer's
loop polls every 22 cycles of 250 MHz (88 ns), and scales its counts by
its core's rate read against its 32.768 kHz crystal. In its cycles:
MSSI 0, 4 and 9 put 63 to 64, 318 to 319 and 636 to 638 before the
first edge (4 and 9 periods of 64 over the first), MIDI 0, 3 and 7 a gap
of 31 to 32, 222 to 224 and 477 to 479, SSOM three rises among four
frames; the last SCK
pulse after the host's end is a whole half period (252 of 252);
`frame_gap` 7 adds its seven periods (478 against 32); the command phase
of `v` keeps D/C low through four frames and high through sixty, the
four modes, polled and on the engines; and SPI1 on PLL2's P runs its SCK
within 0 to 234 ppm of the nominal over thirty runs, against a bound of
1038: the two crystals, 50 ppm each; the G0's conversion of its counts,
read against its crystal over the watch's own span, a fixed 0.47 us
([the STM32G0 clock page](../stm32g0/clock.md), "Its error, measured")
over at least the 64 frames' 512 SCK periods, 1638.4 us, so 287 ppm; and
one count over a frame's fifteen half periods of 102.4 counts, 651 ppm.


## Not covered yet

Driver gaps:

- **The I2S** of SPI1..3: no brio family has an I2S task whose surface could
  be copied; born with its first user (an audio codec).
- **AUDIOCLK and per_ck on another root** as kernel clocks: AUDIOCLK is a
  pad no board here drives, and per_ck is a shared selector; born with a
  user of each.
- **The host's hardware select (SSOE, SSOM, MSSI)** and its CRC phase: the
  shared Request has neither; the resource offers both.
- **The host's simplex and half-duplex phases**: every host phase is full
  duplex; born with a device on a bidirectional data line.
- **The client on the GPDMA**: the runs are polled; born with a client whose
  windows outrun its loop.
- **A bound of its own for a RDY host on the engines**: the host has no
  timer; the arbiter's timeout is the bound, and the page requires it.
- **ES0565 2.18.1 staged**: the failure needs a client whose APB clock is
  under half the SCK, and the clock task keeps every bus at the core's rate;
  staging it needs a second clock configuration on the peer.
- **The H503 and the H5Ex/H5Fx** are refused by name (manuals not read); the
  pads of packages other than the LQFP48, LQFP64 and LQFP100 are checked
  for bonding by the port alone.

Implemented, not bench-verified:

- The select's setup refused after the select fell: no letter stages it, and
  on this family nothing reaches it (brio/stm32h5/spi.hpp's opening comment).
- The STM32H523's 16-bit class: one instance, SPI4, whose pads on the
  LQFP48 are PA0 (the board's key), PB7 and PA8 (the pair's wires): the
  suite reads SPI4's registers and compiles every SPI6 leg out, so no
  transfer of that class is planned on that board.
- **Letters `r` (RDY) and `u` (the client's underrun) on the STM32H523**:
  they need a partner of this family, and the board's partner is an
  STM32G0, whose SPI has neither; their figures above are two STM32H562
  boards'. A second STM32H5 running `spi_peer` would measure them. The H523's `spi_peer` itself is
  measured from the STM32G0B1CB's side ([the STM32G0 SPI
  page](../stm32g0/spi.md), "On the STM32G0B1CB").
- SPI2 and SPI4 beyond letter c's polled runs on the host's own pads (no
  pad of theirs is wired to the peer), SPI5 (compiled on every header, no
  SCK bonded on the two bench packages), and SPI3 beyond letter l's polled
  8-bit requests; 24-bit frames on the wires; frames of 17..32 bits
  through the engines.
- TI mode, IOLOCK, IOSWP, a client's run under the software select; DRDS on
  the H543/H553 (no such board); what a client's RDY does with frames of 16
  bits or more.
- `frames_ahead` (two): every peer window here fills the FIFO before the
  select falls; a client answering frame by frame after RXP would measure it.
- An enabled idle host's current in Stop (the host leaves SPE set between
  requests): a meter. Its first request after the wake is measured on
  PLL3's P with no new `init()` (`test_stm32h5_pll` letter g).
- A host on the bus clock under a dynamic clock: compiled, in no suite (the
  pack the suite runs, up to 250 MHz, refuses one). A host on the HSI and
  one on PLL2's Q are carried through four rates by `test_stm32h5_clock`
  letter c. No transfer is in flight at a round in any letter, and
  `fail_over()` wants the crystal stopped.
