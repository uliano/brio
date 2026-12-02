# SPI (STM32H5)

This document is for a programmer who needs a device on an SPI bus - a
display, a flash chip, a converter, several of them sharing the wires
through the bus arbiter ([design/spi-bus.md](../design/spi-bus.md) is the
model) - or this chip answering on such a bus as a client. The STM32H5's
SPI is a generation of its own: the run is counted by the hardware, the
FIFOs are 16 or 8 bytes deep, a client can tell its host to wait (the RDY
pad), and a host can be told to idle between frames. `brio/stm32h5/spi.hpp`
holds it in three layers: `Spi<n>`, the instance, one verb per register
fact; `SpiHost<n, pins, TxEngine, RxEngine, kernel>`, the host engine
`util/spi_bus.hpp` drives, whose Request carries every family's fields by
name; and `SpiClient<n, pins, kernel>`, the client. The I2S personality of
SPI1..3 is not driven here ("Not covered yet").

The smallest use, a device behind the arbiter, the chip select a GPIO the
host drives around each transaction (an excerpt: `P` is the platform,
`clock` the board's clock tag after its `init()`, `Device` the device's
active object, `cmd` and `rx` its buffers):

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
r.rx      = brio::lend<brio::Lease::reply>(rx);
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
loop inside `start()` and the 64 data frames ride the two GPDMA channels,
the completion posted to the arbiter from the receive channel's vector (one
interrupt a request). A request naming `SpiEngine::polled` (the default)
runs whole inside `start()` and needs no channel and no vector.

What decides correctness even there:

- **The kernel clock.** The rate a request names divides the instance's
  kernel clock, not the core's: the HSI at 32 MHz by default, so `/8` is 4
  MHz and `SpiClock::bypass` 32 MHz. SPI1..3 reach the HSI through `per_ck`,
  which `init()` finds at its reset selection or refuses (false); SPI4..6
  may name the CSI, the HSE or their bus clock instead, each checked at
  compile time against the clock task and DS14258 table 21's 125 MHz
  ("The kernel clock").
- **The pads**, named with the AF DS14258's tables give the signal there:
  on the STM32H562 and H563 the driver checks each against those tables and
  a wrong one does not compile; on other parts the number is the program's
  word. Their slew class is the connection's: `SpiPins::speed`, medium by
  default, the class for flying wires ("The pads").
- **The select**, a GPIO the program configures as an output parked high
  before the first request; the block's hardware select is not used by the
  host, for a reason in "What the silicon does".
- **A bus timeout** on `SpiBus` where a channel that never completes must
  not leave the bus busy for ever (the default is none).
- **The buffers are lent** until `SpiDone` arrives ([design/kernel.md](../design/kernel.md),
  the loans).

## Documents of record

| Document | What is used |
|---|---|
| RM0481 Rev 6, ch. 58 (SPI/I2S) | 58.3 table 645 (the two classes); 58.4.7 (the select); 58.4.8 (RDY); 58.4.9 (formats, the right-aligned data); 58.4.10..58.4.14 (configuration, enable, the procedures, the disable, the DMA); 58.5.1 (TI); 58.5.2 (the error flags, figure 827's underrun); 58.5.3 (the CRC); 58.11 (the registers) |
| RM0481 Rev 6, ch. 11 and 16 | 11.8.42 (RCC_CCIPR3, SPIxSEL), 11.8.44 (RCC_CCIPR5, CKPERSEL, which the header spells CKERPSEL); the GPDMA and table 142's requests ([dma.md](dma.md)) |
| DS14258 Rev 6 | tables 15 and 16 (the alternate functions, extracted cell by cell into `brio/stm32h5/device_tables.hpp`); table 21 (the kernel clock's ceiling by voltage scale); table 115 (the SCK ceilings: a master 135 MHz, 3 MHz on PB13; a slave transmitter 43 MHz, 6 MHz on PB14) |
| ES0565 Rev 9 | 2.18.1 (a client's RDY above twice its APB clock), 2.18.2 (outputs truncated by a disable right after EOT), 2.18.3 and 2.18.4 (TIFRE in the I2S/PCM slave modes) |
| ST's HAL v1.7.0, `stm32h5xx_hal_spi.c` | read as the oracle of shape and cost, never copied (below, "The engine against the chapter") |

## What the silicon does

- **Two classes** (table 645). SPI1, SPI2 and SPI3 take frames and CRCs of
  4 to 32 bits and have FIFOs of 16 bytes each way; SPI4, SPI5 and SPI6
  take 4 to 16 bits over 8-byte FIFOs. A frame occupies one byte of a FIFO
  up to 8 bits, two up to 16, three up to 24, four above. Both classes are
  "full-featured" on this family: the notes of 58.11 on "limited" instances
  (DSIZE[2:0] fixed, FTHLV[3:2] and TSIZE[15:10] reserved, no CTSIZE)
  describe no H5 instance, and letter a reads the whole TSIZE and FTHLV on
  both classes, DSIZE[4], CRCSIZE[4] and the top halves of CRCPOLY and
  UDRDR reading 0 on SPI6. The header declares SPI1..3 on every part, SPI4
  from the H523/H533 on, SPI5 and SPI6 on the H562/H563/H573 and the
  H5Ex/H5Fx.
- **The run is counted.** TSIZE (CR2) holds the frames of the next transfer;
  a master clocks exactly that many, raises TXTF when the last is written
  and EOT when the last is received, and discards writes past the run
  (letter d). EOT comes when the last bit is sampled, half an SCK period
  before the frame's last edge in the CPHA = 0 modes (ES0565 2.18.2). TSIZE
  0 is an endless run that stops only by a suspension.
- **Configuration only with SPE clear.** CFG1, CFG2, CRCPOLY, UDRDR and
  IOLOCK are protected while SPE is set and the silicon ignores writes to
  them there (letter a); TSIZE is to be written with SPE clear (58.11.2;
  a write under SPE is taken, letter a, so the resource refuses it).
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
  input active, SPE still clear). With SSOE a master drives NSS itself:
  inactive until CSTART, active from about five periods after it to EOT
  (letter i); SSOM with MIDI of two or more pulses it inactive between
  frames for MIDI - 1 periods; MSSI adds that many periods between NSS's
  fall and the first edge (letters i and t: the first edge comes MSSI + 1
  periods after the fall). Tied to CSTART and EOT, the hardware select
  rises between a command phase and its data phase, which have a count
  each - the reason the host keeps a GPIO select.
- **MIDI**, the master's idle SCK periods between frames (0..15), is the
  hardware's own way of giving a client time between frames (letter t:
  each period adds one SCK period to the gap, measured across the wire).
- **RDY** (58.4.8). A client with RDIOM drives the RDY pad not ready when
  its transmit FIFO runs empty or its receive FIFO fills - pessimistically,
  a frame or two early - and a host with RDIOM stops its clock while the
  pad says so, mid-frame if need be, and resumes when it says ready: the
  slow client is correct without a gap sized on the host's side. The
  pessimistic logic is lifted only at the end of a counted run, so a client
  with TSIZE 0 can leave its host suspended mid-frame (the "TSIZE = 0" trap
  the section names). RDIOM must stay clear below 8-bit frames. On the
  pads read, SPI1's RDY is on PA8, PB2 and PE11 (the LQFP100), SPI6's on
  PH4 and PH5 alone, which neither package bonds.
- **The client's underrun** (58.5.2, figure 827). A client whose transmit
  FIFO is empty when a frame starts sends, with UDRCFG = 0, one accidental
  frame and then UDRDR's pattern (letter u: 0x00 between the last answer
  and the pattern); with UDRCFG = 1 the frames it received, one frame
  behind. UDR is the flag; a disable and an enable restart the logic.
- **MASRX** suspends a master on a full receive FIFO before it overruns
  (letter e); without it the clock runs on and OVR rises. 58.11.1 calls it
  unreliable below 8-bit frames or on a heavily loaded SCK and asks for
  MIDI of four or more to rely on it.
- **The CRC** (58.5.3): a polynomial of up to 33 bits (17 on SPI4..6) whose
  top bit is CRCPOLY's highest set bit, or the class's full length with
  CRC33_17; CRCSIZE bits of it sent after the run and compared at the
  receiver, CRCE on a mismatch. Letter f computes TXCRC and RXCRC in
  software over what was sent and received and finds them equal at 8, 16
  and 32 bits.
- **The kernel clock** (11.8.42, DS14258 table 21): at most 125 MHz at
  VOS0 and 50 MHz at VOS3. SPI1..3 select PLL1's Q output (the reset
  value), PLL2's or PLL3's P output, AUDIOCLK or per_ck; SPI4..6 their bus
  clock (the reset value), PLL2's or PLL3's Q output, the HSI, the CSI or
  the HSE.
- **Errata** (ES0565 Rev 9, all with no fix on revision X): 2.18.1, a
  client's RDY fails above twice its APB clock with 8..15-bit frames, six
  times with 16..23, fourteen times with 24..32; 2.18.2, a disable right
  after EOT truncates the outputs (letter x reproduces it from the far
  side: a last SCK pulse of 32 cycles where the half period is 1000);
  2.18.3 and 2.18.4 concern the I2S/PCM slave modes, not driven here.

## The silicon's offer, and what this driver takes

| What the chapter offers | Here | Why |
|---|---|---|
| TSIZE, EOT and TXTF: the hardware counts the run and ends it | used | every phase of the host writes its frames' count with SPE clear and ends on EOT; the client's runs arm their count the same way |
| The FIFOs (16 or 8 bytes) | used as the write-ahead | the polled loop keeps as many frames in flight as the receive FIFO holds, so no frame is lost to an overrun however late the loop is, and the clock runs back to back while it keeps up |
| FTHLV, a packet of up to 16 frames, and data packing (one access for two or four frames) | declined | measured, the loop of one frame a turn keeps the wire at every code down to the bypass, 32 MHz (letter k: 62.75 cycles a frame against the wire's 62.5); a packet would add the partial last packet's handling (EOT instead of RXP) for no cycle won. The engines take single beats of the frame's width |
| TXP, RXP and DXP | RXP and TXP used, DXP declined | the receive shape reads on RXP and writes one frame behind it; the transmit shape writes on TXP; DXP is RXP and TXP together, which the loop already tests in one read of SR |
| AFCNTR | used on every host | SCK held at the polarity while the block is disabled between phases and between requests, so the select can fall and a phase can be armed with no glitch; refused on a client (58.11.4) |
| CFG1/CFG2 written only when the setting changes | used | one compare a request; a change costs CFG1 and CFG2, in the window the count needs SPE clear for anyway |
| RDY (RDIOM, RDIOP) | used | a host whose pins name the pad waits for a client that is not ready (its polled bound adds `Config::ready_wait_us`); a client whose pins name it drives it |
| MIDI | used (`SpiHost::Config::frame_gap`) | the idle periods between frames for a client that needs them; the resource's too |
| MSSI, SSOE, SSOM, SSIOP | the resource's | the host's select is a GPIO (the hardware select rises between a command and its data); the request's `cs_setup_us` is the host's lead |
| The underrun (UDRCFG, UDRDR) | used on the client | `Config::underrun`, `underrun_pattern` |
| MASRX and CSUSP | the resource's | the host never keeps more frames in flight than the receive FIFO holds, so it needs no suspension; MASRX is unreliable below 8-bit frames (58.11.1) |
| The DMA requests (table 142) | used | the host's two engines on any GPDMA channels, the receive at `high` and the transmit at `low_weight_high` ([dma.md](dma.md)); TXDMAEN and RXDMAEN set once at `init()` |
| The CRC | the resource's and the client's | the host's Request has no CRC phase (the shared Request's shape); a program frames one with the resource |
| The kernel-clock multiplexer | the HSI on every instance; the CSI, the HSE and the bus clock on SPI4..6 | PLL1's Q output is off under the clock task and PLL2 and PLL3 are not run by it; per_ck is a selector shared with other blocks, read and never written |
| COMM: simplex and half duplex, IOSWP | the resource's | every phase of the host is full duplex; a transmit-only phase reads nothing and leaves the echoes to the next disable, which flushes them and clears OVR |
| TI mode | the resource's and the client's | the client's `Config::format`; not bench-verified |
| DRDS (the master's late sampling) | refused where absent | table 645's note takes it from the H523/533 and H562/563/573, and the header declares it on none of the headers vendored |
| IOLOCK | the resource's (`lock()`) | |
| The interrupts | not armed by the host | the host's completion is its receive channel's; the client's `isr()` hands the flags back for a program that wants them |
| Autonomous mode, its triggers, the security and privilege attributes | not used | out of this chapter's scope ("Not covered yet") |

## Types and verbs

`Spi<n>` (n = 1..6 where the header declares it; refused by name on the
H503 and the H5Ex/H5Fx, whose manuals were not read): `regs()`, `irq()`,
`max_bits`, `fifo_bytes`, `dma_rx_request()`/`dma_tx_request()`,
`bus_clock()`, `reset()`, `kernel_clock()`, `per_ck()`; `enable()` (refused
while MODF stands), `disable()` (SPE cleared at once: the caution of 58.4.12
applies), `finish(spins)` (58.4.13's procedure); `configure(SpiConfig)` and
`configure<SpiConfig>()` (checked at compile time), `size()`, `lock()`,
`software_select_level()`; `start()` (CSTART), `suspend()` (CSUSP),
`status()`, `clear()`, `remaining()` (CTSIZE), `rx_frames_hint()`; the data
registers at each width; `tx_crc()`, `rx_crc()`; `interrupts()`,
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
package and, on the H562/H563, DS14258's cell for that signal.

`SpiHost<n, pins, TxEngine = NoDmaEngine, RxEngine = NoDmaEngine, kernel =
SpiKernel::hsi>`:

- `Request` - `cs`, `dc`, `cmd`, `tx`, `rx`, `reply`, `len`, `cmd_len`,
  `cs_setup_us`, `clock` (`SpiClock::div2..div256` or `bypass`), `mode`,
  `bits` (`SpiDataSize::bits4..bits32`), `engine`; forty bytes. A frame
  occupies one byte of a buffer up to 8 bits, two (low byte first) up to 16,
  four above; `len` and `cmd_len` count frames.
- `init(clock, Config)` / `init(clock, max_sck_hz)` - main context, after
  the clock task; false when the ceiling cannot be made or SPI1..3's per_ck
  is off the HSI. `Config` holds the ceiling, `frame_gap` (MIDI),
  `ready_wait_us` and `ready_active_low` (with a RDY pad).
- `start(r)` - the arbiter's call. True when the request ended inside it
  (polled, empty, refused, stalled); false when the engines have it.
  Polled, it runs with interrupts enabled and masks nothing.
- `dma_isr()` - the two channels' interrupt body; true on the request's end.
- `status()` - `spi_ok`, `spi_rejected`, `spi_stalled`, `spi_dma_fault`.
- `prime(mode, clock, bits)`, `bit_order(lsb)`, `clock_for(hz)`,
  `sck_hz(c)`, `max_sck_hz()`, `ceiling_clock()`, `reference_hz()` (the
  kernel clock), `rebase(hz)`, `recover()`, `release()`, `has_dma`,
  `has_ready`.

The refusals before anything moves (`spi_rejected`, neither the select nor
the D/C moved): a request while this host's own request is on the engines
(the one busy check); a request naming the engines on a host with none;
frames past 16 bits on SPI4..6; frames under 8 bits on a host with RDY;
for the engines, a frame wider than their element or a buffer off the
frame's access.

`SpiClient<n, pins, kernel = SpiKernel::hsi>`: `Config` (mode, bits, bit
order, the select's arrangement and polarity, communication, format, the
CRC, the underrun and its pattern, RDY's polarity, `drive_output`);
`init(clock, Config)` and `init<Config>(clock)`; `arm(frames)` (a window:
SPE cleared, TSIZE, SPE set, the flags cleared; with the select high);
`write()`, `writable()`, `poll()`, `read()`, `standing()`; `selected()`,
`select()`; `status()`, `clear()`, `overrun()`, `underrun()`,
`crc_error()`, `ended()`; the runs `exchange()`, `receive()`, `answer()`
(each arms its own count, fills the FIFO with the select high, ends on
EOT, the select's rise, or its spin budget); `isr()`, `drive_output()`,
`release()`; `frames_ahead` (two).

## The engine against the chapter

**A polled phase**, its stores counted in the release build of the suite
(the setting unchanged): CR1 with SPE clear, CR2 with the count, CR1 with
SPE, IFCR, the first frames into TXDR, the select's BRR (first phase), CR1
with CSTART - five control stores and the prefill. The loop of the receive
shape is fifteen instructions a frame with three accesses to the block
(SR, RXDR, TXDR), every address one offset from one base register, the
counts in registers, no call. A changed setting adds CR1, CFG1 and CFG2,
in the same SPE-clear window.

**The engines.** `start()` takes 304 to 307 cycles for a 256-frame request (the
receive channel's one-shot start, eight stores and a load; the transmit
channel's, four stores; the block's five), the receive channel's vector 163
(letter k), one interrupt a request.

**The vendor's library**, read before this engine was written:
`HAL_SPI_TransmitReceive` writes TSIZE, sets SPE and CSTART per transfer
as here, then loops on TXP with a limit on the frames in flight (the FIFO's
depth over the frame's) and on RXP, falling back to RXWNE and RXPLVL for
the last frames, reading the tick in every turn that finds nothing, and
ends with `SPI_CloseTransfer` (EOTC, TXTFC, SPE cleared, the interrupt
enables and both DMA enables cleared, the error flags read and cleared).
On the DMA, `HAL_SPI_TransmitReceive_DMA` clears and sets the DMA enables
in CFG1 around the channels' starts, and ends a transfer in two interrupts:
the receive channel's completion arms EOTIE, and the SPI's EOT interrupt
closes the transfer. Here the enables are set once, the loop tests one SR
read a turn and the time only on a turn that finds nothing, and a request
on the engines ends in one interrupt.

**Where the request ends.** On both engines, the select rises after the
last SCK edge: EOT is the end in the CPHA = 1 modes, and in the CPHA = 0
modes the loop's tail and the vector wait for the SCK pad to read its idle
level, half an SCK period at most, in reads of the pad bounded by that half
period and 16 cycles (`wire_ended()`, letter c reads the pad after every
request in the four modes). The block is left enabled at a request's end
and disabled at the next one's start, the previous select already high:
ES0565 2.18.2's truncation cannot reach a selected device (letter x).

**Which engine costs the core less** (design/spi-bus.md's E and F, 8-bit
frames, from letter k): E, the engines' fixed cost to the core, is 307 +
163 = 470 cycles at most; F, a polled request's fixed part, is 364 cycles at the
bypass, 466 at /2, 670 at /4, 1877 at /16 and 26 204 at /256 (the start's
five-period latency in it), and a polled frame costs the wire's frame.
So the engines cost the core less from two frames at the bypass, one at
/2 and every request at /4 and slower. Through the arbiter a request on the
engines pays one dispatch more.

## The kernel clock

`SpiKernel::hsi` (the default) runs every instance from the HSI after its
divider - 32 MHz under every clock task but an `hsi` one at another rate -
which the clock task keeps running at every rate: SPI1..3 through per_ck at
its reset selection (CKPERSEL 00, read at `init()`), SPI4..6 by their own
code. `csi`, `hse` and `pclk` are SPI4..6's: the first two only under a
clock task that runs that root, the bus clock only at a rate within table
21's ceiling at the task's scale (50 MHz at VOS3; 125 MHz at VOS0, so not
at the boards' 250 MHz). Each rule is a compile error
(`neg/spi_kernel_csi_on_spi1.cpp`, `spi_kernel_above_ceiling.cpp`,
`spi_kernel_hse_not_running.cpp`).

## The pads

The slew class of the pads an end drives - SCK and MOSI for a host, MISO
and RDY for a client - is `SpiPins::speed`, medium by default: on the
bench pair's flying wires (some 20 cm, no ground between the signals)
every exchange of letter q is exact at medium up to /4 (8 MHz). A host's
RDY pad is pulled toward not ready, so a pad nobody drives never lets it
run; a client's NSS pad keeps the pull its program gives it (PUPDR holds
in the alternate function).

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

An excerpt with the smallest use's setup; the arbiter's dispatch holds for
the request's wire time and the fixed part above.

### A slow client and RDY

A host whose pins name the RDY pad stops when the client says not ready;
the client's pins name the same pad on its side. On SPI1 with PA8:

```cpp
constexpr brio::SpiPins host_pins{
    .sck = {'A', 5, brio::PinFunction::af5}, .miso = {'A', 6, brio::PinFunction::af5},
    .mosi = {'A', 7, brio::PinFunction::af5}, .rdy = {'A', 8, brio::PinFunction::af5}};
using Host = brio::SpiHost<1, host_pins>;
if (!Host::init(clock, Host::Config{.ready_wait_us = 10'000})) { ... }
```

A polled request then waits up to `ready_wait_us` beyond its wire time for
a client that is not ready before it ends `spi_stalled`; on the engines the
wait is the arbiter's timeout. The client arms each window with its count
(`arm()`, or a run that arms itself), which is what lifts RDY's
pessimistic logic at the window's end.

### A client's window

```cpp
using Client = brio::SpiClient<1, client_pins>;   // NSS on PA4 (AF5), pulled up by the program
if (!Client::init(clock, {.mode = brio::SpiMode::mode0})) { ... }
// with the select high:
const auto run = Client::exchange(std::span<const uint8_t>(answers, n),
                                  std::span<uint8_t>(received, n), budget);
// run.count frames received; run.end complete, closed or stalled
```

An excerpt: `answers` and `received` are the program's, `n` the frames the
host will clock, `budget` the spins the run may spend. The run arms its
count, fills the FIFO with the first answers, writes one on each TXP and
reads one on each RXP until EOT.

## Bench findings

The suite `test_stm32h5_spi` on both boards of the pair, each in turn the
host with the other running `spi_peer`; `z` the letters one board judges
alone, `y` the peer letters; every run of the final image green, `z` ten
times and `y` twelve on each board. Figures are the STM32H562RGT6 host's
unless both are named.

- **The two classes** (a): all six instances read 58.11's reset values; SPI1
  keeps every bit written to CFG1's sizes, CRCPOLY and UDRDR, SPI6 drops
  DSIZE[4], CRCSIZE[4] and the top halves of the other two; both take the
  whole TSIZE and FTHLV.
- **The FIFO's depth** (d): TXP stands for 16 byte frames on SPI1 and 8 on
  SPI6, three fewer with a packet of four; a run of 3 with 6 frames written
  receives 3; the re-enable clears EOT, TXC and the FIFO, TXTF stays until
  TXTFC.
- **The host alone** (c): 200 polled runs on SPI1 (4, 8, 12, 16 and 32
  bits) and 160 on SPI6, four modes, five rates down to the bypass, every
  frame the pull's, the SCK pad idle when `start()` returns.
- **MASRX** (e): suspended with the FIFO full and no OVR; without it, OVR.
- **The CRC** (f): TXCRC and RXCRC equal to the software computation at 8,
  16 and 32 bits on SPI1 and at 8 and 16 on SPI6.
- **AFCNTR** (g) holds SCK at the polarity against the opposite pull; without
  it the pad reads its pull.
- **MODF** (h) is raised as soon as the master is configured with its
  select input active, before SPE; MODFC and the input inactive let it
  enable again.
- **The hardware select** (i, t): inactive through its configuration and
  until CSTART, active from four to five SCK periods after CSTART to EOT;
  SSOM's three pulses among four frames; the first edge (MSSI + 1) periods
  after the fall, measured on the board's own pads and by the peer (249,
  1257 and 2481 of the peer's cycles for MSSI 0, 4 and 9 at 250 cycles a
  period); MIDI 3 and 7 add 756 and 1746 cycles to the gap between frames.
  With the STM32H562RGT6 hosting, the watcher on the STM32H562VGT6 also saw
  the select fall once more some 50 us before the run's fall; with the roles
  swapped it saw none, and the core's own reads of PA15 at the configuration
  see none either. Where that fall comes from (the line is held only by the
  host's pull-up until SSOE drives it) is not established.
- **The cost** (k): the polled loop holds the wire at every code from
  /256 to the bypass, reading or writing (per extra frame 62.75 cycles at
  32 MHz against 62.5); F as above; the engines' request of 256 frames at
  /4 takes 64 500 to 64 671 cycles on the two boards against the wire's
  64 000 at a nominal HSI (whose drift DS14258 table 45 bounds at 1.2 %).
- **Failures** (l): a GPDMA source in the core's private bus ends the request
  `spi_dma_fault`, the next one exact; the kernel clock disabled stalls a
  polled request (`spi_stalled`, 307 412 cycles against a bound of 18 000
  polls; 307 317 to 307 363 over both boards), and the next request after
  the clock's return is exact.
- **Integrity** (q): SPI1 and SPI6 hosts against SPI1 and SPI6 clients, four
  modes, 8 and 16 bits, polled and on the engines, 64 frames at /8: every
  frame both ways; 256 frames at /32, /16 and /8 (judged) and /4 (printed),
  exact.
- **RDY** (r): the client stopping 2 ms after frame 24 of 64 at /16: the
  host's request lasts 2234 us (polled) and 2236 us (engines), every frame
  intact, no overrun or underrun at the client, whose receive FIFO held 4
  frames when its pause ended - RDY stopped the host well before the FIFO's
  16; the control without RDY overruns the client (24 frames wrong).
- **The underrun** (u): UDRCFG 0 sends the four answers, one 0x00, then
  UDRDR; UDRCFG 1 sends the host's frames one frame behind, from the frame
  after the last answer.
- **Under contention** (j, item 7b): ten exchanges of 256 frames at /8 on
  the engines with twelve copy engines running back to back on the other
  channels: every frame both ways, `spi_ok`, one interrupt a request, the
  copies exact.

## Not covered yet

Driver gaps:

- **The I2S** of SPI1..3: no brio family has an I2S task whose surface could
  be copied; born with its first user (an audio codec).
- **PLL1's Q output, PLL2 and PLL3, AUDIOCLK and per_ck on another root** as
  kernel clocks: the clock task does not run the PLL outputs and per_ck is a
  shared selector; born with a clock task that runs them.
- **The host's hardware select (SSOE, SSOM, MSSI)** and its CRC phase: the
  shared Request has neither; the resource offers both.
- **The host's simplex and half-duplex phases**: every host phase is full
  duplex; born with a device on a bidirectional data line.
- **The client on the GPDMA**: the runs are polled; born with a client whose
  windows outrun its loop.
- **Autonomous mode, its triggers, the security and privilege attributes**:
  out of this chapter's scope (the stratum's TrustZone is off).
- **ES0565 2.18.1 staged**: the failure needs a client whose APB clock is
  under half the SCK, and the clock task keeps every bus at the core's rate;
  staging it needs a second clock configuration on the peer.
- **The H503 and the H5Ex/H5Fx** are refused by name (manuals not read); the
  pads of packages other than the LQFP64 and LQFP100 are checked for bonding
  by the port alone.

Implemented, not bench-verified:

- SPI2, SPI3, SPI4 and SPI5 (compiled on every header; no pad of theirs is
  wired); 24-bit frames on the wires; frames of 17..32 bits through the
  engines.
- TI mode, IOLOCK, IOSWP, the client's software select; what a client's
  RDY does with frames of 16 bits or more.
- `frames_ahead` (two): every peer window here fills the FIFO before the
  select falls; a client answering frame by frame after RXP would measure it.
- An enabled idle host across Stop (the host leaves SPE set between
  requests): a Stop program would measure its current and its first request
  after the wake.
- `rebase()` under a dynamic clock (this stratum has no DynamicClock).
