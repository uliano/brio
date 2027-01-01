# USART (CH32V00x)

This document is for a programmer who needs a serial port on a CH32V003 or a
CH32V006: the console a program prints to, a line of commands, a byte stream to
another chip, or one of the shapes the peripheral offers (LIN, IrDA, one shared
wire, the flow-control pair, mute mode, and on the CH32V003 a synchronous clock
and a smartcard). `Usart<n>` is the instance, one function per register fact.
`Uart<n, P, ...>` is the task over it (a task, in brio, is a driver layer with
state of its own, served from its peripheral's interrupt, that an active object
or `print` calls; an active object is a component of a brio program with its own
event queue, served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)): a byte transport with a
ring each way, over which `util/line_reader.hpp` and `print()` run
([design/serial.md](../design/serial.md)).

The block is version 1 of WCH's USART, and its driver and its document are the
version's: **read [../wch/usart_v1.md](../wch/usart_v1.md) first**, for what the
silicon does, the types and verbs, how the transport is used, the receive side,
the engine slots and the suite that judges it all. This page holds what the
CH32V00x decides around the block - its two ports, their pads and DMA channels,
what each part's block leaves out - and the measurements made on it.

The smallest use, the console on USART1's PD5 and PD6, which both bench boards
wire to the probe's own serial:

```cpp
using P = brio::Ch32v00xPlatform<>;
using Serial = brio::Uart<1, P>;                 // USART1, PD5/PD6, 8N1
constexpr Serial serial;

BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }

Serial::init(clock, 115200);                     // in main, after SysClock::init()
brio::print(serial, "hello", brio::crlf);        // interrupts enabled
```

The version's page says what each line does. What decides correctness on this
family:

- **`init()` after the clock task's** ([clock.md](clock.md)): a port brought up
  on a chip still at its 8 MHz reset rate, under a 48 MHz clock type, speaks at
  a sixth of the rate asked until the clock task runs. Nothing refuses it.
- **The vector's spelling**: `BRIO_CH32_VECTOR(name) { body }` is the one way to
  write a handler here ([platform.md](platform.md)). One left unbound is the
  startup code's spin, and the port's first interrupt stops the program there.
- **The debug port.** A column that uses PD1, the one wire of the debug port,
  takes the probe away at its `init()`. Nothing refuses it.

## Documents of record

The CH32V00X reference manual V1.5, chapter 14, with 3.4.4 and 3.4.7 for
USART2's reset and gate and table 8-2 for the DMA channels; for the CH32V003 its
manual V1.9, chapter 12 (12.4 the synchronous mode, 12.6 the smartcard, 12.10
the registers); the CH32V006 datasheet V2.0 (table 2-1-1, the pads); tables 7-10
and 7-11 for the pads' columns ([pin.md](pin.md)).

Code: `ch32v00x/usart.hpp`, the family's table of facts and the names, over
`wch/usart_v1.hpp`. Family fixture: `test/family_ch32v00x/usart.cpp` and the
units that must not compile, under `brio check ch32v00x`. Test suite: the
version's, `test_wch_usart_v1`, which no CH32V00x has run
([../wch/usart_v1.md](../wch/usart_v1.md), "The suite").

## What the CH32V00x decides

**The instances.** USART1 on every part, USART2 on the CH32V005, CH32V006 and
CH32V007. Both divide HCLK, so the top rate at 48 MHz is 3 Mbaud. USART2's
registers are in the PB1 address space (0x4000 4400) and its gate and its reset
are PB2's bit 13 (3.4.4, 3.4.7): gated on PB1's bit 17 the block reads zero in
every register (measured).

**What each part's block has.** The CH32V006's leaves out the synchronous clock
and the smartcard: 14.1 promises them and the register description has no such
bits - CTLR2 bits 11 to 7, CTLR3 bits 5 and 4 and GPR's upper half are reserved
(14.8.5 to 14.8.7), and written on a CH32V006K8U6 they read back zero. The
CH32V003's has both. The verbs do not compile where the bits are missing
(`Usart<n>::has_synchronous`, `has_smartcard`). In IrDA's normal mode GPR's
prescaler is 1 and nothing else (14.8.7), and `irda()` refuses another.

**The pads are AFIO's columns**, the `remap` parameter, TX, RX, CTS and RTS
together, and `init()` writes the field for every code. USART1 has ten columns
on the CH32V006 and four on the CH32V003. USART2 takes codes 1 to 6: code 0 puts
TX on PA7, the CH32V006K8's reset pin, and does not compile. Two columns meet
another peripheral's pads:

- column 3's RTS is PA1, and on a board with the 24 MHz crystal PA1 is the
  crystal's. Driven on the CH32V006K8U6's module with the crystal running HCLK,
  it stopped the oscillator: the core froze and the debug port answered nothing
  until the supply was cycled. A program on the crystal gives up column 3's flow
  control;
- column 4's CTS is PB6, the I2C's SDA on its column 3 (tables 7-11 and 7-13-1):
  the two cannot share the part.

**The DMA channels** (table 8-2; the channel is the request, [dma.md](dma.md)):
USART1 transmits on channel 4 and receives on 5, USART2 on 6 and 7. An engine
anywhere else does not compile.

**One wire is a bus, not a loop.** With HDSEL the receiver listens on the TX
pad, an alternate-function open drain on a pull-up the board supplies, and hears
another chip there. With the pad as a plain input it hears nothing, and the
instance never hears its own characters: measured on the CH32V006K8U6 six ways,
push-pull or open drain, the RX pad released, floating, pulled or handed to the
function.

## The names

`ch32v00x/usart.hpp` gives the version's templates the names a program writes,
with this family's vocabulary in them:

```cpp
template <uint8_t instance, typename P, uint16_t rx_size = 64, uint16_t tx_size = 64,
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine, uint8_t remap = 0,
          UartOptions opts = {}, typename Placement = InFlash>
using Uart = ...;
```

`UartOptions` holds the `format`, `half_duplex`, `rts`, `cts` and `rx_priority`.
The table's facts have names too: `usart_remap_valid(n, code)`,
`usart_column_for(n, code)` with the four pads, `usart_pads_for()`,
`usart_pads_bonded()`, `usart_dma_tx_channel(n)`, `usart_dma_rx_channel(n)`,
`usart_base_for()`, `usart_clock_for()`, `usart_irq_for()`. The CH32V003's CK
pad is `afio_usart1_pads(code).ck`.

A second port with a frame and the flow-control pair, on a column:

```cpp
constexpr brio::UartOptions link_opts{
    .format = {.parity = brio::UartParity::even}, .rts = true, .cts = true};
using Link = brio::Uart<2, P, 64, 64, brio::NoDmaEngine, brio::NoDmaEngine, 3, link_opts>;
Link::init(clock, 9600);                          // TX PD2, RX PD3, CTS PA0, RTS PA1
```

A stream received without the CPU, its edge from two vectors:

```cpp
using Stream = brio::Uart<2, P, 256, 256, brio::DmaTxEngine<6>, brio::DmaRxEngine<7>, 3>;
BRIO_CH32_VECTOR(usart2_handler) {
    if (Stream::isr()) { brio::post<LinkLines>(brio::RxActivity{}); }        // idle line, first character
}
BRIO_CH32_VECTOR(dma1_channel7_handler) {
    if (Stream::dma_isr()) { brio::post<LinkLines>(brio::RxActivity{}); }    // the lap's marks
}
BRIO_CH32_VECTOR(dma1_channel6_handler) { (void)Stream::dma_isr(); }
```

**The placement.** `brio::InRam` as the last parameter runs the transmit
engine's block boundary, `dma_isr()`'s whole body, from SRAM; it is refused on a
port without a transmit engine. `isr()` is not placed: a call into SRAM and the
return into the flash cost its short body more than SRAM saves it. A program
that wants an interrupt-driven port's handler in SRAM places the vector
([platform.md](platform.md), "A handler in SRAM"):

```cpp
using Irq = brio::Uart<2, P, 64, 512, brio::NoDmaEngine, brio::NoDmaEngine, 3>;
extern "C" [[gnu::section(".fast_text")]] void usart2_handler();
BRIO_CH32_VECTOR(usart2_handler) { (void)Irq::isr(); }
```

## Bench findings

Measured at 48 MHz, on the CH32V006K8U6 with USART2 on column 3 or 4 unless a
line names another chip, with a transport whose registers were reached by
accesses of 16 bits, whose transmit engine sent the ring's last byte too, and
whose vector took an errored or unmoved entry another way; no chip has run this
driver in its present form. The figures are what the silicon did. The ones that
count entries, cycles or the instant of an edge are that transport's: today a
run ends with one more entry of the USART's vector ([the version's
page](../wch/usart_v1.md), "The engine slots"). `bench_ch32` letter u still
takes the costs; the others have no program in the tree.

### The frame and the modes

- **The bit is the divisor**: a start bit lasts BRR cycles, to the cycle, at
  eight rates from 2400 (20000 cycles) to 3 Mbaud (16), a fraction included
  (76800 is 39 and 1/16, 625 cycles).
- **A run of characters against its wire time**, in thousandths of the time at
  the rate asked: 1003 at 2400 (24 characters), 1000 at 9600, 76800, 115200 and
  1.5 Mbaud, 999 at 460800 and 921600 (the divisor's rounding), 1003 at 3 Mbaud.
  Through the transmit engine 1000 at 9600, 1001 at 115200, 1004 to 1005 at 3
  Mbaud; through the interrupt transmitter 1001 at 115200; through USART1's
  engine on the CH32V006K8U6 and on the CH32V003F4P6 alike 1001 at 115200.
- **Every format** at 9600 in its own time: 9.5 to 12 bits a character, half a
  stop bit and one and a half as written. The receiver takes each.
- **TE's idle frame**: the first byte after the enable waits 1145 us at 9600, 52
  us once the idle frame is out.
- **TC**: a frame after the byte moved, 1059 to 1062 us for a 1042 us frame at
  9600 (CH32V006F8U6). A write of DATAR that no read of STATR came before leaves
  the TC of the frame before standing, and a wait for TC behind it returns at
  once.
- **The receiver's three samples** are a sixteenth of a bit apart, the first
  between 46 and 56 128ths of the bit, all three moving together from one
  character to the next (the 16x clock runs free of the line). A glitch over one
  raises NE and the majority keeps the bit, over two it flips the bit with NE,
  over all three it flips it in silence. Found at 2400 baud with a few thousand
  characters, on the HSI's PLL and on the crystal alike. A character 3 per cent
  off the rate is taken clean, 6 per cent off raises FE or NE.
- **The break** is ten bits of low, thirteen in LIN mode; LBD rises once, at ten
  low bits or at eleven under LBDL, and one bit short of each is a character.
- **Mute mode** wakes both ways, and both notes of 14.8.4 are real.
- **IrDA**: the pulse is 938 cycles at 9600, 3/16 of a bit, and 48 in low-power
  mode with PSC 16, three of its periods. The decoder takes a zero as a pulse
  against the idle level with the line resting either way. With the line idling
  low the break flag rises beside the byte, and a change of the idle level needs
  a frame time before the decoder is clean again.
- **CTS and RTS**: CTS high holds the next character and low lets it out; its
  flag rises on each edge; RTS is high while a received byte waits.
- **Errors under the receive channel**: a break's FE raised after a read of
  STATR is gone once the channel has read the break's character; one raised with
  none since the last read of DATAR stands. With RXNEIE beside DMAR the vector
  is entered once a character, RXNE already down (eight of eight).
- **The CH32V003's synchronous mode** (CH32V003F4P6, the console's USART1, CK on
  PD4 read by a timer): sixteen bytes give 224 transitions without LBCL and 256
  with it, CPOL is the pad's idle level, CPHA changes nothing there, and the
  receiver stores one character of the idle line for each it clocks out. A
  program in this mode reads those as the answer, or keeps RE clear while it
  only sends.

### The transport

- **What a wrong format costs**: 64 characters with a parity bit sent into an
  8N1 console came out as 30 bytes taken and 34 framing errors.
- **Errors under the receive engine**, at 9600: 64 data bytes with 7 breaks
  between them, every byte in order, the breaks stored as 0x00, FE counted 7.
  Two breaks back to back count 1, three count 2. The interrupt receiver: 24 of
  24 bytes, FE 6 for 6.
- **`tx_idle()` is the wire's**: its first true 450 to 551 cycles after the last
  stop bit starts at 115200 (a bit is 416), 202 to 310 at 250000 (a bit is 192),
  on both transmitters.
- **The burst edge**: a burst of 16 told 52485 to 52749 cycles after its last
  stop bit at 9600, one character (CH32V006F8U6), with two USART interrupts;
  four laps of a 256-byte ring with no silence read whole on the marks.
- **An overrun at a burst's tail**, a copy starving the ring under the last
  three characters: ORE up and RXNE down, three entries, no channel given up,
  the overrun and the gap counted once, the next burst whole. Without the read
  of DATAR that clears it: 256 entries, a live channel given up, the next burst
  lost.
- **A receive channel frozen by another peripheral's held request**: 256
  entries, the 255th of the wait giving the channel up, the program running on;
  with the request let go, the ring started again at the next look and a burst
  of eight arrived whole.
- **A released request is held**: the transmit request on channel 6 and the
  receive one on channel 7, let go by clearing the request bit, by UE, TE and
  RE, or by the gate, each leave the channel's next block one stray item; the
  reset line leaves none. A port released with one standing and opened again:
  the ring empty, the next burst whole ([dma.md](dma.md), "A released
  requester").
- **A character's request outlives the CPU's read of DATAR**: a starved channel,
  let go, still stored it.
- **The flow-control options as a port**: 64 characters at 115200 in 1002 to
  1003 thousandths of their time with CTS low, four bytes held 2 ms with it
  high; RTS high while a character waited.
- **The rate verbs**: `can_baud()` yes at 3 Mbaud and no at 3.2 from 48 MHz, yes
  at 733 baud and no at 732; `set_baud(9600)` on a live port gives a start bit
  of 5000 cycles where 115200 gave 417.

### The cost

- **The interrupt receiver** is one entry a byte, 247 cycles between the bench's
  stamps; the receive engine one interrupt a burst of 16, 295 cycles, its edge
  4630 cycles after the last byte landed at 115200 and 1315 at 460800.
- **Transmit** through the engine is wire-bound at 115200, 1 and 3 Mbaud. The
  interrupt transmitter is wire-bound at 115200 and 1.07 and 1.42 times the wire
  at 1 and 3 Mbaud: 135 to 136 cycles an entry from the flash. With its vector
  in SRAM 76, and 1.00 and 1.08. The same body as an instance in SRAM behind a
  vector in the flash took 145.
- **The transmit engine's block boundary** takes 238 to 248 cycles from the
  flash, 196 to 197 as `dma_isr()`'s whole body in SRAM behind the same vector
  (268 bytes of SRAM), 141 with the vector placed too. The restart reaches its
  window at 3 Mbaud from either placement, the median gap within a bit of none.
  Its margin, by cycles spent in the vector ahead of the body: 40 more open a
  gap of 52 to 78 cycles from the flash and of 0 to 25 from SRAM, 80 more one of
  105 to 128 and of 63 to 69.
- **The run copy**: the byte loop is 15 or 18 cycles a byte by where it lies
  behind the flash's two wait states (309 or 363 for 20 bytes), `memcpy` 159 to
  167 with the two ends aligned alike and 309 to 317 with the destination a byte
  past a word. `write_bulk()` takes `memcpy` from 20 bytes on.

### A second chip on the wire

USART2 on column 4 (PB0, PB1) of a CH32V006K8U6 on its 24 MHz crystal doubled,
wired to a CH32X035.

- **The rates**: every 8N1 rate from 9600 to 3 Mbaud echoed byte for byte, and
  gapless runs timed by the far receiver within 200 ppm of HCLK over BRR.
- **Nine formats** echoed, half a stop bit and one and a half timed as
  characters of 19 and 21 half bits.
- **The receiver's tolerance**: 0x00 characters clean from -4 to +5 per cent, FE
  from -5, NE at +6, wrong data and no FE at +8, a fast sender's stop bit
  landing in the idle behind it. 14.3 promises 3.
- **The start bit's filter**: low pulses of up to half a bit are none, three
  quarters is one with NE, a whole bit one with FE.
- **The errors**: odd parity into an even receiver raises PE six times in six;
  ORE on a run read late, DATAR keeping the first; a break detected at both
  lengths.
- **The receive engine** under a gapless second at 1, 2 and 3 Mbaud: 100000,
  200000 and 300000 characters in sequence, no overrun, no fault.
- **Eight characters in a row with a low stop bit** under the engine: all
  stored, FE counted four, eight entries. With a read of STATR added to every
  entry that waits for a character, one of eight.
- **One wire**: another chip's 0x5A heard at 9600 and 115200, the pad an
  alternate-function open drain with TE clear; this end's 0xF0 with 0x3C pulled
  into it read as 0x30.
- **Mute mode** woken both ways and **IrDA** between the two codecs.
- **A low pulse as the block starts.** With the TX pad left on the function
  through the instance's reset and reconfiguration, the far receiver saw a
  framing error after every one. With the pad parked as an output high across
  the reset and handed back the moment TE rose, a low of some five microseconds
  remained; handed back two bit times and 20 us later, none.

`usart_peer` on this chip is the instrument of another board's suite: its polled
receive loop is 34 instructions a character with the echo, four accesses to the
block, and holds 3 Mbaud, a character every 160 cycles.

## Not covered yet

The version's gaps are on [its page](../wch/usart_v1.md). This family's own:

- **The CH32V003**: its one USART is the console's, so the version's suite has
  no program for it. The synchronous clock was measured there; the smartcard's
  verbs were never run, nor `write_bulk()` and `read_span()` beyond the
  console's use.
- **The synchronous mode's data**, and the mode on a column other than the
  console's.
- **USART2's columns 1, 2, 5 and 6, and USART1's but the console's**: each is a
  wire to a peer on its pads.
- **A seven-bit frame's byte, and a parity error in full duplex**, measured on
  the CH32V203C8T6 and the CH32V303CBT6 alone ([their
  page](../ch32vx03/usart.md)).

Implemented and not run on a board in this form: everything, until a board has
run the suite.
