# SPI and I2S (CH32V203, CH32V303)

The SPI of the CH32V203 and the CH32V303 is version 1 of WCH's block, and its
driver and its document are the version's: **read
[../wch/spi_v1.md](../wch/spi_v1.md) first**, for the types and verbs, the
examples and every rule of calling. This page holds what these parts decide
around the block - the instances, their buses, their pads and DMA channels, the
audio face of the CH32V303RC and VC - and every figure measured on one of them.

A program includes `ch32vx03/spi.hpp` and writes `Spi<n>`, `I2s<n>`,
`SpiHost<n, pins, ...>`, `SpiClient<n, pins>`, `SpiPins` and `I2sPins`. SPI2 on
its two DMA engines, which name their controller first:

```cpp
using Fast = brio::SpiHost<2, brio::spi_default_pins<2>,
                           brio::DmaTxEngine<1, 5>, brio::DmaRxEngine<1, 4>>;
(void)Fast::init(clock);                 // no ceiling, the instance's one column: nothing to refuse
Fast::pad_speed(brio::PinSpeed::medium); // on a bus of wires
```

Three facts of this page decide whether it works: the engines on the slots of
"The DMA slots"; the rate, which divides PB2 for SPI1 and PB1, half as fast or
less, for the others; and on a bus of wires the slew class of the pads, the
port's fastest unless the program says otherwise ("A data line's edge").

## Documents of record

The CH32FV2x_V3x reference manual V2.3 (ch. 20 for the block, with tables 20-1
to 20-3 for the three instances' maps and 20.4.10's lot notes for HSCR; 3.3.5.8
and figure 3-3 for the I2S clock; 10.2.11 with tables 10-5, 10-32 and 10-33 for
the pads; 11.2.3 with tables 11-2 to 11-5 for the DMA slots; 3.4.7 and 3.4.8
for the gates and table 9-2 for the vectors), the CH32V203 datasheet V2.8
(table 2-1 for how many SPI a part has, section 3 for which pads it bonds) and
the CH32V303 datasheet V3.5 (table 2-1-1 for the SPI and I2S counts, table 3-4
for the audio pads). Three device classes, WCH's own division of the family,
read the chapter: CH32V20x_D6 for every CH32V203 up to the CH32V203C8,
CH32V20x_D8 for the CH32V203RB and CH32V30x_D8 for the four CH32V303. A section
cited here by number alone is the manual's.

Code: `ch32vx03/spi.hpp`, the family's table and the names, over
[brio/ch32vx03/parts/](../../brio/ch32vx03/parts/) for which instances each
part has, I2S included. Family fixtures: `test/family_ch32vx03/spi.cpp` and
`test/family_ch32vx03/i2s.cpp`, with the units that must not compile, under
`brio check ch32vx03`.

Suites: the version's, `test_wch_spi_v1` and `test_wch_i2s_v1`, which no part
of this family has run. The figures below come from programs written for this
family, on the same sequences with 16-bit accesses to the registers.

## What this family decides

### The instances and their buses

SPI1 is the PB2 instance and SPI2 and SPI3 the PB1 ones, which decides three
things at once: the gate bit, the reset line, and - the one that surprises -
the clock BR divides. PB2 runs at HCLK on this family and PB1 is capped at 72
MHz by this stratum, so at the 144 MHz the bench runs, `SpiClock::div2` is 72
MHz of SCK on SPI1 and 36 MHz on SPI2 and SPI3. A program asks the instance for
its reference and never the system clock.

Which instances a part has is its datasheet's table and nothing else, held as a
mask (`device::spi_instances`): every CH32V203 below the CH32V203C8 carries
SPI1 alone, the CH32V203C8 and RB and the 128 KB CH32V303 carry SPI1 and SPI2,
and the CH32V303RC and VC all three. An instance a part has not got does not
compile. SPI3 answers at 0x4000 3C00 with its gate at PB1PCENR's bit 15 and its
vector at entry 67 of the CH32V303's tail.

### A data line's edge is a correctness parameter

On a bus made of jumper wires the fastest pad is the loudest one, and an edge
coupled from a data line into the clock is one sampling edge too many - which
shows in exactly the two modes that sample on the falling edge while the data
lines change on the rising one, modes 1 and 2. So both tasks (the host engine
and the client below, the driver layers with state of their own over the
resource) carry `pad_speed()`, the slew class of the pads they drive, and the
default is the port's fastest with the measurement in the findings below.

### The pads are a column

Table 10-32 gives SPI1 two columns - PA4/PA5/PA6/PA7 and PA15/PB3/PB4/PB5 -
selected by one bit of AFIO_PCFR1, and gives SPI2 none: the second instance has
no remap field at all and its four pads (PB12..PB15) come from the datasheet's
pin table. Table 10-33 gives SPI3 two behind PCFR1's bit 28: the default
PA15/PB3/PB4/PB5 - the very pads of SPI1's second column - and
PA4/PC10/PC11/PC12, and the same bit moves I2S3's pads with them. Which pads a
package brings out is the part's own table, and three of the CH32V203 parts
bond nothing of SPI1's second column, so naming it there is refused.

### The DMA slots

Tables 11-2 to 11-5, and on this family the channel is the request, on one of
two controllers where the part has two: SPI1 receives on DMA1's channel 2 and
transmits on 3, SPI2 on DMA1's 4 and 5, and SPI3 - and I2S3, whose requests are
the same two - on DMA2's 1 and 2 (a slot is that pair, a controller and one of
its channels). An engine named on any other slot is refused at compile time,
because a wrong one would move nothing.

One interrupt a block: every frame that comes back was clocked out first, so
the receive block's completion proves the transmit block's, and the host arms
its transmit engine for a transfer error alone. The receive engine arms at
VERY_HIGH and the transmit at HIGH ([../design/dma.md](../design/dma.md)):
DATAR's receive half holds one frame, and a receive channel the transmit one
outran would find the next frame on top of its last - OVR, the frame lost
(20.2.7) - while a transmit channel that waits only stops the host's clock
between two frames. The beat - one bus access of a channel - is the frame: a
16-bit request runs on the engines as half-words - DFF and the access to DATAR
agreeing - when its buffers are half-word aligned (a misaligned one is refused:
the controller would round its address down in silence, 11.3.6). And the
requests are raised after both channels are programmed, in one store: a
one-frame transaction can complete before the launch returns, and a request
raised after that completion would stand into the next transaction, whose
transmit block would then complete with nothing clocked and whose receive block
would never start (measured, [dma.md](dma.md)).

In sleep the bus matrix serves the core alone on this family
([dma.md](dma.md)), so a transport with engines holds the program awake while a
block is in flight.

### The high-speed read, by class and by lot

HSCR.HSRXEN moves a host's sampling of MISO late enough to catch an answer at
the top rate, and 20.4.10 tells its story four ways by class and by lot. On the
CH32V20x_D6 it "is only valid at clock division 2" and the bit is write-only.
On the CH32V20x_D8 - the CH32V203RB - the bit is write-only and the mode valid
at /2 alone on lots whose fifth digit from the end is below two, anywhere on
the others. On the CH32V30x_D8 lots whose penultimate sixth digit is not zero
the bit reads back, BR takes a second ladder under it (20.4.1: FPCLK/2, /3, /4
... /9 in place of the powers of two) and a second mode, HSRXEN2, exists -
"used only when HSRXEN is turned on and SPI PCLK is greater than or equal to
120M". On that class's lots whose sixth digit is zero the bit is write-only
again, and the mode valid at /2 alone where the fifth digit is below two. BR =
000 is FPCLK/2 in both ladders, so /2 is the one code at which the mode means
the same thing on every die of every class: `high_speed_read()` refuses at any
other, at run time against the code in the register and at compile time where
the configuration is a constant (`configure_high_speed_read<cfg>()`), and HSCR
is written whole because a write-only bit cannot be read back for a
read-modify-write. HSRXEN2 is a verb that asks the die - the CH32V303's alone,
refused below 120 MHz of the instance's bus, which leaves it to SPI1, PB1 being
capped at 72 - reading HSCR's word before it writes, because an address that
answers for another register has been met on this class ([opa.md](opa.md)'s
EXTEN_CTR2): a word with a bit outside HSCR's two is taken as no, and the two
bits written must come back exactly. Turned off, HSRXEN2 falls and HSRXEN
stands as it was last asked for. The mode outlives a reconfiguration (HSCR
is not CTLR1), so a host that moves off /2 turns it off first.

What the mode buys is measured on the CH32V303VCT6: SPI2 hosting SPI3 at /2 -
36 MHz of SCK, over the evaluation board's jumper wires, every frame a DMA
channel's - read 254 of 256 bytes wrong without it, 253 of them the client's
byte one bit late (shifted one place toward the least significant end with the
previous byte's last bit on top: a sample taken before the answer's edge), and
every byte right with it, in both 8- and 16-bit frames; the client received
every byte both times. That die kept no HSRXEN2.

### The I2S face (the CH32V303RC's and VC's)

The register file carries SPIx_I2S_CFGR on every instance and SPIx_I2SPR on
SPI2 and SPI3, and chapter 20 is written for four families at once; what
decides whether a part has the face is its datasheet - table 2-1-1 gives two
I2S to the 256 KB CH32V303 and none to the 128 KB ones, and the CH32V203's
table 2-1 has no I2S row at all. So `I2s<n>` compiles where the part has the
face and for SPI2 and SPI3 alone, and elsewhere the SPI face keeps
`i2s_config_writable()`, the one question it asks of that register.

- **One block, two faces.** I2SMOD decides which answers. The gate, the reset,
  the vector, DATAR, STATR and CTLR2's interrupt and DMA enables are the one
  block's; CTLR1, the CRC registers, SSOE, MODF and CRCERR are not used in the
  I2S face (20.3.1). I2SMOD "can only be set when SPI or I2S is disabled" and
  every other field of I2S_CFGR and I2SPR "should be set when I2S is turned
  off", so the configuration is written with I2SE and SPE clear, in 20.3.4.1's
  order: I2SPR, then I2S_CFGR whole, then CTLR2's DMA bits.
- **The four standards** (20.3.2): Philips, with WS one clock ahead of the MSB;
  MSB-justified, WS with the MSB; LSB-justified, the datum's last bit against
  the channel's end; PCM, with no channel side and a frame PCMSYNC makes short
  (WS one bit wide) or long (thirteen bits).
- **The widths**: a 16-bit datum in a 16- or a 32-bit channel, a 24-bit or
  32-bit one in a 32-bit channel - DATLEN's fourth code "not allowed", and
  CHLEN "only meaningful when DATLEN = 00, otherwise the channel length is
  fixed to 32 bits by hardware". A wider datum in a 16-bit channel is therefore
  refused rather than quietly given a 32-bit one. A 16-bit datum is one
  data-register access a channel, a 24- or 32-bit one two (the high half first,
  a 24-bit datum's last byte forced to zero on reception) - and two DMA items.
- **The clock a master divides is SYSCLK.** Figure 3-3, the simple tree this
  class has, draws SYSCLK to both I2S interfaces, and RCC_CFGR2's I2S2SRC and
  I2S3SRC (3.3.5.8) only choose between SYSCLK and a PLL3 the CH32V30x_D8C has
  and this class has not. 20.3.3's generator divides it by a linear 2 x
  I2SDIV + ODD (I2SDIV 2..255) and by the frame - two channels of 16 or 32
  bits, or a fixed 256 with the master clock out, MCK being 256 x FS on its own
  pad (PC6 for I2S2, PC7 for I2S3, pads no remap moves). At a 144 MHz SYSCLK a
  two-channel 16-bit frame reaches 47872 Hz for 48 kHz and nothing below some
  8.8 kHz. Measured: 16015 frames a second counted against the core's own
  counter for the 16014 that arithmetic gives at 16 kHz - the generator divides
  SYSCLK, and nothing else.
- **The flags of the face**: CHSIDE (the side of the datum a transmitter is
  about to send or a receiver has just taken; no meaning under PCM nor after an
  error), UDR (a client transmitter clocked before its data register was
  written, cleared by a STATR read), OVR (as the SPI face's), and BSY - which
  20.3.6.1 says stays LOW throughout a master reception, and does (measured:
  never read set through one).
- **TXE reads 1 with I2SE clear**, against 20.3.6.2's "when I2S is turned off
  (I2SE bit is 0), this flag is also 0": on a configured transmitting face,
  before the enable, through it and after the disable, TXE read 1 - and a datum
  written before the enable is the first word on the wire once the face is
  enabled (measured on the CH32V303VCT6). So a program may load its first word
  before it enables, and nothing waits for TXE to rise at the enable.
- **The first word is the left channel's.** Under all four standards a client
  receiver's first word was the host's first datum, on the left (CHSIDE clear);
  and a client transmitter fed one datum ahead put that datum out as the host's
  first word, on the left, under Philips - 20.3.5.1's closing sentence, "a WS
  signal of 1 means that the left channel is sent first", describes no level
  this pair shows.
- **A receiver is stopped on a frame's edge** by 20.3.4.3's sequences: a 16-bit
  datum in a 32-bit channel waits for the second-to-last RXNE and then
  seventeen I2S clock periods when LSB-justified, and for the last RXNE and one
  period under the other three standards; every other combination of widths
  waits for the second-to-last RXNE and one period - and a client clears I2SE
  at the last RXNE (20.3.5.2). `i2s_receive_stop()` states which for a
  configuration, and the timing is the caller's.

## What the silicon does

Figure 20-1 is one transmit buffer, one receive buffer and one shift register.
That single fact shapes both roles:

- **TXE means "the buffer moved into the shifter"** - a frame early - and
  **RXNE means "a frame has been shifted both ways"**, which is the one moment
  the bus is provably idle. A host's receive loop therefore reads on RXNE, and
  the next write follows in the next instruction.
- **A client answers one frame ahead.** 20.2.3: the slave starts to transmit on
  the first sampling edge, moving the buffer into the shifter and raising TXE.
  So the first answer must be in the buffer before the host's first clock, and
  every received frame loads the next. A client that falls behind does not
  stall the bus - the host reads whatever the shifter held, a wrong answer and
  never a missing one (measured: see the dummy byte below).
- **A client that never drains keeps one frame** and raises the overrun for
  every frame after it (measured).
- **RXNE rises at the frame's end, in all four modes, never before the last SCK
  edge** (measured: a masked loop samples STATR and the SCK pad together, 31 to
  39 cycles a turn, one frame at /256 and /64 on every instance; RXNE first
  read up one to three turns after the last sample of SCK away from idle, never
  on or before it, and BSY last read up on that sample or one or two turns
  after it, on both parts; and from the write to RXNE on SPI1 at /256, 2060
  cycles on the CH32V203C8T6 and 2056 to 2080 on the CH32V303VCT6 against 2048
  of wire). 20.2.2 says RXNE is set when the last sampling edge arrives, which
  in modes 0 and 2 is half a bit, 128 cycles on SPI1 at /256, before the
  frame's end; on this silicon nothing shows that half bit. So WHEN A REQUEST
  ENDS THE WIRE HAS ENDED without a wait of the host's own: the polled write's
  tail waits BSY's fall, the polled read's last frame and the receive channel's
  completion rest on RXNE, and the select rises after the last edge on both
  engines ("Bench findings").
- **The transmit buffer's write-ahead: used by the transmit-only loop, declined
  by the receive loop.** 20.2.2: "if the TXE flag bit is set, data needs to be
  filled into the data register to maintain a complete data flow" - one frame
  in the shifter, the next in the transmit buffer, the clock never pausing. A
  host that does not read its answers (a display's pixel path, every command
  phase) writes ahead at every rate and lets the receive side overrun; the
  transmit side goes on regardless (measured: the frames sent, judged by the
  CRC unit, are all there). But the receive buffer is one deep too: with a
  second frame queued behind the one shifting, frame k stands in it while k + 1
  shifts, and if k is not read before k + 1 completes, 20.2.7's overrun
  discards one. Measured on the resource under a live console at 115200 (the
  vendor's loop): a frame lost at every frame of 32, 64 or 128 core cycles in
  seven or eight runs of eight, in none at 256 or more - and no bound on an
  image's handlers, or on the dispatches above a preempted one, can be enforced
  here. So the host's receive loop keeps one frame in flight at every rate: the
  clock waits for the read, and a handler or a preemption is a gap on the bus.
  The price is the turn between two frames, at most 22 cycles a frame on SPI1
  and 32 on SPI2 at 144 MHz ("Bench findings"); a read that wants the wire's
  own rate names the engines, and they keep it.
- **A DMA-fed transmit with CRCEN set is followed by the CRC frame on the
  wire** (measured): the receive block's completion lands with BSY still up and
  RXNE rises once more after it - the hardware sends the CRC after the block's
  last datum with no CRCNEXT written, as the F1 lineage's own manual says and
  20.2.5 does not. TCRCR read while that frame shifts holds a value of the
  frame in flight; 20.4.7's "read when BSY is 0" is the rule.

## What each engine costs the core

The host decides nothing by cost; a program that names the engine may want to
know what it buys. On the engines a request costs the core their fixed cost,
E - `start()`, the launch of both channels, the receive channel's one interrupt
and the completion - whatever its length: the wire's time is the core's own.
Polled, it costs the core the whole request: a fixed part F and each frame's
time, the wire's frame or the loop's own turn, the longer. So the engines cost
the core fewer cycles from the length N at which F + N x frame reaches E, N =
ceil((E - F) / frame), and below it the loop does. Every figure was measured
through one and the same call, so that the call's own cycles cancel: E as an
engined request of 32 byte frames at /4 less its frames' time in the block (the
frame there the difference of a 256- and a 32-frame request over 224), for a
read and for a write; at every code each loop's frame as the difference of a
12- and a 4-frame polled line over 8, and F as the 4-frame line less its
frames, the line extrapolated to no frames; and N from those, which was then
walked at a read at /4 and /2 and a write at /2 - the fewest frames whose
polled line costs E - and judged against the arithmetic within what the
readings can tell. A polled request returns on a poll of its last wait, so each
reading stands up to one poll turn above the straight line - fourteen cycles at
most, and three more for the loop's closing branch - and the walked length is
that far from the line through the 4- and the 12-frame readings, levered by the
distance where it lies past the second: one frame for the read at /4, one or
two for the read at /2, two to four for the write at /2, whose 16-cycle frames
are walked to twice that length. That verdict judges the line's straightness
and none of the cost: E, F and the frame stand on both sides of it. The cost
has two verdicts of its own, against counts drawn over the release listing (an
instruction a cycle, a load or a taken branch two, a call or a return three,
the trap's entry and MRET as [platform.md](platform.md) measures them) with a
fifth of the count as the margin: E under 744 and 748 cycles for a read and a
write on the CH32V203, 900 and 883 on the CH32V303, in the builds with the
hardware prologue; and at every code a polled read's frame no shorter than its
wire and at most 30 cycles over it (the loop's turn with no wait and one poll
turn), a polled write's the wire's own from /4 down and at most 25 cycles at
/2, each within the 2.3 cycles two readings can tell. At 144 MHz, ten runs a
part, cycles:

| figure | CH32V203C8T6 (V4B) | CH32V303VCT6 (V4F) |
|---|---|---|
| E, SPI1, a read / a write | 601 / 608 | 669 to 685 / 645 to 664 |
| F, SPI1, a read / a write (at /4) | 296 / 317 | 256 / 265 to 268 |
| E, SPI2, a read / a write | 551 / 557 to 561 | 596 to 611 / 572 to 582 |
| F, SPI2, a read / a write (at /4) | 259 to 261 / 291 to 293 | 225 / 225 to 229 |

N, the frames from which the engines cost the core fewer cycles, byte frames, a
read / a write (byte frames alone were measured; 16-bit frames have no table
here, and at /2 and /4, where the loop's turn and not the wire sets the frame,
halving the byte figure would not give theirs):

| code | SPI1, V4B | SPI1, V4F | SPI2, V4B | SPI2, V4F |
|---|---|---|---|---|
| /2 | 11 / 19 | 13 to 14 / 23 to 25 | 6 / 9 | 7 to 8 / 11 |
| /4 | 6 / 10 | 10 to 11 / 12 to 13 | 4 / 5 | 5 / 6 |
| /8 | 4 / 5 | 6 / 6 to 7 | 2 / 3 | 3 / 3 |
| /16 | 3 / 3 | 3 / 3 to 4 | 2 / 2 | 2 / 2 |
| /32 | 2 / 2 | 2 / 2 | 1 / 1 | 1 / 1 |
| /64, /128, /256 | 1 / 1 | 1 / 1 | 1 / 1 | 1 / 1 |

Both tables are one image's per part, and a loop's placement moves them ("Bench
findings"): the V4F's SPI1 column is the image whose receive poll sits on a
word boundary; two bytes off one, N reads 15 to 17 / 24 to 26 at /2 and 9 to 10
/ 12 to 13 at /4 on the CH32V303CBT6. On the CH32V203C8T6 another image of the
same source reads E 608 / 614 and F 305 at /4 on SPI1.

In words: on SPI1, whose bus is HCLK, a single frame costs the core more polled
than on the engines at /64 and slower on both cores, while at /2 a read repays
the engines from 11 frames on the CH32V203 and 13 to 17 on the CH32V303 and a
write from 19 and 22 to 26; on SPI2, whose bus is half of HCLK and whose frames
are twice as long in core cycles at a code, a single frame at /32 and slower.
The table is SPI1's and SPI2's; SPI3 shares SPI2's bus and is not in it. The
arithmetic is advice: nothing in the code reads it, and a program that names
the engine where the loop would have been cheaper pays time, never correctness.
Through the arbiter a request on the engines also pays the post of
`TransferDone` and its dispatch, which E leaves out, so there N sits a little
higher. The V4F's E is the longer by its DMA vector, a naked trampoline over a
handler that saves the f-registers ([platform.md](platform.md)); its loops are
the quicker by a few cycles. A loop's figures move with where the image places
it, by up to one poll turn a frame ("Bench findings"; on the CH32V203C8T6 one
image reads the receive loop's frame on SPI1 at /4 in 8-bit frames 10 cycles
over the wire and another 19; on the CH32V303VCT6 14 and 10 to 11).

## Bench findings

The CH32V203C8T6 at 144 MHz of HCLK (PB2 = 144 MHz, PB1 = 72 MHz), with a strap
from PA7 to PA6 that makes SPI1's own MOSI its MISO; "both parts" adds the
CH32V303VCT6 or the CH32V303CBT6 as the line says. The CH32V303VCT6's own
findings follow in a section of their own, and the pair's - each part against
the other's `spi_peer` - in the one after it.

- **A starved receive channel loses a frame, and only the instance's vector
  hears it** (no wire). 1024 frames at /16 on SPI1's engines, and 256 bytes
  copied on DMA1's channel 1 at the receive channel's very_high right after
  `start()` returned - equal levels, the lower number winning every
  arbitration: the copy ran whole (1704 cycles) with neither SPI channel
  served, the frame standing in the transmit buffer was clocked out onto the
  unread one before it, and STATR read 0x42 (OVR) with the receive channel's
  count stuck at 1 and the transmit channel's at 0. With no interrupt of the
  block armed the request never ended (the reference, the same block alone,
  ended `spi_ok` after 131658 cycles); after `recover()` the next 256 bytes ran
  exact through the strap. So a host on the engines raises ERRIE with its two
  requests and ends such a block `spi_dma_fault` in `error_isr()`.
- **The clock is right on the pad that carries it.** SPI1 on its second column
  puts SCK on PB3, which is TIM2's channel 2 under that timer's partial remap,
  and the pad's own edges reach the capture input while the SPI drives it: at
  every one of the eight BR codes a 64-frame burst produced exactly 512 rising
  edges, the fastest (72 MHz of SCK counted by a 144 MHz timer) included.
- **The two instances' rate tables differ**, as their buses do: SPI1's ladder
  runs 72 MHz down to 562.5 kHz, SPI2's 36 MHz down to 281.25 kHz.
- **THE ENGINES RUN AT THE RATE ASKED** (no wire, both parts). A loop shares
  one clock at both ends and the edge count above is a count, so neither can
  tell a bus whose rate is not the tree's: a frame inside an engined block -
  the difference of a 2048- and a 256-frame block on the engines, neither
  buffer named, the best of three each - is timed on the core's counter, which
  counts HCLK, against its SCK periods at the instance's own bus over the
  division. The counter and SCK share HCLK, so no clock error enters; the
  difference was judged within one SCK period (where the first edge falls on
  the bus's divider) and two turns of the wait's poll (where the end is seen),
  22 cycles a turn by the release listing, on readings no tick and no console
  entry lengthened. SPI1 read 1000 thousandths at /4, /16 and /64 and in 16-bit
  frames at /4, SPI2 1000 at /2 and /16 (999 in some of twenty runs): the clock
  does not pause between frames while the engine refills (20.2.2), and each bus
  divides as the clock tree says. The polled path is never faster than its wire
  at the rate asked - SPI1 on its second column, 64 frames: 1220 cycles at /2
  against the wire's 1024, 2247 to 2273 at /4 against 2048, 131266 at /256
  against 131072 - nor is the polled ladder on the strap, one frame in flight
  at every code (30 cycles a frame at /2 against 16, 52 at /4 against 32, 2065
  at /256 against 2048).
- **THE HOST ABOVE THE WIRE**, on SPI1 with no engines, MISO floating, each
  line the best of 4 from a fresh tick (the wire's cycles a frame: 32 and 128
  for 8-bit frames at /4 and /16, 64 and 256 for 16-bit ones). A POLLED WRITE
  of 256 frames runs at the wire: 32, 128, 64 and 256 cycles a frame; the
  vendor's own loop on the same board (the EVT's 2Lines_FullDuplex shape,
  transcribed onto brio's crt and console) reads 39, 128, 64 and 256, and at /4
  in 8-bit frames LOSES A FRAME IN TWO RUNS OF FOUR with nothing live but the
  tick: a loop that refills on TXE whenever it can falls behind a 32-cycle
  frame (its turn is 39) and the receive side overruns. A POLLED RECEIVE, one
  frame in flight at every rate, is 42 and 138 cycles a frame in 8-bit frames
  at /4 and /16 (1.31 and 1.08 times the wire's frame, larger being slower), 84
  and 276 in 16-bit ones (1.31 and 1.08). No line takes an interrupt. What the
  turn costs at every rate is the `spi.frame` table, HCLK cycles a frame over
  the wire from 256 less 16 frames, the least of five runs with interrupts
  masked, SCK and MOSI at the medium class, on both parts:

  | over the wire, 144 MHz | /2 | /4 | /8 | /16 | /32 | /64 | /128 | /256 |
  |---|---|---|---|---|---|---|---|---|
  | CH32V203C8T6, SPI1, 8-bit, mode 0 | 14 | 10 | 14 | 10 | 14 | 10 | 14 | 10 |
  | CH32V203C8T6, SPI1, 8-bit, mode 1 | 14 | 22 | 14 | 22 | 14 | 22 | 14 | 22 |
  | CH32V203C8T6, SPI1, 16-bit, both modes | 16 | 20 | 16 | 20 | 16 | 20 | 16 | 20 |
  | CH32V203C8T6, SPI2, 8-bit, both modes | 20 | 30 | 22 | 20 | 30 | 22 | 20 | 30 |
  | CH32V203C8T6, SPI2, 16-bit, both modes | 24 | 30 | 28 | 24 | 30 | 28 | 24 | 30 |
  | CH32V303VCT6, SPI1, 8-bit, both modes | 18 | 11 | 18 | 17 | 15 | 20 | 21 | 14 |
  | CH32V303VCT6, SPI1, 16-bit, both modes | 17 | 15 | 14 | 21 | 17 | 18 | 20 | 15 |
  | CH32V303VCT6, SPI2, 8-bit, mode 0 | 26 | 20 | 28 | 20 | 28 | 20 | 28 | 20 |
  | CH32V303VCT6, SPI2, 8-bit, mode 1 | 26 | 32 | 28 | 32 | 28 | 32 | 28 | 32 |
  | CH32V303VCT6, SPI2, 16-bit, both modes | 28 | 24 | 28 | 24 | 28 | 24 | 28 | 24 |
  | CH32V303CBT6, SPI1, 8-bit, mode 0 | 10 | 13 | 16 | 22 | 14 | 18 | 16 | 22 |
  | CH32V303CBT6, SPI1, 8-bit, mode 1 | 20 | 14 | 16 | 22 | 24 | 18 | 16 | 22 |
  | CH32V303CBT6, SPI1, 16-bit, mode 0 | 10 | 21 | 18 | 20 | 14 | 22 | 18 | 20 |
  | CH32V303CBT6, SPI1, 16-bit, mode 1 | 20 | 22 | 18 | 20 | 24 | 22 | 18 | 20 |
  | CH32V303CBT6, SPI2, 8-bit, mode 0 | 25 | 20 | 28 | 20 | 28 | 20 | 28 | 20 |
  | CH32V303CBT6, SPI2, 8-bit, mode 1 | 26 | 32 | 28 | 32 | 28 | 32 | 28 | 32 |
  | CH32V303CBT6, SPI2, 16-bit, both modes | 28 | 24 | 28 | 24 | 28 | 24 | 28 | 24 |

  Modes 2 and 3, the same loops with the clock idle high, read as modes 0 and 1
  to the cycle at every code, width and instance on the CH32V203C8T6 and the
  CH32V303CBT6 (three runs on each).

  The wire's frame is the bits x the division x HCLK over the bus: 32 cycles at
  /4 on SPI1 in 8-bit frames, four times that on SPI2 in 16-bit ones. RXNE
  rises at the frame's end ("What the silicon does", above), so the turn shows
  at every rate and in both modes, no half bit hiding it. The figures step by a
  few cycles from code to code in no order of the rate, the same to a tenth of
  a cycle in three runs. SPI1's in 8-bit frames, on the CH32V303CBT6 and in one
  image on the CH32V203C8T6, follow one rule (the 16-bit loop and SPI2 are not
  known to, "Not covered yet"): A FRAME IS THE WIRE ROUNDED UP TO WHOLE TURNS
  OF THE POLL, the five instructions that wait for RXNE. On the CH32V303CBT6,
  SPI1 in 8-bit frames, a frame of W cycles on the wire takes K + P x
  ceil((W - 6) / P): P is the poll's turn, 9 cycles where its first
  instruction - the load of STATR, which the turn's branch comes back to - sits
  on a word boundary and 10 where it lies across two (a taken branch onto such
  an instruction costs the V4F one cycle more, [platform.md](platform.md)), and
  K is 16 while the wait is three turns or fewer and 19 or 20 beyond. WHERE THE
  IMAGE PUTS THE LOOP PICKS THE ROW among images of one source in mode 0 with
  the branch prediction on (the mode and corecfgr move it too, below): eight
  images of one program - two groupings of its parts, each as built and with
  the host's two polled functions moved onto the other placement - read 32.8 to
  34.5, 42.2 to 43.5, 81.5 to 82.5, 144.6 to 146.0, 270.6 to 271.5, 531.5 to
  532.5, 1044.1 to 1045.3 and 2060.7 to 2062.6 cycles a frame at /2 to /256
  with them on a word boundary (25 runs in four images; the rule's 34, 43, 82,
  145, 271, 532, 1045, 2062) and 24.5 to 26.3, 45.6 to 46.1, 79.7 to 80.1,
  149.6 to 151.3, 270.0 to 270.1, 529.7 to 530.3, 1039.7 to 1040.1 and 2069.0
  to 2071.3 two bytes off one (33 runs in four; 26, 46, 80, 150, 270, 530,
  1040, 2070), whichever grouping carries them. A cycle more a turn moves which
  poll sees the flag, not every frame by a cycle: the placement with the slower
  poll reads 8 cycles a frame less at /2 and 3 more at /4, and over the eight
  codes the two read alike, 16.6 and 16.3 cycles over the wire. So the table's
  CH32V303 rows for SPI1 in 8-bit frames are two placements and not two parts:
  the CH32V303VCT6's is the word-boundary rule to the cycle, the CH32V303CBT6's
  mode 0 row the other with one cell a cycle off, and its mode 1 row fits the
  same rule with the flag seen a cycle later, which costs one turn more at the
  two codes whose last poll meets the flag on its very cycle in mode 0, /2 and
  /32. This page's two readings of the CH32V303VCT6 are the two rows as well:
  43 and 145 cycles a frame at /4 and /16 in the table, 46 and 150 in the lines
  below. On the CH32V203C8T6 the rule holds with a turn of 11 cycles and one K
  at every code (29, 51, 84, 139, 271, 524, 1040 to 1042 and 2064 cycles a
  frame in that image, the poll on a word boundary), and placement moves its
  figures too: the same loop on SPI1 at /4 in 8-bit frames reads 10 cycles over
  the wire here and 19 there. THE V4F'S BRANCH PREDICTION IS IN THESE FIGURES,
  measured on the CH32V303CBT6 in the image whose loop lies two bytes off a
  word, with corecfgr as the crt leaves it and cleared as `main()`'s first
  instruction (ten runs): cleared, a frame takes 35, 47, 83, 143, 274 to 275,
  527, 1042 to 1043 and 2062 to 2063 cycles - a turn of 12 where it was 10, and
  one K, 23, at every code, so the three or four cycles K gains past a wait of
  three turns are the predictor's - and the /2 and /4 lines read the same in
  all ten runs, where with the prediction on the /2 lines take two or three
  values from run to run (a 4-frame read 379 or 385 cycles, a 12-frame write
  462 or 469). The fixed costs go the other way and further: E 909 cycles a
  read and 896 a write against 666 and 658, F 383 to 407 against 257 to 287
  ([platform.md](platform.md)). A POLLED REQUEST OF THREE BYTES - a command and
  two data, the D/C scripted, the select and the D/C on two pads - costs 232
  cycles above its wire time at /16 (the stopwatch's 28 inside), one byte 184,
  sixteen 224: the price of a DCS command. Of the four pin edges each is one
  BSHR or BCR store inline through `PinRef::set/clear` (pin.hpp forces the two
  verbs inline; as calls they cost the 3-byte request 25 cycles more,
  measured). On the CH32V303VCT6 - the V4F, the image built under ilp32f, the
  same program on the evaluation board's SPI1 pads with MISO undriven - the
  shapes land where the CH32V203C8T6's do: the polled write of 256 frames at
  32, 128, 64 and 256 cycles a frame; the polled receive at 46 and 150 cycles a
  frame in 8-bit frames (1.44 and 1.17 times the wire's frame), 86 and 276 in
  16-bit ones (1.34 and 1.08); the polled request of three bytes 213 cycles
  above its wire time at /16, one byte 171, sixteen 210; every line ended with
  status 0 and no overrun standing.
- **THE BEAT IS THE FRAME, on the strap** (ten runs): sixteen 16-bit frames
  over half-word aligned buffers ride both engines as half-words - byte-exact
  through the loop, ONE channel interrupt for the transaction and no SPI one;
  the same frames over buffers one byte off, which the engines cannot carry,
  are refused, `spi_rejected`, no interrupt at all and the in buffer untouched,
  and named polled they run in the loop, byte-exact.
- **A COMMAND PHASE IN THE LOOP, THE DATA ON THE ENGINES** (on the strap, ten
  runs): a command of one frame and one of 32 frames at /8 each run in the loop
  inside `start()`, and the 32 data frames after either ride the engines, one
  channel interrupt, the data exact through the loop.
- **THE ENGINE A REQUEST NAMES** (no wire, both parts, thirteen runs each): a
  dma request on the engineless host answered at once `spi_rejected`, its
  select's output latch untouched, CTLR1 not rewritten though the request asked
  for another mode, rate and width, the block idle - and the same request
  polled `spi_ok`, its select framing it. On the engined host ONE FRAME named
  dma at /2, /4 and /16 on SPI1, read at both levels of a port-held MISO and
  written: `start()` false, one channel interrupt, `spi_ok`, the frame read
  exact, nine of nine - at codes where the loop costs the core fewer cycles
  ("What each engine costs the core" above). THE REFUSALS, each from a block
  primed at mode 0 and /64 with the request at mode 3 and /8: 16-bit frames
  with the out buffer odd, with the in buffer odd, a command alone at an odd
  address, 16-bit frames over engines of `uint8_t`, and on the CH32V303's DMA1
  a byte run across 0x0801 0000 in flash, a run one byte past it, a half-word
  run one half-word past it and an in buffer running past the SRAM's 64 KB
  page - each `spi_rejected` with `start()` true, the select's and D/C's
  latches unmoved, CTLR1 as primed, no frame clocked, no request raised and no
  channel interrupt, and the next read on the engines exact after each. Runs
  ending at 0x0800 FFFF and starting at 0x0801 0000, bytes and half-words, ride
  DMA1 `spi_ok`, and the byte run across the boundary rides DMA2 on SPI3
  `spi_ok` (note (3)). A polled read of 256 frames at /4 and at /64 runs the
  loop on the engined host, no channel interrupt, and the same read at /4 with
  global interrupts masked, `spi_ok`: a polled request needs no vector.
- **THE COMMAND RULE, D/C'S EDGE AGAINST SCK'S** (both parts): SPI1 on its
  second column, TIM2 counting SCK's rising edges on PB3 and its channel 1
  capturing that count at D/C's edge on PA15, in mode 0. A command of 2 frames
  then 4 of data, named dma at /64 and at /8: one channel interrupt, D/C rising
  at exactly the 16th edge of 48 and falling before the first, the same as the
  polled run of that request; a 16-bit command at an odd address before aligned
  data, D/C at the 16th edge of 80, the data on the engines; a command alone of
  4 frames on the engines, one interrupt, D/C rising at the 32nd edge of 32, as
  polled.
- **WHEN A REQUEST ENDS THE WIRE HAS ENDED** (no wire, both parts, thirteen
  runs each). The SCK pad's input read on the first instruction after the end -
  after `start()` returned true, or in the vector on the line after the body
  answered true - in the four modes at /256 and /64, a read, a write and a
  command alone, polled and on the engines, through a select and through a null
  one, four times each: 192 of 192 at the mode's idle level on each engine and
  each instance (SPI1, SPI2, and SPI3 on the CH32V303VCT6), the select's latch
  high. What the reading can see: a request that ended half a bit early would
  leave SCK away from idle for that half bit in modes 0 and 2, 128 cycles on
  SPI1 at /256 and 256 on a PB1 instance, 32 and 64 at /64. The polled path
  reads the pad a few instructions after its last flag; the vector reads it 185
  to 190 cycles after SCK's last edge on SPI1 and 166 to 180 on SPI2 and SPI3,
  both cores (measured: the thread sampling the pad until the vector's stamp),
  so on a PB1 instance at /256 an early end would show and on SPI1 it would
  not. RXNE itself, sampled with the pad in a masked loop of 31 to 39 cycles a
  turn on the resource, came up after the last sample away from idle in every
  mode at both rates on every instance, ten runs on each part: one turn after
  it in most cases, two or three on the CH32V203C8T6's SPI1 at /64 (71 cycles
  in modes 0 and 2, 109 in modes 1 and 3, every run) and in a few runs of the
  CH32V303VCT6's instances (66 to 73, and once 118), BSY last seen up on that
  sample or a turn or two after it. The flag never leads the pad's return to
  idle, where an early end would show it up to half a bit, 256 cycles, ahead.
  The transmit-only tail, staged: 2048 polled writes of two frames an instance,
  the four modes at /256 and /64, STATR read on the instruction after
  `start()` - no OVR and no RXNE left on the CH32V203C8T6 or the CH32V303CBT6,
  ten runs each (the CH32X035 drops BSY before such a write's last frame lands
  and left one in 10 to 12 of 2048: [its SPI page](../ch32x035/spi.md)). The
  engined host empties the receive buffer and clears OVR before its engines
  start all the same, so a block never depends on what the last polled request
  left.
- **A POLLED WAIT THAT RUNS OUT ends `spi_stalled`** (both parts): a polled
  write of 16 frames started with SPI1's gate closed under the engine - every
  STATR load reading zero, so TXE never comes - returned `spi_stalled` after
  183949 to 183975 cycles on the CH32V203C8T6 and 167268 to 167305 on the
  CH32V303VCT6, over the budget's 16640 spins (16 frames of 8 bits at /64 of
  PB2, twice over, and 256): 11 and 10 cycles a spin of a loop of five
  instructions, and 12 and 9 in other layouts of the same loop (the STATR load,
  the bit test, the budget's decrement and test, the branch). The floor is five
  cycles a spin - the budget spent whole -; what the APB load adds on PB2 no
  written figure states. The next request on the closed gate stalled too, on
  its own budget; with the gate open the same request ran `spi_ok`. Ten runs a
  part.
- **THE NEXT REQUEST WITH NOTHING CALLED, AFTER A STALL** (no wire, ten runs a
  part, and against a far client, three runs a part). The stage is one a reset
  cures: the block's enable taken down under the host with the request's own
  word primed, so `start()` writes nothing on the way in (a changed word's
  disable and enable would raise SPE and cure it). With no wire, two frames
  left standing with RXNE and OVR up and MISO held high by its port; then a
  polled write of 16 frames, a polled read of 16, or a command phase run polled
  before a data block, MISO held low. Every one ended `spi_stalled` in 6341 to
  201277 cycles on the CH32V203C8T6 and 5381 to 167876 on the CH32V303VCT6, by
  the frames' budget, the select's latch high, and on `start()`'s return CTLR1
  held the applied word with SPE up in modes 0, 2 and 3, STATR read TXE alone
  and SCK stood at the mode's idle level. The next polled read and the next
  read on the engines each read all zeros: no frame left standing came back in
  front. With a far client armed: a stall in each of the four modes and in a
  command phase, each followed by a polled and by an engined window of 32
  frames at /64 (/8 behind the command phase), both ends exact. The reset
  itself, `recover()`'s whole call on an idle block, is 575 cycles on the
  CH32V203C8T6 and 551 to 554 on the CH32V303VCT6.
- **A REAL TRANSFER ERROR, AND THE NEXT REQUEST** (ten runs a part, and three
  against a far client). A channel is refused at the top of the SRAM region,
  0x2FFF F000, read or written ([dma.md](dma.md)), and on a read past the
  memory it can reach: a block whose out buffer ends at the last byte below
  0x2000 5000 on the CH32V203C8T6, or below 0x0807 8000 on the CH32V303VCT6,
  runs 16 frames and is refused mid-block. No address faulted the core, and
  neither board wedged. Each of the three - the mid-block one, the transmit
  channel's first beat and the receive channel's first - in modes 0 and 3: the
  vector's body answered true, `spi_dma_fault`, the select's latch high, both
  requests down and the enable standing, nothing reset in the vector; twelve
  runs of twelve then found a frame standing in the receive buffer. MISO moved
  from high to low after the fault, the next polled read and the next engined
  read each read all zeros, on SPI1 on DMA1. On the pair's instance the same
  three, then a window exact at both ends, twelve windows of twelve on SPI2
  (DMA1) on the CH32V203C8T6 and SPI3 (DMA2) on the CH32V303VCT6.
- **QUEUED BEHIND A FAILURE THROUGH `SpiBus`** (three runs a part): one client
  posting two requests from one dispatch, the first staged to stall or to fault
  mid-block, the second a window with its select in the Request. The replies
  came in order, `spi_stalled` or `spi_dma_fault` and then `spi_ok`, the second
  window exact at both ends, polled and on the engines, modes 0 and 3, four of
  four each way. Nothing called `recover()`.
- **THE TRANSMIT INTERRUPT ON A HOST**: SPI1 bare, no pad handed over, a vector
  writing the next frame on each TXE and silencing TXEIE after the last - 64
  frames at /64 in 65 entries, every frame out in order by the CRC unit's own
  sum (TCRCR 0x1E, the bitwise loop's), back to back: 32895 to 32897 cycles on
  the CH32V203C8T6 and 32887 to 32902 on the CH32V303VCT6 against the frames'
  32768, thirteen runs a part. The stream was judged against a run of 8 frames:
  the 56 frames more take their 56 frames' time within one SCK period and two
  turns of the wait's poll (114 cycles), on runs no tick and no console entry
  lengthened. `txe_interrupt()` and the resource's `isr()` reporting TXE under
  its enable are what it exercises - the host's own interrupt is its error line
  alone (`error_isr()`), this being the shape of a transmit-only stream with no
  reader, for a program that drives the resource itself.
- **THE WRITE-AHEAD ON THE RESOURCE, AND THE HOST UNDER THE SAME LOAD**: the
  vendor's write-ahead loop run on the resource at every code and width, 1024
  frames a run, eight runs a point under a console print in flight, loses a
  frame in seven or eight runs of eight at 32, 64 and 128 cycles a frame on
  both parts (four to seven at 16, where a run is too short to meet every
  interrupt) and in none at 256 and above; the host under the same load, both
  shapes of the polled loop, every code and width, finishes all sixty-four
  points with no overrun standing and `spi_ok`. ON A PB1 INSTANCE THE
  RESOURCE'S BOUNDARY MOVES ONE CODE (SPI2 at 72 MHz of bus under 144 of HCLK,
  both parts): five to eight runs of eight at 32, 64 and 128 cycles a frame -
  /2, /4 and /8 in 8-bit frames, /2 and /4 in 16-bit ones - and none at 256 and
  above; the host's sixty-four points finish the same way.
- **THE ENGINED TRANSACTION'S FIXED COST**, a write on SPI1's engines with MISO
  floating at 144 MHz: 503 cycles above the frames' own wire time at /4, 498 at
  /16, ONE interrupt (the receive channel's) - the launch 320 of it (the
  refusals' tests inside), the completion's handler 142 with its stamps
  ([dma.md](dma.md)). 256 frames at /4 are 8695 cycles against 8192 of SCK, at
  /16 33266 against 32768. What that fixed cost weighs against a polled
  transfer is "What each engine costs the core" above. On the CH32V303VCT6: 577
  to 580 cycles above the wire at /4 and 558 at /16, ONE interrupt - the launch
  395 to 398, the 64 KB test of both buffers inside, the completion's handler
  142 to 147 with its stamps - and 256 frames at /4 in 8769 cycles against
  8192, at /16 in 33326 against 32768. One run a part.
- **16-bit frames through the engines**: a 256-frame write of half-words in
  16897 cycles at /4 against 16384 of SCK (1.03 times the wire), and 66048 at
  /16 against 65536, one interrupt each. The CH32V303VCT6: 16949 cycles at /4
  (1.03) and 66099 at /16, one interrupt each.
- **THE TRANSMITTED DATA JUDGED WITH NO WIRE, by the CRC unit**: with CRCEN
  raised under SPE down, TCRCR accumulates every frame the shift register
  sends, so an engined write of 256 frames must leave there what a bitwise loop
  computes over the same buffer - and it did, 0x2E for 8-bit frames under the
  polynomial 0x07 and 0xEA0D for 16-bit ones under 0x1021: the half-word beat,
  and the order of the two bytes inside a frame, are the Request's. The CRC
  frame follows the block on the wire (above), and TCRCR read before it is out
  holds another number - 0x7D16 and 0x7E8B in two runs for the 16-bit block,
  0xEA0D once BSY is down. The CH32V303VCT6's TCRCR held the same 0x2E and
  0xEA0D, the CRC frame following the block there too.
- **THE STRAP IS CLEAN TO 36 MHz AND BREAKS AT 72.** Every BR code at /4 and
  slower carried 256 bytes byte-exact; /2 did not. Four kilobytes at /4 (36 MHz
  of SCK), sent as sixteen chunks, came back byte-exact.
- **The polled read on the strap takes no interrupt**: 32 frames byte-exact,
  SPI1's vector never entered; the four modes, both widths, both bit orders and
  the CRC are judged by a foreign client (the pair's section).
- **The mode fault takes the role away, and the chapter's way back wants
  nothing between its two steps** (twelve runs on each part, every attempt from
  a fresh fault with interrupts masked). Clearing SSI on a software-managed
  host raises MODF and the block loses MSTR and SPE with it (CTLR1 0x228, STATR
  0x22 at the fault), and the error reaches the instance's vector under ERRIE -
  one entry carrying the mode-fault bit. 20.2.7's "a read or write operation to
  STATR, then a write to CTLR1" clears the flag on the CH32V203C8T6 and on the
  CH32V303CBT6 with nothing between the STATR read and the CTLR1 write, and a
  write raising SPE takes after it; a second STATR read between the two changes
  nothing. A read of CTLR1 or of CTLR2 between them leaves MODF standing on the
  CH32V203C8T6, every time, and on the CH32V303CBT6 the flag clears all the
  same. The manual says nothing of the order. The shape WCH's own library
  documents (`SPI_I2S_GetFlagStatus` then `SPI_Cmd`, a read-modify-write of
  CTLR1) has that read in it; `clear_mode_fault()` reads CTLR1 before the STATR
  read and writes the value it kept, and clears the flag on both parts. While
  MODF stands, a CTLR1 write raising SPE does not take, so a demoted host
  cannot be re-enabled until the flag is down. Since MODF has taken SPE and
  MSTR with it, a demoted host must be reconfigured anyway, and the block's RCC
  reset pulse, which puts the flag down on both parts, is the first step of
  that.
- **CRCERR is the received CRC frame against RCRCR** (on the resource with no
  wire, MISO held by its port, one data frame and then CRCNEXT): with MISO held
  low the CRC frame read 0x00, which is the receive CRC of a zero frame, and no
  error; held high, the frame read 0xFF against an RCRCR of 0xF3, the CRC of
  the one 0xFF frame received under the polynomial 7, and CRCERR rose. A zero
  written into its bit with ones elsewhere put it down, and a one written into
  it left it down.
- **The one-wire line mode turns around on the same pad**: BIDIMODE with BIDIOE
  drives a frame out of MOSI, and clearing BIDIOE makes that same pad the
  receiver, with the clock running on either side of the turn.
- **The overrun is a level with a sequence, and 20.2.7's sequence holds** (both
  parts, ten runs each, on the resource with no wire): two frames at /32 with
  nothing read leave STATR at 0x43, RXNE and OVR with TXE. DATAR then STATR
  clears it, with a load before the DATAR or none: that STATR load, a
  microsecond after the read, reads 0x42, RXNE down and OVR still up, and the
  load after it 0x02. A zero written to the flag leaves 0x43. `clear_overrun()`
  and `flush_rx()` each leave 0x02 from both standing, and so does the tail of
  a polled write of sixteen frames at /8, whose answers overrun the buffer from
  the second frame on.
- **The high-speed read at 72 MHz of SCK on a strap** (SPI1's /2 over each
  board's own MOSI-MISO strap, 256 bytes polled, ten runs on each part,
  printed): on the CH32V203C8T6 255 of 256 wrong without HSRXEN, 127 of them
  one bit late, and none with it - the polled ladder clean to 36 MHz and broken
  at 72; on the CH32V303CBT6 none wrong without the mode, with HSRXEN and with
  HSRXEN2 on top, its die keeping HSRXEN2 and its ladder clean to 72 MHz; the
  CH32V203's class has no HSRXEN2 (20.4.10).
- **A starved receive channel ends its request** (ten runs a part): 1024 frames
  at /16 on the engines with an unpaced copy at the same level on a lower
  channel - the copy runs whole, a frame is lost, and the request ends, status
  `spi_dma_fault`, 2278 to 2298 cycles in on the CH32V303CBT6 against a bound
  of about 134000 (the reference block's 131725 cycles, the copy's 1745 and the
  derived slack) and 2132 cycles in every run on the CH32V203C8T6 against about
  133900 (131605 to 131623, 1689 and the slack); with nothing called the next
  256 bytes on the engines run `spi_ok`, read back exact.
- **THE CEILING ACROSS A CLOCK ROUND** (no wire: ten runs on the CH32V203C8T6,
  twenty on the CH32V303CBT6): SPI1 on its second column under a DynamicClock
  at 48 MHz with a ceiling of 400 kHz comes up clamped to /128 (375 kHz; /64
  would make 750), and sixteen frames asked at /2 run at /128 - 128 rising
  edges counted on PB3, in 16492 cycles on the CH32V203C8T6 and 16475 to 16486
  on the CH32V303CBT6 against the wire's 16384. The round to 144 MHz, where no
  division honours the ceiling (/256 makes 562.5 kHz), is REFUSED BEFORE THE
  SWITCH: the rate stays 48 MHz, the clamp /128, the next request as before. A
  `commit()` at 144 MHz with no `prepare()` leaves the clamp at /256 - never
  none, never the /128 of the rate left - and the request after it, on the 48
  MHz still in force, runs at /256: 128 edges, in 32969 or 32970 cycles on the
  CH32V203C8T6 and 32958 to 32970 on the CH32V303CBT6 against 32768.
  `fail_over()` to 144 MHz answers false and leaves /256 too, `commit()` at 48
  MHz puts /128 back (the request after it 16593 cycles, and 16574 to 16579),
  and a released host does not veto: with its ceiling still standing the round
  to 144 MHz is made.

### On the CH32V303VCT6

The single-board measurements of the SPI and of the I2S on WCH's evaluation
board at the same 144 MHz, over four jumper wires between SPI2's column and
SPI3's default one - PB12-PA15, PB13-PB3, PB14-PB4, PB15-PB5, each looked for
before it was used - which carry I2S2 to I2S3 as well; there is no strap on
SPI1's own pads.

- **The high-speed read** (above): at SPI2's /2, 36 MHz, 254 bytes of 256 wrong
  without HSRXEN, 253 of them one bit late, none with it, in 8282 core cycles
  for the block against the wire's 8192. SPI1's /2 is 72 MHz of SCK, reached
  here through SPI1's second column, whose pads are SPI3's default ones and so
  ride the same wires to SPI2 - and there the far end is SPI2 as a CLIENT on a
  72 MHz bus, taking a clock at its own bus rate: the host read 254 or 255
  bytes wrong with the mode and without it, and the client itself received 254
  to 256 wrong in some runs and none in another, so that pairing says nothing
  about the host's read. At /8 the same path is exact both ways.
- **The clock counted on PB3 at /2** - 72 MHz of SCK, half the counting timer's
  clock - came to between 233 and 369 of 512 edges in four runs on this board,
  where PB3 carries the jumper to PB13; every slower code counted exactly 512.
  The lost edges are this board's: the CH32V203C8T6 and the CH32V303CBT6, with
  nothing on PB3, counted all 512 at /2 (the CH32V303CBT6 in ten runs of ten),
  so a CH32V303's timer input takes 72 MHz of SCK whole.
- **Half-words through all four channels** (DMA1's 4 and 5 for SPI2, DMA2's 1
  and 2 for SPI3, every channel moving 16-bit items into 16-bit frames) against
  the same bytes as 8-bit frames, a 256-byte block each way, in core cycles: a
  16-bit frame 64.7 at /2 (the wire's 64), 128.7 at /4, 256.7 at /8 and 512.7
  at /16; a byte 32.3, 64.3, 128.3 and 256.3 cycles in either frame width. The
  engines add under one per cent to the wire at every rate, so a half-word
  frame halves the number of requests and costs nothing on the wire; the block
  was exact both ways at /4, /8 and /16 and at /2 with HSRXEN, and one bit late
  at /2 without it, in both widths.
- **THE LINKS NEVER BEAT THEIR WIRE**: SPI2 and SPI3 both divide PB1, so the
  link between them cannot tell a wrong bus; the host's run was timed on the
  core's counter in thousandths of the wire at PB1 over the division: blocks of
  256 frames 1005 at /4 and 1011 at /2 with HSRXEN; and with half-words 1011 at
  /2 in both widths, 1005 at /4, 1002 at /8 and 1001 at /16 - the 80 to 90
  cycles between the enable and the receive channel's completion inside every
  block, the wire's own time at every row. No block is shorter than its wire
  (the span holds every SCK period, on a shared clock); the excess is the
  block's fixed path.
- **The I2S face**, I2S2 against I2S3 on WS, CK and SD: every field of I2S_CFGR
  and I2SPR written and read back on both instances; Philips, MSB- and
  LSB-justified and PCM in both frames carrying 96 words word for word with the
  channel side flipping at every word where the standard has one; a 16-bit
  datum in a 32-bit channel in one access, 24- and 32-bit data in two, the
  24-bit datum's low byte reading zero in 48 of 48 second accesses; the roles
  swapped; a host RECEIVING from a client fed one datum ahead, stopped on the
  word 20.3.4.3 names; OVR on a receiver nobody read and UDR on a client
  transmitter nobody fed, each reaching its instance's vector under ERRIE, and
  TXE and RXNE through both vectors; and a block of 256 half-words at 48 kHz -
  2674 us, the frame rate's own - through I2S2's transmit request on DMA1's
  channel 5 and I2S3's receive request on DMA2's channel 1.
- **SPI1's I2SMOD reads back zero** on this part, whose datasheet gives the
  face to SPI2 and SPI3 alone.

### The pair: the CH32V203C8T6 and the CH32V303VCT6

Each board measured against the other's `spi_peer`, both at 144 MHz on their
crystals: the CH32V203C8T6's SPI2 (PB12..PB15) wired to the CH32V303VCT6's SPI3
on its second column (PA4, PC10, PC11, PC12), both selects hardware NSS pads,
over the pair's cable - SCK with 33 Ohm in series at each end and two grounds
of its own, MISO with 56 Ohm at the CH32V203C8T6's PB14, MOSI with 56 Ohm at
the CH32V303VCT6's PC12, the select on its own wire
([../boards/weact-ch32v203c8.md](../boards/weact-ch32v203c8.md),
[../boards/ch32v303-evt.md](../boards/ch32v303-evt.md)) - and every pad either
end drives on it at the MEDIUM slew class. The bounds were derived from the two
datasheets' SPI tables (the CH32V203's 4-25, the CH32V303's 4-27) and the
peer's loops: the far client's hearing judged at /4 and slower (a half period
holds the 20 ns SCK edge the tables allow into 30 pF), this end's read-back at
/8 and slower (the client's MISO valid 25 ns after its edge and the host's 5 ns
of setup inside the half period), the far POLLED run at /16 and slower for
8-bit frames and at /8 and slower for 16-bit ones (two of its turns inside a
frame). Ten runs each way.

- **THE ENGINE A REQUEST NAMES, judged by the far client** (both ways, thirteen
  runs each): one frame named dma at /8, /16 and /32 of PB1, read and written,
  `start()` false, the far client hearing the frame and this end reading its
  answer, six of six; 16-bit frames from an odd address started inside the
  select's window, the far client armed and selected, refused `spi_rejected` in
  all four modes with the far client counting nothing of it, and the 32-frame
  window after it exact at both ends; a command of four frames in the loop then
  28 data frames on the engines, in the four modes and both widths, every frame
  heard in order at the far client and the data's answers read exact, eight of
  eight; and a command alone of 32 frames on the engines, heard in order in the
  four modes.
- **THE LADDER, both ways, both host shapes**: the polled request and the
  engines (a request naming them, 64 frames) against the far client's DMA
  serve, and the polled request against its polled run, 64 frames a row - exact
  both ways at every code from /256 to /4 = 18 MHz, in both directions, the far
  run included at /4 (above its judged bound). At /2 = 36 MHz THE FAR CLIENT
  HEARS EVERY FRAME, on every shape and in both directions (sixty windows of 64
  frames each way over the twenty runs, printed - /2 is outside the tables' SCK
  edge), and THIS END READS ITS ANSWERS BACK ONE BIT LATE (0xC2 for 0x84 in the
  first frame: every frame's bits one place down, the frame before's last bit
  on top): the client's MISO is valid 25 ns after its edge (tV(SO)) and the
  host wants 5 ns of setup (tSU(MI)), 30 ns against the 13.9 ns of /2's half
  period - the silicon's answer timing, not the wire's. The high-speed read
  (HSRXEN, 20.4.10's late sample) brought it back exact on the CH32V303VCT6's
  host in 2 of 10 runs, on the CH32V203C8T6's in none. So the pair's ceiling
  for an exchange is /4, and its write reaches /2 (below). THE COST OF EACH
  HOST SHAPE beside the wire's (cycles a frame, 8-bit, the wire 8 x division x
  2; from the `start()` call to the completion, the engines' fixed cost spread
  over the 64 frames): the polled request 4128 on the CH32V203C8T6 and 4118 on
  the CH32V303VCT6 at /256 (the wire's 4096), 278 at /16 (256), 152 and 158 at
  /8 (128), 96 and 86 at /4 (64); the engines 263 to 264 at /16, 135 to 136 at
  /8 and 71 to 72 at /4 - the polled request at the wire plus its turn, the
  engines within their fixed cost of it at every code.
- **A HANDLER LONGER THAN A FRAME IS A GAP ON THE BUS** (both ways, fifteen
  runs each): TIM3's vector holding the core for some 340 to 380 cycles every
  720 (5 us) beside the polled receive loop at /8 of PB1, 128 cycles a frame,
  64 frames against the far client's DMA serve: ten windows of ten exact both
  ways, `spi_ok`, the peer's count right, OVR never standing. The window
  lengthens from 9770 to 15368 to 15502 cycles on the CH32V203C8T6 and from
  10131 to 10136 to 15370 to 15514 on the CH32V303VCT6, by what the arithmetic
  allows (2665 to 11800 and 2870 to 12212 cycles, the handler's length counted
  in its listing).
- **The extended exchange against a foreign unit**: 16-bit frames exact both
  ways on every shape and both far serves (report_extended); the CRC at both
  widths - CRC-8 (0x07) TCRCR 0x62 and RCRCR 0x5B, CRC-16 (0x8005) 0x5FB6 and
  0x2B13, each what a bitwise loop computes over what went and what came, the
  CRC frame read the far unit's own, CRCERR down at both ends, and a polynomial
  mismatch (0x07 here, 0x31 there) raising CRCERR at BOTH ends; and this end's
  WRITE shape - no in buffer, the transmit-only loop writing ahead - heard
  exact by a far client that only listens, polled and engined, both widths,
  judged at /16 and /4 where the far client's hearing is, and printed at /2,
  where every run was heard exact as well: the transmit path holds at 36 MHz
  where the answer path does not.
- **THE ROLES INVERT**: each chip's `SpiClient::exchange()` run under the far
  chip's host_burst answers one frame ahead, both ends agreeing frame for
  frame, in 8- and 16-bit frames, and hands its MISO back; each part's client
  in all four modes and both bit orders, answering, and in all four
  receive-only with its MISO dark.
- **THE PADS' SLEW CLASS, THROUGH THE CABLE: EVERY CLASS EXACT.** Each host's
  SCK and MOSI walked at the three classes in all four modes and both bit
  orders (8 of 8 at each class in every one of the twenty runs), each client's
  MISO likewise (3 of 3 bursts at each class, twenty runs), and each part's
  client ANSWERING in all four modes and both orders at the pair's class (ten
  runs on each part; sixty cells - 240 exchanges at /256, /64 and /8 on both
  far serves - none bad with the CH32V203C8T6 answering). Over loose wires of
  the same length, with neither the resistors nor the grounds beside SCK, a
  client's own answer edge reached its SCK and select inputs: the fast class
  broke every answer window at 281 kHz, and on the CH32V203C8T6's board even
  the slow class lost frames in modes 1 and 2 - the two modes whose answer
  changes while SCK is high and that sample on the falling edge (17 bad cells
  of the 60) - while a series resistor at that board's PB14 alone took it to no
  bad cell in 180. The pair runs every pad at the MEDIUM class: the two
  datasheets' I/O AC tables (the CH32V203's 4-21, the CH32V303's 4-23) give its
  edge as 25 ns at most into 50 pF, inside the 27.8 ns half period of /4, the
  top judged rung, where the slow class's 125 ns fits no rung above /32.
- **THE SELECT WIRE CARRIES THE OTHERS' TRANSIENTS.** Over loose wires, on the
  CH32V203C8T6 as a client, its NSS pad read high for an instant inside a
  window: a polled run that took one high read for the host's close ended after
  3 to 17 frames of 32 (and once a DMA serve after 10), while the SPI block's
  own NSS input never saw it (the serves it fed were exact). The client's runs
  therefore close only on two looks in a row reading the pad high, which ended
  it: no early close in the runs since.
- **A LATE FIRST ANSWER GOES INTO THE SHIFTER AT ONCE, AND THE CLIENT RESTARTS
  ITS FRAME THERE** (both parts as the far client, the same frames from each):
  an answer written inside the host's first frame comes out at the next bit -
  the first frame reads the shifter's leftover bit over the answer's top seven
  (0x36 for 0x6D) - and from there the client is ONE BIT behind the host both
  ways: every later answer one bit late (the frame before's last bit on top)
  and the window's last frame never completes (15 heard of 16, each wrong). It
  is not spi_link.hpp's "leftover, then one place late": a client too slow for
  its first answer corrupts the whole window on this silicon, which is why the
  preload (`enable(first)`, or a run started with the select high) is the rule.
- **MODF FROM A SECOND CHIP**: a host of the pair with its NSS pad the
  multi-host input, the far chip's ss_pulse pulling the shared select low: MODF
  set within the pulse (CTLR1 0x28 after it: MSTR and SPE gone, STATR 0x22),
  one entry of the instance's vector under ERRIE carrying the mode-fault bit,
  and `clear_mode_fault()` - 20.2.7's STATR read and CTLR1 write with nothing
  between them - putting it down (the CH32V203C8T6 as that host, the
  CH32V303CBT6's spi_peer pulling the select).
- **SSOE'S SELECT FALLS WITH THE FIRST FRAME, NOT WITH SPE**: a host with SSOE
  set keeps its NSS pad high under SPE until the first frame is written, drives
  it low from then to the disable, and the far client it frames carries sixteen
  frames exact both ways.
- **A HOST DEMOTED MID-TRANSACTION BY A SECOND DEVICE**: an engined write of
  2000 frames at /256 (57 ms) under a TIMED SpiBus (a per-bus timeout of 120
  ms), this host's NSS pad made the multi-host input under the engine, and the
  far chip's ss_pulse taking the select low 30 ms after its ack: MODF 24 ms
  into the transaction (the derived window 22 to 27: the far chip's 30 ms less
  this end's settle of 5 to 6 ms, each stamp a whole millisecond) - SPE and
  MSTR gone, so no frame comes back for the receive channel to count - and
  `error_isr()` ends the block there: the arbiter answered `spi_dma_fault` 24
  ms after the post, within a millisecond of MODF and long before the bus's
  timeout, and the next transaction ran `spi_ok` on the same arbiter, its
  `start()` paying the reset the fault owed, the block a software-selected host
  again with MODF down, the command channel answering. Ten runs each way
  between the CH32V203C8T6 and the CH32V303CBT6.
- **`commit()` UNDER A DYNAMICCLOCK**: the pair's host a user of a DynamicClock
  of 144, 96 and 48 MHz on the HSI's PLL, a ceiling of 6 MHz declared at
  init(), each switch's commit leaving the engine's bus at 72, 48 and 48 MHz
  and the ceiling at /16, /8 and /8 (4.5, 6 and 6 MHz) - each what the new bus
  makes it; and at every rate a request at /2 ran clamped to the ceiling, 32
  frames exact both ways against the far client in 9023 to 9062, 4977 to 5206
  and 2680 to 2719 cycles (the two parts together) against floors of 6144, 4096
  and 2048 - no bit shorter than HCLK over 6 MHz. Fourteen runs each way
  between the CH32V203C8T6 and the CH32V303CBT6. A select's setup of 40 us
  follows each switch, late by some 140 to 150 cycles whatever the rate (eleven
  runs on each part): the request longer than the same one without it by 151 or
  152 cycles over the 5760, 3840 and 1920 asked on the CH32V203C8T6, by 136 to
  144 on the CH32V303CBT6.
- **A SELECT'S SETUP AND THE CLOCK** (twenty runs on each part). A crystal's
  fall made by hand some 60 us into a setup of 250 us starts it again in full,
  326 to 331 us in all at the least, from 96 MHz and from the bare crystal, the
  request `spi_ok`. With the STK stopped the request is refused before anything
  moves: `spi_rejected`, the select never low, nothing received, and the same
  request served once the counter runs.
- **The rest, against a foreign client**: a bit-order mismatch an exact two-way
  reversal; a client that never drains keeps ONE frame and raises OVR; the
  select a real wire; a ten-second stress at 4.5 MHz, polled and engined in
  turn, 23 exchanges of 32 frames exact at both ends.

### This part as the desk's instrument: `spi_peer`

`ch32vx03/src/apps/spi_peer.cpp`, kind 0x05 of spi_link.hpp, ONE for the
stratum over `PeerLink<instance, column>`: SPI2 where the part has no SPI3,
SPI3 on its second column where it has. Its whole repertoire but mspi (no USART
of these parts reaches the link): the dark listener on the hardware NSS pad,
the exchange on the DMA engines by default and on the client's polled runs with
`spare_polled_pump`, the answer run alone, THE EXTENDED EXCHANGE whole (16-bit
frames, the CRC with CRCNEXT the store after the last answer's, receive-only
with MISO dark), sink_slow, ss_pulse and host_burst with its own NSS pad a GPIO
select, the clock on the 8 MHz crystal at 144 MHz so that its PB1 instance
takes a host's /2. What the silicon taught it: THE CORE LEAVES THE BUS TO THE
ENGINES inside a DMA serve - a core polling the select pad back to back starved
the receive channel on the CH32V303VCT6 (14 to 31 frames of 64 landed at 18
MHz), polling it once every 256 turns of an SRAM loop kept every frame
([dma.md](dma.md)); its answer line at the pair's medium slew class; the close
on two reads. The answer path never runs from a vector, so the CH32V303's float
tax does not reach it. Its polled run is the client's `exchange()`; its
measured ceiling behind the polled host is /4 on both parts (the ladder).

## Not covered yet

The version's page has the block's own list
([../wch/spi_v1.md](../wch/spi_v1.md)). What is this family's:

- **The suites on a board.** `test_wch_spi_v1` wants one wire, PA7 to PA6, on
  any part; `test_wch_i2s_v1` three on a CH32V303VC, PA15 to PB12, PB3 to PB13
  and PB5 to PB15.
- **The loops of this driver timed.** The costs above are of loops with the
  same waits; a frame's instructions are counted, not timed, in this form.
- **`Spi<2>` as a CLIENT under software management** (SSM with SSI driven low
  by the program instead of by the wire): the peer's select is a real wire
  here, so the software-selected client has no user.
- **The master clock on its pad, and a codec**: MCKOE is written and read back,
  and `claim_pads()` hands PC6 or PC7 to a host - but the evaluation board's
  PC6 carries the timers' wire, and no codec is on the desk.
- **The select's setup refused once the select has fallen** was staged on no
  chip. A setup of a tick or more, refused at `start()`, wants a rate under 256
  kHz, at which no console runs: it is judged on the CH32X035's counter
  ([../ch32x035/spi.md](../ch32x035/spi.md)).
- **The `spi.frame` table read by placement.** Each of its CH32V303 rows for
  SPI1 is one placement of the loop, in an image whose placement is on no
  record; one image has the loop two bytes off a word boundary on both parts,
  where the rule above gives the CH32V303VCT6 the other row. The table measured
  on each part in two images that differ in the placement of the host's two
  polled functions would put both rows under each part, and say whether the
  16-bit loop and SPI2's follow the same rule.
- **The receive loop's frame on SPI3**: SPI3 sits on PB1 as SPI2 does, and its
  row of the table wants the evaluation board's jumpers free; the pair's ladder
  reads 86 cycles a frame at /4 on it, in mode 0 and 8-bit frames.
- **What each engine costs the core on SPI3**: SPI1 and SPI2 were measured, and
  SPI3 shares SPI2's bus; the same measurement run on SPI3's host on the
  CH32V303, the pair's wires idle, would put its row in the table.
- **What HSRXEN2 buys on the CH32V303CBT6**: its die keeps the bit, and on its
  SPI1 strap at /2 the read is exact without the high-speed mode, with HSRXEN
  and with HSRXEN2 on top alike (Bench findings) - the strap is short enough
  that nothing needs the mode; a longer wire at 72 MHz, late without HSRXEN, is
  what would show what the second bit adds.
- **I2S3 on SPI3's second column**: the code is the SPI face's, measured as the
  pair's link; the audio face on it wants a far I2S end, and no chip on this
  desk is one.
- **SPI1's hardware NSS input and output on its own pad.** SPI1's select was
  never arranged in hardware: on the CH32V203C8T6's board PA4 is a free pad, on
  the CH32V303VCT6's it is the pair's SPI select wire. The CH32V203C8T6 driving
  SSOE's output on PA4, and a second host's select into it, would measure it.
- **The high-speed read across a reset**: HSCR reads zero with HSRXEN just
  written on both dies here, the bit write-only on them, so whether the RCC
  pulse takes the mode down is the manual's reset value and not a reading. A
  read at 36 MHz after a stall would measure it.
- **`Spi<n>::disable()`'s bounded waits**: no stage here reaches them, every
  stalled block reading SPE clear, and no reset of the host's goes through them.
  A block with SPE set whose BSY never falls would measure them, 13 108 polls
  each.
