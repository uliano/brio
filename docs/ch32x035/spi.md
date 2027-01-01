# SPI (CH32X035)

The SPI of the CH32X035 and the CH32X033 is version 1 of WCH's block, and its
driver and its document are the version's: **read
[../wch/spi_v1.md](../wch/spi_v1.md) first**, for the types and verbs, the
examples and every rule of calling. This page holds what these parts decide
around the block, and every figure measured on the CH32X035F8U6.

A program includes `ch32x035/spi.hpp` and writes `Spi<1>`, `SpiHost<1, pins,
...>`, `SpiClient<1, pins>` and `SpiPins`. A display on the DMA engines, its
commands in the loop and its pixels one block each:

```cpp
using Bus = brio::SpiHost<1, brio::spi1_default_pins,  // PA5 SCK, PA7 MOSI, PA6 MISO
                          brio::DmaTxEngine<3, uint8_t>, brio::DmaRxEngine<2, uint8_t>>;
if (!Bus::init(clock, 8'000'000)) { /* not even HCLK/256 honours the ceiling */ }
```

Three facts of this page decide whether it works: the engines on channel 3 to
transmit and 2 to receive, and on no other; their two vectors and `spi1`'s
bound; and a kernel that does not sleep while a block runs, which this family's
platform sees to ([dma.md](dma.md)).

## Documents of record

The CH32X035 reference manual V1.8 (ch. 16; table 8-4 for the pads, 8.3.2.1 for
SPI1_RM, 9.2.3 for the DMA requests, table 7-1 for the vector) and the
CH32X035/X033 datasheet V1.7 (table 2-1 for the pads, table 3-19 for the
timing, table 3-14 for the pads' speed). A section cited here by number alone
is the manual's.

Code: `ch32x035/spi.hpp`, the family's table and the names, over
[brio/ch32x035/afio.hpp](../../brio/ch32x035/afio.hpp) for the columns. Family
fixture: `test/family_ch32x035/spi.cpp` with the units that must not compile,
under `brio check ch32x035`: a pad this part shares with another driven, a
column whose pads it does not bond, an engine on another channel, one engine of
two, a beat wider than DATAR.

Suite: the version's, `test_wch_spi_v1`, which no CH32X035 has run. The figures
below come from programs written for this family, on the same sequences with
16-bit accesses to the registers.

## What this family decides

- **One instance**, on PB2, whose clock is HCLK: SCK reaches 24 MHz at 48.
- **`Config::high_speed_read` is on** unless the program says no: at /2 a
  client's answer has no timing margin without it ("What the silicon does").
- **`Config::open_drain`** is the one class these pads have: NSS, SCK and MOSI,
  never a client's MISO. The port has no speed and no open drain of its own.
- **A client answers most significant bit first**, in all four modes; one that
  would answer the other way round is refused, and a listener is not.
- **A polled write waits for its last frame** after BSY has fallen, BSY falling
  first here ("Bench findings").
- **`Placement`**, the host's last parameter, is where the polled loops run:
  `InFlash`, the default, or `InRam`, some 750 bytes of SRAM a host type
  ([platform.md](platform.md), "A handler in SRAM"). What each costs is "The
  host above the wire".

```cpp
using Bus = brio::SpiHost<1, brio::spi1_default_pins, brio::DmaTxEngine<3, uint8_t>,
                          brio::DmaRxEngine<2, uint8_t>, brio::InRam>;
```

A stall holds the core for its count of polls: 1 280 for sixteen frames at /16,
some 23 050 to 33 700 cycles from the flash and some 12 200 from SRAM, up to
about 0.7 ms at 48 MHz. At 187.5 kHz of HCLK, the bottom rung, a select's setup
of 187 us or more is a whole tick and is refused.

## What the silicon does

- **RXNE does not come half a bit early** (measured, below, and the `spi.frame`
  table under "The host above the wire"). 16.2.2 raises RXNE at "the last
  sample clock edge of the data word", which in CPHA = 0 is half a bit before
  the frame ends. On this silicon the flag comes with the frame's last edge: at
  the first STATR load that shows RXNE the SCK pad already reads its idle
  level, in all four modes, at /256 and /64, 8 and 16 bits, and the receive
  channel's completion flag the same; and a frame's dead bus from the flash is
  the same in modes 0 and 1 at every code, at /256 too, where that half bit is
  128 cycles and the loop's turn under 50. So when a request ends the wire has
  ended, on both engines, with no wait added for that edge (the bench findings,
  "When a request ends"). From SRAM the 16-bit figure is 8 cycles higher in
  mode 1 but at /2, where both modes read 14, the 8-bit one the same.
- **RXNE leads TXE by less than a load** (measured on the resource; the chapter
  does not order them). With a frame waiting behind the one shifting, frame k's
  end raises RXNE and moves frame k + 1 out of the buffer. Polled from SRAM, in
  all four modes, both widths, /8 to /256, over ten runs of 5 760 frame ends: a
  load saw RXNE with TXE still low at 5 583 of 57 600, and at every one of
  those the very next load, 2.2 cycles on, had TXE up; no load ever saw TXE
  alone. CPHA makes no difference (2 877 of 28 800 with CPHA = 0, 2 706 of 28
  800 with CPHA = 1), and the share at a rate goes with the frame's length
  against the poll's 6-cycle turn and not with the half bit: 17 to 32 of 120 a
  line at /256 in 8-bit frames, whose half bit is 128 cycles, and 17 to 30 at
  /128 in 16-bit ones, the same 2048 cycles of frame. So this die has not the
  CH32V006K8U6's gap in modes 1 and 3
  ([../ch32v00x/spi.md](../ch32v00x/spi.md), "RXNE does not say TXE"). No loop
  of the host rests on this; it is what a program writing ahead with the
  resource's verbs would need to know.
- **OVR does not clear as 16.2.7 says** (measured). The chapter: "Reading the
  data register and then reading the status register will eliminate this bit".
  On this die that order leaves it standing, through as many loads as follow,
  RXNE down. What clears it is a DATAR read after a STATR load that showed it,
  the buffer full or empty, at every gap tried from back to back to some 200
  cycles, from SRAM and from the flash. The register table's RW0 (16.3.3)
  clears nothing: a zero written leaves it up, and so does clearing SPE. It
  falls just after the read: of two loads back to back, DATAR then STATR, in
  compressed instructions, the second still reads it up and the load after that
  does not. Such a late load is itself a load that showed it, and in one
  sequence the next DATAR read then cleared a later overrun with no load
  between, so a program should not treat that read as a guarantee the flag was
  seen.
- **8 or 16 bits** (DFF), SCK = HCLK / 2^(BR+1), /2 to /256 (16.3.1), up to
  "half of FHCLK" (16.1): 24 MHz at 48, table 3-19's ceiling for both roles.
  Every bus of this series runs at HCLK, so HCLK is the reference.
- **The chapter's two mode numberings disagree** and neither is the Motorola
  one. Table 16-1 prints CPOL 0/1/1/1 and CPHA 0/0/0/1 for modes 0..3, a table
  no numbering produces; figures 16-2..16-9 number the modes CPHA first (mode 1
  = CPHA 0, CPOL 1; mode 2 = CPHA 1, CPOL 0). The driver's `SpiMode` is the
  Motorola numbering every stratum speaks, mode = CPOL x 2 + CPHA, written into
  the bits by name - and measured standard in all four.
- **Nothing is enable-protected** (measured): 16.3.1 says DFF and CRCEN "can
  only be written when SPE is 0" and that MSTR, CPOL, CPHA and LSBFIRST must
  not change "during communication", and a raw write to each of eight fields
  lands with SPE set (DFF, CRCEN, CPOL, CPHA, LSBFIRST, BR, MSTR, BIDIMODE).
  The driver's disable/enable pair is the only protection there is.
- **HSRXEN changes the ladder** (measured). 16.3.8 makes the bit a read enable
  for "CLK greater than or equal to 36MHz", "only valid when the clock is
  divided by 2" and "not readable"; 16.3.1's note on BR says that with it set
  "the SCK frequency is FHCLK/(BR+2)". 16.3.1 is right: with the bit set every
  code gives HCLK/(BR+2) - a second ladder /2, /3 .. /9 - and HSCR reads zero
  whatever was written. The two texts agree at BR = 000 alone.
- **At /2 a client's answer needs HSRXEN** (measured, and the datasheet's
  arithmetic). Table 3-19 gives a client's data valid up to 25 ns after its
  shifting edge, tV(SO), and the host 5 ns of setup, tSU(MI): 30 ns against the
  20.8 ns half period of 24 MHz, no margin. Against the CH32V006's client in
  mode 3, without the bit a 32-frame window on the engines read one frame's
  first bit as 1 where the client sent 0 in 29 of 70 windows on one image and 2
  of 70 on its twin, and with the bit none in 28; what the client hears is
  exact either way.
- **The select has three arrangements** (16.2.1): software (SSM, the level from
  SSI, the pad free), hardware output (SSOE), hardware input (a low level
  raises MODF and demotes a host). SSOE drives NSS low "when the SPI host sends
  output" - measured: low from the host's first frame and not at SPE, held low
  between frames, high again only when SPE clears. MODF - from a second chip's
  pulse on a hardware select, or from SSI cleared on a host whose select is
  software's, both causes 16.2.7 lists - clears MSTR and SPE (measured).
  16.2.7's way down is two steps, "a read or write operation to R16_SPI1_STATR,
  and then write R16_SPI1_CTLR1"; the chapter does not say whether another
  access to the block between them breaks the sequence, so `clear_mode_fault()`
  puts nothing there: it reads CTLR1 first, then STATR, then writes back the
  value it kept, and answers whether the flag went down.
- **ODEN** (16.3.2) makes NSS, SCK and MOSI open drain - the only open drain
  this series has outside the I2C (RM 8.3.1.1 gives the GPIO none), a client's
  MISO excepted. Measured: on a wire with no pull-up SCK never rises, and NSS
  comes back through the far end's pull-up.
- **CRC** (16.2.5): two calculators over the frames sent and received, CRCNEXT
  after the last data frame, CRCERR. Measured: TXCRCR over six frames sent is
  what a bitwise CRC-8 over the same polynomial computes, and RXCRCR over a
  foreign chip's eight frames is that of the frames that came.
- **The DMA requests are channels 2 (receive) and 3 (transmit)** (RM 9.2.3):
  the channel is the request. DATAR is sixteen bits, so a 16-bit frame is one
  half-word beat, from a half-word boundary only (9.3.6).
- **The client's restrictions, measured.** 16.2.3: "If transmitting in slave
  mode is required, CPOL needs to be set and configured as mode 2 or mode 3";
  16.3.1, of LSBFIRST: "LSB is only supported by SPI as host". Under the
  CH32V006's host this die receives exact in all four modes and both bit
  orders, answers exact in all four modes MSb first - the first restriction
  does not hold here, not even under the data that makes the CH32V006's client
  slip in modes 0 and 1 (a first answer bit of 1 with the host's MOSI low at
  the select's fall, measured exact in all four modes) - and LSb first its MISO
  never moves, in every mode: the second holds, for what a client sends. 16-bit
  frames and the CRC as a client, both ways, measured under the CH32V006's host
  (`spi_peer`, below).
- **As a client, it hears at every rate up to /2 and is read at /4 and slower**
  (three runs of that chip's own measurement, and its ladder): under that
  chip's host every pattern is heard exact at 12 and 24 MHz - a PRBS, MISO
  quiet low or high, MISO toggling under a quiet MOSI, modes 1 and 3 - and its
  answers are read exact to 12 MHz; at 24 MHz the far host reads them wrong
  whenever MISO toggles in modes 0 and 3, the timing budget of table 3-19 (25
  ns of a client's output valid time and 5 ns of the host's setup against a
  20.8 ns half period) not closing for a host without a high-speed read.
- **The pads are a column** (8.3.2.1, SPI1_RM[1:0]): 00 PA4/PA5/PA6/PA7 (NSS,
  SCK, MISO, MOSI), 01 PB21/PB15/PA8/PA9, 10 PA12/PA11/PA9/PA10, 11
  PC4/PC5/PC6/PC7. The QFN20 bonds the first column alone; the CH32X033F8P6
  bonds PA7 with PB0 on one pin (table 2-1, note 7), so a host's MOSI may not
  be driven there and the host on that column does not compile, where a
  client - MISO on PA6 - does. Table 8-4: a host's MISO a floating or pulled-up
  input, a client's SCK a floating input.
- **The pads have no speed field** (RM 8.3.1.1): port A's outputs reach 40 MHz
  at 50 pF (table 3-14), past the SPI's 24. ODEN is the one pad class an SPI
  has here.

## Bench findings

The CH32X035F8U6 at 48 MHz, its SPI1 on PA4..PA7. Where a second chip judges,
it is a CH32V006F8U6 running `spi_peer` from its HSI's PLL, its SPI1 on PC0,
PC5, PC6 and PC7, wired straight; "no wire" and "wireless" say that its client
was deselected. SCK and the counter that times it are both HCLK, so the HSI's
tolerance cancels, and a frame is judged to the instrument's excess in cycles.

- **The reset values are table 16-2's** (STATR 0x0002, CRCR 0x0007, the rest
  zero), a control word lands as spelled, and eight of eight CTLR1 fields take
  a write under SPE.
- **The engines run at the rate asked**: a frame inside an engined block, the
  difference of a 256- and a 32-frame block with the select high, is 997 to
  1011 thousandths of its SCK periods at /2, 999 to 1001 at every code from /4
  to /256, and 1000 to 1002 in 16-bit frames at /4, 999 to 1000 at /16, ten
  runs.
- **HSRXEN's rate**: 16 035 to 16 178, 24 035 to 24 071, 31 982 to 32 053, 39
  982 to 40 071, 47 982 to 48 053, 56 000 to 56 053, 64 000 to 64 071 and 71
  964 to 72 053 thousandths of a cycle an 8-bit frame at BR 0..7, the same ten
  runs - 8 x (BR + 2) cycles at every code, which meets the usual ladder of
  powers of two at BR 0 alone.
- **The waveforms, this chip as the analyser** (PA4..PA7 sampled through INDR
  every 25 cycles at /256, each data change filed under the SCK edge before it,
  the line read at the standard sampling edge, this host's frame written from
  inside the sampling loop - a frame written before it began had its first SCK
  edge in before the first sample in some runs, and the line's idle level
  unread): this host's SCK idles at CPOL and its MOSI changes on the standard
  edge and carries the frame in all four modes, alone and inside a block back
  to back; the CH32V006's host is the same in all four; this chip as a client
  drives its answer on the standard edge in all four MSb first, and LSb first
  its MISO never moves.
- **A mode change reaches SCK at the CTLR1 write** (every ordered pair of modes
  three times at /256 and at /2, the pad read through INDR): with SPE cleared
  the pad holds the old idle level; the word carrying the new CPOL, written
  with SPE still clear, moves it, and it stands there 50 us later with SPE up
  and no frame sent. The host's `start()` and `prime()` write that word before
  the select falls, so a window opens on the new idle level and a selected
  client sees no extra edge.
- **Against a foreign client** (the CH32V006): all four modes, both bit orders,
  on the peer's DMA serve and on its polled run - eight frames heard exact by
  the client every time, and its answers read exact by this host in modes 2 and
  3, the modes that client answers in (CPOL = 1, its RM 16.2.3; in modes 0 and
  1 it listens alone - its document, "THE ANSWERING CLIENT NEEDS CPOL = 1"); a
  bit-order mismatch an exact two-way reversal. And two of the client's frames
  clocked with nothing read leave OVR up and the first frame in the buffer, the
  third read next exact, 8 of 8 (the frame a loss keeps).
- **The ladder against the peer** (43 runs): the polled host and the engines
  exact at every code to /2 = 24 MHz against the peer's DMA serve, /2 with the
  high-speed read as the driver's default has it, in every run; the same window
  on the engines with the bit off, printed and not judged, read one frame wrong
  at this end in 3 of the 43, the client's own hearing exact in all of them.
  The peer's polled run is its own ceiling, exact to /8 behind both the polled
  host and the engines' back-to-back frames. HSRXEN's /3, /5 and /6 (16, 9.6
  and 8 MHz) exact on the engines.
- **The CH32V006 client's runs** (its driver's answer, exchange and receive
  runs, 32 frames of 8 and of 16 bits, under this end's polled loop - a gap
  after every frame - and back to back under the engines): every run exact to 6
  MHz under both hosts at both widths, and above that the runs' own ceilings
  from that chip's flash - the exchange to 12 MHz in 16-bit frames, the answer
  and receive runs to 12 MHz back to back and 24 MHz gapped in 8-bit frames and
  to 24 MHz in 16-bit ones; the cost and the cause of each in
  [../ch32v00x/spi.md](../ch32v00x/spi.md), "The client's runs". Those ceilings
  are the far client's code and not the wire's: its receive run, from SRAM,
  hears 24 MHz back to back.
- **The kernel over a second chip**: four transactions queued in one dispatch,
  one polled among three on the engines - one of those a command of four frames
  in the loop inside `start()` and its data block of four on the engines, one a
  command of eight alone on them - in one select window: four `spi_ok`, every
  byte read back by the far chip, in eighteen runs.
- **When a request ends, the wire has ended** (wireless, thirteen runs): the
  select rises after the last SCK edge, and `start()`'s true or `dma_isr()`'s
  true comes after it too. The SCK pad was read against the mode's idle level
  at the flag the end is read from - the first STATR load showing RXNE, the
  first INTFR load showing the receive channel's completion, one frame by hand
  with interrupts masked - and right after each request: on the instruction
  after `start()` returned true, in the vector after `dma_isr()` returned true;
  all four modes, /256 and /64, read and write, a select and a null one, both
  placements. At every flag the pad is at its idle level, zero polls to idle,
  and after every request too, 0 of 192 pairs. Half a bit is 128 cycles at /256
  and 32 at /64. That the pad shows the wire is read first: a loop that reads
  the pad alone, five instructions a turn, waits for the frame's first SCK
  edge, and saw it on every pass. A poll turn of the flag is then the frame's
  cycles from that edge over the polls counted, 26 to 37 cycles (66 polls at
  RXNE and 78 or 79 at the channel's flag at /256, 14 and 15 at /64), so an
  early flag would leave the pad off idle for some four polls at /256, and at
  /64 would be seen on most passes; from /32 up the instrument cannot see it.
  The vector reads the pad at most 364 to 488 cycles after the flag (each run's
  worst; the shortest is not printed), so its read is taken to prove the order
  alone, and the flag's read the timing. So the host adds no wait for the edge:
  the receive loop and the vector end at their flag, and the transmit-only
  loop's tail is the wait on TXE and then on BSY it needs to know the shifter
  is empty, the frames the loop wrote ahead having left it no other witness.
- **BSY falls before a polled write's last frame lands**: in mode 3 at /256 the
  transmit-only loop's OVR rose a few cycles after the STATR load that showed
  BSY low, between it and the tail's DATAR read, so the flag outlived the loop
  (STATR 0x42 after it, OVR and TXE); the next request on the engines then
  ended `spi_dma_fault` at its start through the overrun guard, and a block it
  left running ended later with SCK still moving - 16 to 48 of the 192 pairs in
  a run, in about half the runs. So the tail also waits for the frame's own
  mark in the receive buffer, OVR or a lone frame's RXNE, and the engined host
  empties the receive buffer and clears OVR before its engines start, ERRIE
  rising with the transmit request that starts the clock: 0 of 192 pairs in
  each of eleven runs with that. The tail staged, 2048 polled writes of two
  frames over both placements with STATR read right after `start()`: a tail
  that waited for BSY alone left a flag in 10 to 12 of them every run, all in
  modes 1 and 3 (CPHA = 1), and one that waits for the mark none in ten runs.
  The mark is a frame's own for one frame or two; of three and more the OVR
  that ends the wait is an earlier frame's, and what holds there is the time
  the wait's load and branch take, longer than the few cycles measured. That was
  measured at /256 and /64, and not at /2, where HSRXEN moves the sampling. A
  frame that lands later still is dropped by the polled read behind it, which
  empties the receiver before its first frame.
- **The SPI stack under the preemptive kernel** (120 verdicts, on each
  scheduler placement, the CH32V006's `spi_peer` its client, every data window
  in a CPOL = 1 mode its client answers in): the command channel, the matrix
  (modes 2 and 3, both widths, both bit orders), the ladders (the polled loop,
  five frames on the engines - each rung's way read at the DMA vector, the
  engines at every rung - and 32 frames on the engines, from /256 to /2), the
  arbiter under pressure (three requesters in one select window in mode 3: two
  on the engines, one of them with requests of one frame, and one polled):
  exact in three runs of the whole on each scheduler placement, and the ladders
  in fifteen runs more. The polled loop keeps one frame in flight, so a
  preemption longer than a frame is a gap on the bus and the bound on lost
  frames is zero: 2016 polled rungs on each placement in the ladders' eighteen
  runs, none not exact, the 3000-cycle preemption outlasting a frame at /64 and
  faster.
- **This chip as client** (the peer's `host_burst` at 1.5 MHz, 20 us between
  frames): received exact in all eight mode-order combinations; answered exact
  in the four MSb-first ones, and LSb first the far host read 0xFF or 0x00 - a
  line that does not move - in all four.
- **MODF from a second chip**: the peer's PC0 held low 2 ms demotes a host
  whose NSS is a hardware input 24 to 25 ms after the enable - judged no sooner
  than 22 ms, the earliest the peer's 30 ms wait less this end's 5 ms settle
  allows on the two HSIs' tolerances -, MSTR and SPE cleared, four of four;
  STATR 0x22 before `clear_mode_fault()`, 0x02 after it, the verb answering the
  flag down at its first call, once the pad has been high a millisecond.
- **MODF raised in software, and its clear** (wireless): the block reset, a
  host on software NSS at /64, SSI cleared - the fault and the demotion with
  nothing on any wire - and from that fresh fault, with interrupts masked,
  16.2.7's STATR read then CTLR1 write with nothing between them clears the
  flag, and a write raising SPE takes after it; `clear_mode_fault()` clears it
  too and says so. What a CTLR1 read, a CTLR2 read or a second STATR read
  between the two steps does is printed, each from a fresh fault, and judged
  nowhere: the verb does not depend on it.
- **A handler longer than a frame is a gap on the bus** (against the peer): the
  tick's handler dragged by an empty loop to hold main context off 1856 to 1888
  cycles, past three frames of 512, beside ten windows of 128 frames at /64:
  ten of ten exact both ways, `spi_ok`, the peer's count right, OVR never
  standing, in ten runs. A window lengthens by 1252 to 1296 cycles (71 423 to
  71 447 undragged, 72 699 to 72 723 dragged, one tick landing), where the
  arithmetic allows some 680 to 3860, computed from each run's figures.
- **The fetch**: the same bare transmit loop takes 20.0 cycles a frame at /2
  from the flash and 16.0, the wire, from SRAM. From the flash a loop's cost is
  a function of its address modulo four, the fetch's word: the host's polled
  functions, the same instructions moved half a word at a time through 8 bytes,
  took at offsets 0 and 4 47.8 to 48.0 cycles a frame at /2, 47.9 at /4 and
  148.0 to 148.4 at /16 for the receive loop and 24.0 at /2 for the
  transmit-only loop, and at offsets 2 and 6 43.8 to 44.0, 67.9 to 68.0, 171.8
  to 172.2 and 28.0: two values, nothing between them, half a word saving 4
  cycles on the receive turn at /2 and costing 20 at /4, 24 at /16 and 4 on the
  transmit-only loop. Code of four taken forward branches showed the same
  period (68 and 72 cycles, through 32 bytes), straight-line code and
  three-instruction loops none, and SRAM none within a cycle
  ([platform.md](platform.md), "A handler in SRAM"). A function under -Os with
  the compressed instructions is aligned to two bytes only, so the image's
  layout would pick the cost, and `-falign-loops` does nothing in a function
  optimized for size. The two polled functions are therefore `aligned(4)` in
  the flash, under `InFlash`: two bytes of padding at most, the cost the code's
  own. The host also offers the program its per-frame paths in SRAM, `InRam`,
  and the table below gives both placements. From SRAM the address modulo four
  decides too, by less: with the loops moved through 38 bytes, the receive
  loop's frame took 24.0 cycles at /2, 40.0 at /4 and 140.0 at /16 at one of
  the two, 26.0, 42.0 and 141.0 at the other, nothing between them, and the
  transmit-only loop 16.0 at both. The SRAM instances are not aligned, so the
  image's layout picks the value (the gap list).

### This part as the desk's instrument: `spi_peer`

`spi_peer` makes the CH32X035F8U6 the desk's SPI client for a CH32V006 under
measurement ([../ch32v00x/spi.md](../ch32v00x/spi.md)): spi_link's command
channel in band over SPI1's column 0 with the hardware select on PA4 (pulled
up), the dark listener, its answer windows in mode 0, the exchange served on
the DMA engines (channels 2 and 3, polled with no interrupt, the window read
off the NSS pad) or on the client's runs, the extended exchange whole - 16-bit
frames (the engines in half-word beats, the runs over `uint16_t`), the CRC on a
polled run (CRCNEXT set the instant the last answer is in the buffer, the
host's CRC frame taken as one more frame), a receive-only run with MISO
undriven -, `sink_slow`, `ss_pulse` on PA4 as a GPIO, `host_burst` with PA4 the
host's GPIO select (16-bit frames too); an answering exchange LSb first
refused, as `SpiClient` refuses it, and `mspi` refused (no USART of this
package reaches the wires). The voltage detector at 3.0 V gates the link pads
at boot; PB3 is never touched. What the far chip measured of this client:

- **The hardware select frames it**: every exchange the CH32V006 host clocked,
  in all four modes MSb first, on both serves, exact both ways; LSb first the
  client hears exact as a listener and the far host's LSb against its MSb is an
  exact two-way reversal. It took the far host's select low four times on
  command.
- **16-bit frames and the CRC**: sixteen 16-bit frames from the far host in
  every mode and 32 on its engines exact both ways; CRC-8 (0x07) and CRC-16
  (0x8005) over eight frames - this client's TXCRCR frame the bitwise CRC of
  its stream, its check of the host's CRC frame clear - and on two polynomials
  its CRCERR set.
- **The rate**: the DMA serve exact both ways at every code to 12 MHz behind
  the far host's polled loop and its engines, and at 24 MHz heard exact while
  the far host reads its answers wrong (What the silicon does: the read's
  timing budget); the receive engine alone, MISO undriven, to 24 MHz. The
  client's polled run - each answer reloaded on the TXE of the frame before it
  by code fetched from the flash - to 6 MHz behind a host with gaps between
  frames and to 3 MHz behind frames back to back (three runs).
- **As a host** (`host_burst`, one polled frame a request, 20 us apart, 1.5
  MHz): the CH32V006's client on its hardware NSS, answering in modes 2 and 3
  (the modes its driver admits an answering client in), read twelve frames
  exact MSb and LSb first, whatever its first answer bit, and eight 16-bit
  frames in mode 3, and this host read its answers exact.

### Refusals and the engines' ends

- **The busy check's refusal is `start()`'s returned value**, never a
  `status()` left for the transfer in flight (wireless, ten runs): 64 leads a
  run on the engines, 78 to 83 calls refused while one ran, in 6 to 11 rounds
  with the lead's end beside the refused call; none answered `spi_ok` with
  nothing received, and every lead read ended `spi_ok`.
- **The engines beside a busy core** (one run): 240 blocks of 240 ended; the /2
  frame 998 to 1001 thousandths of the wire with the completion polled in SRAM,
  997 to 1050 waited off the bus.
- **No slip against the peer** (one run, the CH32V006F8 on `spi_peer`): 10
  bursts of 8 frames a mode at HCLK / 256, all byte-exact, and the command
  channel answers after them.

### A select's setup the clock cannot time

Twenty runs. With the STK stopped the request is refused before anything moves:
`spi_rejected`, the D/C and the select where they stood, nothing received, and
the same request served once the counter runs. Over the 187-cycle tick of the
187.5 kHz rung the wait's judge takes 186 us and refuses 187 and 255.

## The host above the wire

What a transaction costs beyond its frames' time, measured at 48 MHz with the
select high, in one image for both placements - each line the best of three or
five, the console quiet, the figures the range over ten runs; a line going out
beside a measurement lengthens it, a 256-frame block at /2 lasting about what a
console character does at 115200, and the engines' frame at /2 read up to 1045
thousandths that way; `fixed` from a 32-frame transaction less 32 frames, one
call - a request built, the call, the wait on the completion - inside it. The
call's own cycles move with where its code sits (a zero-length request through
the two twins' copies of one call takes 236 to 240 and 232 to 236 cycles), so a
fixed cost is a figure of one image. The frame costs are not, bar the receive
turn's two values from SRAM (above):

| path | a frame, SRAM / flash | fixed, SRAM / flash | the wire a frame |
|---|---|---|---|
| the engines | the wire (997 to 1011 thousandths at /2, 999 to 1001 from /4 to /256) | 1116 to 1128 / 1240 to 1244 | 16 at /2, 32 at /4 |
| the receive loop | 23.9 / 47.9 to 48.0 at /2, 39.9 to 40.0 / 47.9 to 48.0 at /4, 139.9 to 140.1 / 148.0 to 148.1 at /16, 523.9 to 524.2 / 532.0 to 533.2 at /64 | 487 to 505 / 520 to 524 at /4 | 16, 32, 128, 512 |
| the transmit-only loop | 15.9 to 16.0 / 24.0 at /2, 31.9 to 32.0 / 32.0 at /4, 64.0 / 64.0 at /8, 128.0 / 128.0 at /16 | - | 16, 32, 64, 128 |
| a 3-frame polled request (a command and two data frames) | 994 / 1036 to 1044 in all at /16 | - | 384 |

- **The transmit-only loop** is seven instructions a frame with one taken
  branch, specialized on whether the out buffer exists (the dummy an
  immediate): from SRAM at the wire at every rate; from the flash at the wire
  at /4 and slower, its frame at /2 24.0, the fetch's bound (28.0 when the
  function sat half a word off, above).
- **The receive loop** keeps one frame in flight at every rate: the poll's last
  turn, the read and the write are the bus's dead time, and the table below is
  what that costs, `spi.frame` (best of five, interrupts masked, every code, 8
  and 16 bits, modes 0 and 1, ten runs within two cycles):

  | the frame over the wire | /2 | /4 | /8 | /16 | /32 | /64 | /128 | /256 |
  |---|---|---|---|---|---|---|---|---|
  | flash, 8-bit, modes 0 and 1 | 32 | 16 | 32 | 20 | 36 | 20 | 36 | 20 |
  | flash, 16-bit, modes 0 and 1 | 40 | 32 | 44 | 36 | 44 | 36 | 44 | 38 |
  | SRAM, 8-bit, modes 0 and 1 | 8 | 8 | 12 | 12 | 12 | 12 | 12 | 12 |
  | SRAM, 16-bit, mode 0 | 14 | 10 | 10 | 10 | 10 | 10 | 10 | 10 |
  | SRAM, 16-bit, mode 1 | 14 | 18 | 18 | 18 | 18 | 18 | 18 | 18 |

  The figure does not grow with the frame, so at a slow rate it is a small
  share of the wire: 20 cycles on 512 at /64 from the flash. At /2 and /4 it is
  what limits the rate: from the flash the loop's own turn, 48 cycles, is the
  frame at both. A long read that wants the wire's rate names the engines.
- **What `InRam` costs in SRAM** (the map, `.fast_text.brio`): some 750 bytes a
  host type - eight instances, the two widths with and without an out buffer of
  the transmit-only loop and the receive loop; under `InFlash`, nothing. Two
  host types on one instance (a plain and an engined host) carry two sets of
  loops.

## Which engine to name

The program names the engine; the host runs the request there at any length
([design/spi-bus.md](../design/spi-bus.md), "Two ways to run a request"). What
follows is guidance for that choice in core cycles; nothing in the code reads
it. On the engines a transaction costs the core a fixed E whatever its length -
`start()`, the launch, the one interrupt, the completion - and the wire is the
core's own; polled it costs a fixed part F and each frame: the wire's frame or
the loop's turn, the longer, the receive loop's dead bus with it. So the
engines cost the core less from the smallest count N with F + N x frame >= E,
and only E - F enters. It was measured as one difference - the engines'
32-frame block and a polled line's F, the intercept of a line of 8 frames and
one of 24, through one and the same call, so the call's own cycles cancel - on
the engined host of each placement, one for a read and one for a write, and the
length itself found, the fewest frames whose polled line costs E, and judged
against the arithmetic on the same figures within what the readings can tell. A
polled request returns on a poll of its last wait, so each reading stands up to
one poll turn above the straight line - 13 cycles from SRAM and 28 from the
flash by the two cost models ([platform.md](platform.md)), where a stall
measured 8.9 to 10.6 and 17.3 to 25.5 a poll - and the loop's closing branch is
one more predicted site, 3 or 4 cycles; the walked length is that far from the
line through the 8- and the 24-frame readings, levered by the distance where it
lies past the second: one frame for the reads in both placements, two for the
write at /2 from the flash and two or three from SRAM, where the frame is the
wire's 16 cycles. In every run the two were within one frame:

| measured (ten runs), SRAM / flash | E | F read /4 | F read /2 | F write /2 | E - F read | E - F written | from which length, read /4, read /2, write /2 |
|---|---|---|---|---|---|---|---|
| CH32X035F8U6 | 1116 to 1128 / 1240 to 1244 | 538 to 559 / 564 | 529 to 533 / 564 | 550 to 561 / 532 | 559 to 581 / 676 to 680 | 555 to 570 / 708 to 712 | 15, 25 to 26, 35 to 37 / 15, 15, 30 |

E takes several values from run to run of one flashed image: from the flash
1240 and 1244 in five runs each, from SRAM 1116 and 1120 in four each and 1124
and 1128 once each; what picks the value is not established ("Not covered
yet"). From SRAM the receive turn takes one of its two values by where the
image puts the loop ("Not covered yet"). The guidance at every code, in byte
frames, from those figures (a read's frame the wire plus `spi.frame`'s dead
bus, a write's the wire, the loop's turn at /2): the engines cost the core
fewer cycles than the loop from

| frames | /2 | /4 | /8 | /16 | /32 | /64 | /128 and slower |
|---|---|---|---|---|---|---|---|
| flash, read | 15 | 15 | 8 | 5 | 3 | 2 | 1 |
| flash, write | 30 | 23 | 12 | 6 | 3 | 2 | 1 |
| SRAM, read | 25 to 26 | 15 | 8 | 4 to 5 | 3 | 2 | 1 |
| SRAM, write | 35 to 37 | 18 | 9 | 5 | 3 | 2 | 1 |

In words: one frame costs the core less on the engines at /128 and slower in
either placement; at /2 the loop is the cheaper below 15 to 26 frames read and
30 to 37 written. The figures count core cycles alone: a request on the engines
also leaves the core free through the wire time, which a program that must keep
other work running needs whatever the count says, and E does not count the
arbiter's round trip (the gap list).

## The fault exits, the client's vector

- **The stalls, provoked**: a polled duplex request of 16 at /16 with SPI1 held
  in reset ends `spi_stalled` after 33 450 to 33 680 cycles from the flash and
  12 190 to 12 300 with the loops in SRAM - the count of 1 280 polls (16 x
  64 + 256) at 25.5 and 8.9 cycles a poll, less the reset below; the same with
  SPE taken down under the host, a write of sixteen (23 060 to 23 230, 12 200
  to 12 350; 17.3 and 9.0 a poll) and a command phase in the loop in front of a
  block on the engines (320 polls: 8 260 to 8 400, 4 260 to 4 380; 23 and 11 a
  poll), ten runs. Never under the polls' lowest time (5 120 cycles for sixteen
  frames, 1 280 for the command phase, each poll at four cycles), and the D/C
  and the select high after each. The host's own pulse lets the reset line go:
  CTLR1 reads 0x35C, SPE and MSTR up, RXNE and OVR down, and with no
  `recover()` the next polled request and the next on the engines are `spi_ok`,
  the latter with its one interrupt. Exact against a second chip, below.
- **The drain the reset goes without**: `Spi::disable()` costs 132 cycles on a
  block behind a closed gate, where SPE reads down and neither of its waits
  starts. Its two waits spend something only on a block with SPE up whose TXE
  or BSY never comes, each bounded by one count, 13 108 polls, for a host and
  for a client alike: at five cycles a poll, sixteen times the longest frame (16
  bits at /256, 4096 cycles) - no staging here reached them. A client whose host
  is slower than that is answered false. The drain gains nothing on this path:
  the select has been released, so a frame the reset cuts reaches no device,
  and the chapter asks it for a block that goes on working (16.2.7), not for one
  the RCC is about to reset. So a stall, an owed reset and `recover()` do not
  drain; `recover()` cuts the frame in flight, and answers false for a closed
  gate alone.
- **A closed gate is not cured**: with SPI1's gate shut the registers read a
  stale word (CTLR1 0x02, STATR 0x02), each request stalls on its own bound, 33
  410 to 33 580 cycles, and the reset behind it reaches nothing that stays. The
  gate opened, the block has lost its configuration, so the first request
  stalls once more and puts it back, and the next is `spi_ok`, with no
  `recover()`.
- **A real transfer error**: 9.2.1 promises TEIF for a reserved address, and it
  is the addresses just past a memory that give it: a block whose buffer starts
  at the end of the SRAM (0x20005000), read or written, and one reading or
  writing past the end of the flash (0x0000F800). The holes elsewhere in the
  map complete as ordinary blocks ([dma.md](dma.md)). The store past the flash
  was staged: on the receive channel the first frame's store falls there, one
  frame into a block of 32 at /256; on the transmit channel a buffer whose last
  eight bytes are the SRAM's stops the channel eight frames in. Either way
  `dma_isr()` answers true once, `spi_dma_fault`, the select released, no core
  fault, no wedge.
- **The reset the interrupt leaves to the next request**: about 1000 cycles
  with the host in the flash and 796 in seven runs of ten under `InRam` (about
  1000 in the others), the same function from the flash, read as a `prime()`
  with the reset owed (1336 to 1372, 1152 to 1364) against one with nothing
  owed (352 to 356, 348 to 356). The interrupt writes a byte and waits for
  nothing. The request that pays it is the next one that moves something: a
  refused or an empty one touches nothing and leaves the reset owed (CTLR2's
  ERRIE, set by hand after the fault, stands through a refused request and
  falls to the reset the next `prime()` pays).
- **The next request after a failure, against the second chip**: the exchange
  commanded first, then the host brought up and touched by nothing but the
  failure and the next request. The failed request frames PA1, a pad with no
  wire, the next one the peer's select, in mode 3, whose idle SCK the reset
  moves; 16 frames at /256, this end's read and the peer's report judged. Three
  stall paths and the two channels' transfer errors, each followed by a polled
  request and by one on the engines; the transfer error also with a caller
  framing its own select behind `prime()`; a stall and a transfer error with
  the loops in SRAM; and through `SpiBus`, two requests posted from one
  dispatch, the first failing: replies in order, the failure's code then
  `spi_ok`. Every next request exact both ways, 0 mismatches, in all ten runs
  of 22 cases. With the reset taken out every case fails, the sixteen frames of
  a next read all wrong behind a transfer error.
- **A polled request over a dead channel**: TIM1's compare request held on DMA
  channel 2 (its channel 1's row) leaves the receive channel dead - one stray
  item at its next enable, then nothing ([dma.md](dma.md)) - and a polled
  request of 64 on the engined host over it runs its loop to `spi_ok`, no
  channel touched and no channel interrupt: a polled request depends on
  neither. The engines over the same channel never claim a completion: the
  transmit side keeps clocking, the second frame overruns the unread first, and
  the guard the host raises with the block ends it `spi_dma_fault` from SPI1's
  vector, at once; with TIM1 reset and `recover()` run, both paths complete
  `spi_ok`.
- **The block's own transmit request outlives its gate while SPE stands**: SPE
  up as a host with nothing written - TXE standing - and TXDMAEN set with no
  channel enabled; channel 3's next block then moved 4 items with the block
  live, 1 with its gate closed alone, none with SPE cleared before the gate,
  none after `release()` - which clears SPE and closes the gate, with no reset.
- **The client from its vector**: the peer's host at 1.5 MHz, in bursts, served
  by spi1's vector - RXNEIE and TXEIE, the body `SpiClient::isr()`, the glue
  writing the next answer on TXE and taking the frame on RXNE - exact both ways
  in every combination the client admits (modes 0 to 3, MSb first): 25 entries
  for 12 frames (one a flag, the last TXE turning its enable off), no entry
  finding nothing, the longest body some 200 cycles with the measurement's
  stamps inside it.
- **The /2 frame and the core's poll**: the engined frame at /2 read 998 to
  1001 thousandths of the wire in 100 of 100 measurements with the completion
  flag polled in SRAM, and 995 to 1004 in 100 of 100 with the core waiting off
  the bus (`delay_us` on its own STK, the block's end stamped by the DMA
  vector) - the core's SRAM poll takes nothing measurable from the channels.
  (Sleeping through the block is no instrument here: in this die's Sleep the
  DMA moves nothing.)
- **Against the EVT** (counted, not run): the `2Lines_FullDuplex` host loop
  over WCH's library, compiled with this project's compiler at -Os, is 22
  instructions and four calls a frame (`SPI_I2S_GetFlagStatus` twice,
  `SendData`, `ReceiveData`), about 34 instructions with the callees' - at the
  three to four cycles an instruction this core's loops measure from the flash,
  some 100 to 140 cycles, three to four times the wire at /4, where brio's
  receive loop is 1.5 times it from the flash and 1.25 from SRAM. Its DMA
  example arms the transmit channel at VeryHigh and the receive one at High,
  the opposite of [the priority rule](../design/dma.md).

## Not covered yet

The version's page has the block's own list
([../wch/spi_v1.md](../wch/spi_v1.md)). What is this family's:

- **The suite on a board.** `test_wch_spi_v1` wants one wire, PA7 to PA6.
- **The loops of this driver timed.** The costs above are of loops with the
  same waits; the instructions of a frame are counted, not timed, in this form.
- `start()` and the engines' launch under `InRam`: declined - kept in the flash
  under either placement, since they run once a transaction and would take SRAM
  a host type for a cost a transaction, where the placed paths' is a cost a
  frame; a placement of their own waits for a program that needs those cycles.
- E counts the host's work and not the arbiter's: a completion on the engines
  adds a `TransferDone` posted from the vector and one dispatch of the arbiter,
  which a request answered inside `start()` does not, so near the guidance's
  count the engines cost a program more than the arithmetic says and the length
  sits a few frames later. Measuring it wants one request timed through the
  arbiter both ways; the guidance needs the order of magnitude only, which it
  has.
- **The receive turn's two values from SRAM**: `InRam` leaves the loops'
  instances aligned to two bytes, so the image's layout picks between 24.0 and
  26.0 cycles a frame at /2 (40.0 and 42.0 at /4), and the guidance above is
  the lower pair's, the default image's. Aligning the instances would fix the
  value; which one, and what it does to the other users of `InRam`, is not
  measured.
- The select's setup refused once the select has fallen was staged on no chip,
  nor is a request refused at 187.5 kHz itself, where no console runs: the
  judge is measured over that rung's tick (above).
- **The last 11 thousandths of the engines' frame at /2**: it read 997 to 1011
  with the console quiet, and the same rung measured 5 000 times over 998 to
  1002, so the engines hold the wire; 11 thousandths at /2 are 40 cycles over
  the 224 frames, what a turn of the wait for the completion (28 cycles) and
  the instruction in flight at the vector (12) put into one block's span and
  not the other's. Printing the two blocks' timings of each run would confirm
  that this is where the spread lives.
- **E's several values**: the engines' fixed cost reads, from the flash, 1240
  to 1244 cycles and from SRAM 1116 to 1128 from run to run of one image.
  Printing the 32-frame block's own timings and the completion vector's entry
  on each run would say which part moves.
- **This host's receive in mode 1 against an answering client**: the desk's
  CH32V006 client answers with CPOL = 1 only, so it was read in modes 2 and 3,
  and this chip's own client answers only under a host clocking a frame per
  request; this host's MOSI in mode 1 is the standard's. A client that answers
  in mode 1 at a frame per select - this chip as the peer of a third host -
  would read it.
- **The other columns and parts**: the other three columns compile on every
  part where they are bonded (`brio check ch32x035`); a board of each package
  would run them.
