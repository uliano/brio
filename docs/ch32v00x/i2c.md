# I2C (CH32V00x)

The I2C of the CH32V003 and the CH32V006 is version 1 of WCH's block, and its
driver and its document are the version's: **read
[../wch/i2c_v1.md](../wch/i2c_v1.md) first**, for the types and verbs, the
examples and every rule of calling. This page holds what these two parts decide
around the block, and every figure measured on one of them.

A program includes `ch32v00x/i2c.hpp` and writes `I2c<1>`, `I2cHost<1, pins,
...>`, `I2cClient<1, pins>` and `I2cPins`. The host on the default pads, and on
another column with its DMA engines:

```cpp
using Bus     = brio::I2cHost<1>;                      // PC2 SCL, PC1 SDA
using Engined = brio::I2cHost<1, brio::i2c1_pins_for(1),   // PD1 SCL, PD0 SDA
                              brio::DmaTxEngine<6>, brio::DmaRxEngine<7>>;
if (!Engined::init(clock)) { /* a clock under 8 MHz: no speed is legal */ }
```

Three facts of this page decide whether it works: resistors on both wires, for
a pad under the peripheral has no pull of its own; a core at 8 MHz or more; and
the engines on channel 6 to transmit and 7 to receive, and on no other.

## Documents of record

The CH32V00X reference manual V1.5 (ch. 15 for the block: 15.3 the host's
sequences, 15.4 the target's, 15.5 the errors, 15.8 the DMA, 15.10 the
registers; table 8-2 for the DMA requests), the CH32V003 reference manual V1.9
(ch. 13, the same chapter word for word, table 13-1), the CH32V006 datasheet
V2.0 (table 2-1-1 for the pads). A section cited here by number alone is the
first manual's.

Code: `ch32v00x/i2c.hpp`, the family's table and the names. Family fixture:
`test/family_ch32v00x/i2c.cpp` with the units that must not compile, under
`brio check ch32v00x`.

Suite: the version's, `test_wch_i2c_v1`, which neither part has run. The
figures below come from programs written for this family, on the host whose
sequences the version's driver keeps, with 16-bit accesses to the registers.

## What this family decides

- **One instance**, on PB1, whose clock is HCLK. FREQ takes 8 to 48 MHz
  (15.10.2), so below 8 MHz `init()` answers false.
- **No rise-time register and no SMBus bit**, on either part.
- **The pads are a column of the AFIO**, `i2c1_pins_for(code)`, and the two
  parts have different columns under the same codes ([pin.md](pin.md)). The
  default is PC2 and PC1 on both.
- **The event vector's body takes no placement**: a program that wants it in
  SRAM places its vector in `.fast_text`, which carries the inline body with it
  ([platform.md](platform.md), "A handler in SRAM"). A body in SRAM behind a
  vector in the flash would still pay the trip through the flash and its two
  wait states (RM 18.3.1).
- **The energy of `dma` is a part's own**: the CH32V006's Sleep lets the DMA
  work, the CH32V003's does not ("Which engine to name").

## What the silicon does

- **No rise-time register, on either part.** 15.3's prose names an
  "R16_I2C1_RTR" that table 15-1 does not list, and the CH32V003's 13.3 does
  the same against its table 13-1; both peripherals end at CKCFGR, and so do
  the vendor's own headers. The SCL timing is CCR under F/S and DUTY, and
  CTLR2.FREQ must hold the bus clock in MHz between 8 and 48 (15.10.2) - below
  8 MHz no speed is legal.
- **The CCR arithmetic is stated by the vendor's init and not by the register
  description.**
- **OADDR1's bit 14 is reserved** (measured): it reads back zero whatever is
  written.
- **CKCFGR and FREQ take a write with PE set** (measured): no lock behind the
  enable.
- **The DMA requests are channels 6 (transmit) and 7 (receive)**, table 8-2,
  and CTLR2.LAST makes the controller NACK the last byte a receive DMA block
  takes. 15.8 sets no length on a DMA transfer either way, and forbids ITBUFEN
  while DMA is used.
- **LAST's NACK follows the channel, and a channel's store does not clear BTF**
  (measured: STAR1 reads 0x0004 behind such a block's last store, BTF with TxE
  down). The NACK lands on the byte after the one the channel moved next to
  last, so a channel held off through the last byte's acknowledge leaves that
  byte acknowledged, and the target clocks one more out when the channel comes
  back. POS with ACK cleared behind ADDR's clear (15.10.1's note on POS) sets a
  read of two's NACK before any byte moves, so a read of two under DMAEN runs
  on them; a read of three or more has no such bit. 15.3 clears BTF by a read
  of STAR1 followed by a store into DATAR: a channel's store lets SCL go with
  no read before it, and once the channel has fallen behind a byte's end BTF
  stays up across the block's remaining bytes, until a START or a STOP.
- **The default pads** are SCL PC2 and SDA PC1 on both parts (table 2-1-1 of
  each datasheet; the remap columns are each part's own, pin.md). An
  alternate-function open-drain pad has no internal pull on this family: the
  pull-ups are the wire's.
- **A START into a line held low is answered ARLO** (measured): with a peer
  holding SDA low and no clock on the wire, the START comes back as arbitration
  lost at once, and the requester gets `i2c_arb_lost`. `start()` sets no such
  START: it answers the held line `i2c_line_held`.
- **A START into a tenure another controller is clocking waits for that
  tenure's STOP** (measured, raw, this peripheral a bystander at 100 kHz):
  stored 30 us behind the STOP that lets the peer's probe of an address nobody
  answers go, it raised no ARLO and no BERR, and SB rose 111 us after the
  store, behind the peer's STOP (SDA's last rise under a high SCL, 80 us after
  the store; eleven runs), the peer's tenure undisturbed (its probe ended
  `i2c_nack_addr`). With the store swept over a part of the peer's probe at
  100, 50 and 20 kHz (20 to 51 us behind that STOP, 30 to 123, 30 to 247), SB
  rose in all of 256 stores at each rate, four runs, wherever the store fell
  against the lines. So the two busy buses get two answers: a line held with no
  clock is answered ARLO, a live tenure is waited out. A tenure that ends with
  no STOP is the design page's case
  ([../design/i2c-bus.md](../design/i2c-bus.md), "A wire that is not free").
- **A client holding SCL is answered by nothing** (measured): the block has no
  clock-low time-out here, and a 45 ms stretch stands with no flag raised - the
  per-bus timeout is the only answer.
- **The client half raises STOPF on a STOP it was not addressed in**
  (measured): after the START and STOP `unstick()` puts on the wire by hand -
  no address byte completed, ACK clear - STOPF stands with nothing in flight,
  and with ITEVTEN up it re-enters the event vector without end until its
  sequence (a STAR1 read, then a CTLR1 write, 15.10.6) clears it.
- **A tenure completes before its STOP is on the wire.** The controller raises
  no flag when its own STOP has gone out: STOPF belongs to the client half. The
  host reports a tenure complete once it has requested the STOP and, except for
  a write whose end on the transmit engine finds BTF up, does not wait for the
  STOP to leave (read from the code). The STOP then goes out after the last bit
  and the STOP's own timing, later while a target stretches the clock after the
  last acknowledge (the bus's timing; not measured on this part). `start()`
  waits for it before it writes CTLR1. A block reset or pads given back in
  between let both lines rise together, which is no STOP. Measured: when the
  program on this part, right after writing six bytes as the host, initialized
  the same instance as a target without calling `release()` - the target's
  `init()` pulsing the block's reset under the STOP - the CH32X035's target
  reported no STOP behind the bytes in 7 runs of 20 and read its BUSY still
  standing. So `release()` waits for the STOP bit first, bounded by 5 ms as
  `start()` is; with that wait the same target saw the STOP behind the bytes in
  20 runs of 20. The host's `init()` and `recover()` reset the block without
  the wait: a program that turns the instance from a host into a target, or
  initializes its host again, calls the host's `release()` first.
- **BTF stands until the STOP or the repeated START is on the wire** (15.10.6:
  the hardware clears it "after initiating a start or stop event"). Measured
  raw, with the interrupt lines down, each requested at EVT8_2: at 100 kHz a
  STOP leaves BTF up 534 cycles and a repeated START 492, about one bit, and SB
  rises 234 cycles after BTF falls; at 400 kHz a STOP 234 and a repeated START
  168 to 270, one and a half to two and a quarter bits, and SB rises 66 or 169
  cycles after it. With the event line (ITEVTEN) up that is a vector entry, or
  more, for nothing.
- **A repeated START requested while a byte shifts survives that byte's NACK**
  (measured raw): the controller generates the Sr after the refused byte all
  the same, SB rising 834 cycles after AF at 100 kHz and 414 at 400 kHz (the
  far end a CH32 target); a CTLR1 store that clears START and sets STOP at the
  NACK leaves STOP standing over a master that holds the bus at 400 kHz (CTLR1
  0x201, STAR2 MSL, BUSY and TRA a millisecond later), while at 100 kHz the
  STOP alone goes out.

- **TxE stands at ADDR, and the first two bytes of a write load at once**
  (measured raw, both speeds): STAR1 reads 0x82 at ADDR and 0x80 after its
  clear. The first store goes through the data register into the empty shifter,
  the next read of STAR1 finds TxE up (no read found it down in 240 tenures),
  and the second store takes it down, STAR1 0x00, the byte waiting in the data
  register. Two stores with no read between them, and with one read whose
  answer is ignored, were byte-exact at the far end too.
- **BUSY is the wire's, and a STOP takes it down** (15.10.7: "low level exists
  in SDA or SCL"; measured): SCL low alone raises it, and it stands over both
  lines high until a STOP is seen ("A BUSY left standing", below). With PE
  clear BUSY reads 0, against 15.10.7's "still updated when the interface is
  disabled", and a START made with PE up, PE then cleared or the gate then shut
  over it, leaves nothing once the peripheral is back.

- **What those two bytes save** (measured): the one-byte index of a register
  read takes two entries, SB and ADDR, the second also requesting the repeated
  START; at 400 kHz 180 to 350 busy cycles a tenure against one entry a byte.

## Bench findings

Measured on the CH32V006K8U6 at 48 MHz, its bus on I2C1's remap code 011, PB5
SCL and PB6 SDA, against a CH32X035F8U6 running `twi_peer` (a peer firmware
that is a polled target, or a controller on command, told what to do over the
same two wires) on its PC16 and PC17, with a 1.5 kOhm resistor from each line
to that board's PB3. On the CH32V003F4P6, whose board's pads reached no peer,
only what needs no wire was measured.

- **The reset values are table 15-1's**, and both speeds resolve exactly at 48
  MHz (CCR 240 and 40).
- **Against the CH32X035** the four receive procedures, the vocabulary, the
  repeated START acknowledged and refused, the engines, the arbiter over the
  host, the two hosts and the raw sequences all held. A write to 0x7A and one
  to the general call were answered `i2c_rejected`, the peer's client,
  answering the general call, taking only the write to its own address that
  followed - one match, two bytes (ten runs).
- **An address of 0x78 to 0x7B never reaches the wire**: `start()` refuses it.
  So a correct program cannot reach what such a write's address byte, 1111
  0xx0, would be to this machine: a 10-bit header (CTLR1 and OADDR1 carry no
  controller addressing mode), which the driver ends `i2c_bus_error` in the
  address phase.
- **The rate asked, on the wire** (a tenure timed on the ticker's cycle count
  from `start()` to its completion, nine SCL periods a byte with the address's,
  START, STOP and the software inside, on the same HCLK that drives SCL): an
  8-byte write on the pump at about 95 kHz for 100 asked and 347 kHz for 400,
  on the engines a 16-byte write and read at about 97 kHz each and a 16-byte
  read at 368 or 369 kHz for 400. The bracket they were judged in: never above
  the divisor's rate, which CCR makes exactly at 48 MHz, but for half a period
  (a read's completion may come as its last clock rises); never below the same
  periods at their longest - each lengthened by the rise to the pad's
  guaranteed high, inside the I2C specification's largest rise time (1000 ns in
  Standard mode, 300 ns in Fast mode, UM10204), and the input's sampling - with
  the tenure's two ends and the peer's stretch at its address: 86.8 and 300.5
  kHz for the 8-byte write, 88.4 and 320.0 kHz for the 16-byte tenures. Each
  line's rise from the pad reads SCL 97 cycles and SDA 109 in every run, an
  upper bound: the count starts before the call that releases the pad.
- **A port read through its shut gate answers zero** (RM 3.4.7's PB2 enable):
  right after a reset nothing has opened port B, and the two lines would read
  low with the pull-ups on them. So a program opens the bus port's gate before
  it reads the lines itself.
- **A CH32X035 target stretches one byte late**: the CH32X035 holding every
  data byte of an 8-byte write for 2 ms lengthened the tenure by seven holds
  (14 ms), the address's and the first six bytes', the last two falling after
  the tenure; and asked for a read, it left one byte in its DATAR past this
  host's closing NACK in each of the two read tenures of a serve (a commanded
  spell as a target, reported afterwards), dropped by its `flush()`, the bytes
  read exact all the same.
- **Two controllers on one wire**, both STARTs released by one STOP: aimed at
  0x6B this host lost to the CH32X035's 0x2C and reported `i2c_arb_lost`, the
  peer's controller keeping the bus; aimed at 0x11 it kept the bus
  (`i2c_nack_addr`, nobody there) and the peer reported the loss. The two
  STARTs are set microseconds apart, so a round can miss the race: one set
  after the other has reached the wire waits for that tenure's STOP, and the
  wire carries two tenures, each a NACK on its address. In 18 runs none of 54
  rounds missed. A START set into the peer's 100 kHz tenure is held ("What the
  silicon does"): `start()`'s bounded BUSY wait met the peer's STOP and
  returned 96 or 97 us after the call, its own probe of nobody `i2c_nack_addr`
  and the peer's tenure undisturbed. A tenure that outlasts the wait is judged
  in "A BUSY left standing" below.
- **This board as the client of another chip's controller**, polled: written
  six bytes by the CH32X035's host, it answered its own address and took them
  byte-exact, with no STOP event among them and exactly one behind them, in 20
  runs of 20 - the far program releasing its host before it initializes its
  target. The START and STOP this board makes by hand before the tenure, which
  open and close the window the peer's controller starts in, raised one STOP
  event of their own ahead of the address match in every run. Its stretch is
  one byte late (two milliseconds after the first byte was left in DATAR, RxNE
  and BTF both up: the next byte in the shifter, SCL held). Read twice six
  bytes back to back, it served each run byte-exact as a transmitter, one byte
  standing in DATAR at each closing NACK, and `flush()` dropped both - the
  second read opened on its own first byte.
- **The client from its vectors**: the same two cases with the interrupt
  enables up, `service()` and `error_service()` the bodies of i2c1_ev and
  i2c1_er - six bytes written to it byte-exact (eight event entries: ADDR, six
  RxNE, STOPF), two reads of six served as a transmitter (each closing NACK on
  the error vector, `flush()` there dropping the byte asked beyond it, the
  second read opening on its own first byte), seventeen event entries and two
  error ones, no entry finding nothing; the event body 83 or 84 cycles on
  average at 48 MHz, 91 at most, stamped inside the vector.
- **The dead channel**: a timer's compare request raised by a match with no
  channel enabled, the timer's gate then closed with no reset - TIM1's channel
  3 on DMA channel 6, TIM2's channel 2 on channel 7 (table 8-2) - is held on
  this die: the channel takes one stray item at its next enable and serves
  nothing after it ([dma.md](dma.md)). The manual does not say so. A write of
  32 on the engines over the dead channel 6 and a read of 16 over the dead
  channel 7 never complete, the far end holding one byte of the write, the
  event vector entered twice (SB, ADDR) and never stormed - the event line is
  down for the DMA block - and no `i2c_ok` claimed, so only a bound outside the
  host answers them: under the arbiter the per-bus timeout and its `recover()`,
  and with no per-bus timeout nothing. Each completes intact once the timer is
  reset.
- **A block above the host's channels** (fifteen runs of eight rows a shape): a
  memory-to-memory block of 30000 words on channel 1 at very_high, which leaves
  the channels below it nothing until it ends, at 100 kHz, a read of four on
  the same host behind each tenure. A write of two or eight under it, and a
  write of eight caught at its third byte or followed by a read of two, land
  whole behind the block, `i2c_ok` in every row, the far end counting exactly
  what was asked: SCL stands at BTF with the event line down. Caught at its
  third byte, or with the interrupts masked across its end, a write's
  completion finds BTF up (taken on the event line instead, 39 to 82 event
  entries over a byte's time and `i2c_ok` over the refused byte in every row)
  and takes the end in its own entry, the event vector at two entries (SB,
  ADDR); its last byte refused is `i2c_nack_data` in every row, never `i2c_ok`.
  Reads of one, two and eight under it, and a read of eight caught at its third
  byte, are exact with the event vector at two entries, the far end giving what
  was asked: a read of two gave two, the next read starting on the third byte.
  A read of eight with the block starting on its seventh byte is exact and
  takes one byte more off the far end, 8 of 8 rows in every run, the next read
  starting a byte on. So a block that outranks the channels costs a write or a
  read only time, but for that window; a copy at its default `low` lies below
  them (the controller's rule, not staged at `low`).
- **The peripheral's own request does not outlive its gate**: a read stalled
  over that dead channel, RxNE and BTF standing under DMAEN, gave channel 7's
  next enable four items while the peripheral stayed live, and none once its
  gate was closed - with PE up or cleared - or after a `release()` that closed
  the gate and pulsed no reset. So on this part the reset pulse in `init()` and
  `release()` finds nothing of this peripheral's to clear. It stays because the
  release contract asks it of every DMA request on the chip, and a timer's
  request does outlive its gate.

### The repeated START: on the last byte's TxE, and the refusal

A write-then-read turns around on a repeated START, and the host requests it on
the TxE that says the last written byte went into the shifter: 15.10.1's START
bit repeats the start condition, and requested while a byte shifts it goes out
as that byte ends. 15.3 ends a write at EVT8_2 instead - "TxE=1, BTF=1", SCL
held low past the last acknowledge - and WCH's polled EEPROM example requests
its repeated START there; WCH's interrupt example requests it a byte earlier,
as this host does.

Measured here against the CH32X035 target, polled: one to four bytes written,
then four read, at 100 and 400 kHz, through the pump and through the engines -
the target counts and sums every written byte, the read is its pattern, and BTF
never enters the vector behind the pending START (the pump's tenure takes 7, 8,
9 and 10 entries at both speeds, a one-byte index's repeated START requested in
the entry that clears ADDR; under `I2cEngine::dma`, both halves on the engines,
five event entries and one completion of each DMA block, whatever the length
written).

No delivery depends on this order on this part. The polled master of WCH's EVT
library (the vendor's example package), its repeated START requested at BTF,
wrote a register index before reads at each speed and the CH32X035 took every
byte. The BTF order's loss was measured on the CH32V203C8T6 and the
CH32V303VCT6 ([../ch32vx03/i2c.md](../ch32vx03/i2c.md)), in three arrangements:
a target polled by the core that also serves the host lost the byte, a target
on the same chip served from its own vector did not, and a target polled on
another board did not. This part's one I2C cannot be both ends. What the order
buys here is the BTF entry it saves, and what it costs is below.

**The refusal.** The START is requested before the last byte's acknowledge is
known, so a NACK of that byte arrives with the START standing and is
`i2c_nack_data`. What the controller does next was measured raw (the vectors
dark, STAR1 polled with nothing written): it generates the repeated START all
the same - SB rises 834 cycles after AF at 100 kHz and 414 at 400 kHz. A CTLR1
store that clears START and sets STOP at the NACK races that generation: at 100
kHz the STOP alone goes out; at 400 kHz the controller is left with STOP
standing over a master that holds the bus (CTLR1 0x201, STAR2 MSL, BUSY and
TRA, a millisecond later). So the host touches nothing at the NACK: it waits
for the Sr's SB and closes the tenure with the one sequence EVT5 allows, the
address with the write bit and STOP requested behind it - a void write, Sr A P
on the wire - its ADDR cleared (or its own NACK taken) before the reply.
Measured, one to four bytes with the last refused, both speeds, under
`interrupt` and under `dma`: sixteen of sixteen `i2c_nack_data`, CTLR1 back to
PE alone and MSL clear within a millisecond (at 100 kHz the void write's STOP
still stands at the reply, CTLR1 0x201), and the next tenure on the same host -
a probe of the same address - completing on the wire: `i2c_nack_addr` in all
sixteen, the CH32X035 target keeping its acknowledge down after the refused
byte until its window closes, which refused the void write's address too. The
price of the order is the refusal's: one void write on the wire. An
acknowledged tenure pays for it only the SB entry's test of its phase.

### The first bytes of a write: at the entry that clears ADDR

15.3 draws two events behind ADDR's clear: EVT8_1, TxE up with the shifter and
the data register both empty, and EVT8, TxE up with the shifter full. The entry
that clears ADDR serves both, so what the pump would otherwise take in a TxE
entry each costs it a store. Fifteen runs:

- **The silicon, raw**: the flags of the bullet in "What the silicon does", and
  two bytes stored behind ADDR's clear byte-exact at the peer in all 240
  tenures of each of the three orders (TxE polled, one read ignored, back to
  back), half of them at each speed.
- **Entries, counted**: a write of 1, 2, 3, 4 takes 3, 3, 4 and 5 (SB, ADDR, a
  TxE a byte past the second, BTF), a 1 + 1 five (SB, ADDR with the index and
  the repeated START, SB, ADDR, RxNE) and a 2 + 1 six, at both speeds. One more
  would be the STAR1 read finding TxE down: it left no byte to the buffer
  vector in 180 tenures.
- **The STOP stays at BTF**: a write of 1 or 2 with its last byte refused is
  `i2c_nack_data`, never `i2c_ok`, the acknowledge being known before the STOP
  is requested.
- **The first byte refused, the second committed in the data register**:
  `i2c_nack_data`, the far end's count and sum holding the refused byte alone,
  so the committed one never goes out; STAR1 0x00 and CTLR1 back to PE a
  millisecond later. The pump's own write position is an internal cursor over
  the bytes stored, reported to nobody. No flush is needed: the next tenure's
  address store at SB replaces the byte. A stale byte going out as the address
  would change who answers. With the stale byte the peer's command address, the
  next write, aimed at nobody, is still `i2c_nack_addr`; with the stale byte
  nobody's address, the next write, a whole command frame to the peer, is
  `i2c_ok` and its acknowledgement reads back.

### A BUSY left standing over an idle wire

BUSY can stand over both lines high after a line went low and no STOP followed,
and 15.10.1 names SWRST for it: it "can reset the I2C module when the stop
condition is not detected on the bus but the bus bit is 1", having asked that
"the pin of the I2C bus is released and the bus is idle". `start()` takes it
behind a watch of both lines. Eighteen runs, each making every staging below
eight times, and ten more right behind a far board's reset, 28 runs in all.

**What brings a correct program to it**, no hand on the wire:

- **A client holding the clock past the per-bus timeout.** The arbiter's
  `recover()` takes SWRST under the low SCL, BUSY rises again over it, and the
  client lets go with no STOP. In every one of 56 rounds, half of them at each
  speed: the stretched request `i2c_timeout` at 20 ms, then both lines high
  with BUSY up, and the next request takes the reset and is on the wire, 262 us
  after its post at 100 kHz and 185 at 400. That costs one timeout, the
  stretched request's own.
- **The pull-ups restarted.** On this bench they hang from the CH32X035's PB3,
  which lets go in a reset: both lines fall and rise together with no STOP
  seen. BUSY stood over both lines high after 9 of 9 far-board resets (the
  tenth found the image just flashed, the peripheral not yet up), and the first
  request behind each was `i2c_ok` with one reset. A board restarted on a live
  bus, its pull-ups with it, is this case.

**What makes it by hand.** On the pads, BUSY standing over both lines high and
still two milliseconds later, every time (224 of 224 each): a START, then SDA
let go under a low SCL, then SCL; SCL alone low and let go, no START at all;
both lines low over `recover()`, SDA let go first; SCL low over `recover()`; a
START over the reset line and the peripheral brought up again. Not standing,
every time: SDA alone low and let go, which is a START and its STOP; both lines
low over `recover()` with SCL let go first, a STOP; PE down over a START, or
the gate shut, with no STOP, both reading 0 at the end; a real tenure cut
mid-byte by `recover()`. No read of 1, 2, 3, 4 or 16 bytes left it, on the pump
or on the engines at either speed (0 of 2240, BUSY read 300 us behind each).

**The watch.** BUSY found up at the end of `start()`'s wait for the STOP sends
it out of line, and each read of the wait also reads both lines. The reset is
taken when BUSY stood for the whole of its bound of 100 us and no read in that
time found either line low; one read would not do, since both lines read high
at some instant of any tenure. The assumption this rests on: **a foreign
controller's clock whose high phase is longer than the bound, a clock under 5
kHz, is taken for an idle wire.** SMBus's ceiling on that phase is 50 us.

A poll of the watch is 63 or 64 cycles, 1.3 us at 48 MHz (the bounds' section
below). A low phase shorter than that can fall between two reads, and a low
phase is what the watch looks for. At 100 kHz the low phase is 5 us, at 400 kHz
in DUTY 2 1.67 us, 80 cycles, so at both speeds every low phase holds a read
unless an interrupt lands there; a tick's entry, 220 cycles, can hide two low
phases at 400 kHz of the forty the bound spans.

A request posted into a tenure of the peer's controller longer than the bound,
the moment swept by 7 us, this request at 100 kHz, was staged so: at 100 and
400 kHz the peer writes 24 bytes that this board's own client half acknowledges
to the last, there being no third chip on the wire. At 20 kHz the peer probes
an address nobody answers, this peripheral a bystander. The bound ran out in
every round and **no reset was taken in 1920 of 1920 rounds** (twenty runs, 32
rounds at each of the three rates). The peer's tenure was whole in every one:
at 20 kHz it ended `i2c_nack_addr`, at 100 and 400 kHz its 24 bytes were all
taken here and it ended `i2c_ok`.

**What a request meets, both ways out**, at either speed:

- **The watch finds both lines high throughout: the reset, then the wire.**
  SWRST leaves CTLR1, CTLR2 and CKCFGR at zero (read back), so `start()` writes
  the timing, PE and the error line again. Over a BUSY staged by hand `start()`
  returns in at most 115 us (116 with a PE cycle for the other speed),
  answering false, the tenure then running in the vectors, and the probe is
  `i2c_ok` at most 224 us after the call at 100 kHz and 152 at 400, one reset
  counted, two event entries, BUSY down behind it: 224 of 224 at each speed
  over each of the two stagings. The derived bound is 245 and 172: the watch's
  100 us, its last poll, the call and the reset's stores under 10, and the
  probe's nine clocks at their longest with its two ends and the peer's stretch
  at the address. Through the arbiter, at 100 kHz, one reply, `i2c_ok`, 261 us
  after the post, no timeout spent, and the next request `i2c_ok` in 151 to
  154; the bound there is the raw one and the kernel's turn twice, the turn
  read in the same round on a request `start()` refuses with nothing on the
  wire.
- **A line seen low in the bound: no reset, and the request answered from the
  wire.** Behind each of the three tenures above the lines move inside the
  bound, and `start()` answers `i2c_bus_busy` with nothing on the wire, in all
  1920 rounds. In the 24-byte rounds this chip's own client half takes the
  peer's bytes from its event vector while the watch runs, and the host's body
  must not run there with no tenure of its own: its idle phase drops the event
  enables, the client half's next byte goes unread and its clock is held, and
  the watch then read a still, low line, `i2c_line_held`, in every round posted
  after the address.

**With no per-bus timeout**, staged:

- Over a BUSY left standing the request is `i2c_ok`, one reply, 260 to 262 us
  after its post, where the watch finds both lines high.
- A client holding the clock 45 ms and letting go cuts nothing, since no
  `recover()` runs: a write of two bytes is `i2c_ok` 45.5 ms after its post and
  no BUSY is left.
- A request posted right behind that reply, the client still holding SCL under
  the host's STOP, is answered `i2c_timeout` by `start()` ("The answer to a
  STOP held past its bound", below).
- A request into a foreign tenure that stands when it is made needs no timeout
  either: `start()` answers it `i2c_bus_busy` (above). A shared wire needs one
  all the same, for the foreign START that lands between `start()`'s read of
  the pads and its own.

**What takes it down**: a START and a STOP made by hand on the pads and SWRST,
224 of 224 each. Fifty milliseconds alone never do. A PE cycle reads it down,
224 of 224, and `start()` does not use it: with the reset taken out of
`start()`, a request whose speed change cycled PE over a BUSY left by a START
with no STOP stayed held, STAR2 reading 0 and no answer in 30 ms, in 15 runs of
15. `start()` takes SWRST before that PE cycle, so a program changing speed
does nothing.

### The two bounds of `start()` against their names

Eighteen runs. `stop_drain_us` is the bound on the last STOP, 5 ms, and
`bus_free_us` the one on BUSY, 100 us. The time is the ticker's cycle count
around the call, 20.8 ns a count, a read of it 57 cycles inside each figure, so
a figure reads high by that and never low. How far past its name a wait ends
holds `start()`'s own cost around it, the call into the cold watch and its last
poll.

| wait | named | measured at 48 MHz | how it was staged |
|---|---|---|---|
| free bus | 0 | 273 cycles on the ruler, 5.7 us | nothing standing: the two first looks |
| `bus_free_us` | 100 us | 5191 to 5301 cycles, 108 to 110 us | SCL held low from this board's pad |
| `bus_free_us` with the reset | 100 us | 5442 cycles, 113 us, the reset's stores 4 of them | BUSY over an idle wire |
| `stop_drain_us` | 5 ms | 240 267 to 240 308 cycles, 5005 or 5006 us | a client holding SCL 45 ms behind a write of two, both speeds; `start()` true with `i2c_timeout`, no START, no vector entered |

Less `start()`'s own 5.7 us the `bus_free_us` wait is 102 to 105 us at the name
of 100. A `start()` that runs out returns before most of what that 5.7 us
holds, so the figure at the name of 5000 is not reduced the same way. The poll
is out of line and cold, reached on a bus not free: 42 cycles waiting for the
STOP, 63 or 64 in the watch. On a free bus the two first looks are one load and
a branch each, with no counter read and no call (the host's cost, below).

**The wait reads what the counter moved**, each poll adding the difference, and
where the counter has restarted from zero (it counts up to its compare and
reloads, RM 6.5.4) what it counted since alone, so a bound spans ticks: the
stretch between the last poll and the restart is not credited, and the wait
ends later by at most one poll a tick. It reads a register and consults no
handler, so it holds with interrupts masked. A gap of a whole period between
two polls, a handler a millisecond long, is lost from the sum and the wait ends
later, never earlier.

**Before the ticker runs** nothing moves the counter, so the wait also spends a
budget, the time asked at eight cycles a poll, which a running counter always
beats (the loop is more than eight instructions, on a core that retires one a
cycle at most). With STE cleared by hand, timed on TIM2 at 2 us a count:
`bus_free_us` ends after its 600 polls in 722 or 724 us with SCL low and 726 or
728 us over an idle wire (on the CH32V006F8U6, thirteen runs), and
`stop_drain_us` after 30 000 polls in 26.3 ms. The wait ends in every case. A
program that calls `start()` before `Ticker::init()` has bounds that long.

### The answer to a STOP held past its bound

A client that stretches after a write's last acknowledge holds the host's STOP
in CTLR1, and a request behind it finds that STOP standing. When
`stop_drain_us` runs out `start()` answers that request itself: true,
`i2c_timeout` in `status()`, CTLR1 untouched, no vector. The arbiter replies
and takes its next request, and no `recover()` runs under the hold, so the STOP
stays requested and goes out when the client lets go. Nothing of the request
reached the wire, so it can be posted again.

| | post to reply | the next request, the hold over |
|---|---|---|
| a 20 ms per-bus timeout, the client holding 15 ms, 100 and 400 kHz | 5032 to 5034 us | on the wire, 150 to 154 us from its post at 100 kHz, 77 at 400 |
| no per-bus timeout, the client holding 45 ms, 100 and 400 kHz | 5032 or 5033 us | the same |

Eighteen runs, 12 rounds a run, all sound: CTLR1's STOP up, START down and BUSY
up at the reply, no reset, no vector, and behind the hold STOP and BUSY down
with nothing done. The kernel's own turn, read in the same round as the
post-to-reply of a request refused with nothing on the wire, is 29 us of it.

What a program sees of it: a client that stretches past 5 ms after a write
loses the request behind it to `i2c_timeout` however long the per-bus timeout
is, and that request's 5 ms are the dispatch's. A requester that posts again at
once meets the same bound until the client lets go, each try 5 ms of every
object's time. Requests waiting behind the tenure when its reply comes are each
answered in that one dispatch, 5 ms apiece: two behind a 15 ms hold, every
reply in 25.5 ms, and a queue of four holds the kernel 20 ms. A program with
such a client spaces its requests by the client's own time.

### The mechanism a request names

Four rows against the CH32X035's counting serve, each judged by its statuses,
its bytes, the peer's count and sum and the DMA vectors' entries, thirteen
runs, every one as written here:

- **`dma` at one byte**: a one-byte write, a one-byte read and a register read
  of 1 + 1, every half on the engines - one completion of the transmit DMA
  block a write half, one of the receive DMA block a read half - the bytes
  exact and no fault counted. A read of one byte rides the receive DMA block
  with its NACK prepared before the address and its STOP set in the ADDR entry,
  LAST clear: the controller NACKs it and the channel moves it, at 100 kHz and
  at 400.
- **`interrupt` at sixteen bytes** on the host with engines bound: no DMA
  vector entered, both channels' configuration word and count as `init()` left
  them, 17 event entries for the write and 17 for the read.
- **`dma` on the host with no engines**: `i2c_rejected` inside `start()`, the
  vector never entered, MSL clear, the peer seeing only the request that
  followed.
- **The edges under `dma`**: an address nobody answers is `i2c_nack_addr`
  writing and reading; a NACK on the third of six bytes written is
  `i2c_nack_data`, channel 6 put away and one fault counted; the next write
  `i2c_ok`, whole. An arbitration lost under `dma` is `i2c_arb_lost` with no
  transmit DMA block started or thrown away.

### Which engine to name

The host chooses nothing: the program names the mechanism of each request. On a
host with engines bound, either name delivers the same bytes, and the choice
costs time or energy. On the CH32V006K8U6, tenures with no tick inside
compared, the engines cost the core fewer cycles for a write from four bytes
and for a read from three, at both speeds; under that, name the interrupt.
**For a write-then-read, a short register read stays cheaper under
`interrupt`:** `dma` pays for two DMA blocks, so a register read of one byte
written and two read is 2092 cycles on the pump against 2731 at 400 kHz, and
the engines win from four bytes read behind the index. These figures are that
part's: none was taken on the CH32V003.

What each costs the core is its `busy`: the cycles outside the idle path's
windows ([../design/benchmark.md](../design/benchmark.md), "Busy"), the best of
eight tenures, over three runs. The lowest figure of a cell is a tenure with no
tick inside; a higher one holds a tick's entry:

| tenure | 400 kHz: pump, engines | 100 kHz: pump, engines |
|---|---|---|
| write 1 | 1308 to 1531, 1639 | 1447, 1778 |
| write 2 | 1317, 1639 or 1723 | 1401 or 1456, 1723 or 1778 |
| write 3 | 1646, 1778 or 2001 | 1785, 1917 |
| write 4 | 1936, 1778 | 2298, 1917 |
| read 1 | 1395, 1524 | 1476 or 1534, 1608 or 1663 |
| read 2 | 1428, 1554 | 1567, 1693 or 1916 |
| read 3 | 1871 or 2094, 1515 | 2010, 1654 |
| read 4 | 2191, 1515 | 2553, 1515 or 1654 |
| register read 1 + 1 | 2059, 2701 or 2924 | 2198, 2701 or 3063 |
| register read 1 + 2 | 2092, 2731 | 2454, 2731 or 3093 |
| register read 1 + 3 | 2535 or 2758, 2692 to 3100 | 2897, 2692 or 2915 |
| register read 1 + 4 | 2855 or 3078, 2692 | 3217, 2831 to 3015 |
| register read 1 + 16 | 6731, 2915 | 7316, 3277 |

The register read of 1 + 3 is 157 cycles in the pump's favour at 400 kHz (2535
against 2692), and at 100 kHz the engines are ahead (2897 against 2692 or
2915). A slope does not serve at the short lengths: a write's first two bytes
share an entry, so the pump's line is flat from one to two, and the engines'
line steps up by 139 cycles from the third byte at the same entries, which is
not explained.

Against the wire: `b`, the pump's busy cycles a byte between its 16- and
255-byte tenures, which holds each entry's trip and the stamps as well as its
body, is 294 cycles of a 1098-cycle byte at 400 kHz (a quarter of the core) and
311 of a 4338-cycle byte at 100 kHz (a fourteenth); the engines spend none a
byte.

**The energy is a part's own.** On the CH32V006 the Sleep lets the DMA work
(QingKe V2C), and `idle()` sleeps through a DMA block: `dma` costs no awake
time. On the CH32V003 it does not (measured, [dma.md](dma.md),
[../../brio/ch32v00x/parts/ch32v003.hpp](../../brio/ch32v00x/parts/ch32v003.hpp),
`sleep_stops_bus_masters`), and `idle()` does not sleep while a channel works
([../../brio/qingke/platform.hpp](../../brio/qingke/platform.hpp)): a half on
the engines keeps the core awake for its whole wire time - a 32-byte write at
400 kHz some 0.75 ms - where the pump would sleep between its entries, so on
that part `dma` buys core cycles at the price of a sleep.

### Two roles, the ACK kept, and a wire that is not free

The CH32V006, ten runs of each, the CH32X035F8 on `twi_peer` where a partner is
named.

- **Both roles of one instance under a dynamic clock** (no wire). The host's
  `commit()` re-times only a block it holds - its bus gate open and no target
  configured in it (`I2c<1>::holds_target()`: OADDR1, OADDR2's ENDUAL, CTLR1's
  ENGC, all zero from the RCC reset its `init()` starts from, 15.10.1, 15.10.3,
  15.10.4). With the client up and the host a clock user never brought up, a
  round to 24 MHz and back leaves CTLR1, CTLR2, CKCFGR and OADDR1 as the client
  wrote them; the host up, its own block is re-timed at each rung. A released
  host leaves its state idle, so its `prepare()` vetoes nothing and its
  `fail_over()` cuts nothing (from the code). A target given the own address
  0x00 and nothing else reads as no target, and a host's block made addressable
  by hand through the resource reads as one.
- **`flush()` keeps the ACK the program set** (against the partner): ACK
  lowered at the first of two reads of the peer's controller and `flush()` run
  at its closing NACK, the second address is refused; with ACK raised again
  after the flush the second read is answered and exact.  Not measured on the
  CH32V003.
- **A wire that is not free is answered by `start()`** (against the partner):
  the peer's held SDA, `i2c_line_held` within 2 ticks of the post, through the
  timed arbiter; a request into another controller's tenure, `i2c_bus_busy` ("A
  BUSY left standing over an idle wire", above).

### This part as another board's peer: `twi_peer`

`twi_peer` (ch32v00x/src/apps/twi_peer.cpp) is the CH32V006's peer on the
twi_link protocol, on I2C1's remap code 011 - SCL PB5, SDA PB6, wired to the
CH32X035, whose PB3 holds the pull-ups. Its target is polled
(`I2cClientOptions`, the three enables and the two PFIC lines left down) and
drops the byte it was asked beyond a closing NACK with `flush()`. It showed the
habits of this peripheral as a target, each measured from the far end:

- **A target transmitter is asked for one byte more than the controller
  takes**: at the closing NACK of a read a byte stands in DATAR, never clocked
  out; `flush()` drops it and the tally gives it back - 254 such drops counted,
  and no byte of a later read out of its place.
- **A refusal is a bit set in advance, and it stays**: with the acknowledge
  cleared for a refused byte, the far host's next probe of the same address
  inside the action's window was refused too (a device's NACK,
  `i2c_nack_addr`); the action's deadline and the re-init behind it put ACK
  back.
- **A counted serve ends on the wire at rest, never on a Stop.** Polled as a
  target transmitter, this peripheral raised no STOPF the loop saw after a read
  (its flush, a PE cycle, falls between the closing NACK and the Stop, so
  whether the Stop alone would raise it is not separated), and a count reached
  by reads alone never ended a serve that waited for a Stop. `twi_peer` ends a
  counted serve once its count has moved and both lines have stood high for
  forty microseconds: armed for eight bytes and 2000 ms, it is back in command
  mode 9 ms after the read, the eighth byte its own (ten runs).

### The host's cost

Every tenure shape on the CH32V006K8U6 against the CH32X035's `twi_peer`,
serving at 0x2C for a bounded window and holding its count of the bytes moved
against this side's (20 060 bytes at each speed, the counts and sums agreeing):
writes and reads of 1, 2, 3, 4, 16 and 255 bytes, the register read (one
written, a repeated START, 1, 2, 3, 4 and 16 read), the probe answered and not,
a write to the address nobody answers - through the pump and through the
engines (every request naming `I2cEngine::dma`), at both speeds. `wire` is the
bus's own time at the SCL period measured as the slope of two engined writes
(482 cycles at 100 kHz, 99.6 kHz; 122 at 400 kHz, 393 kHz). A wall under the
floor the configured timing sets - the tenure's clocks at the register's own
SCL period, less half a period - is refused as a fault of the instrument. `the
rest`, the wall less the wire, is the tenure's fixed cost. It holds the far
end's own answer (a polled target stretches the clock until its loop has taken
each step), and in the pump's column the instrument's share as well: a stamp
pair an entry (42 to 48 cycles of it charged to the body), an idle turn, a
ruler read. `x` is wall over wire. The vendor's column is the polled master of
WCH's EVT library (its `CheckEvent` loops, the EEPROM example's shape,
`ch32v00X_i2c.c`), built with this stratum's crt, clock, console and ruler and
run on the same board against the same peer, the CPU spinning through the whole
tenure, its wall ending once the STOP has gone out, with no stamp inside it. At
400 kHz:

| tenure | the pump: the rest (cycles), entries | WCH's library, polled: the rest (its busy is its wall) |
|---|---|---|
| write 1 | 1097 to 1102, 3 or 4 | 780 |
| write 16 | 1102, 18 | 797 |
| read 1 | 1165 to 1178, 3 | 707 |
| read 16 | 1462 to 1540, 17 or 18 | 741 |
| register read 1 + 1 | 1712 or 1725, 5 | 1221 |
| probe answered | 929, 2 | 572 |
| write 255 on the engines, x | 1.00 | 1.00 |

(An entry count is the I2C's two vectors, channels 6 and 7 and the tick: any
tenure may hold one of the tick's, the longer the likelier.)

- **`start()` is 190 cycles** (247 on the ruler, a read of it 57), with engines
  bound or not: the tenure copies the five fields its entries read and not the
  whole Request, the two waits' first looks are one load and a branch each on a
  free bus, with no counter read and no call, the address phase's control is
  one CTLR1 store and the event line one CTLR2 store; the refusal of `dma` on
  this host with no engines is a load and a compare. With engines bound the
  refusal folds away and the mechanism named is one store.
- **The pump's entry is 106 to 112 cycles a byte** (154 between the stamps, the
  slope between its 4- and 16-byte writes at 400 kHz with the one tick the
  longer holds taken out, 42 to 48 of them the stamps'), one entry a byte being
  this silicon's past a write's first two.
- **The engines** take a 255-byte write in four entries (SB, ADDR, the transmit
  DMA block's completion and BTF) and a read in three (SB, ADDR and the receive
  DMA block's completion), at x 1.00, the core busy 2 977 or 3 116 and 2 853
  cycles of 282 440 and 282 512 (the tick's entries inside them). Their fixed
  cost, wall less wire (no column of the table above), is over the pump's for a
  write of any length (1230 cycles against 1097 to 1102) and for a read of one
  (1293 against 1165 to 1178), and under it for a read of sixteen (1302 against
  1462 to 1540). That says when the tenure ends, not what the core pays: the
  core's cost is the busy cycles of "Which engine to name". The transmit DMA
  block's completion entry is the price of carrying a write half before a read:
  it hands the half back to the event vector for the BTF or the TxE that ends
  it.
- **The register read** (one byte written, the repeated START on its TxE in the
  entry that clears ADDR, one read) takes five entries and 1712 or 1725 cycles
  of fixed cost on the pump; under `dma`, both halves on the engines, seven
  entries and 1899.
- **Against WCH's library** the comparison is between two contracts: the polled
  loop's fixed cost is some 300 to 800 cycles under this host's and its CPU is
  the bus's for the whole tenure - 281 972 cycles for a 255-byte write at 400
  kHz, where this host's pump keeps the core busy for 75 786 to 75 899 of them
  and its engines for 2 977 or 3 116.

## Not covered yet

- **Anything of the version's driver on a board.** The suite is
  `test_wch_i2c_v1`: two wires, PC2 to PC3 and PC1 to PD0, on either part. Its
  first questions for these two: the first bytes behind ADDR, the two bounds
  and the closing of a refused byte with 32-bit accesses.
- **The CH32V003 against another board.** All that wants a peer was measured on
  the CH32V006, the same registers and the same manual text: the engines'
  costs, the repeated START, the client, the dead channel.
- **A foreign clock whose high phase is longer than 100 us**, taken for an idle
  wire, and one past 400 kHz, whose low phases reads can fall between. The
  peer's divider tops out at 85 us of high phase; a controller under 5 kHz
  would measure the first.
- **This peripheral at 400 kHz under a foreign clock**: the requests into
  another controller's tenure and the raw rows ran at 100 kHz.
- **A START pending behind a tenure that ends with no STOP**: a peer that
  resets its controller in the middle of a tenure would stage it.
- **What a START into a live tenure puts on the wire**: the flags and, at 100
  kHz, the peer's report measure it (held until the STOP, the peer
  undisturbed); the edges want a logic analyser.
- **The target's general call**: armed and read back, never clocked by another
  chip, since no brio host sends one.
- **The address phase's end on ADD10**, which `start()`'s refusal keeps off the
  wire: measured on the CH32V303VCT6 alone
  ([../ch32vx03/i2c.md](../ch32vx03/i2c.md)).
- **`unstick()` with a clock whose rate is not settled**: with the counter
  stopped `i2c_unstick_untimed` is measured (twenty runs on the CH32V006), with
  the rate not settled it is argued from the wait the two share.
- **A write-then-read ended behind a late channel whose last written byte is
  refused, and a write so ended whose target holds the clock**: measured on the
  CH32V203 and the CH32V303 ([../ch32vx03/i2c.md](../ch32vx03/i2c.md)), not
  here.
- **The vector's body in SRAM against the flash**: no figure on this family.
