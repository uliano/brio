# I2C (CH32X035)

The I2C of the CH32X035 and the CH32X033 is version 1 of WCH's block, and its
driver and its document are the version's: **read
[../wch/i2c_v1.md](../wch/i2c_v1.md) first**, for the types and verbs, the
examples and every rule of calling. This page holds what these parts decide
around the block, and every figure measured on one of them, all on the
CH32X035F8U6.

A program includes `ch32x035/i2c.hpp` and writes `I2c<1>`, `I2cHost<1, pins,
...>`, `I2cClient<1, pins>` and `I2cPins`. On the CH32X035F8, whose first
column is PC16 and PC17:

```cpp
using Bus     = brio::I2cHost<1>;                      // PC16 SCL, PC17 SDA on the F8
using PullUps = brio::Pin<'B', 3>;                     // the resistors' common end

PullUps::output(true);                                 // the bus rises, after the boot pin was read
if (!Bus::init(clock)) { /* no I2C on this die, a column taken, or a clock under 4 MHz */ }
```

Three facts of this page decide whether it works:

- **On the CH32X035F8, resistors to the supply on the default column send every
  power-up into WCH's boot loader.** PC17 is SDA there, and PC17 high at
  power-up selects the loader (the evaluation board's reference V1.3, section
  5: the chip "powers up and detects USB_P (PC17) high level to enter BOOT").
  The F8 has no other column off the debug port, so its pull-ups hang from a
  pad the program drives high once it runs, as above: 1.5 kOhm a line to PB3, a
  pad that floats from every reset. On a part whose column is not PC16/PC17 the
  resistors go to the supply as usual and the two `PullUps` lines drop out (the
  CH32X035R8, C8 and the CH32X033F8 default to PA10/PA11; PB3 is not bonded on
  every part, and the compiler says so).
- **The bus needs resistors of its own on any column**: a pad under the I2C's
  alternate function is open drain, and the chip's USB pull-up modes do not act
  under it (below).
- **`init()`'s answer read**, because on this series the block may be absent
  from a die. A program that goes on without it has every request answered
  `i2c_timeout`, if its arbiter has a timeout (read from the code: the bench
  die has the block).

## Documents of record

The CH32X035 reference manual V1.8 (15.3 for the host's event sequences and
figures 15-3 and 15-4, 15.4 for the target's, 15.5 for the errors, 15.6 for the
clock stretch, 15.9 for the registers; 8.2.8 and table 8-5 for the pads,
8.3.2.1 for I2C1_RM, 8.3.2.4 for the USB pads' pulls; figure 9-1 for the DMA
requests; table 7-1 for the vectors), the CH32X035/X033 datasheet V1.7 (table
2-1 with its notes 3 to 7, 1.4.16), and WCH's EVT library (`ch32x035_i2c.c` and
the two I2C examples) as the vendor's shape. A section cited here by number
alone is the manual's.

Code: `ch32x035/i2c.hpp`, the family's table and the names, the columns in
[brio/ch32x035/afio.hpp](../../brio/ch32x035/afio.hpp). Family fixture:
`test/family_ch32x035/i2c.cpp` with the units that must not compile, under
`brio check ch32x035`.

Suite: the version's, `test_wch_i2c_v1`, which no CH32X035 has run. The figures
below come from programs written for this family, on the host whose sequences
the version's driver keeps, with 16-bit accesses to the registers.

## What this family decides

- **One instance**, on PB1, whose clock is HCLK. FREQ takes 4 to 60 MHz
  (15.9.2), so below 4 MHz `init()` answers false.
- **The block asked for**: `I2c<1>::present()`, and both `init()`s, which
  refuse one that does not hold what they wrote.
- **No rise-time register; of the SMBus bits ENARP alone**, a verb with nothing
  behind it.
- **A column of the AFIO, taken only when free**: a column on the debug port's
  pads is refused by `init()` while the probe has them, and one on PC16/PC17
  while the USB transceiver has them (AFIO_CTLR's USB_IOEN, 8.3.2.4). One the
  package does not bring out, or joins with another pad, does not compile.
- **No open-drain GPIO**: `unstick()` pulls a line low by making its pad an
  output and lets it go by making it an input.
- **Channels 6 and 7 are USART2's too**: one owner a channel
  ([../design/dma.md](../design/dma.md)).
- **Where the event vector's body lives** is the host's last parameter,
  `InFlash` or `InRam` ("The host's cost").
- **The core stays awake under `dma`**: on this series the Sleep stalls the DMA
  ("Which engine to name").

## What the silicon does

- **The peripheral may not be there.** The datasheet withdraws the I2C - and
  the ADC's channels 3, 7, 11 and 15 - from every lot "with a 0 in the
  penultimate 5 digits of the lot number" (table 2-1's note 3, 1.4.16's note),
  and no register names a die's lot. The driver asks the peripheral:
  `I2c<1>::present()` writes CKCFGR with PE clear and reads it back, and both
  `init()`s refuse one that does not hold what they wrote. On the bench die
  (its marking unreadable) it is there (measured, below).
- **Two vectors**: the events are table 7-1's entry 30, the errors 31.
- **No rise-time register.** Table 15-1 ends at CKCFGR (0x1C) and so does the
  chapter's prose; the word after it holds nothing written to it (measured).
  The SCL timing is CTLR2.FREQ and CKCFGR: FREQ "must be set between 000100b
  and 111100b", 4 to 60 MHz (15.9.2), and every bus of the series runs at HCLK,
  whose ceiling is 48 MHz. So only the window's floor is ever reached: an HCLK
  of 3 MHz or less, the bottom of the HPRE ladder, has no legal timing.
- **The CCR arithmetic is stated by WCH's I2C_Init** and not by the register
  description. The vendor's function rounds CCR down - a bus faster than
  asked - and this driver rounds it up.
- **No SMBus mode, whatever the feature list says.** The datasheet's overview
  says "support SMBus/PMBus", CTLR1's STOP bit is "set by hardware when a
  timeout error is detected" and ITERREN lists TIMEOUT and SMBAlert - but
  CTLR1's bits 3:1 are reserved and read zero when written (measured), STAR1
  has no TIMEOUT or SMBALERT bit (15:13 reserved), and ENARP (bit 4) takes its
  bit (measured) with nothing in the chapter behind it.
- **OADDR1's bit 14 is reserved** (measured: written, it reads zero).
- **CKCFGR and FREQ take a write with PE set** (measured): no lock behind the
  enable.
- **Six columns** in I2C1_RM's eight codes (8.3.2.1): 000 PA10/PA11, 001
  PA13/PA14, 010 PC16/PC17, 011 PC19/PC18, 1x0 PC17/PC16 and 1x1 PC18/PC19, SCL
  named first. A pad under the I2C's alternate function is open drain by itself
  (8.2.8, table 8-5) - this series has no open-drain GPIO at all.
- **The USB pads' pulls do not reach the I2C.** AFIO_CTLR's UDP_PUE and UDM_PUE
  give PC17 and PC16 a weak, a 10 kOhm or a 1.5 kOhm pull-up, the GPIO
  configuration deciding whether it acts (8.3.2.4). Measured with the bus's own
  pull-ups off: every mode, both output-data levels, under the alternate
  function - both lines driven low and released stay low; the 1.5 kOhm and 10
  kOhm modes pull both pads up as pulled inputs. An I2C on PC16/PC17 wants
  resistors of its own.
- **The DMA requests are channels 6 (transmit) and 7 (receive)**, figure 9-1 -
  ORs the I2C shares with USART2's receive and transmit - and CTLR2.LAST makes
  the controller NACK the last byte a receive DMA block takes (15.9.2). The
  chapter has no DMA section: CTLR2's DMAEN and LAST are all it says, with no
  length named.
- **LAST's NACK follows the channel, and a channel's store does not clear BTF**
  (measured). The NACK lands on the byte after the one the channel moved next
  to last, so a channel held off through the last byte's acknowledge leaves
  that byte acknowledged, and the target clocks one more out when the channel
  comes back. POS with ACK cleared behind ADDR's clear (15.9.1's note on POS)
  sets a read of two's NACK before any byte moves, so a read of two under DMAEN
  runs on them; a read of three or more has no such bit. 15.3 clears BTF by a
  read of STAR1 followed by a store into DATAR: a channel's store lets SCL go
  with no read before it, and once the channel has fallen behind a byte's end
  BTF stays up across the block's remaining bytes, until a START or a STOP.
- **A START into a held SDA goes out, and the address loses.** With the peer
  holding SDA low, a START set by a peripheral that saw the line taken raised
  SB 64 to 70 us later at 100 kHz, MSL and BUSY up, and the address written
  then lost arbitration 16 or 17 us on, at its first one bit (measured,
  thirteen runs): the requester gets `i2c_arb_lost`, inside any per-bus
  timeout. A peripheral reset while the line was already held, by `init()` or
  by `recover()`'s SWRST, has not seen it taken, and the same START stays
  pending: no SB and no ARLO in 50 ms, START standing in CTLR1, BUSY up - the
  case the per-bus timeout answers (measured). The chapter does not say what a
  START into a held line does, and the other families' blocks answer otherwise.
  `start()` sets no such START: it answers the held line `i2c_line_held`.
- **The host's own STOP stands in CTLR1 for under a bit** after the completion
  edge - 320 to 440 cycles at 100 kHz at 48 MHz, and at 400 kHz gone by the
  first look behind the edge (measured, thirteen runs) - and no flag marks it
  leaving: `start()` waits for it, bounded, before anything writes CTLR1. A
  read-modify-write of CTLR1 under it (STOP written back as it stood, ACK set)
  left no trace: STOP cleared on its own a millisecond later and the next
  tenure ran (measured). The host writes no CTLR1 while STOP stands all the
  same, and the wait costs that bit.
- **A tenure completes before its STOP is on the wire**: the host reports a
  tenure complete once it has requested the STOP and, except for a write whose
  end on the transmit engine finds BTF up, does not wait for the STOP to leave
  (read from the code; the bullet above times the STOP standing). A block reset
  or pads given back in between let both lines rise together, which is no STOP.
  Measured on the CH32V006's host: when its program, right after writing six
  bytes, initialized the instance as a target without calling `release()`, this
  part's target reported no STOP behind the bytes in 7 runs of 20, its BUSY
  left standing ([../ch32v00x/i2c.md](../ch32v00x/i2c.md)). This part's host,
  its program doing the same, lost no STOP in 20 such runs; why the two hosts
  differ is not established, and by reading a reset under this host's STOP
  loses it the same way. So `release()` waits for the STOP bit first, bounded
  by 5 ms as `start()` is. The host's `init()` and `recover()` reset the block
  without the wait: a program that turns the instance from a host into a
  target, or initializes its host again, calls the host's `release()` first.
- **The client half raises STOPF on a STOP it was not addressed in**, ACK clear
  or set (measured: a START and a STOP by hand, no address byte, STAR1 0x10),
  against 15.9.6's "after an acknowledge (if ACK=1)": `isr()` clears a STOPF it
  meets inside a tenure once no START or STOP stands, and `unstick()` clears
  the one its own STOP leaves.
- **A target stretches one byte late** (measured as the client): a byte left in
  DATAR lets the NEXT one into the shifter, and only then is SCL held - two
  milliseconds on, STAR1 reads RxNE and BTF both up. The CH32V006's target does
  the same: a commanded 2 ms hold before every byte of an 8-byte write puts
  seven holds on the wire - the address's and the first six bytes' - and the
  last two fall after the tenure.

## Bench findings

Measured on the CH32X035F8U6 at 48 MHz against a CH32V006F8U6 running
`twi_peer` (a peer firmware that is a polled target, or a controller on
command, told what to do over the same two wires) on its PC2 and PC1, the bus
pulled up by a 1.5 kOhm resistor from each line to this board's PB3.

- **The lot probe** answered present: FREQ, CKCFGR and OADDR1 hold what they
  are given, PE sets, and a START on the idle bus raises SB with MSL and BUSY
  (after 23 polls of STAR1), a STOP behind it giving the bus back. The reset
  values are table 15-1's (all zero).
- **The wire's rise**: each line released from low reads high at the first read
  after the release, its count starting after the release's return (32 cycles
  on SCL and 55 on SDA, no poll - the stamps' own instructions), which is
  within a 400 kHz bit, 120 cycles; the I2C specification's 300 ns for a
  fast-mode rise is 14 cycles, under what this instrument resolves.
- **The scan, the shapes, the vocabulary**: 112 addresses probed in 14 ms, the
  peer's command address the one answering and 111 `i2c_nack_addr`; a write, a
  read and a write-then-read against the peer, its count and the repeated START
  counted at its end; reads of one to four bytes, the four receive procedures,
  each closed at the right byte; `i2c_nack_addr` from a deaf peer and
  `i2c_nack_data` at a commanded byte.
- **The rate asked, on the wire** (a tenure timed from `start()` to its
  completion, nine SCL periods a byte with the address's): an 8-byte write on
  the pump at about 94 kHz for 100 and 332 kHz for 400, on the engines a
  16-byte write and read at 96 kHz and a 16-byte read at 359 kHz. Past the
  chapter, CKCFGR's fast-mode CCR at 16 (1 MHz asked) carried an 8-byte write
  and read byte-exact at about 690 kHz - measured, and no speed of the host's:
  15.1 names two.
- **The engines**: a 16-byte write and read, a write-then-read, a two-byte read
  under POS, a one-byte read and a 16-byte read at 400 kHz byte-exact, the peer
  accounting all 59 bytes, no transfer fault; one completion interrupt a DMA
  block, the write's handing its half back to the event vector; a write three
  event entries (SB, ADDR, BTF), a read two.
- **The mechanism a request names** (thirteen runs, every one the same): `dma`
  at one byte - a one-byte write, a one-byte read and a 1 + 1, every half on
  the engines, one completion a DMA block, no fault; a read of one byte rides
  the receive DMA block with its NACK prepared before the address and its STOP
  set in the ADDR entry, LAST clear. `interrupt` at sixteen bytes on the host
  with engines bound: no DMA entry, both channels' configuration word and count
  as `init()` left them, 17 event entries each way. `dma` on the host with no
  engines: `i2c_rejected` inside `start()`, the vector never entered, nothing
  on the wire. Under `dma` an address nobody answers is `i2c_nack_addr` writing
  and reading, a NACK on the third of six bytes written `i2c_nack_data` with
  channel 6 put away and one fault counted, and the next write whole. A lost
  arbitration under `dma` is `i2c_arb_lost`, no transmit DMA block started or
  thrown away (eighteen runs).
- **The kernel**: four tenures through `I2cBus` answered in order with the NACK
  in its place, a full queue's rejection, the sleep vote for an idle bus and
  against a busy one; a tenure into an SDA the peer holds answered
  `i2c_arb_lost` in under a millisecond and a clock held 45 ms answered
  `i2c_timeout` at the arbiter's 20 ms, the same arbiter carrying the next
  tenure to `i2c_ok` after each. A speed the clock cannot make is
  `i2c_rejected` inside `start()`, the vector never entered.
- **Arbitration in both directions**: two controllers' STARTs released by one
  STOP - this host aimed at 0x6B lost to the peer's 0x2C and reported
  `i2c_arb_lost`; aimed at 0x11 it kept the bus (`i2c_nack_addr`, nobody there)
  and the peer reported the loss. The two STARTs are set microseconds apart, so
  a round can miss the race: one set after the other has reached the wire waits
  for that tenure's STOP, and the wire carries two tenures, each a NACK on its
  address. Over 18 runs 11 of 65 rounds missed and were repeated.
- **As the peer's client**, polled, this board answered its own address in a
  write tenure and took six bytes byte-exact, with no STOP event among them and
  exactly one behind them in 20 runs of 20, the far program releasing its host
  before it initializes its target; the START and STOP this board makes by hand
  before the tenure, which open and close the window the peer's controller
  starts in, raised one STOP event of their own ahead of the address match in
  every run. Read twice six bytes back to back by the peer's controller
  (twi_link's `host_read`), it served each run byte-exact as a transmitter, one
  byte standing in DATAR at each closing NACK, and `flush()` dropped both - the
  second read opened on its own first byte.
- **The stuck bus**: the peer holding SDA until four falling edges, `unstick()`
  clocked four pulses, its hand-made START and STOP left no STOPF and no entry
  of the event vector, and the channel came back.
- **The repeated START** of a write-then-read requested on the last byte's TxE:
  one to four bytes written then four read, at 100 and 400 kHz, under
  `interrupt` and under `dma` - the CH32V006, a polled CH32 target, took every
  written byte (its count and sum) and every read byte was its pattern; the
  pump's tenures took 7, 8, 9 and 10 event entries; under `I2cEngine::dma`,
  both halves on the engines, five event entries and one completion of each DMA
  block, whatever the length written. The last written byte refused by the
  peer's NACK: `i2c_nack_data`, CTLR1 back to PE alone and MSL clear within a
  millisecond, and the next tenure - a probe of the same address - completed on
  the wire; it is `i2c_nack_addr` because a CH32 target keeps its acknowledge
  down after a refused byte until its window closes (the peer's own header).
- **The status a polling thread reads is the vectors'.** `status()` is a load
  of a volatile field the vectors write, so a polled caller that has `start()`
  inlined reads their answer. The arbiter's completion carries the status from
  the vector.
- **The reserved addresses refused by the host**: `start()` returned true and
  left `i2c_rejected` on a write to 0x7A and one to the general call (its true
  is the synchronous completion), and the CH32V006's client, answering the
  general call, took only the write to its own address that follows - one
  match, two bytes (ten runs).
- **An address of 0x78 to 0x7B never reaches the wire**: `start()` refuses it.
  So a correct program cannot reach what such a write's address byte, 1111
  0xx0, would be to this machine: a 10-bit header, which the driver ends
  `i2c_bus_error` in the address phase.
- **Fast mode at DUTY 16/9**: CKCFGR 0xC005 - F/S, DUTY and CCR 5, 48 MHz / (25
  x 400 kHz) = 4.8 rounded up so the bus never runs faster than asked - the
  chooser's 384 kHz; an 8-byte write at about 321 kHz with the software inside
  it (332 at DUTY 2's 400: the same 0.96), a write and a read byte-exact.
- **A BUSY left standing over an idle wire**: a START made by hand, SDA let go
  while SCL was held low, then SCL - no STOP condition ever on the wire - left
  BUSY up with both lines high; `start()`'s 100 us wait ran out with no read
  finding a line low, it took SWRST (`unwedges()` one more) and the tenure
  behind it completed `i2c_ok` at 100 and at 400 kHz, BUSY down after. A STOP
  made with the peripheral's gate closed leaves nothing: BUSY read 0 at the
  reopening - the flag follows the wire. No hand on the wire, the case is a
  client holding the clock past the per-bus timeout (`recover()`'s SWRST under
  the low SCL, the client then letting go with no STOP) or a board restarted on
  a live bus with its pull-ups. Those two are read from the code here: a tenure
  behind such a timeout was `i2c_ok`, its resets not counted.
- **The dead channel**: a timer's compare request raised by a match with no
  channel enabled, the timer's gate then closed with no reset - TIM1's channel
  3 on DMA channel 6, TIM2's channel 2 on channel 7 (figure 9-1) - is held: the
  channel takes one stray item at its next enable and serves nothing after it.
  (The software compare event, SWEVGR's CCxG, left it nothing: the match is the
  request.) A write of 32 on the engines over the dead channel 6 and a read of
  16 over the dead channel 7 never complete, the far end holding one byte of
  the write, the event vector entered twice (SB, ADDR) and never stormed - the
  event line is down for the DMA block - and no `i2c_ok` claimed, so only a
  bound outside the host answers them: under the arbiter the per-bus timeout
  and its `recover()`, and with no per-bus timeout nothing. Each completes
  intact once the timer is reset.
- **A block above the host's channels** (fifteen runs of eight rows a shape): a
  memory-to-memory block of 30000 words on channel 1 at very_high, which leaves
  the channels below it nothing until it ends, at 100 kHz, a read of four on
  the same host behind each tenure. A write of two or eight under it, and a
  write of eight caught at its third byte or followed by a read of two, land
  whole behind the block, `i2c_ok` in every row, the far end counting exactly
  what was asked: SCL stands at BTF with the event line down. Caught at its
  third byte, or with the interrupts masked across its end, a write's
  completion finds BTF up and takes the end in its own entry, the event vector
  at two entries (SB, ADDR); its last byte refused is `i2c_nack_data` in every
  row, never `i2c_ok`. Reads of one, two and eight under it, and a read of
  eight caught at its third byte, are exact with the event vector at two
  entries, the far end giving what was asked: a read of two gave two, the next
  read starting on the third byte. A read of eight with the block starting on
  its seventh byte is exact and takes one byte more off the far end, 8 of 8
  rows in every run, the next read starting a byte on. So a block that outranks
  the channels costs a write or a read only time, but for that window; a copy
  at its default `low` lies below them (the controller's rule, not staged at
  `low`).
- **The peripheral's own request does not outlive its gate**: a read stalled
  under DMAEN, RxNE and BTF standing, gave channel 7's next enable four items
  while the peripheral stayed live, and none once its gate was closed - with PE
  up or cleared - or after a `release()` that closed the gate and pulsed no
  reset. So on this part the reset pulse in `init()` and `release()` finds
  nothing of this peripheral's to clear. It stays, because USART3's request on
  this die does outlive its gate ([dma.md](dma.md), "A released requester").
- **The client from its vectors**: the two cases of "As the peer's client" with
  the interrupt enables up, `service()` and `error_service()` the bodies of
  i2c1_ev and i2c1_er - six bytes written to it byte-exact (eight event
  entries: ADDR, six RxNE, STOPF), two reads of six served as a transmitter
  (each closing NACK on the error vector, `flush()` there dropping the byte
  asked beyond it, the second read opening on its own first byte), seventeen
  event entries and two error ones, no entry finding nothing; the event body
  125 or 126 cycles on average at 48 MHz, 137 at most, stamped inside the
  vector.

### Two roles, the ACK kept, and a wire that is not free

Ten runs of each, the CH32V006F8 on `twi_peer` where a partner is named.

- **Both roles of one instance under a dynamic clock** (no wire). The host's
  `prepare()`, `commit()` and `fail_over()` act only on a block it holds - its
  bus gate open and no target configured in it (`I2c<1>::holds_target()`:
  OADDR1, OADDR2's ENDUAL, CTLR1's ENGC, all zero from the RCC reset its
  `init()` starts from, 15.9.1, 15.9.3, 15.9.4). With the client up and the
  host a clock user never brought up, a round to 24 MHz and back leaves CTLR1,
  CTLR2, CKCFGR and OADDR1 as the client wrote them; the host up, its own block
  is re-timed at each rung. A target given the own address 0x00 and nothing
  else reads as no target, and a host's block made addressable by hand through
  the resource reads as one.
- **`flush()` keeps the ACK the program set** (against the partner): ACK
  lowered at the first of two reads of the peer's controller and `flush()` run
  at its closing NACK, the second address is refused; with ACK raised again
  after the flush the second read is answered and exact.
- **The peer's held SDA is answered by `start()`** (against the partner):
  `i2c_line_held` within 2 ticks of the post, SDA still low at the reply.

### This part as another board's peer: `twi_peer`

`twi_peer` (ch32x035/src/apps/twi_peer.cpp) is the CH32X035's peer on the
twi_link protocol, on column 010 - SCL PC16, SDA PC17, wired to the
CH32V006F8U6's PC2 and PC1. It drives PB3 high, the bus's pull-ups, from the
supply check at boot (the voltage detector at 3.0 V; below it PB3 and the pads
stay floating) to the end of its run. Its target is polled (`I2cClientOptions`)
and drops the byte it was asked beyond a closing NACK with `flush()`. It showed
this peripheral's habits as a target, each measured from the far end:

- **A target transmitter is asked for one byte more than the controller
  takes**: at the closing NACK of a read a byte stands in DATAR; `flush()`
  drops it and the tally gives it back - 233 such drops counted, no byte of a
  later read out of its place.
- **The stretch is one byte late**: a 2 ms hold before every byte of an 8-byte
  write lengthened the far host's tenure by seven holds.
- **A refusal stays**: after a byte it refused, the far host's void write and
  its next probe of the same address inside the action's window met the same
  NACK (`i2c_nack_addr`, sixteen of sixteen).
- **The last written byte before a repeated START is taken in either order**:
  the far host requests the Sr on that byte's TxE, and WCH's EVT library (the
  vendor's example package), built and run on the CH32V006, requests it at
  BTF - this target took every written byte both ways, at 100 and 400 kHz.
- **A counted serve ends on the wire at rest, never on a Stop.** Polled as a
  target transmitter, this peripheral raised no STOPF the loop saw after a read
  (its flush, a PE cycle, falls between the closing NACK and the Stop, so
  whether the Stop alone would raise it is not separated), and a count reached
  by reads alone never ended a serve that waited for a Stop. `twi_peer` ends a
  counted serve once its count has moved and both lines have stood high for
  forty microseconds: armed for eight bytes and 2000 ms, it is back in command
  mode 9 ms after the read, the eighth byte its own (ten runs).

### The two bounds of `start()` against their names

Eighteen runs. `stop_drain_us` is the bound on the last STOP, 5 ms, and
`bus_free_us` the one on BUSY, 100 us. The time is the ticker's cycle count
around the call, 20.8 ns a count, a read of it some 76 cycles inside each
figure, so a figure reads high by that and never low. How far past its name a
wait ends holds the free bus's own figure and the poll in which the bound runs
out.

| wait | named | measured at 48 MHz | how it was staged |
|---|---|---|---|
| free bus | 0 | 304 to 320 cycles, 7 us | nothing standing: the two first looks |
| `bus_free_us` | 100 us | 5276 to 5344 cycles, 109 to 111 us | SCL held low from this board's pad |
| `bus_free_us` with the reset | 100 us | 5468 to 5544 cycles, 113 to 115 us | BUSY over an idle wire |
| `stop_drain_us` | 5 ms | 240 332 to 240 392 cycles, 5007 or 5008 us | a client holding SCL 45 ms behind a write of two, both speeds; `start()` true with `i2c_timeout`, no START, no vector entered |

The wait reads what the STK's low half moved (RM 7.5.5), each poll adding the
difference, and where the counter has restarted from zero what it counted since
alone, so a bound spans ticks and ends later by at most one poll a tick; it
consults no handler, so it holds with interrupts masked, and a gap of a whole
period between two polls is lost from the sum and ends it later, never earlier.
On a free bus the two first looks are one load and a branch each, with no
counter read and no call; the poll is out of line and cold.

**Before the ticker runs** nothing moves the counter, so the wait also spends a
budget, the time asked at eight cycles a poll, which a running counter always
beats. With STE cleared by hand, timed on TIM2 at 2 us a count: `bus_free_us`
ends after its 600 polls in 1012 us with SCL low and 1066 us over an idle wire,
a poll 80 and 85 cycles, and `stop_drain_us` after 30 000 polls in 37.5 ms, a
poll 60 cycles - the wait's entry, its last look and over the idle wire the
reset spread over the polls. A program that calls `start()` before
`Ticker::init()` has bounds that long.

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
| a 20 ms per-bus timeout, the client holding 15 ms, 100 and 400 kHz | 5043 or 5044 us | on the wire, 171 or 172 us from its post at 100 kHz, 92 to 99 at 400 |
| no per-bus timeout, the client holding 45 ms, 100 and 400 kHz | 5043 to 5045 us | the same |

Eighteen runs, 12 rounds a run, all sound: CTLR1's STOP up, START down and BUSY
up at the reply, no reset, no vector, and behind the hold STOP and BUSY down
with nothing done. The kernel's own turn, read in the same round as the
post-to-reply of a request refused with nothing on the wire, is 41 to 43 us of
it.

What a program sees of it: a client that stretches past 5 ms after a write
loses the request behind it to `i2c_timeout` however long the per-bus timeout
is, and that request's 5 ms are the dispatch's. A requester that posts again at
once meets the same bound until the client lets go, each try 5 ms of every
object's time. Requests waiting behind the tenure when its reply comes are each
answered in that one dispatch, 5 ms apiece: two behind a 15 ms hold, every
reply in 25.4 ms, and a queue of four holds the kernel 20 ms. A program with
such a client spaces its requests by the client's own time.

### A request into another controller's tenure

`start()` takes SWRST only when BUSY stood for the whole of its 100 us and no
read in that time found a line low: 15.9.1's "Make sure the pins of the I2C bus
are released and the bus is idle before the reset". One read would not do: both
lines stand high in SCL's high phase on a 1 (the last column below). The
assumption this rests on: **a foreign controller's clock whose high phase is
longer than the bound, a clock under 5 kHz, is taken for an idle wire.**
SMBus's ceiling on that phase is 50 us.

A poll of the watch is 76 to 81 cycles, 1.7 us at 48 MHz, read on a timer with
the STK stopped: some 60 reads in the bound. A low phase shorter than that can
fall between two of them, and a low phase is what the watch looks for. At 100
kHz the low phase is 5 us, at 400 kHz in DUTY 2 1.67 us, 80 cycles, about one
poll, 40 of them in the bound; a poll is not a multiple of that clock's period,
so successive reads do not stay in its high phase. A tick's entry, 220 cycles,
can hide two low phases at 400 kHz. A clock past 400 kHz is not staged ("Not
covered yet").

It was staged so: this board's probe of nobody at 100 kHz posted into a tenure
of the peer's controller longer than the bound, the moment swept by 7 us, 64
rounds a kind, twenty runs against the CH32V006F8 on `twi_peer`. At 100 and 400
kHz the peer writes 24 bytes of 0x55 that this board's own client half
acknowledges from the event vector, there being no third chip on the wire. At
20 kHz it probes an address nobody answers, nine clocks of 50 us, this
peripheral a bystander. The bound ran out in every round, **no reset was
taken**, and every request was answered `i2c_bus_busy` by `start()`, no START
set.

| the peer's tenure | requests | resets taken | both lines high, by arithmetic and read | this request | the peer's tenure |
|---|---|---|---|---|---|
| 24 bytes at 100 kHz | 1280 | 0 | half of the bit x 4 of 9 bits, 22 %; the thread's reads 18.8 % | `i2c_bus_busy` in 1280 | `i2c_ok` in 1280, the 24 bytes taken |
| 24 bytes at 400 kHz | 1280 | 0 | a third of the bit x 4 of 9 bits, 15 %; the thread's reads 18.6 %, 62 a tenure | `i2c_bus_busy` in 1280 | `i2c_ok` in 1280, the 24 bytes taken |
| probe at 20 kHz | 1280 | 0 | half of the bit x 4 of 9 bits, 22 %; the thread's reads 23.4 % | `i2c_bus_busy` in 1280 | `i2c_nack_addr` in 1280 |

**A START stored by hand into a tenure leaves after that tenure's STOP.** Raw,
the vectors dark, the store swept inside the peer's probe of nobody with this
peripheral a bystander at 100 kHz: SB rose inside the 3 ms it was watched in
all 1280 stores at each of 100, 50 and 20 kHz, the same twenty runs. `start()`
sets no such START into a tenure it sees; one can be caught by a foreign START
that lands behind its read of the pads, and what it meets there, a tenure that
ends with no STOP included, is the design page's
([../design/i2c-bus.md](../design/i2c-bus.md), "A wire that is not free").

### The host's cost

Every shape at 400 kHz against the peer, the SCL period from the slope of two
engined writes (121 or 122 cycles, 393 to 396 kHz, the rest below taken at 122
throughout); `wall` from `start()` to the completion edge, `wire` = (bytes +
the address) x 9 x the period, `rest` = wall - wire; the cycles inside the
event vector stamped at its entry and exit (the vector's own entry and exit, 70
cycles with the hardware prologue, [platform.md](platform.md), outside them;
inside them a counter and a switch over three hosts that the program's vector
had). The pump in both placements: the default, its body inline in the vector
in the flash, and a twin host with its event pump in SRAM (`InRam`) behind the
same vector:

| tenure | the pump from the flash: rest, entries, cycles an entry | from SRAM: rest, cycles an entry | the engines: rest, entries + DMA |
|---|---|---|---|
| write 1 | 1332, 3, 223 | 1053 to 1075, 148 to 154 | 1240 or 1244, 3 + 1 |
| write 2 | 1314 or 1326, 3, 234 | - | 1234, 3 + 1 |
| write 16 | 1310 or 1318, 17, 210 | 1045 to 1049, 140 to 142 | 1230 to 1238, 3 + 1 |
| write 255 | 1324 or 1332, 256, 201 | 1041 or 1042, 132 or 133 | 1244 to 1268, 3 + 1 |
| read 1 | 1380 or 1396, 3, 241 | 1086 to 1154, 153 or 155 | 1292 to 1352, 2 + 1 |
| read 2 | 1434, 3, 249 | 1129 to 1139, 154 to 158 | 1310 to 1334, 2 + 1 |
| read 16 | 1758, 17, 242 | 1297 to 1338, 148 | 1362 to 1398, 2 + 1 |
| read 255 | 1760, 256, 233 | - | 1316 or 1336, 2 + 1 |
| register read 1 + 1 | 2160 to 2172, 5, 247 | - | 1984 to 1996, 5 + 2 |
| register read 1 + 4 | 2518 or 2522, 7, 259 or 260 | 1883 to 1935, 158 or 159 | 2018 to 2042, 5 + 2 |
| probe | 1062, 2, 205 | 868 or 876, 138 or 140 | - |

Each figure is the range over three runs.

- **`start()` is 300 to 316 cycles** on the ticker's ruler for every shape on
  the pump and the engines, the bounded waits' first looks included.
- **The pump's entry is 201 cycles a byte from the flash between the stamps**
  over the 255-byte write, 271 with its trip, of a 1098-cycle byte at 400 kHz:
  a quarter of the core. The event body is a leaf, the tenure's fields one base
  address, and a byte's path runs from the flash behind two wait states at 48
  MHz, this core's fetch (the DMA controller's own 6 cycles an item from SRAM
  against 11.6 from the flash, [dma.md](dma.md)). The longest entry over every
  shape is 313 or 317 cycles, the stamps and that switch included, and the
  family's longest handler with every driver in the flash
  ([platform.md](platform.md) places it among the handlers); main context waits
  that long, as it does for any polled loop.
- **The pump in SRAM, two ways, and only if the program wants the core**: the
  host's `InRam` places the event body (`.fast_text.brio`, 968 bytes for a
  plain host, flattened, a leaf): 132 or 133 cycles an entry over the 255-byte
  write and 148 over the 16-byte read, the longest 187 or 189, behind a vector
  in the flash. A program that places the vector (`.fast_text`,
  [platform.md](platform.md), "A handler in SRAM") carries the default host's
  inline body with it, one attribute where the program binds the vector, with
  no call between the two memories; `InRam` is for a program that keeps its
  vector in the flash. Under `InRam` every shape stays `i2c_ok` with the same
  entries and the wire's own time does not move, since SCL stretches behind a
  late entry and the rate is the bus's: the placement buys core time, not the
  wire.
- **The engines** carry a 255-byte write in three event entries and a read in
  two, each with one DMA interrupt (its body 163 to 204 cycles between the
  stamps), the write at 1004 thousandths of its wire, the core in the event
  vector 583 to 591 cycles of some 282 350. The write's DMA entry, its DMA
  block's completion, is the price of carrying a write half before a read: the
  completion hands the half back to the event vector, which ends a plain write
  at BTF and requests a write-then-read's repeated START on the last byte's
  TxE.
- **No vector re-entered after a completion edge**: the event line is the
  tenure's.
- **Against WCH's EVT library** (read, not run: no vendor build for this series
  has been made): WCH's examples are polled - `I2C_CheckEvent` loops of two
  status loads and a compare around every step, the CPU the bus's for the whole
  tenure (282 000 cycles for a 255-byte write at 400 kHz, where this pump
  spends some 52 000 of them in its vector and the engines some 770), CCR
  rounded down, and the DMA example's channel 6 at VeryHigh and re-initialised
  whole - DMA_DeInit and DMA_Init - for every DMA block, where the host stores
  five words.

### Which engine to name

The host chooses nothing: the program names the mechanism of each request. On a
host with engines bound, either name delivers the same bytes, and the choice
costs time or energy. At 400 kHz, read directly, the engines cost the core
fewer cycles for a read at every length, a read of two being level (1265
against 1256 or 1264), and for a write from 3 bytes (no write of three was
measured: write 2's 1221 and the pump's 271 cycles a byte give some 1490
against 1322 to 1342); under that, name the interrupt. **For a write-then-read,
the shortest register read stays cheaper under `interrupt`:** `dma` pays for
two DMA blocks, so 1 + 1 is 1895 cycles on the pump against 2178 or 2186. A
register read of 1 + 2 has no row of its own: the slope between 1 + 1 and 1 +
4, 241 cycles a byte, puts it at some 2136, under what the engines cost, and on
this series `dma` costs the sleep (below), so name the interrupt there too. The
same slope puts 1 + 3 at some 2377 against the engines' 2206 to 2222, and from
1 + 4 (2617 or 2621 against 2206 to 2222) the rows say it: from there name
`dma`, if the core has other work to run. At 100 kHz there is the estimate
only.

What each costs the core, at both speeds, is a tenure's cycles between the
stamps (`start()`, the event entries and the DMA entries) and the trip of every
entry outside them, 70 cycles under the hardware prologue
([platform.md](platform.md), the interrupt round trip). A first estimate: `b`
the pump's cycles a byte, the slope between its 16- and 255-byte tenures; `F`
its fixed part, its 16-byte tenure less sixteen `b`; `E` the engines' cost of a
one-byte tenure, which does not grow with the length; `N`, the smallest length
with E <= F + N x b:

| at | write: b, F, E | N | read: b, F, E | N |
|---|---|---|---|---|
| 400 kHz | 270 or 271, 743 or 755, 1330 or 1334 | 3 ((1334 - 743) / 271 = 2.2) | 303, 779, 1208 to 1216 | 2 ((1216 - 779) / 303 = 1.4) |
| 100 kHz | 270, 771, 1334 to 1350 | 3 ((1350 - 771) / 270 = 2.1) | 303, 779, 1200 or 1204 | 2 ((1204 - 779) / 303 = 1.4) |

The estimate counts a byte the same at every length, and a write's first two
bytes cost the pump less: the entry that clears ADDR loads both, so a second
byte costs it no entry. So the short lengths are read directly, at 400 kHz with
the trips:

| tenure | pump | engines |
|---|---|---|
| write 1 | 1189 | 1330 or 1334 |
| write 2 | 1221 | 1322 |
| write 16 | 5075 or 5079 | 1338 or 1342 |
| read 1 | 1241 | 1208 or 1216 |
| read 2 | 1265 | 1256 or 1264 |
| register read 1 + 1 | 1895 | 2178 or 2186 |
| register read 1 + 4 | 2617 or 2621 | 2206 to 2222 |

Against the wire: the pump spends 271 cycles of a 1098-cycle byte at 400 kHz (a
quarter of the core) and 270 of a byte of at least 4320 cycles at 100 kHz (CCR
240, twice, nine times: a sixteenth at most); the engines spend none a byte.

**The energy.** On this series the Sleep stalls the DMA - measured, against RM
2.3.2, which has the peripherals run in the Sleep ([dma.md](dma.md)) - so
`idle()` does not sleep while a channel works
([../../brio/qingke/platform.hpp](../../brio/qingke/platform.hpp)): a half on
the engines keeps the core awake for its wire time - the receive DMA block for
the whole read, the transmit DMA block until its last byte is in DATAR - where
the pump would sleep between its entries. `dma` buys core cycles at the price
of a sleep.

### The stack under the preemptive kernel

Measured with `util/i2c_bus.hpp`'s arbiter (pending depth 4, the per-bus
timeout at 20 ms) over the engined `I2cHost<1>` on PC16/PC17 (channels 6 and 7)
inside Rubato, the preemptive kernel, against the same CH32V006F8U6, by one
source built twice: the scheduler path, the kernel's own code that runs a
preempting object, in SRAM in the default image and in the flash in its twin
([platform.md](platform.md), "The scheduler's place"). Each request names its
mechanism by its shape: `dma` for a read of two bytes or more or a write of
three or more, `interrupt` otherwise. The program's active objects are the
pack. Pressure, an object of the pack, is the highest: TIM2 posts to it every
97, 193 or 389 us and its dispatch spins 300 or 3000 cycles, at 97 us x 3000 64
% of the core. Below it stand a requester, the arbiter and a second requester;
the Console, the lowest, runs the measurements, and so runs only when every
object above it is idle.

Everything ran once with TIM2 silent (the control) and six times under it,
three to eleven runs of each on each image.

**Where a preemption can reach this host: before the START, or in `start()`'s
last instructions after it.** `start()` waits for the last STOP and for BUSY,
then stores START last: a dispatch above the arbiter that lands in it delays
the START, a gap between tenures, and every byte decision after it is the
vectors'. Counted on 400 writes of 16 bytes on the engines, `start()` takes 301
or 302 cycles with TIM2 silent in the default image and 300 or 301 in the twin,
`start()` in the flash in both. That figure includes the program's own code in
front of the host's `start()`, 23 instructions from the flash that copy the
Request and set its `engine`, and it is taken on another ruler than "The host's
cost" above. Under 97 us x 3000 the interrupt landed inside it 151 to 160 times
in 400 in each of three runs of the default image, and 210 to 215 in each of
three of the twin, against the 26 that ticks independent of the tenures would
give. That excess is not explained: the landings were counted and their phase
not timed. MSL stood at such a landing rarely, a preemption after the START
store that outlasted the START's way onto the wire, the tenure then the
vector's from its first bit:

| image | eleven runs of those writes | three runs of everything |
|---|---|---|
| default | none | none |
| twin | none | one in one of the runs |

**Every shape under `interrupt` and under `dma`, under every pressure as in the
control.** At 400 kHz against one serve counted to its last byte: the probe,
reads of 1 (the interrupt) and of 2, 3, 8 and 32 (channel 7 under POS at two,
LAST above), write-then-reads of 1+1 (both halves the interrupt), 1+2 and 2+8
(both halves on the engines, the write half handed back by channel 6's
completion for the repeated START), writes of 1 and 2 (the interrupt, both
bytes loaded in the ADDR entry) and of 3, 8 and 32 (channel 6, its completion,
then BTF) - every one `i2c_ok`, every read byte-exact, the peer's count, sum
and address matches exact. A shape's post-to-reply under pressure is the
control's plus at most one dispatch and the path behind it: the 32-byte write
807 or 808 us silent and at most 886 under pressure with the scheduler path in
SRAM, 823 and at most 1160 with it in the flash; the probe 73 or 74 and at most
213, 86 and at most 480. A read of 16, a 1+4 and a write of 16 were byte-exact
at 100 and 400 kHz (the write of 16 in 1596 to 1598 and 442 or 443 us silent
with the scheduler path in SRAM, 1611 to 1613 and 456 to 458 with it in the
flash, against the wire's 1530 and 382), and the peer's commanded stretch of
1000 us a byte priced from below - a read of 8 in 9266 to 9601 us against its
nine holds, a write of 8 in 7562 to 8134 us against its seven (the peer one
byte late: the hold before each byte it takes overlaps the next byte's shifting
in, and the write's last two fall after its tenure), under the 20 ms timeout.

**The vocabulary under pressure, with this peer's answers.** A deaf client -
the peer's client parked at another address, 0x5D - answers the probe and a
four-byte write `i2c_nack_addr`, and the probe of 0x5D `i2c_ok`; a write to
0x7A and one to the general call answer `i2c_rejected`, the host's own, the
peer, answering the general call, matching only the probe that follows; the
third byte of a six-byte write on the engines refused by the peer's NACK
answers `i2c_nack_data`; the last written byte of a 2+4 refused answers
`i2c_nack_data`, the controller let go by its void write and no read half
begun. After each refusal the CH32V006 keeps its acknowledge down until its
action's window closes, so the probe that follows inside the window is answered
`i2c_nack_addr` and the peer counts one address match for each refused tenure,
the void write's address refused too - in every pass of every run - and after
the deadline a probe of the command address is `i2c_ok`.

**The arbiter with three requesters of three priorities.** At 400 kHz: the
requester above the arbiter's twenty write-then-reads of 1+6 (both halves on
the engines), two outstanding; the one below it ten writes of two bytes (the
interrupt); Pressure's eight probes in a pressure pass - every reply `i2c_ok`,
to its own requester, in its order (slot k complete and k + 1 untouched at
reply k), nothing rejected, the timeout never firing, the peer's count, sum and
address matches exact; all of it in 6.97 to 14.26 ms with the scheduler path in
SRAM and 7.51 to 25.51 with it in the flash.

**The held wire: `i2c_arb_lost` at the speed in force and at another.** These
were measured when `start()` still set a START into a held wire, where it now
answers `i2c_line_held` at once. The peer holds SDA for 60 ms, the tenure into
it, and in a pressure pass Pressure's flood of probes, paced as below: at the
speed in force the held tenure answered `i2c_arb_lost` in 167 to 328 us from
its `start()` (167 to 363 with the scheduler path in the flash), its START out
into the held line and its address's first one bit read back low - in 17 passes
of 21 with the scheduler path in SRAM and 18 of 21 with it in the flash, over
three runs of each image. Of that time 100 us is `start()`'s wait for BUSY; the
rest is not broken down. Where a flood probe met the hold first and its
recovery (SWRST, after which the peripheral's START stays pending) came before
the held tenure's START, the held tenure answered `i2c_timeout`, 19.6 to 20.6
ms from its `start()` and up to 21.4 ms from its post (the other 4 and 3
passes). Met at 400 kHz after commands at 100 - the timing written again before
the START, a PE cycle - it is `i2c_arb_lost` too (159 to 245 us): unlike SWRST,
a PE cycle does not make this peripheral forget the line it saw taken.

Up to three of Pressure's requests a pass arrived in the arbiter's draining
window (after a timeout's recovery, before the arbiter serves the `BusFlushed`
marker event it posted itself, an order only the preemptive kernel produces),
every one answered once.

**At 97 us x 3000 a probe at every tick is more than this core can answer, so
that flood was paced.** A 97 us period is 4656 cycles. Pressure's spin takes
3000 of them, and its way in, its tick's own dispatch and a probe answered
`i2c_rejected` by an arbiter holding its four waiting - the flood's common case
while the line is held - leave nothing.

Unpaced, a probe at every tick for 2000 ticks, the pressure's vector then
stopping the timer: in ten runs of each image past the arbiter's pending four
the arbiter's event queue (the kernel's queue of the active object, not the
pending four) dropped 634 to 645 posts with the scheduler path in SRAM and 1578
to 1587 in the flash, with no reply; 1356 to 1367 of the 2000 probes were
answered, 415 to 424 in the flash, each once (`i2c_rejected` but for four
`i2c_ok` after the release and one that met the hold, `i2c_arb_lost` or
`i2c_timeout`), and the next tenure was `i2c_ok` and the arbiter idle once the
flood was over. The held tenure, whose timeout is a time event the overload
starves, was answered `i2c_timeout` some 193 ms from its `start()` in every run
with the scheduler path in SRAM. With it in the flash it was answered
`i2c_rejected` in three runs and in the other seven not at all, its post among
those dropped: a load this core cannot serve, which a program sizes away by
keeping at most ten requests outstanding (util/bus_master.hpp). The preemptive
kernel's stack stayed within its bound through it: a high-water of 1288 to 1400
bytes with the scheduler path in SRAM and 1288 to 1320 in the flash, against
the 2144 derived from the kernel's count of runs - at most five for the pack's
five objects - and the release listing's frames ([platform.md](platform.md)).

Paced, a probe is posted at a tick only when the Console has turned since the
last (the first probe of a hold excepted): at 97 us x 3000 that is 307 to 309
probes in the pass's 1117 or 1118 ticks with the scheduler path in SRAM and 164
in 1141 to 1161 in the flash. The arbiter's queue never overflows, the held
tenure is answered in its place, and at least 14136 bytes of the 20 KB of stack
stay untouched by the kernel's ledger in every pass (three runs of each image,
the default's figure the lower).

**Dark**: every object idle, the arbiter's vote for the sleep, no time event
armed, TIM2 stopped with its update interrupt and every DMA enable of DMAINTENR
clear, the host's phase idle with CTLR2 at the error vector alone, channels 6
and 7 with nothing left to move, the console's DMA enables clear and TIM1's
gate shut (the other requesters ORed into channels 6 and 7), BUSY and MSL
clear, both lines high, PB3 driven high. `unwedges()` stayed 0 and the receive
engine counted no fault in every run. The transmit engine's fault count rises
by one at every tenure an error ends while its DMA block is in flight - a NACK
on a byte the engine is writing - and at no other: the error path puts away
only the DMA block the tenure's phase holds.

**Where the code runs.** With the scheduler path in SRAM, `activate()` is 2014
bytes there, with the dispatches of Pressure, the requester below the arbiter
and the console inlined into it, `.data` 2716 bytes against the twin's 420; the
arbiter's dispatch is reached through its state machine's handler pointer, in
the flash in both images, and so is `start()`.

## Not covered yet

- **Anything of the version's driver on a board.** The suite is
  `test_wch_i2c_v1`: two wires, PC16 to PA0 and PC17 to PA1, no resistor to the
  supply, and a die that has the block. Its first questions here: the port with
  no open drain under `unstick()`, a START behind a BUSY the block saw rise,
  and the 32-bit accesses.
- **The columns other than PC16/PC17**: they compile on every part and are
  refused where the package says; a board of each package would run them, and
  the debug port's pair only with the probe given up.
- **The USB_IOEN refusal**: nothing in the stratum sets the bit, so only the
  model has seen `init()` refuse.
- **The event vector placed in `.fast_text`**: it compiles beside the `InRam`
  instances in the family's fixture and has no figure against `InRam`.
- **A foreign clock whose high phase is longer than 100 us**, taken for an idle
  wire, and one past 400 kHz, whose low phases reads can fall between. The
  peer's divider tops out at 85 us of high phase; a controller under 5 kHz
  would measure the first.
- **This peripheral at 400 kHz under a foreign clock**: the requests and the
  raw stores above ran at 100 kHz.
- **A START pending behind a tenure that ends with no STOP**: a peer that
  resets its controller in the middle of a tenure would stage it.
- **What a START into a live tenure puts on the wire**: the flags and the far
  controller's report were read; the edges want a logic analyser.
- **The target's general call**: armed and read back, never clocked by another
  chip, since no brio host sends one.
- **The address phase's end on ADD10**, which `start()`'s refusal keeps off the
  wire: measured on the CH32V303VCT6 alone
  ([../ch32vx03/i2c.md](../ch32vx03/i2c.md)).
- **`unstick()` under a clock somebody holds, and with a clock whose rate is
  not settled**: with the counter stopped `i2c_unstick_untimed` is measured
  (twenty runs); the held clock is measured on the CH32V203 and the CH32V303
  and not here; the unsettled rate is argued from the wait the two share.
- **A write-then-read ended behind a late channel whose last written byte is
  refused, and a write so ended whose target holds the clock**: measured on the
  CH32V203 and the CH32V303, not here.
- **`release()` under a target that holds SCL past its bound**: measured on the
  CH32V203 and the CH32V303, not here.
