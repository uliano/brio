# SERCOM I2C (SAM C21)

This document is for a programmer who needs an I2C bus on the SAM C21: a
host reading and writing devices (a sensor, an EEPROM, a DAC) through
the bus arbiter, or this chip answering another host as a client.
`samc21/i2c.hpp` is the SERCOM's I2C mode in four parts: `I2cm<n>` and
`I2cs<n>`, the host and the client resources, one function per register
fact of one SERCOM instance; `I2cHost<n, pads, generator, TxEngine>`, the
transfer engine `util/i2c_bus.hpp` drives, a task (in brio, a driver layer
with state of its own, served from its peripheral's interrupt) whose
Request every target's I2cHost carries field for field, with an optional
DMA transmit engine for the writes; and `I2cClient<n, pads, generator>`,
the client role. The arbiter, `I2cBus`
([design/i2c-bus.md](../design/i2c-bus.md) is the model), is an active
object (a component of a brio program with its own event queue, served
one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)) that owns the
bus on behalf of every other active object: a client posts one Request
describing one tenure - one ownership of the bus from its START to its
STOP: a write, a read, or a write then a read joined by a repeated START
- and gets one `I2cDone` reply when it is over, the tenures run one at a
time in the order they arrived.

The smallest use, a device client on the arbitrated bus, is the block
of "How to use" below:

```cpp
using I2cHw = brio::I2cHost<3, my_pads>;          // generator 0 on a clean wire
using I2c = brio::I2cBus<I2cHw, P, 4, brio::BusPassThrough,
                         brio::ticks_from_ms<P>(20)>;   // the per-bus timeout
// main, after the clock task's init(): if I2cHw::init(clock, measured_rise_ns)
// answers false there is no bus; then run the kernel with I2c in its list.
extern "C" void SERCOM3_Handler() {
    if (I2cHw::isr()) { brio::post<I2c>(brio::TransferDone{I2cHw::status()}); }
}
// from an AO: {addr, tx spans as lend<Lease::reply>(...), rx, reply,
// speed} posted to I2c; the I2cDone reply carries i2c_ok, the wire's
// own answer (i2c_nack_addr is the address-scanner's probe result) or
// i2c_timeout.
```

Line by line: `I2cHw` names the engine over SERCOM3 with the pads
`my_pads` (an `I2cPads` constant naming the two pins: SDA is the
SERCOM's PAD[0] and SCL its PAD[1] by the chapter) and the SERCOM's core
clock taken from generator 0, which runs at the CPU rate; `I2c` is the
arbiter over that engine on the platform `P`
([platform.md](platform.md)), with four pending requests,
`BusPassThrough` (no policy of its own between the requests) and a
per-bus timeout of 20 ms in kernel ticks. **The timeout is not optional
on this chip**: a line a client holds in the middle of a tenure stops the
tenure with no flag this silicon raises outside its SMBus time-outs, so
without a timeout - `util/i2c_bus.hpp`'s default, 0 - that tenure never
ends and the arbiter serves nobody again. With one, the arbiter answers the
tenure `i2c_timeout` and `recover()`s the engine. (A line already held
when a request starts is `start()`'s to answer, with nothing on the wire:
the paragraph before "Documents of record".) The timeout counts the kernel's ticks, so the platform's
ticker must run, and it must sit above the longest tenure a client's
legal clock stretching makes (a whole tenure, not a byte;
`util/i2c_bus.hpp`'s comment). `I2cHw::init(clock, measured_rise_ns)`
takes the clock task's tag ([clock.md](clock.md)) and the bus's rise
time in nanoseconds, which enters the baud arithmetic (300 ns when it is
left out), and the rest of `main()` starts the kernel with `I2c` in its
list of active objects (`run()` calls every active object's `init()`);
the `extern "C"` function is the
SERCOM3 interrupt handler, as in C, under the name the crt's vector
table gives it, and `I2cHw::isr()` answers true when a tenure has just
completed, the edge on which the handler posts `TransferDone` with the
engine's status to the arbiter; and an active object (AO) fills a
`Request` - the 7-bit address, the bytes to write and the buffer to read
into, both lent with `lend<Lease::reply>(...)`, the reply channel, the
speed - posts it to `I2c` and receives `I2cDone` with `i2c_ok` or the
wire's answer (an address nobody acknowledged is `i2c_nack_addr`, the
probe result an address scanner reads). The Request's last field,
`engine`, is left out here and so takes its default,
`I2cEngine::interrupt`: every byte on the SERCOM's interrupt. A host given
a transmit engine runs a write that names `I2cEngine::dma` on the DMA
("How to use", the second block).

What decides correctness even there. `init()` comes after the clock
task's: the three speeds' register pairs are computed from the rate the
clock type claims (or from the `core_hz` a caller states for a divided
generator), not read from the hardware. `init()` answers false when even
the standard 100 kHz speed cannot be produced at that core rate, or a
synchronization of the peripheral, the forcing of the bus state to IDLE
included, did not complete; a faster speed the core cannot make is not
an error at init but a request answered `i2c_rejected` without moving a
byte, and so is a request whose address lies outside 0x08..0x77 - the
general call and the 10-bit prefixes among them, which every host
refuses ([../design/i2c-bus.md](../design/i2c-bus.md)) - and one that
names `I2cEngine::dma` on a host with no engine. The pads are handed to the SERCOM with input enable and no pull,
so the bus's pull-up resistors are the board's, and which pins may carry
I2C at all is the data sheet's per-package table, which no header symbol
encodes: the code cannot check the pins named. Every tenure that moves
the wire begins and ends in the SERCOM's interrupt, and a tenure that
names `I2cEngine::interrupt` - every tenure on a host with no engine,
and every read - takes one entry a byte there, so the SERCOM's vector
must be bound to `isr()` as above on every host; an unbound vector is a
weak alias of the crt's silent spin, where the program stops at the
first interrupt. A write that names `I2cEngine::dma` on an engined host
moves its bytes on a DMA channel, with three interrupts whatever its
length, and then the DMAC's vector must be bound to `dma_isr()` too, and
the channel counts against the image's budget of two, its one owner
SERCOM n's transmit request: a channel another request of the image owns
does not compile ([dmac.md](dmac.md), "One owner a channel"). The
request's buffers are lent: the client leaves them untouched and in
scope from the post until its `I2cDone` arrives, whatever the status,
and nothing checks it. And the wire decides the core rate this engine
can run at: the I2C logic has no input filter, so on a bundled pair with
crosstalk a 48 MHz core reads glitches as false Start and Stop
conditions and only a slowed core works (the headline section below);
generator 0 is the choice for a clean, short wire.

The page is long because the chapter is. In order: the documents of
record; the headline, the wire finding that decides the core rate; what
the silicon does (two register sets, SYSOP, the bus state machine, the
clock hold, the automatic length and smart mode as this silicon runs
them, the offer the engine takes or declines, the SMBus time-outs, the
errata as code); the types and verbs; how to use; the host's cost,
measured, and which engine to name by it; the bench findings beyond the
headline, the write on the transmit engine among them; and what is not
covered.

**A wire that is not free is answered at once.** `start()` reads
STATUS.BUSSTATE and both pads (PORT IN, the pads' input buffer on under
the SERCOM function) before it writes ADDR. BUSY - another host's tenure,
or a held SDA that fell under a high SCL - is answered `i2c_bus_busy`;
IDLE or UNKNOWN with a line low - a held line behind `recover()`'s forced
IDLE - is answered `i2c_line_held`; OWNER is the host's own last STOP
still going out and is left to the ADDR write. A START is never parked
behind another tenure, the case "A tenure into a busy bus parks in
hardware" describes. On `i2c_bus_busy` the request may be posted again; on
`i2c_line_held` freeing the wire is the program's (`unstick()`) ([design/i2c-bus.md](../design/i2c-bus.md), "A wire that is not free").

## Documents of record

SAM C20/C21 data sheet DS60001479M ch. 33 (over
the shared SERCOM ch. 30) and errata DS80000740S 1.17.x. Driver:
`samc21/i2c.hpp` over `Sercom<n>`'s instance facts (sercom.md owns the
address ladder; `i2cm_regs()`/`i2cs_regs()` and `gclk_slow_id()` sit
beside the SPI view); the transmit engine is `samc21/dmac.hpp`'s
`DmaTxEngine` ([dmac.md](dmac.md)). Family fixture
`test/family_samc21/i2c.cpp` + eight negatives (the per-bus timeout adds a
ninth at the util level: an engine without `recover()` refused);
the bench suite `test_samc_i2c`, eighteen letters (a letter is one
command key of a suite's console and the group of verdicts it runs;
`z` runs letter a, the block alone, and `y` the two-board letters, each
proving its peer first by a ping `twi_peer` alone acknowledges), and
`bench_samc`'s letter i, the cost. Both are two-board: the peer board
runs `twi_peer` on an AVR64EA48, an AVR DA/DB or a second SAM C21, one
`twi_link.hpp` wire format between them, commanded in band over the bus
under test. And `test_samc_rubato_i2c`
for the stack under the preemptive kernel (the last of the bench
findings).

## The headline: this peripheral has no input filter, and the wire decides everything

The C21's I2C logic - the host's bus monitor and the client's
Start/Stop/address machinery alike - samples SDA and SCL on
GCLK_SERCOMx_CORE with NO glitch filter. The AVR's TWI filters its
inputs, and that SMBus-grade suppression is what carries this very node
at 1 MHz there; the C21 believes every nanosecond of the wire.
On a clean short bus that is free speed. On a bundled desk - the I2C
pair riding a SEVEN-WIRE BUNDLE between the boards - per-edge crosstalk
(~100 ns class, SCL's driven edges coupling into the released SDA)
reads as false Start/Stop conditions, with three measured
consequences:

- **The host's glitch wall is a CORE-RATE wall, not an SCL wall.** A
  hand-driven tenure (SWD only, no driver code in the loop) dies with
  BUSERR+ARBLOST on its FIRST address at 48, 24 and 12 MHz core - at
  every SCL rate tried, including 25 kHz - while a 6 MHz core is clean
  six-for-six at SCL 400 kHz, and at a 32 kHz core the whole address
  was watched crossing the wire pin by pin and the peer ACKed it. Same
  registers, same wire, only the sampling rate moved: the fine core
  SEES the glitches, the coarse one steps over them.
- **A bundled pair therefore wants a slow core** - generator 6 =
  OSC48M/8 = 6 MHz is a notch above 400 kHz SCL and no more - and
  `I2cHost` has the two knobs that make that expressible: the
  `generator` template argument and `init(clock, rise_ns, core_hz)`'s
  stated core rate (the freqm reference_hz pattern: a divided
  generator's rate is the caller's claim). Fm+ (1 MHz) needs a 12 MHz
  core and is therefore UNREACHABLE behind such a wall: `speed_ok()`
  says so and a Request naming it is answered `i2c_rejected` without
  moving a byte - never run slow in silence.
- **The client cannot dodge the wall by slowing down, because it does
  not own the edges.** As a CLIENT the same silicon matched a
  bit-banged address (seconds per edge, driven from the AVR's PORT over
  UPDI) perfectly - AMATCH up, SCL stretched, registers identical to
  the failing case - and stayed DEAF to the peer's real 100 kHz host at
  BOTH 6 and 48 MHz core, while that host read a clean address NACK
  (MSTATUS 0x72, the same nobody-home signature the AVR's TWI reports).
  A client must follow foreign edges wherever they land; per-edge
  glitches reset its machinery every time.
- **AND THE FIX IS MEASURED, NOT JUST NAMED - with its confound
  stated.** With the I2C pair wired SHORT AND SEPARATE the
  wall is gone: the whole suite runs with BOTH ends' cores at 48 MHz -
  the peer's client serves the command channel at the very rate that is
  stone deaf on the bundle, the client letter takes a foreign 100 kHz
  host's burst byte-exact and rests its data verdicts on it, and
  fast-mode-plus (unreachable behind the bundle's 6 MHz core) runs 25
  tenures x 16 bytes in 6 ms, all i2c_ok. TWO THINGS DIFFER TOGETHER,
  though, and the experiment does not split them: the clean pair is
  both shorter AND out of the bundle. Since the identified aggressor
  was largely SCL's own edges coupling into the released SDA - and SDA
  and SCL are still adjacent, being a pair - the LENGTH of the parallel
  run (which mutual capacitance scales with) is plausibly the dominant
  term and the bundle its multiplier. What is measured: the long
  bundled pair dies above a 6 MHz core; the short separated pair is
  clean at 48. The split between length and separation is not.

## What the silicon does

**Two register sets, really different.** Unlike the SPI's SPIM/SPIS
pair, I2CM and I2CS differ at the same offsets (the client has no BAUD
and no bus state; AMATCH/DRDY/PREC against MB/SB; different STATUS
bits) - so `samc21/i2c.hpp` carries TWO resources, `I2cm<n>` and
`I2cs<n>`, and the role picks which one speaks the truth.

**The host's third SYNCBUSY bit.** Beside SWRST and ENABLE the host
has SYSOP, raised by writing CTRLB.CMD, STATUS.BUSSTATE, ADDR or DATA
while enabled (33.6.6). Every such store in the driver waits first
(the sdadc discipline).

**The bus state machine and its exits.** A freshly enabled host is
UNKNOWN and leaves it by a Stop, by the INACTOUT time-out, or by
software forcing IDLE (33.6.2.3). Measured: with no time-out the state
sits in UNKNOWN until `force_idle()`; whether INACTOUT walks it out by
itself came out both ways on this bench (IDLE on one run, still
UNKNOWN on the next, same code) - the suite records the observation
and relies on `force_idle()`, which the engine's init always spends.

**MB/SB hold SCL.** Both host flags stretch the clock until software
answers with DATA, ADDR, a command or a flag clear - unlimited time to
respond. STATUS.CLKHOLD says so, and erratum 1.17.8 (live) makes that
bit writable against the datasheet - writing it corrupts the clock
hold, so both resources' W1C masks exclude bit 7 by construction
(`I2cmStatus::w1c_all` / `I2csStatus::w1c_all` cannot express it).

**One wire fault raises MB and ERROR together**: an ISR that consumes
MB and leaves ERROR standing lets the level storm the vector with main
starved - measured, with IPSR reading the SERCOM's IRQ and INTFLAG
0x80. So every exit of the engine sweeps all flags and W1C statuses
(`finish()`), and a flag arriving with no tenure in flight is swept by
the idle guard rather than returned to.

**A tenure into a busy bus parks in hardware.** Writing ADDR while
another agent holds the wire parks the START until the bus idles
(33.6.2.4.2). Behind a real foreign tenure it fires at that tenure's
STOP: started 1 ms into the peer's 16-byte write, a tenure waits it out
and completes (letter o). Behind a phantom - the peer pinning SDA low
from a pin, no tenure around it - the bus reads BUSY for the hold's
whole length, not one byte moves, and on this silicon the parked START
does not fire when the hold releases (the phantom Start keeps the state
machine BUSY and even a configured INACTOUT does not walk it back): the
way out is the engine's own re-init, and letter g prints the timeline.

**Writing ADDR is the clear ceremony.** BUSERR, ARBLOST, LENERR and
the time-out statuses auto-clear on the next tenure's ADDR write
(33.10.7), which is why the engine starts a tenure with no ceremony.

**The automatic length, as this silicon runs it** (ADDR.LEN + LENEN,
33.10.9, 33.6.4.1.2; every point traced flag by flag against the peer at
100 kHz; the host uses it for the write on the transmit engine alone, the
table below):

- A WRITE under LEN = n raises MB after the address and after every data
  byte but the n-th, each with the clock held for the next DATA; after
  the n-th it sends the STOP by itself and no flag rises - no MB after
  the last byte, none after the STOP, the bus simply going IDLE. With
  LEN = n + 1 the MB after byte n stands with the clock held and its
  acknowledge read, ready for a STOP or a repeated START.
- A NACK under LEN - the address's or any data byte's before LEN - is
  LENERR + RXNACK + ERROR with no MB, and the STOP already sent: one
  signature for an absent client and for a refused byte.
- A READ under LEN = n raises SB for each byte; the DATA read of the
  n-th sends the NACK and the STOP by themselves. SB then stands for a
  while (some hundred cycles at 100 kHz), and an ADDR written while it
  stands is taken as a repeated START: the next tenure dies in BUSERR +
  ARBLOST, whether or not software swept the flag first. Waiting for SB
  to fall, then writing ADDR, is clean: the host holds the new START
  until its own STOP has left.
- An empty probe under LEN = 0 is the STOP after the address's ACK, again
  with no flag; to nobody, RXNACK and the STOP with no ERROR.
- LEN is eight bits (33.10.9): 255 bytes is the longest counted tenure,
  so a write that wants the MB after its last byte (LEN = n + 1) is at
  most 254 bytes long.

**Smart mode, as this silicon runs it** (CTRLB.SMEN, 33.6.3.2): the DATA
read sends ACKACT and clocks the next byte in whatever ACKACT says -
with ACKACT = NACK the read sent the NACK and still read one more byte
(measured), unlike the AVR TWI's smart mode, which sends nothing on a
NACK. So the last byte is closed by the STOP command with its NACK while
SB holds the clock, synchronized, and only then read (33.10.10's
"reading the last data byte after the stop condition has been sent").
And ACKACT persists: a read's closing NACK leaves it set, and the next
read's first DATA read would NACK that byte - every reading phase puts
ACK back first.

### What the silicon offers for the cost, and what the engine takes

| item | where | the engine |
|---|---|---|
| MB / SB, one interrupt a byte with the clock held | 33.6.2.4, 33.10.6 | THE PUMP: every tenure named `I2cEngine::interrupt`, every read, and a write the transmit engine does not carry (255 bytes, or no buffer). One STATUS snapshot a handler, the SYSOP wait inline (one load when the last operation synchronized long ago) |
| smart mode | 33.6.3.2 | USED, always: a pumped read byte is one DATA load, no command and no SYSOP wait |
| the transmit DMA request | 33.6.4.1.2, table 33-2 | USED, for a write that names `I2cEngine::dma` on a host given a `DmaTxEngine`: the block starts at the address's MB, three interrupts a write whatever its length (below the table) |
| the receive DMA request | 33.6.4.1.2, table 33-2 | DECLINED: a read runs on the pump. Of the shapes the DMAC's two-channel budget rests on ([dmac.md](dmac.md), "What the rule rests on"), the I2C one is a write-only channel beside a console's; an I2C receive phase was not measured there |
| ADDR.LEN + LENEN | 33.10.9 | USED, by the engined write alone, with LEN = n + 1: LEN keeps the channel from feeding DATA past a NACK, and the extra one leaves the MB the write ends on. So the engine carries 1 to 254 bytes; a write of 255 runs on the pump. The pump closes a read by smart mode and a write by its last MB |
| quick command (QCEN) | 33.6.3.4 | DECLINED for the probe: an empty request costs one MB either way. On the wire (letter m) it changes a READ alone: SB after the address's acknowledge, nine SCL rises, where a plain read clocks the byte in first (seventeen); a write raises MB at the acknowledge either way |
| SCLSM = 1 | 33.6.2.4.5 | DECLINED: the engine's decisions are taken before the acknowledge (SCLSM = 0), and erratum 1.17.13 refuses it beside QCEN |
| High-speed mode | 33.6.2.4.6 | REFUSED: errata 1.17.7 and 1.17.9 |
| the SMBus time-outs | 33.6.3.1 | the caller's, over `configuration()` (the finding above); the engine answers a time-out's ERROR with `i2c_bus_error` |
| INACTOUT | 33.6.2.3 | USED: 205 us, the BUSY state's escape |

**The write on the transmit engine, as this host runs it.** A write of n
bytes (1 to 254) that names `I2cEngine::dma` writes ADDR with LENEN and
LEN = n + 1, MB and ERROR armed. The address's MB is the one proof the
client acknowledged it, so the block starts there: the channel is enabled
on the standing transmit request, which fires its first beat, and MB is
disarmed while the block runs: every byte that leaves raises it
(33.10.6), and the beat that writes the next DATA clears it. Measured
with MB left armed through the block (`bench_samc` letter i on an image
changed in that alone), a write of 16 bytes took 17 to 19 interrupt
entries instead of three and a write of 254 took 255 to 257 (the tick's
entries taken out) - an entry for very nearly every byte, each about 150
cycles with the meter's stamps, so that the 254-byte write at 400 kHz
kept the core busy 96701 cycles against about 4000 with MB disarmed. The block's end (TCMPL, in the
DMAC's vector) re-arms MB, and the MB after byte n - LEN not yet reached,
the clock held - is where the host sends its STOP or its repeated START.
Three interrupts a write: the address's MB, the block's TCMPL, the last
byte's MB. What ends a write early:

- a NACK of the address or of a data byte is LENERR with ERROR, the STOP
  already sent by the silicon (33.6.4.1.2), answered `i2c_nack_addr`
  before the block started and `i2c_nack_data` after;
- a NACK, a lost arbitration or a bus error while the block still has
  beats leaves the channel enabled, with no trigger to come: the host
  abandons it in the SERCOM's vector (`TxEngine::abandon()`, the channel
  reset and counted in `TxEngine::faults()`) - a channel disabled
  mid-block with no beat in flight, [dmac.md](dmac.md)'s "The rule's
  exceptions" - and a block already over is completed, uncounted, its
  TCMPL taken there so no later write reads it as its own;
- a transfer error on the channel (TERR: the channel disabled by the
  silicon with its count written back, 25.6.2.8) is abandoned in the
  DMAC's vector and the STOP sent, the tenure ended `i2c_dma_fault`
  (`samc21/i2c.hpp`, the first engine-defined code after
  `util/i2c_bus.hpp`'s four).

The engine's launch refuses nothing: the channel is armed at `init()`,
the host checks the count before it writes ADDR, and a block is started
only on an idle channel, every tenure that started one ending it.

**The SMBus time-outs bound a client's hold of SCL, as 33.6.3.1 reads -
when they are armed, on a slow clock weighed to 32 kHz.** Under LOWTOUTEN
and SEXTTOEN a client stretching every byte by 40 ms ends the tenure at
29 ms, inside the 25..35 ms window, and the engine answers
`i2c_bus_error` (letter j). They bound the host's own unserviced hold as
well: MB left unserviced trips LOWTOUT at 29 ms measured, with the
chapter's exact signature - STATUS.LOWTOUT + BUSERR and INTFLAG.ERROR
beside the still-standing MB. MEXTTOEN, the host's own extend, polices
that same unserviced hold alone - STATUS.MEXTTOUT + BUSERR and
INTFLAG.ERROR, LOWTOUT never reached - and does not see a client's
stretch: two bytes stretched 15 ms each complete `i2c_ok` under it.
**The three counts are not the chapter's numbers.** Timed in
microseconds on the meter FREQM weighs (33.0 to 33.1 kHz, the factory
trim), every shot of three runs: LOWTOUT at 963 or 964 meter cycles,
SEXTTOEN alone (one 40 ms stretch, timed from the tenure's start to its
completion, the address and a byte included) at 966 or 967, MEXTTOEN at
482 or 483 (sixteen shots a run, a spread of about 30 us). At 32.768 kHz
those are 29.4, 29.5 and 14.7 ms: LOWTOUT inside its
25..35 ms window, but SEXT and MEXT late against the 25 and 10 ms
33.6.3.1 states - MEXT exactly half of the other two - and both errata
documents silent. A design that leans on SMBus's T_LOW:SEXT and
T_LOW:MEXT gets them from this silicon at those counts. Two operational rules the chapter does not
state: the counter arms at configure() - the enables left in CTRLA by an
earlier configuration time nothing until a fresh disable/write/enable
cycle - and a wrong-rate meter is mute, not scaled: with
GCLK_SERCOM_SLOW at 48 MHz the same hold never trips at all (a
clock-domain limit), so a design that enables these time-outs must weigh
its slow clock (the suite prices its OSC32K meter on FREQM, 33.0 to
33.1 kHz with the factory trim). And a third, the one that hid the first finding
for a while: `I2cm<n>::configure()` disarms every interrupt, so a caller
that reconfigures the resource behind a running engine must start from
`I2cHost::configuration()` - which keeps smart mode, the INACTOUT escape
and the rest of what the engine relies on - and the engine arms ERROR
again with every phase. What the time-outs cannot see is a wire wedged
by SDA: a START written there parks with no clock moving. `start()`
therefore reads the bus first and answers such a wire `i2c_bus_busy`
inside the call (letters g and l), and a tenure that parks anyway is
answered by the arbiter's per-bus `timeout_ticks` (util/bus_master.hpp)
with `i2c_timeout` on the kernel's clock and a `recover()` of the
engine; the wire - unstick(), re-probing the clients - stays the
application's recovery ladder (docs/design/i2c-bus.md).

**Erratum 1.17.16 not reproduced in I2C mode either**: SWRST from the
disabled state reset the block with its synchronization completing
(0x30200014 -> 0), matching the SPI-mode measurement. The enable-first
discipline is kept in both resources - the sheet marks every revision
and the cost is one enable.

**The rest of the errata as code.** 1.17.10 (10-bit client addressing
dead): `I2csConfig` has no ten-bit knob at all. 1.17.11 (client error
bits not cleared with AMATCH): `I2cs::clear_errors()` writes them by
hand and `answer_address()` spends it on every match. 1.17.13 (quick
command + SCLSM=1 = bus error): the pair is refused at compile and run
time. 1.17.21 (AACKEN broken on repeated start): no AACKEN knob - an
AMATCH handler is the workaround's own prescription and `I2cClient` is
one. 1.17.22 (client RXNACK invalid at the first DRDY): the software
flag the workaround prescribes is `I2cClient::first_drdy()`, armed by
the acknowledged AMATCH. 1.17.6/7/9 (repeated starts in 10-bit and
High-speed): the engine's only repeated start is the 7-bit
write-to-read turn, which none of them touches; HS itself is refused
by `i2cm_config_valid()` (both its repeated-start halves are broken
with no workaround, and no bench wire here could carry 3.4 MHz).

## Types and verbs

- **`I2cm<n>` / `I2cs<n>`** - the two resources: full register
  surfaces, enable-protected configuration written disabled, bounded
  synchronization waits, the SYSOP discipline (host), the CLKHOLD-free
  W1C masks, `force_idle()`, the erratum sweeps - and the client's
  `end_transaction()` (table 33-3's CMD 0x2: after the host's closing
  NACK of a read tenure the machinery goes back to waiting for a start
  instead of stretching for a byte nobody wants - what a client that
  serves reads needs).
- **`i2c_baud_for(gclk_hz, scl_hz, rise_ns, fast_plus)`** - the
  chapter's own formula solved for BAUD/BAUDLOW, the rise time an
  argument (a budget that ignores it lands T_LOW under the
  specification floor), the Fm+ 1:2 split per the chapter's note,
  rounding that never lands above the request, and
  `i2c_scl_hz()` as the readback. Pinned by static_asserts.
- **`I2cHost<n, pads, generator, TxEngine>`** - the engine
  `util/i2c_bus.hpp` (= BusMaster) drives: the I2cHost Request every
  target shares, field for field ({addr, tx, tx_len, rx, rx_len,
  ReplyTo<I2cDone>, speed, engine}; one tenure = write, read, or
  write-then-read on a repeated START; the empty request is the address
  probe; `engine` sits in the padding after `speed`, so the Request is no
  larger for it, a static_assert in the header holding it there),
  asynchronous whenever the wire moves, smart mode always on, `init()`
  starting from a reset SERCOM and `release()` disabling and gating it with
  no reset ([dmac.md](dmac.md), "A released requester"), the i2c_*
  status vocabulary on the wire (nack_addr for any address nobody
  acknowledged, nack_data for a refused written byte, arb_lost,
  bus_error), per-speed register pairs cached with `speed_ok()` and the
  refused-not-slowed rule (a speed the core cannot make, and an address
  outside 0x08..0x77, are answered `i2c_rejected` inside `start()`, the
  synchronous completion, delivered through the arbiter, and so is
  `I2cEngine::dma` on a host with no engine). `I2cEngine::interrupt`, the
  default, rides the byte pump, one interrupt a byte. `TxEngine` is
  `NoDmaEngine` by default, or a `DmaTxEngine<ch>` of `samc21/dmac.hpp`
  (a receive engine there does not compile: the slot is the transmit
  engine's, `neg/i2c_engine_slot_receive_engine.cpp`, and there is no
  second slot, `neg/i2c_engine_slot_absent.cpp`): then `has_engines` and
  `has_dma` are true, `init()` arms the channel, and a write of 1 to
  `dma_write_max` (254) bytes naming `I2cEngine::dma` rides it, the rest
  of that Request - its read half, a write of 255 - on the pump;
  `dma_isr()` is the DMAC vector's body, and `i2c_dma_fault` the status
  of a write the channel's bus error ended. `configuration(speed)` is the resource
  configuration the engine runs, what a caller that reconfigures the
  resource behind it starts from. `unstick()` - nine open-drain pulses
  and a Stop by hand, which leaves a healthy wire untouched (SDA read
  first; zero pulses is the answer and the action) and a held clock too
  (SCL read before SDA and at every release: low, `i2c_unstick_clock_held`,
  the pulses stopped, no Stop and the bus not forced idle) - and `recover()`,
  the init() tail re-run from the cached configuration, an engined
  write's block abandoned first: what a timed I2cBus calls on a tenure that never answered,
  and the only way out of a START parked behind a phantom hold on this
  silicon (the release does not fire it - letter g). recover() fixes the peripheral;
  unstick() fixes the wire; neither replaces the other. No placement
  parameter: the event entry is inline in the vector that binds it, and
  a program that wants it in SRAM places that vector in `.fast_text`
  ([platform.md](platform.md), "A handler in SRAM"); the entry as a
  util/placement.hpp `InRam` instance behind a vector in the flash was
  measured and declined (below).
- **`I2cClient<n, pads, generator>`** - the polled surface plus the ISR
  body (the SpiClient position: a client is a protocol and the
  protocol is the application's), with the erratum discipline built
  in: `answer_address()` sweeps 1.17.11's leftovers and arms
  1.17.22's `first_drdy()` gate; `take()`/`give()` ride CTRLB.CMD 0x3
  with the acknowledge action.

## How to use

The device client on the arbitrated bus, the smallest use the opening
reads line by line - an excerpt, assuming the bus's pads `my_pads`, the
platform `P` and the clock task's `clock`:

```cpp
using I2cHw = brio::I2cHost<3, my_pads>;          // generator 0 on a clean wire
using I2c = brio::I2cBus<I2cHw, P, 4, brio::BusPassThrough,
                         brio::ticks_from_ms<P>(20)>;   // the per-bus timeout
// main, after the clock task's init(): if I2cHw::init(clock, measured_rise_ns)
// answers false there is no bus; then run the kernel with I2c in its list.
extern "C" void SERCOM3_Handler() {
    if (I2cHw::isr()) { brio::post<I2c>(brio::TransferDone{I2cHw::status()}); }
}
// from an AO: {addr, tx spans as lend<Lease::reply>(...), rx, reply,
// speed} posted to I2c; the I2cDone reply carries i2c_ok, the wire's
// own answer (i2c_nack_addr is the address-scanner's probe result) or
// i2c_timeout.
```

A write on the transmit engine, beside a console whose transmitter runs
on the image's other channel - an excerpt: it assumes the console's pads
`console_pads` ([sercom.md](sercom.md)), the bus's `my_pads`, the platform
`P`, an active object `Me` that takes `I2cDone`, and a buffer `run`, an
array of 32 `uint8_t` that `Me` leaves untouched until the reply:

```cpp
#include "kernel/time.hpp"
#include "samc21/dmac.hpp"
#include "samc21/i2c.hpp"
#include "samc21/sercom.hpp"

using Serial = brio::Uart<5, console_pads, 64, 256, brio::DmaTxEngine<0>>;
using I2cHw = brio::I2cHost<3, my_pads, 0, brio::DmaTxEngine<1>>;
using I2c = brio::I2cBus<I2cHw, P, 4, brio::BusPassThrough,
                         brio::ticks_from_ms<P>(20)>;
static_assert(I2cHw::has_dma);               // this program needs the engine

extern "C" void SERCOM3_Handler() {
    if (I2cHw::isr()) { brio::post<I2c>(brio::TransferDone{I2cHw::status()}); }
}
extern "C" void DMAC_Handler() {             // every owner of a channel
    (void)Serial::dma_isr();                 // the console's blocks
    if (I2cHw::dma_isr()) { brio::post<I2c>(brio::TransferDone{I2cHw::status()}); }
}

// in a handler of Me: a display's 32-byte command run, on the engine
brio::post<I2c>(I2cHw::Request{.addr = 0x3C,
                               .tx = brio::lend<brio::Lease::reply>(run),
                               .tx_len = 32,
                               .rx = {},
                               .rx_len = 0,
                               .reply = brio::reply_to<Me, brio::I2cDone>(),
                               .speed = brio::I2cSpeed::fast_400k,
                               .engine = brio::I2cEngine::dma});
```

`DmaTxEngine<1>` puts the I2C host's writes on DMA channel 1 and the
console's transmitter is on channel 0: the image's two channels
([dmac.md](dmac.md), "The rule"), each with one owner, claimed when the
program is compiled ("One owner a channel" there).
Both vectors are the program's. The SERCOM's still ends every tenure, and
the DMAC's serves both owners, the cast discarding the console's answer
(its receive edge, which a transport with no receive engine never raises);
`dma_isr()` answers true only when a transfer error ended the write. The
arbiter carries the per-bus timeout of the smallest use, for the same
reason. The request names `I2cEngine::dma`: its 32 bytes go out on the channel, with
three interrupts in all instead of thirty-three. A read in the same
Request would still run on the pump, and a write of 255 bytes too.
`I2cEngine::dma` costs the core fewer cycles from four bytes up, and it
does not hold the clock low between the bytes ("Which engine, by the
cycles", below).

## The host's cost, measured (bench_samc letter i)

SERCOM3 on PA22/PA23 at 48 MHz against an AVR64EA48 running
`twi_peer` as a client at 0x2C on the desk's 5 V node (its CLK_PER the
board's 20 MHz quartz); the SCL period is
the register pair's on this node (481, 121 and 49 cycles at 100 kHz,
400 kHz and Fm+, 166 ns rise); `wire` is the tenure's SCL rising edges
times that period. THE PEER IS A POLLED CLIENT and stretches every byte
by its own turnaround - about 280 cycles a frame on a read at 400 kHz,
which a 255-byte read reads almost alone (x 1.26) - so the host's own share is
the difference between the columns, and its CPU is `busy` and `isr`.
Best of 8, three runs (a range is the runs' lowest to highest), CLK_CPU cycles; `plain` is the engine with the thread
spinning on the completion edge and no stamp in the vector, `metered`
the same engine with the thread idling masked between the vector's
edges and every entry stamped (56 cycles an entry inside `isr`). The
meter counts SysTick's entries too: `irq` and `isr` hold one tick a
millisecond of wall, 40 cycles each in this image:

| tenure | wire | plain | metered: wall (irq, isr, busy) |
|---|---|---|---|
| 1-byte write, 400 kHz | 2299 | 3325 to 3334 | 3650 to 3696 (2, 572, 1479) |
| 1 + 1 register read, 400 kHz | 4598 | 6064 to 6069 | 6520 to 6564 (3, 873, 2002) |
| 16-byte write, 400 kHz | 18634 | 24522 to 24576 | 27098 to 27194 (17 to 18, 3632 to 3672, 7869 to 7992) |
| 16-byte read, 400 kHz | 18634 | 23382 to 23459 | 26018 to 26029 (16 to 17, 2951 to 2991, 6994 to 7034) |
| 255-byte read, 400 kHz | 278905 | 350561 to 350871 (x 1.26) | 388607 to 388731 (263 to 264, 45096 to 45136, 103307 to 103589) |
| 255-byte write, 400 kHz | 278905 | 363134 to 363164 (x 1.30) | 401748 to 401818 (264 to 265, 52708 to 52748, 111035 to 111258) |
| 255-byte read, 100 kHz | 1108705 | 1141138 to 1142332 (x 1.03) | 1168519 to 1168767 (279, 45736, 107342 to 107614) |
| 255-byte read, Fm+ | 112945 | 194231 to 194395 (x 1.72) | 232521 to 232640 (260, 44976 to 45005, 102106 to 102415) |

What the rows say:

- THE PUMP'S BYTE: 205 cycles an entry for a written byte and 176 for
  a read one, the same at the three speeds - `isr` less the ticks'
  cycles, over the SERCOM's entries (256 for a write of 255 bytes, 255
  for a read), the stamps included; 149 and 120 without them, and 148
  and 119 for each byte a tenure adds (the slope, the next section's
  b). One STATUS
  snapshot, the SYSOP wait (a call to the resource's bounded wait), and
  on a read the DATA load alone - smart mode. A short tenure carries the
  START through `start()` (264 to 292 cycles), two interrupt entries
  and exits behind two flash wait states, and the completion edge.
- THE SAME CODE COSTS WHAT ITS PLACE IN THE FLASH COSTS: the pump's
  `settle()` is the same instructions, byte for byte, in three images
  of this letter whose code lies at other addresses, and its written
  byte measured 188, 193 and 205 cycles an entry, its read byte 157, 170
  and 176 (counted as above) - the two wait states behind the NVMCTRL cache (the
  file header of `bench_samc`).
- IN SRAM (`bench_samc_ram`, the vector in `.fast_text`, three runs): the pump's
  entry costs 128 cycles for a written byte and 113 for a read one,
  counted as above (the stamps 38 cycles there and a tick 28, letter r
  of the same image), against 205 and 176 from the flash behind two wait
  states; 90 and 75 without the stamps, against 149 and 120. The
  written byte's SYSOP wait stays a call, through a veneer back into
  the flash, and so does `settle()`, the first and the last entry of a
  tenure; the host takes no placement. At Fm+ the polled peer's
  turnaround, not the host, paces a long tenure (x 1.72 above). The
  same image's engined write ("Which engine", below, counted the same
  way) costs 995 cycles - `start()` 275, the three entries 720 - against
  the pump's 470 and 89 for each byte added, so the crossing there is
  six bytes;
  but the image runs the engined host's SERCOM body from the flash,
  called out of line (the next section), so two of those three entries
  are the flash's and the figure is not an SRAM program's.

### Which engine, by the cycles (bench_samc letter i)

The same letter runs a second host type on the same SERCOM3, given a
transmit engine (`i2c.write.dma`, `i2c.wr.dma`), against the same peer
inside the same serve. Its engine is on channel 0, which is SERCOM3's in
the bench image that carries this letter (the bench's console runs on its
interrupt); a program like the excerpt above, whose console holds
channel 0, gives the I2C host channel 1. The two host types take the SERCOM in turn, and the one
SERCOM3 vector the letter binds serves whichever holds it, by a flag; it
calls the engined host's body out of line, so that the pump's body stays
the vector's alone, as in a program that binds one host (flattened
beside it, the second body measured 26 cycles more on every pumped byte,
one image against another; the cost section's last points say how far
an image's layout alone moves a figure). Letter r's instrument costs are
taken out: 56 cycles of stamps an entry inside `isr`, one ruler read
(63) inside `start()`, and the ticks as above. The figures are the same
at 100 kHz, 400 kHz and 1 MHz, to the cycle:

| write of n bytes | `start()` | vector bodies (entries) | core cycles |
|---|---|---|---|
| `interrupt`, n = 1 | 201 | 460 (2) | 661 |
| `interrupt`, each byte more | - | 148 (1) | + 148 |
| `dma`, n = 1 .. 254 | 275 | 782 (3: two SERCOM, one DMAC) | 1057 |
| `dma`, n = 255 | as `interrupt` | as `interrupt` | the pump's |

So E, the engine's cost to the core of a write, is 1057 cycles whatever
its length; F, the pump's beyond its bytes, is 661 - 148 = 513; and b,
the pump's cost of a byte, is 148. The engine costs the core fewer cycles
from the smallest n where E <= F + n x b ([the I2C bus design
page](../design/i2c-bus.md)): 1057 <= 513 + 4 x 148 = 1105, so **from
four bytes**, by 48 cycles there and by 148 more a byte after; at three
bytes the pump is 100 cycles cheaper. The crossing was four in another
image of this letter too, its code at other addresses (E 1034 against F
511 and b 136). A Request's read half has no such choice (it always runs on the
pump), so a write-then-read pays the difference on its write half:
a register read of one written byte and one read costs 1406 cycles with
`dma`, 906 with `interrupt` - 500 more: the write half's 396, and 104 on
the read half, whose entry on the engined host passes through that
host's body, called out of line in this letter (measured, not itemized
further). The
hardware's own entry and exit, which no stamp sees, falls on every entry,
and the pump has n + 1 of them to the engine's three, which moves the
crossing toward the engine, never away.

**The wire is the larger difference.** A pumped written byte holds SCL
low from its MB until the vector writes DATA (MB holds the clock,
33.10.6), while on the engine the channel answers the transmit request
with no interrupt between. The same peer, 255 bytes on the pump and 254
on the engine, walls in cycles against each tenure's own wire, in the
two ways the letter runs every tenure: `plain`, the thread spinning on the
completion and no stamp in the vectors, which leaves the vector's own
path between MB and DATA; and `metered`, the thread asleep between
entries and the meter's stamps in each vector, as the cost table's last
column. The last column is the pump's time above its wire less the
engine's, over 255 bytes:

| SCL | `interrupt`, 255 bytes: wall plain / metered (wire) | `dma`, 254 bytes: wall plain / metered (wire) | the pump's hold a byte, plain / metered |
|---|---|---|---|
| 100 kHz | 1152108 to 1152760 / 1181790 to 1181948 (1108705) | 1110862 to 1113634 / 1111120 to 1114163 (1104376) | 136 to 145 / 248 to 261 cycles |
| 400 kHz | 363134 to 363164 / 401748 to 401818 (278905) | 323205 to 323347 / 323500 to 323631 (277816) | 152 / 302 to 303 cycles |
| 1 MHz | 206069 to 206183 / 245397 to 245825 (112945) | 167427 to 167467 / 167755 to 167852 (112504) | 150 / 303 to 304 cycles |

What stays above the wire on the engine is the polled peer's own stretch
(the cost section above), the same in both runs. At 1 MHz the pump turns
a 255-byte write into 4.3 ms of bus spinning and 5.1 ms asleep, where
the engine takes 3.5 ms either way.

**The core sleeps while the channel works.** The platform's idle is a
WFI in whatever sleep mode PM.SLEEPCFG holds ([platform.md](platform.md)),
and in IDLE the CPU stops while the AHB and APB clocks stay with the
peripherals that request them (19.6.3.3.1), the DMAC among them: a channel
runs in any sleep mode, standby only with its RUNSTDBY set (25.6.7). So an
engined write costs no sleep in IDLE, and wakes the core three times where
the pump wakes it n + 1 times. A STANDBY entered with a block in flight is
outside what this stratum has run ([dmac.md](dmac.md), "Not covered yet").

None of this is read by the code: the program names its engine.

## Bench findings (beyond the headline)

- The command channel itself is the proof of the host: every twi_link
  command is TWO tenures of the engine under test (a write carrying
  the frame, a read collecting the answer), and letters b..k ran
  hundreds of them.
- The tenure shapes: write, read and write-then-read all i2c_ok; the
  peer saw the combined tenure as TWO address matches on one tenure
  (the repeated start from the client's side) and accounted all 24
  bytes.
- The vocabulary on the wire: a deaf peer answers the write AND the
  empty probe with i2c_nack_addr; a commanded NACK on the 3rd data
  byte comes back i2c_nack_data with the peer's own report_nacked
  beside it; a write to 0x7A and one to the general call are answered
  true and i2c_rejected by `start()`, and the peer's client, answering
  the general call, takes only the write to its own address that
  follows - one match, two bytes.
- Clock stretching is flow control: a client holding every data byte
  2 ms stretched an 8-byte tenure to exactly 16 ms, data intact,
  i2c_ok.
- The speeds: 25 tenures x 16 bytes in 40 ms at 100 kHz, 13 ms at
  400 kHz and 7 ms at Fm+ - the peer's polled turnaround rides on top of
  the divisor, a polled client pacing the bus exactly as the AVR's TWI
  measures it from the other side.
- THE SCL RATE ON THE WIRE (letter f; [../design/overview.md](../design/overview.md),
  "A loop proves the bytes, never the rate"). A tenure's wall cannot
  time the host's clock here - the polled peer stretches every byte, and
  a clock that runs fast hides under one that waits - and PA23 cannot be
  SERCOM3's pad and an EIC line at once. But its input buffer stays on
  under the SERCOM function, so a loop in SRAM samples SCL through one
  16-byte write over the IOBUS (single-cycle, 28.6.5, the pin's group in
  continuous sampling, 28.8.10), four instructions a sample, and takes
  SysTick's count at every rising edge; the mean of the rise-to-rise
  intervals within a quarter of their lower quartile is the host's unhindered
  period (the holds and stretches fall between bytes and before an
  acknowledge). With the node's 166 ns rise given to `init()`, three
  runs against the AVR64EA48 peer: 100 kHz at 998 to 1000 thousandths of
  the rate asked (479.8 to 480.8 cycles a period), 400 kHz at 1009
  (118.8), Fm+ at 930 to 932 (51.5) - inside the bracket, never more
  than 2 % above the rate asked and within a quarter below it. At Fm+
  the sampler is at its limit: an edge's own path and a period nearly
  meet, so 114 to 116 of the write's 153 rise-to-rise intervals are
  caught, about half of them a single period and the rest two or more. Every
  disturbance lengthens an interval, so the reference is the LOWER
  QUARTILE, not the median, which at Fm+ can fall on the doubled
  intervals - and the reading is the coarsest of the three.
- A RISE BUDGET IS NOT A MARGIN. The formula (33.6.2.4.1) subtracts the
  rise from the period the register pair makes, so a budget longer than
  the bus's rise runs SCL FAST by the difference: the same letter with
  `init(clock, 300)` on this 166 ns node measured 100 kHz at 1011 to
  1012 thousandths and 400 kHz at 1070 to 1075 - 7 % above the rate
  asked, outside the bracket. A program states the rise its bus has.
- unstick(): 0 pulses on a healthy wire, and none SPENT - the verb
  reads SDA before driving anything - against exactly 4 with the peer
  releasing on the 4th falling edge, the same number the AVR's verb
  reports. Asked inside the peer's 40 ms stretch (letter i), it reads
  SCL low and answers `i2c_unstick_clock_held` with the pulses stopped,
  no Stop and the bus state left as the SERCOM saw it: ten runs, all
  green.
- THE KERNEL LETTER: four tenures queued in one dispatch came back
  through their own ReplyTo in order over the real wire, the one aimed
  at an empty address answered i2c_nack_addr IN ITS PLACE; an
  over-full arbiter rejected immediately; an idle bus voted ok on
  PrepareSleep and a busy one refused. `util/i2c_bus.hpp` and
  `util/bus_master.hpp` arbitrate this engine as written: the same
  vocabulary both buses speak on every target.
- THE HELD WIRE REFUSED (letter g, ten runs of ten): a tenure into the
  peer's SDA hold of 100 ms is answered `i2c_bus_busy` inside `start()`
  at once, the bus reading BUSY and nothing completing while the hold
  stands (BUSSTATE Busy from the start, Idle at 92 ms in one run), and
  the next command round trip is clean.
- THE TIMED BUS (letter l, ten runs of ten): a tenure into the peer's
  SDA hold (its 400 ms deadline) under a 35 ms arbiter is answered by
  `start()` itself, `i2c_bus_busy`, within a millisecond, WITH THE WIRE
  STILL HELD - never the arbiter's timeout -, no stale event follows,
  and the same bus AO carries the next tenure i2c_ok after the release;
  a client stretching every byte 1 ms completes i2c_ok under the same
  limit (stretching is flow control - the limit sits above the tenure).
  The race legs (a stale timeout, a straggler completion) are the host
  suite's, deterministic on the virtual clock.

- THE CLIENT ROLE (letter h): the peer's host writes ten bytes to this
  board's client, which takes them byte-exact by polling - AMATCH, the
  direction, the data, the Stop - while the peer's host reads every byte
  acknowledged. The choreography's one trap: the tenure that arms the
  peer goes to an address NOBODY holds; aimed at the peer's own parked
  client, that client stretches it through the whole lead-in and the
  peer's held START fires on its STOP, before this board is a client.
- THE QUICK COMMAND (letter m), counted on SCL through the pad's input
  buffer: with QCEN a READ raises SB after nine rises - the address and
  its acknowledge - and the STOP is one more; the plain read clocks the
  byte in first, seventeen rises, then the owed NACK and the STOP. A
  write raises MB after nine either way. The peer saw four matches and
  four Stops, every tenure acknowledged and ended IDLE.
- THE ADDRESS-MATCH WAKE (letter n): this board's client asleep, the
  peer's host writing ten bytes to it 30 ms after the bus went Busy. In
  IDLE0, and in STANDBY with CTRLA.RUNSTDBY, the match is the one
  wake-up - SERCOM3's line the pending one, the RTC backstop silent -
  and the client holds SCL from the match until the polled loop answers,
  so the burst lands whole after the wake-up. Without RUNSTDBY the
  client is deaf in STANDBY (33.6.5, "all receptions will be dropped"):
  no match, the backstop ends the sleep, the peer's host reads an
  address NACK.
- TWO LIVE HOSTS (letter o): this board's tenure T1 to the peer's
  client, the peer's START armed behind it, and T2 - its Request built
  before T1 starts - started a LAG after T1 completes: both STARTs
  queued behind T1's one STOP. Against the AVR128DB64 board's
  `twi_peer`, twenty runs: each direction runs its own coarse pass,
  every 32 cycles, to the lag from which T2 no longer goes first alone
  (544 to 768 core cycles by run and direction), and its own fine sweep
  every two cycles from 192 below that edge to 32 above the crossing.
  The two STARTs land inside each other's detection at lags 506 to 688
  and the wired AND arbitrates on the address: aiming twi_link's
  `deaf_addr` (0x5D) above the peer's 0x11, T2 comes back `i2c_arb_lost`
  and the peer's tenure completes (12 to 30 attempts a run); aiming 0x08
  below it, the peer reports ARBLOST and T2 completes (10 to 24); the
  rest of the attempts, one host first. None broken, and the bus whole
  after. A request started into the peer's real tenure is answered
  `i2c_bus_busy` inside `start()` in 15 us, and that tenure completes
  whole.

### The write on the transmit engine (letters p, q and s)

The engined host (`DmaTxEngine<1>`) on SERCOM3 against the AVR64EA48's
`twi_peer`, whose counted serve reports the bytes it received, their
16-bit sum, the first one and the address matches - every write judged at
the far end. What ran is read beside it: channel 1's slot, marked before
the tenure (a block the engine starts overwrites its count and source, a
pumped tenure leaves the mark), the SERCOM3 and DMAC vectors' entries, and
the engine's abandonments.

- **`dma` from one byte** (letter p): a write of 1 byte rides the engine -
  the block's count 1, two SERCOM entries and one DMAC entry - and the
  peer took it exact; so did 2, 16 and 254 bytes at 100 kHz and 254 at
  400 kHz and 1 MHz, three entries whatever the length.
- **`interrupt` touches no channel**: 200 bytes named `interrupt` on the
  engined host left the slot's mark, no DMAC entry, 201 SERCOM entries,
  exact.
- **What the engine cannot carry completes on the pump**, named `dma`: a
  write of 255 (the mark kept, 256 entries), a read of 16 (no channel, the
  peer's counting stream exact), and a write of 2 with a repeated START
  and a read of 8 - the write on the engine, the read on the pump, both
  exact and the peer's two address matches.
- **`dma` on the host with no engine**: `start()` answers true with
  `i2c_rejected`, and the peer, serving at the address, matched only the
  write that followed, exact.
- **The NACKs under `dma`**: a deaf address is `i2c_nack_addr` with the
  block never started; a NACK of the 3rd byte of 16 is `i2c_nack_data`
  with the block abandoned once (the channel reset, its slot cleared); of
  the last of 6 and of a one-byte write's only byte, `i2c_nack_data` with
  the block completed and nothing abandoned - the peer received exactly up
  to its NACK each time, and the next engined write was exact.
- **A transfer error**: a run whose source crosses the end of SRAM (eight
  readable bytes below 0x20008000, then the fault) ends `i2c_dma_fault`
  with the block abandoned, the peer having taken the eight bytes and the
  STOP; the next engined write is exact.
- **The protocol letters under `dma`** (letter q): c's shapes, d's
  address and data NACKs and reserved addresses, and o's parked START and
  live collisions re-run with every tenure naming `I2cEngine::dma`, their
  verdicts unchanged; one block abandoned across the three (d's NACK of
  the 3rd of 6). o's collisions are lost in T2's address, a one-byte
  engined write: `i2c_arb_lost` here when aiming above the peer's
  address, the peer's ARBLOST when aiming below, with the crossing
  earlier than the pump's (at 160 cycles in two of three runs and 128 in
  the third, against 192 in each) - the engined `start()` is the longer,
  271 cycles against 199 ("Which engine, by the cycles").
- **Ten minutes beside the console's engine** (letter s, not in `z`): the
  console on channel 0 printing one numbered line a write, the I2C writes
  on channel 1 at 400 kHz and 1 MHz in turn, 1 to 254 bytes each named
  `dma`, every eighth batch a write the peer NACKs mid-block: 134,744
  writes, 17,171,759 bytes, 1192 of them NACKed mid-block, each abandoned
  beside the console's running channel; the console's channel enabled at
  93 % of the writes' starts. Every status the expected one, no tenure
  unfinished, every peer report exact (count, sum, first, matches,
  STOPs), no channel left enabled, only the NACKs' blocks abandoned and
  none of the console's, and the host read all 134,744 lines whole (a
  sequence with no gap and a CRC on each). At 95 %: below 2.3e-5 faults
  a write, and below 2.6e-3 lost triggers a mid-block abandonment beside
  the console's channel.

### The stack under the preemptive kernel (`test_samc_rubato_i2c`)

Measured by `test_samc_rubato_i2c`: `util/i2c_bus.hpp`'s arbiter
(pending depth 4, the per-bus timeout at 20 ms) over `I2cHost<3>` on
PA22/PA23 at 48 MHz inside Rubato, the preemptive kernel, against the
same AVR64EA48 `twi_peer`, while TC4 posts to the pack's highest object
every 97, 193 or 389 us and its dispatch spins 300 or 3000 cycles - at
97 us x 3000, 64 % of the core. Every letter runs once with TC4 silent
and six times under it; **209 verdicts, green in each of five runs of
`y`**. The pack, the command channel through the arbiter and the letters
are the I2C suites' shared body (`avrxt/src/apps/rubato_i2c.hpp`, whose
header describes them), and [platform.md](platform.md) places the suite
among the preemptive kernel's. Every serve the body commands asks the
AVR peer for its stop interrupt (`twi_link.hpp`'s `flag_stop_interrupt`):
that peer sees a STOP, and so ends a counted serve on its count, only
with it.

**Where a preemption can reach this host: in `start()`, never between
two bytes.** `start()` copies the request's fields, applies the speed and
ends on the ADDR store, so a dispatch above the arbiter that lands in it
delays the START, or, landing after the ADDR store, the return from
`start()` with the address already on the wire. After the ADDR store
every byte is the pump's, served in the SERCOM's vector, and the
preemptive kernel's dispatches run in thread mode
([platform.md](platform.md)), below every vector: a dispatch can keep
the next request waiting, never the next byte, which only another
interrupt could hold (a late vector is a held SCL, MB and SB, 33.10.6).
Letter `x` counts the landings on 400 writes of 16 bytes: `start()`
takes 297 cycles with TC4 silent; under 97 us x 3000 the interrupt
landed inside it 326 to 339 times in three runs, against the 25 that
ticks independent of the tenures would give (400 x 297 cycles over the
period's 4656), and `start()` averaged 3956 to 4023 cycles there, the
dispatch inside it included. The tenure cycle locks to the pressure's
period: 400 to 403 of the pass's 4086 to 4107 ticks landed inside a
completion's dispatch, about one a tenure; which step of the cycle sets
the phase is not established. None of x's landings found the bus
monitor reading OWNER (0 in each run). The suite's other passes did,
after the ADDR store: at most two in a pass, except the held wire's
97 us x 3000 pass (letter `h` below), 0 to 2 in three runs of five and
31 in the other two, the pass in which a START goes out into the line
the peer holds.

**Every shape on the pump, under every pressure as in the control.**
Letter `o`, at 400 kHz: the probe, reads of 1, 2, 3, 8 and 32,
write-then-reads of 1+1, 1+2 and 2+8, writes of 1, 2, 3, 8 and 32 -
every one `i2c_ok`, every read byte-exact, the peer's count, sum and
address matches exact. A shape's post-to-reply under pressure is the
control's plus at most a dispatch and the path behind it: the 32-byte
write 1007 to 1016 us silent and at most 1245 pressed, the probe 77 to
80 and at most 286. Letter `p`: a read of 16, a 1+4 and a write of 16
byte-exact at 100 kHz, 400 kHz and 1 MHz (the read of 16 in 1600 to
1844, 527 to 689 and 312 to 482 us against the wire's 1530, 382 and 153
- the polled peer's turnaround, not the host, sets the faster rungs),
and the peer's
commanded stretch of 1000 us a byte priced from below by its eight
holds: a read of 8 in 8908 to 9032 us, a write of 8 in 9613 to 9958 -
the read's ninth hold, at its closing NACK, falls after the read's STOP
and stretches the address of the write that follows it at once.

**The vocabulary and the arbiter.** Letter `q`: a deaf client - the
peer's client parked at 0x5D - answers the probe and a four-byte write
`i2c_nack_addr` and the probe of 0x5D `i2c_ok`, the third byte of six
refused answers `i2c_nack_data` (the peer reporting the refusal and two
address matches), the last written byte of a 2+4 refused answers
`i2c_nack_data` with no read half (the peer counting two address
matches and no byte served), the next tenure `i2c_ok` after each; a
write to 0x7A and one to the general call answer `i2c_rejected`, the
peer, answering the general call, matching only the probe that
follows.
Letter `w`: the Client above the arbiter (20 write-then-reads of 1+6,
two outstanding), a requester below it (10 writes of two) and, in a
pressure pass, the preempting object itself (8 probes from its tick):
every reply `i2c_ok`, to its requester, in its order, nothing rejected,
no timeout, the peer's tallies exact, in 7.5 to 15.2 ms a pass.

**THE HELD WIRE HAS THREE SIGNATURES HERE.** Letter `h` has the peer
hold SDA low for 60 ms. A tenure posted at the speed in force parks
behind the BUSY its monitor saw ("A tenure into a busy bus parks in
hardware" above) and is answered `i2c_timeout` by the arbiter at 20 ms
(19989 to 20128 us from its `start()`), in 30 of the 35 passes of five
runs; in the other five - the 97 us x 3000 pass of every run - a probe
the preempting object posted first parked instead and timed out, the
arbiter's `recover()` forced the bus state to IDLE, and the held
tenure's START went out into the held line and lost its address:
`i2c_arb_lost`, 186 to 193 us from its `start()` and 20.66 ms at most
from its post. The same tenure posted at 400 kHz after commands at
100 kHz makes `start()` change the speed - `apply()`, which rewrites
BAUD and CTRLA.SPEED, enable-protected, with a disable and an enable
that re-boots the state machine, then a forced IDLE - and is answered
`i2c_arb_lost` in 47 to 50 us, every run. The third is
`i2c_bus_error`: ARBLOST with BUSERR beside it, which the engine
reports as the bus error it also is (the suite's
`I2cTraits::held_bus_error`) - met once in 10 of the 30 pressed passes,
always on a probe that completed after the release, in the moment the
peer's TWI is put back to its command address. Under the flood every
request was answered exactly once: while held `i2c_rejected` (the FIFO
full), `i2c_timeout` or `i2c_arb_lost`, after the release `i2c_ok`,
`i2c_nack_addr` or that bus error; a request arrived in the arbiter's
draining window, between a timeout's `recover()` and the marker after
it, in 20 of the 30 pressed passes. After the release the next tenure
was `i2c_ok` and the arbiter voted idle with nothing waiting, every
pass. Those are STARTs written into the held wire; `start()` writes none: it
reads the wire first and answers `i2c_bus_busy` or `i2c_line_held` (the
orientation's paragraph), which the held-wire letter of the preemptive suite
accepts beside the three - its run is owed.

**THE FLOOD IS PACED, BECAUSE AT 97 us x 3000 A PROBE A TICK IS MORE THAN
THIS CORE SERVES.** A flooding probe costs this core some 3500 cycles
end to end (its post, the arbiter's dispatch of it, a START that loses
at once after a recovery, the completion's vector and dispatch, the
reply into the preempting object); with a 3000-cycle spin that is more
than the 4656 cycles of a 97 us period. Posted at every tick, the
objects above the Console never empty, the Console - the one object
that stops the flood - does not run while the flood lasts, and the pack
is overloaded for good: its queues drop what they cannot hold, while the
stack stays within the pack's five runs of the scheduler (the suite's
letter `u`, outside `z`, floods so for 1000 ticks: 1292 bytes of
high-water, [platform.md](platform.md) has the bound and the
measurement). The shared letter therefore posts a probe at a
tick only when the Console has turned since the last: a turn of the
lowest object says the pack above it was idle, so the flood takes only
the time the core has left (the first probe of a hold excepted, which
needs no turn). At 97 us x 3000 that is 183 probes in the hold's 60 ms,
some 620 ticks, in each of five runs (the lighter passes keep a probe at
more ticks: 514 to 547 at 97 us x 300); the suite paints and reads the
stack around every pass: 1044 to 1564 bytes over every letter, `h`
included (1124 to 1292 there).

**Dark** (letter `i`): every object idle, the arbiter's vote for the
sleep, no time event armed, TC4 stopped, the host between tenures with
ERROR alone armed and no flag standing, its line enabled and not
pending, the bus monitor IDLE and PA22 and PA23 reading high on their
pads.

## Not covered yet

Driver gaps (not built), each with its reason:

- **A read phase on the DMA, on the host or the client**: declined. Of
  the shapes the image's two-channel budget rests on ([dmac.md](dmac.md),
  "What the rule rests on"), the I2C one is a write-only channel beside a
  console's; a receive phase was not measured beside another channel, and
  the pump closes a read by smart mode.
- **The client on the DMA**: not built - `I2cClient`'s protocol is the
  application's, and no util service serves a client in blocks.
- **The 4-wire PINOUT** (CTRLA.PINOUT, an external transceiver's
  shape): no user and no transceiver on the bench.
- **This chip as the bus's target, served from an active object, under
  the preemptive kernel.** A target whose bytes come from an object (its
  vector posting "the host reads" and leaving SCL held, a dispatch giving
  the byte) is the one place a held-off reader would stretch the clock;
  no util service serves a target that way (`I2cClient` is served from
  its vector), and the desk peer, avrxt's `twi_peer` on the AVR128DB64
  board, has no `host_read` to read from this board's target. Born with the first util
  target object.
- **High-speed mode**: REFUSED, because errata 1.17.7 and 1.17.9 break
  its repeated starts with no workaround.
- **10-bit HOST addressing**: the register surface only - the Request
  is 7-bit on every target, and `design/i2c-bus.md` records that the
  arbiter's descriptor has no shape for it.
- **The general call as a HOST verb**: `start()` refuses address 0x00
  with every reserved address ([../design/i2c-bus.md](../design/i2c-bus.md));
  a broadcast is a feature of its own, born with its first user.

Implemented but not bench-verified:

- `i2c_line_held` from `start()` after `recover()` over the peer's held
  SDA (letter i): green in the few whole runs of the suite's `y` on the
  desk's pair, short of the ten that would establish it.
- **The engined write's cost with its whole path in SRAM**: the bench's
  SRAM image places the vectors but calls the engined host's SERCOM body
  out of line from the flash (its figure above is that hybrid's); a
  bench vector with the engined body inline, placed in `.fast_text`,
  would measure it.
- **The engined write on any die but one ATSAMC21J18A at revision F**:
  every bound of letter s is that die's, as dmac.md's are.

- **The client's general call** (`general_call`, ADDR.GENCEN): written and
  read back, and taken on the wire no longer - every brio host refuses
  address 0x00, the desk partner's included. A controller that sends a
  general call would measure it.

- **The engine against the naive shape and the data sheet's own polled
  loop** (33.6.2.4, smart mode off) on this desk: both are scratch
  programs beside `bench_samc`, and the AVR peer paces every
  tenure with its own turnaround, so their columns are owed against it
  before the comparison is stated again.
- **XOSC32K as the time-outs' 32 kHz source**: the letter runs on a
  FREQM-weighed OSC32K with the factory trim; the crystal source needs a
  32.768 kHz crystal, which the bench board has not got fitted (the
  board's page) - a board with one would measure it.

Stated, not enforced: `SercomPadPin`'s pin-reaches-pad claim and table
6-7's I2C-capable list both remain the caller's obligations.
