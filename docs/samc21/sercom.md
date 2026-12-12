# SERCOM - USART mode (SAM C21)

This document is for a programmer who needs a serial port on the SAM
C21: the console a program prints to, a line-oriented link, a byte
transport to another chip, or one of the shapes the USART offers
(RS-485, LIN, IrDA, a synchronous host or client, a one-wire bus with
collision detection). `Sercom<n>` is the resource, one SERCOM instance
in USART mode with one function per register fact. `Uart<n, pads, ...>`
is the task over it (a task, in brio, is a driver layer with state of
its own, served from its peripheral's interrupt, that an active object
or `print` calls; an active object is a component of a brio program
with its own event queue, served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)): a byte
transport with a transmit ring and a receive ring, both served from the
instance's one interrupt, with the same public surface as the other
targets' tasks, which is what lets `util/line_reader.hpp` and `print()`
run here unchanged ([design/serial.md](../design/serial.md) is the
stack above it). The SERCOM's SPI and I2C modes have their own
documents, [spi.md](spi.md) and [i2c.md](i2c.md).

The smallest use, the console on the board's CH340 bridge, is the first
block of "How to use it" below:

```cpp
constexpr brio::UartPads console_pads{
    .tx = brio::SercomPad::pad0,          // PB30 - the silicon's choice
    .rx = brio::SercomPad::pad1,          // PB31
    .tx_pin = {'B', 30, brio::PinFunction::d},
    .rx_pin = {'B', 31, brio::PinFunction::d},
};
using Serial = brio::Uart<5, console_pads>;
constexpr Serial serial;

extern "C" void SERCOM5_Handler() {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}

int main() {
    SysClock::init();
    Serial::init(clock, 115200);
    brio::enable_interrupts();
    brio::print(serial, "hello", brio::crlf);
}
```

Line by line: `console_pads` names which SERCOM pad carries each
direction (TxD on PAD[0], one of the only two pads TxD can use; RxD on
PAD[1]) and the pins those pads come out on with their PMUX function,
PB30 and PB31 under function D; the pad side is checked when the
program is compiled (`uart_pads_valid`), the pin side is the package's
I/O table and the program's to get right. `Serial` names the transport
type: `5` the instance, the pads, and every other template argument at
its default (a 64-byte receive ring, a 256-byte transmit ring, no DMA
engine, the flash placement). `serial` is an empty tag object of that
type, the argument `print` takes to pick the port, since the type's
functions are all static and it has no object of its own. The
`extern "C"` function is the instance's one interrupt handler, as in C,
under the name the crt's vector table gives it; it calls `isr()`, which
returns true when a received byte made the receive ring non-empty, and
then posts `RxActivity` to `SerialLines`, the program's line-assembling
active object (a `LineReader` of `util/line_reader.hpp`, declared
elsewhere in the program). `SysClock::init()` is the clock task's
([clock.md](clock.md)); `Serial::init()` takes that task's tag
(`constexpr SysClock clock;`) and the baud rate, the frame at its
default (eight bits, no parity, one stop bit, LSB first), and opens the
instance's NVIC line itself; `brio::crlf` is the line ending. The block
shows the console's own lines only: a real program's `main()` goes on
to the kernel's `run()` over its active objects, `SerialLines` among
them ([platform.md](platform.md)).

What decides correctness even there. `init()` comes after the clock
task's and before interrupts are enabled: the BAUD register is computed
from the rate the clock type claims for generator 0 and not read from
the hardware, so a port initialized while the CPU still runs at its
4 MHz reset rate under a 48 MHz type speaks at a twelfth of the rate
asked until the clock moves, and at the rate asked after (BAUD is
written once), and nothing refuses it (derived from the generator's
arithmetic, not measured). `init()` answers false when the rate cannot
be produced at that clock or one of the instance's synchronizations
did not complete, and the transport is then not up; the smallest use
discards the answer. The vector is the program's to bind, under the crt's name for it
(`extern "C"` keeps that plain C name; a misspelled or C++-decorated
name binds nothing and draws no error): `init()` arms
the receive interrupt and the first write arms the transmit one, and a
`SERCOM5_Handler` left undefined is a weak alias of the crt's silent
spin, so the program stops there at its first print or its first
received byte. A SERCOM input pad can only pull down (31.5.1): an idle
RxD line is held high by whatever drives it, and `init()` leaves the
pad bare. And three facts to know before the first `print`: `print`
waits until the ring has taken every byte, so a long message printed
from an active object's handler stalls every other active object for
that long, and `print` is never called from an interrupt handler (the
handler is the ring's other end)
([design/serial.md](../design/serial.md)); the transmit ring has one
producer, so `write_byte` and `write_bulk` are called from active
objects and from `main`, never from an interrupt handler, and both
copy, the caller's buffer being free when the call returns -
`write_byte` answers false when the ring is full, `write_bulk` the
number of bytes the ring took, so a caller that writes directly
handles the rest itself, where `print` waits for it; and on the
transport without an engine nothing masks interrupts (the transmit
interrupt is armed by a plain INTENSET store), where an engined one
masks a few short decisions - an engine's reservation, a channel register's
select and use, whether a receive count still belongs to the block in
flight, the dead-block test's three readings - and never a copy or a wait ("The optional
engines" below).

The page is long because the chapter is. In order: the documents of
record; what the silicon does, ending with the transmit and the receive
side item by item; the types and verbs; the optional engines;
how to use it, one example per shape (the console, the engined
transmitter, the engined pair, the placement, a synchronous host, an asynchronous rate on
either generator, RS485, LIN, collision detection, the loop with no
wire); the bench findings, most of the page; and what is not covered.

## Documents of record

SAM C20/C21 data sheet DS60001479M - SERCOM
common ch. 30 (the baud generators, 30.6.2.3 table 30-2), USART
ch. 31 (clock generation and the synchronous clock 31.6.2.3, transmission
and reception 31.6.2.5-31.6.2.6 with the operational range 31.6.2.6.4,
hardware handshaking 31.6.3.2, IrDA 31.6.3.3, break detection and
auto-baud 31.6.3.4, the LIN host 31.6.3.5, RS485 31.6.3.6, collision
detection 31.6.3.7, the loop-back 31.6.3.8, start-of-frame detection
31.6.3.9, sample adjustment 31.6.3.10, the DMA and interrupt requests
31.6.4, CTRLA to RXPL 31.8.1-31.8.5, INTFLAG and STATUS 31.8.8-31.8.9) -
and errata DS80000740S items 1.17.15, 1.17.16, 1.17.12 (collision
detection's clock rule, refused at configuration) and 1.17.2 (auto-baud's
missing stop bit, answered by the die's revision), all encoded in code
(1.17.4, 1.17.14 and 1.17.19 are named where their fields live), and
1.10.4 (the DMAC's, [dmac.md](dmac.md)). Driver: `samc21/sercom.hpp` (`Sercom<n>` resource +
`Uart<n, pads, rx, tx, TxEngine, RxEngine, Placement>` task, the two engine
slots optional, and where their completions run from). The family fixture is `test/family_samc21/sercom.cpp` plus
its negatives under `brio check samc21`; the bench suite is
`test_samc_uart`, driven from the host by `brio stress` (a letter,
cited below for this suite and for the `bench_samc` cost instrument,
is one command key of that program's console and the group of verdicts
or measurements the key runs).

## What the silicon does

**One interrupt vector for the whole instance.** DRE, TXC, RXC, RXS,
CTSIC, RXBRK and ERROR all share the instance's single NVIC line,
where the AVR DA/DB's USART has two vectors and two ISR bodies. And
DRE is a condition, not an event: it reads 1 whenever the transmit
buffer is empty, which is most of the time, so a handler acting on raw
INTFLAG would run the transmit path on every receive interrupt. The
mask that matters is INTFLAG AND INTENSET.

**Instance count is the family's one package difference.** The E
package bonds four SERCOMs (0..3), the G and J six - read from the
device header, refused beyond. The GCLK core-clock channel is a
per-instance header constant, not a formula: SERCOM0..4 sit at
19..23, SERCOM5 at 25 (24 is its private slow channel where the
others share 18).

**TxD lives on PAD[0] or PAD[2], and nowhere else** (CTRLA.TXPO);
RxD may be any pad. A two-wire link therefore cannot swap its pads
when a board turns out crossed - "the other way round" is a different
pad pair, not a configuration. The device header adds a naming trap:
its enumerator `TXPO_PAD1_Val` names the code 0x1, and that code
routes TxD to PAD[2].

**The frame is LSB-first on the wire - but the register's reset is
not.** CTRLA.DORD resets to MSB-first; a standard UART frame is
LSB-first and the chapter's own init sequence says to set the bit.
The measured consequence of getting this wrong: every byte arrives
exactly bit-reversed at the correct baud (0x0D 0x0A 'S' reads back
0xB0 0x50 0xCA), with every other register correct - the driver's
`UartFormat` defaults the bit and a family static_assert keeps it from
regressing.

**Enable-protection and synchronization are both real.** CTRLA,
CTRLB and BAUD accept writes only while the instance is disabled -
an enabled-time write is discarded (31.6.2.1). SWRST, ENABLE and
CTRLB cross into the peripheral clock domain: 31.8.10 promises an
APB error for a CTRLB write while the previous one is in flight, and
enabling the instance clears CTRLB.TXEN/RXEN, raising SYNCBUSY.CTRLB
until each direction is really up - verified verbatim in 31.8.2, and
the reason the driver's enable waits both sync bits. Two errata
complete the picture: SWRST does nothing while ENABLE = 0 (1.17.16 -
so a reset from the disabled state must enable first), and the ERROR
interrupt does not wake the device (1.17.15 - so it is never enabled
at all; errors are taken on the RXC path, where STATUS must be read
before DATA anyway, 31.8.11).

**Two baud generators, three sample counts** (table 30-2, CTRLA.SAMPR):
the arithmetic one, `BAUD = 65536 x (1 - S x f_baud / f_ref)`, a 16-bit
register whose step is 1/65536 of the reference averaged over a frame;
the fractional one, `f_baud = f_ref / (S x (BAUD + FP/8))`, a 13-bit
integer part of at least 1 under a 3-bit fraction in BAUD's top bits
(31.8.4) - an eighth of a sample, coarse at the top rates and exact
wherever S x f_baud divides 8 x f_ref. f_ref is the instance's GCLK core
clock, S is 16, 8 or 3 (SAMPR 0x0..0x4: 16x and 8x on either generator,
3x arithmetic only, 0x5-0x7 reserved), and f_baud <= f_ref / S. Neither
generator is better everywhere: on a 24 MHz reference 921 600 baud is
-0.001 % on the arithmetic one and +0.16 % on the fractional, 3750 baud
+0.1 % and exact. BAUD = 0 is a legal arithmetic value - the fastest
rate - which is why the arithmetic returns an optional rather than
overloading zero. SAMPA (31.6.3.10) moves the three voting samples later,
two samples a step at 16x. TXC is exact: cleared by every DATA write and
set only when the shifter empties with nothing queued - "the last byte
is on the wire", no timing guesswork.

**The synchronous mode is two bits, not one** (31.6.2.3): CTRLA.CMODE
chooses synchronous framing and CTRLA.MODE the clock - the internal
generator (the host: XCK an output at f_ref / (2 x (BAUD + 1)), the
eight low bits of BAUD) or the XCK pad (the client: the shift registers
run on XCK itself, "up to the system frequency", BAUD ignored). XCK
lands on the pad TXPO puts beside TxD - PAD[1] next to PAD[0], PAD[3]
next to PAD[2] - so RxD cannot be there. CTRLA.CPOL swaps the edges:
0 changes TxD on the rising XCK edge and samples RxD on the falling
one, 1 the other way round (31.6.2.3.1). The asynchronous mode on an
external clock takes XCK as the baud generator's reference.

**The IrDA coder** (31.6.3.3, CTRLB.ENC) works asynchronous at 16x on
the arithmetic generator (the section's "16x sample rate
(CTRLA.SAMPR[0]=0)" read as the one code both halves of it admit). It
transmits a 0 bit as a high pulse of 3/16 of a bit and nothing else -
there is no programmable transmit pulse - and receives a low pulse of at
least RXPL + 2 core clocks (31.8.5) as a 0: "the polarity of the
transmitter and receiver are opposite".

**The two directions switch at run time** (31.8.2): CTRLB.TXEN and RXEN
are the CTRLB bits that are not enable-protected, and they are
write-synchronized like the rest of CTRLB. Disabling the transmitter
"will not become effective until ongoing and pending transmissions are
completed"; disabling the receiver flushes the two-level buffer and
clears FERR, PERR and BUFOVF. A disabled transmitter still drives its
pad at the idle level (measured, Bench findings) - the one release the
chapter describes, TxD tri-stated, is 31.6.3.7's after a collision - so
a pad that must carry no driver is taken from the SERCOM or the instance
disabled.

**Four pinouts beside TxD** (CTRLA.TXPO, 31.8.1; `UartPinout`): codes
0x0 and 0x1 put TxD on PAD[0] or PAD[2] with XCK beside it; 0x2 puts TxD
on PAD[0], RTS on PAD[2] and CTS on PAD[3] - hardware handshaking
(31.6.3.2), asynchronous on the internal clock only: the receiver drives
RTS high while it is disabled or its buffer full, and a character starts
only while CTS reads 0 -; 0x3 puts TxD on PAD[0], XCK on PAD[1] and TE on
PAD[2] - RS485 (31.6.3.6), the USART frame formats only: TE is high from
a frame's start bit to the end of its stop bit and CTRLC.GTIME bit times
more (0..7), and TXC rises only once TE has fallen. RxD cannot share the
output pad, nor CTS's.

**Three frame families** (CTRLA.FORM; `UartForm`), both LIN ones
asynchronous at 16x on the FRACTIONAL generator (31.6.3.4, 31.6.3.5):
the USART frame (0x0, 0x1 with parity); the LIN host (0x2, no parity
code), whose transmitter makes the header on CTRLB.LINCMD's strobe - 0x1
a break of CTRLC.BRKLEN bit times (13, 17, 21, 26) on the next DATA write,
the sync and identifier then the caller's writes; 0x2 the whole header,
break, the delay CTRLC.HDRDLY names, 0x55, a second delay and the
identifier written to DATA - and STATUS.TXE once it is out; and break
detection with auto-baud (0x4, 0x5): a low of more than 11 nominal bit
times raises INTFLAG.RXBRK, the 0x55 sync field after it is timed and the
measured rate written into BAUD and FP, a sync that is not 0x55 raises
STATUS.ISF with ERROR and leaves BAUD alone - and so, measured, does a
0x55 whose bits are under about half the receiver's bit, which the
chapter does not say: a rate is learned from a fallback above half of
it, and from half only by chance (Bench findings). Erratum 1.17.2: on revisions
B to E of the E, G and J parts a missing stop bit in auto-baud mode is
flagged neither as ISF nor as FERR (`sercom_autobaud_checks_stop()` asks
the die's DID.REVISION).

**Collision detection** (CTRLB.COLDEN, 31.6.3.7) compares every bit the
transmitter sends with what the receiver takes off the same wire - both
directions enabled, the receiver on the transmitter's pad or wire. A bit
that differs aborts the transfer and clears TXEN (TxD tri-stated) and
raises STATUS.COLL with ERROR; 31.6.3.7 also has the transmit buffer
flushed and TXC raised, which this die does not do (Bench findings).
Erratum 1.17.12: the transfer is not aborted when the SERCOM's APB clock
is lower than its core clock - the work-around, an APB clock always
higher, is the rule `configure()` enforces (`SercomClocks`).

**Start-of-frame detection** (CTRLB.SFDE, 31.6.3.9): a 1-to-0 transition
on RxD raises INTFLAG.RXS, and with the internal fast oscillator as the
core's source wakes the device from standby; 31.8.2's table names which
interrupt wakes it (RXS, RXC or both) and reserves SFDE with neither -
`UartStartOfFrame`'s three rows, the reserved one unwritable.

**A SERCOM input pin can only pull down** (31.5.1, verified
verbatim): PULLEN still works under the peripheral function, but the
pull-up is not available - an idle RxD line must be held high by
whatever drives it.

**A receiver on its own transmitter's pad is a loop with no wire**
(31.6.3.8: RXPO and TXPO naming one pad, "the loop-back is through the
pad, so the signal is also available externally"). `UartPads` admits
the pair when it names one pin for both directions (`uart_pads_loop_back`);
the suite and the bench run SERCOM1 that way on PAD[2], PA18 (TXPO 0x1,
RXPO 0x2), at every rate the generator makes - a pad nothing drives but
this board: on a desk whose four SERCOM1 wires reach an AVR64EA48's
USART1, PA18 meets that board's RxD, an input.

**The transmit side, item by item** - what the chapter offers that bears
on a run's cost:

- The transmit buffer, DATA ahead of the shift register (31.6.2.5): used -
  one frame queued behind the one on the wire, so a writer that keeps
  DRE served puts frames back to back.
- DRE as a DMA request (31.6.4.1): used by the optional transmit engine
  (below); the stratum's other users of the DMA controller are the SPI
  host's engines and the I2C host's transmit engine ([dmac.md](dmac.md)).
- TXC (31.8.8): used, `tx_idle()`'s last clause.
- The baud generators: every regime offered at the resource
  (`UartSampling`, `sercom_closest_baud()` asking both at one S); the
  task stays on 16x arithmetic, generator 0, which is the console's.
- 8x sampling: offered - twice the rate on one reference (the ceiling
  f_ref / 8) for a receiver with half the samples to vote on; 3x the same
  again (f_ref / 3) with three.
- The synchronous mode: offered at the resource - a bit in two reference
  clocks as the host, no oversampling at all.
- TE (RS-485, TXPO 0x3, GTIME), RTS/CTS (TXPO 0x2), LIN's header
  generation (LINCMD, BRKLEN, HDRDLY), collision detection (COLDEN):
  offered at the resource (`SercomUartConfig`, `lin_command()`); the task
  carries none of them - a console has no second driver on its wire.

**The receive side, item by item** - what the chapter offers for
taking a burst, and what this driver does with each:

- The two-level receive buffer (31.6.2.6): used, every level an entry -
  the handler reads RXC again after each character and leaves when it
  reads clear, so one entry serves the two characters a late entry
  finds, and the receiver keeps a 3 Mbaud stream (letter t).
- RXC as a DMA request (31.6.4.1, cleared by the channel's read of
  DATA): used by the receive engine, which comes with the transmit
  engine and never alone ("The optional engines" below).
- An idle-line flag, a receiver time-out: not in this silicon - the
  receiver's interrupts are RXC, RXS, RXBRK and ERROR (31.6.4.2), and no
  counter of bit times after the last stop bit exists. The interrupt
  receiver needs neither: it has an edge on every character.
- Start-of-frame detection (31.6.3.9, CTRLB.SFDE, the RXS interrupt):
  offered at the resource (`UartStartOfFrame`), declined by the task for
  the edge - it says a character is beginning, not that a run has ended;
  its use is the wake from standby, a power chapter's.
- RXBRK and the auto-baud measurement (31.6.3.4): offered at the resource
  (`UartForm::auto_baud`, the learned rate read back with `baud_reg()`).
- The errors: STATUS's PERR, FERR and BUFOVF clear by being written
  (31.6.2.6.2, 31.8.9) - no read of DATA, so a clear never takes a byte
  a channel was owed. The interrupt receiver reads STATUS before each
  character (31.8.11) and drops the hit ones. The ERROR interrupt is not armed (erratum 1.17.15).
- IBON (31.6.2.6.2): BUFOVF raised at once instead of travelling with
  the data - exposed (`SercomUartConfig::immediate_overflow`), off by
  default: the counter is per event either way.
- TXC (31.8.8): `tx_idle()`'s last clause - set when the stop bit has
  left with nothing in DATA, cleared by any write to DATA, a channel's
  beat included (measured, letter q).

## Types and verbs

- **`Sercom<n>`** - the resource: bus clock (MCLK mask) and core
  clock (GCLK channel) wiring, reset/enable with their bounded sync
  waits, `configure(SercomUartConfig)` writing the whole
  configuration while disabled (RXPL with it) and refusing one the
  chapter does not offer, `configure<cfg>()` its compile-time twin,
  `enable_tx(bool)` / `enable_rx(bool)` - the two directions on a
  running instance, each waiting a CTRLB synchronization out before its
  write and its own after (31.8.10's APB error) - with `tx_enabled()` /
  `rx_enabled()`, the flag verbs with the W1C half spelled out (RXC and
  DRE are conditions and ignore writes; the flag reads forced inline,
  the test of every turn of a polled loop), `pending()` = INTFLAG AND
  INTENSET (the shared vector's one question), STATUS with its
  read-before-DATA discipline, DATA, `flush_rx()`.
- **`SercomUartConfig`** - pads, frame, BAUD register, `UartSampling`
  (CTRLA.SAMPR's five codes), `sample_adjust` (SAMPA), `synchronous`
  (CMODE), `external_clock` (MODE 0x0), `invert_clock` (CPOL), `irda`
  (ENC) with `rx_pulse` (RXPL), the two direction enables, RUNSTDBY,
  IBON, DBGSTOP, `pinout` (`UartPinout`: TXPO 0x2 and 0x3) with
  `guard_time` (GTIME), `form` (`UartForm`: FORM's three families) with
  `lin_break` (BRKLEN) and `lin_header_delay` (HDRDLY), `collision_detect`
  (COLDEN), `start_of_frame` (`UartStartOfFrame`: SFDE and the interrupt
  it wakes on). `sercom_uart_config_valid()` is the chapter's rules
  between them: SAMPA two bits; a synchronous link samples nothing, keeps
  RxD off the XCK pad (`uart_xck_pad(tx)`) and as the host has an 8-bit
  BAUD; a fractional BAUD's integer part at least 1; IrDA asynchronous at
  16x arithmetic, and RXPL under it alone; the two pinouts beside TxD with
  TxD on PAD[0], RxD off PAD[2] (and off PAD[3] beside CTS), handshaking
  asynchronous on the internal clock, RS485 on the USART frame, GTIME
  three bits under RS485 alone; the LIN families asynchronous at 16x
  fractional, no parity for the host, BRKLEN and HDRDLY two bits under it
  alone; collision detection with both directions. The register words are
  `sercom_uart_ctrla()`, `_ctrlb()`, `_ctrlc()` (with `sercom_uart_txpo()`,
  `sercom_uart_form()`, `uart_control_pad()`). The USART_EXT view is
  static_asserted to share USART_INT's layout, so one view speaks for
  both clockings.
- **Collision detection's clocks** - `SercomClocks{apb_hz, core_hz}` and
  `sercom_uart_clocks_valid()`: a COLDEN configuration is written only
  through `configure(cfg, clocks)` (or `configure<cfg, clocks>()`), and
  only with the APB clock the higher (erratum 1.17.12); the clockless
  `configure()` refuses it, its compile-time twin fails to compile.
- **The LIN header's verbs** - `lin_command(LinCommand)` strobes
  CTRLB.LINCMD on a running LIN host (write-synchronized like the
  direction verbs; false on another form); `lin_break_bits()`,
  `lin_break_to_sync_bits()` and `lin_sync_to_id_gap_bits()` are the
  header's lengths in bit times, the last as this silicon makes it (Bench
  findings); `SercomStatus::transmitter_empty` is STATUS.TXE.
- **`sercom_autobaud_checks_stop(revision)`** - erratum 1.17.2's
  revision matrix for the E, G and J parts, keyed by `Dsu::device_id()`'s
  DID.REVISION.
- **The baud arithmetic**, pure and constexpr: `sercom_baud_reg()` /
  `sercom_actual_baud()` (arithmetic, any S), `sercom_fractional_baud_reg()`
  / `sercom_fractional_actual_baud()`, `sercom_uart_baud_reg()` /
  `sercom_uart_actual_baud()` under a whole `UartSampling`,
  `sercom_closest_baud()` (the generator nearer the rate at S = 16 or 8,
  the arithmetic one on a tie), `sercom_sync_baud_reg()` /
  `sercom_sync_actual_hz()` (the host's XCK). Every product inside 32
  bits.
- **`UartPads`** - which pad carries each direction plus where those
  pads come out (`SercomPadPin`: port, pin, PMUX function). The pad
  side is checked exactly (`uart_pads_valid` refuses TxD anywhere but
  PAD[0]/PAD[2] at compile time); the pin side as far as this header
  can know it - that a given PIN reaches that PAD is the package's
  I/O table, and an application can static_assert its claim against
  the device header's own `MUX_...` constants.
- **`UartFormat`** - bits (5..9), parity (one enum, because FORM and
  PMODE must agree), stop bits, and the LSB-first default above.
- **`Uart<n, pads, rx_size, tx_size, TxEngine, RxEngine, Placement>`** - the
  task: two SPSC rings (lock-free at any size here - `atomic_width` 4
  - so 64/256 are console-class defaults, not a ceiling),
  `init(clock, baud, format)` speaking hertz off the clock tag,
  `isr()` as the one handler body honouring the edge-return contract
  (true on the RX ring's empty-to-non-empty transition - the kernel
  wakeup), taking every level of the receive buffer an entry and
  calling nothing on a clean character's path (the body, the ring's
  verbs and the register accesses all inline, so a vector placed in
  `.fast_text` runs that path from SRAM whole, [platform.md](platform.md);
  a receive error and a full ring, the rare paths, are calls out of
  line, which keep the clean path's registers: inline, the gap marks
  spilled the character to the stack), try-semantics `write_byte`
  and `write_bulk` (a run: as
  many as fit, its first byte pushed and DRE armed before the rest is
  copied and armed again behind it, or with the engine the run queued
  whole and the engine pumped once - the verb `print` hands every
  string and number), `read_byte`, `read_bulk` and `read_span`/`consume` (the
  receive run in place), `tx_idle()` - the wire idle: nothing queued, no
  block in flight and TXC, the last stop bit gone (a port that has sent
  nothing since `init()` is idle too: TXC is clear out of reset) -, error
  counters, `rx_skips()` (the skip epoch, util/stream.hpp's
  `SkippingSource`: never cleared - neither by `clear_errors()` nor by
  `init()` -, it moves whenever the line carried a character the ring
  will not deliver clean, between the run before and the run after: the
  receive ring's skips (a `SkipRing`, modulo 2^8), one at the consumer's
  look after a character dropped on a full ring, carrying BUFOVF or
  dropped for a frame or parity error - the look discarding what the
  ring held. A step an event, not a character: the hardware reports an overflow, not how
  many it lost. Moved on those rare paths alone, nothing on a clean
  character's), `rx_settles()` (with a receive engine, how its errors
  were settled - at `harvest()`, kept for a later look, at a block's end
  with the characters it dropped, and the rare emptying that ran out of
  turns: rare-path diagnostics, `UartSettles`),
  `serves`/`prepare(hz)`/`commit(hz)` for a program that moves the
  reference itself (no dynamic clock exists here), `set_baud(hz, baud)`
  (a new rate under the running port, never waiting: `busy` while TX is
  not idle, `unreachable`, `closed`, `done`), `tx_tail_frames` (2),
  `release()` - the engine first, then the SERCOM disabled and its
  clocks gated, with no reset: a gated instance left enabled holds its
  transmit request, and `init()` withdraws it, whatever left the block so
  ([dmac.md](dmac.md), "A released requester"). Init
  order is deliberate: clocks, reset (CTRLA.SWRST, 31.6.2.2, before a
  register of its own and before an engine is armed), configure,
  enable, and only then the pads to the SERCOM - the transmitter
  idles high before the pad leaves PORT, so no glitch start bit
  reaches the wire. `ByteTransport`, `EdgeSink` and `ClockUser` are
  static_asserted. Both engine slots default to `NoDmaEngine` - see "The
  optional engines" below.
- **The transmit room and edge** (util/stream.hpp's `RoomSink` and
  `EdgeSink`, [design/serial.md](../design/serial.md)): `tx_room()` is
  the bytes `write_bulk()` would take now, the transmit ring's free
  count, growing a byte at a time as `feed()` hands DATA the ring's
  bytes, or a block at a time with the engine, whose block (half the
  ring at most) holds its run until its completion. `tx_drained()` is
  the transmit edge, true once each time the ring ran dry: raised by
  `isr()` on the DRE entry that hands DATA the ring's last byte and
  disarms DRE, or by `dma_isr()` on the completion that leaves the ring
  empty, and read by the program's glue right after that body, in the
  same vector (the SERCOM's, or `DMAC_Handler`).
- **The copy into the transmit ring and out of the receive one**
  (`write_bulk`, `read_bulk`): an inline byte loop, six instructions a
  byte - about ten cycles behind the flash's two wait states -, or the
  runtime's `memcpy` for a run of `uart_copy_crossover` bytes (24) or
  more whatever the alignment of its two ends: past its fixed cost
  about one cycle a byte when they share their alignment in the word,
  three to three and a half when they do not (it copies
  words across alignments too, [design/runtime.md](../design/runtime.md)).
  Measured with letter u, below.
- **The resource's DMA constants** - `Sercom<n>::dma_tx_trigger()` and
  `dma_rx_trigger()` (table 25-2's codes, read off the device header per
  instance beside the GCLK id and APB mask) and `data_address()`, the one
  register the engines write and read.

## The optional engines

An application that wants a direction on the DMAC includes
`samc21/dmac.hpp` alongside this header and names the engines in the
Uart's two slots, each a channel of the two an image may hold
([dmac.md](dmac.md), "The rule"). The transmitter alone, the receiver on
its interrupt:

```cpp
using Serial = brio::Uart<5, console_pads, 64, 256, brio::DmaTxEngine<0>>;

extern "C" void DMAC_Handler() { (void)Serial::dma_isr(); }
```

Both directions, the pair holding the whole budget:

```cpp
using Link = brio::Uart<1, link_pads, 1024, 1024, brio::DmaTxEngine<0>, brio::DmaRxEngine<1>>;

extern "C" void DMAC_Handler() {
    if (Link::dma_isr()) { brio::post<LinkLines>(brio::RxActivity{}); }
}
```

The engines are a policy, not a feature of the task:

- **Zero when absent.** `NoDmaEngine` (the default) is a tag with
  `present = false`; every engine branch sits behind `if constexpr`, so
  a Uart that names no engine carries no test, no state and no code.
  sercom.hpp never includes dmac.hpp, so a program with a serial port
  does not carry the controller.
- **The trigger replaces the interrupt.** DRE is the same condition as
  the transmit trigger and RXC as the receive one, so an engined
  direction does not arm its interrupt - both armed would serve every
  byte twice.
- **The budget's two channels, and the receive engine never alone.** The
  engines name channel 0 or 1, each a channel the transport claims for
  SERCOM n's transmit or receive request when the program is compiled
  (`sercom_dma_claimed()`): a channel another request of the image owns,
  or this request on both channels, does not compile (dmac.md, "One
  owner a channel"). The transport arms its engines at `init()` and holds
  them to `release()`. A receive
  engine comes with the transmit engine
  (`neg/uart_receive_engine_alone.cpp`), on the other channel
  (`neg/uart_engines_one_channel.cpp`): a receive block on an idle line
  has no end, and the transport lets its receive channel go only when it
  knows no other channel runs, which the pair, holding the whole budget,
  guarantees. The first engine of the image brings the DMAC block up at
  its `init()`, the last one's `release()` takes it down.
- **TX drains the ring in blocks of half the ring at most.**
  `write_byte`, `write_bulk` and `print` are unchanged; the engine is
  handed the ring's contiguous run (`read_span`, design/ring.md), cut at
  half the ring, and its completion interrupt consumes exactly the block
  it carried and starts the next - a wrapped ring goes out in two
  blocks. The cut is what keeps a producer longer than the ring on the
  wire: a block's slots come back only at its completion, so a block of
  the whole ring left the producer nothing to refill until the wire had
  gone idle - measured, 4096 bytes through a 2048-byte ring at 3 Mbaud
  ran at x 1.06, the second copy in the gap; cut at half, x 1.00
  (letter u, below). The mask covers the reservation: a block start (from
  `write_byte`/`write_bulk` in main context or from the completion in
  the handler) takes the engine's reservation - a test-and-set of its
  busy flag under PRIMASK - and reads the run and programs the channel
  unmasked, because no completion of an engine that has no block in
  flight can land under it; the enable is a select and a store under the
  mask (dmac.md). An engined transmit ring is at most 65535 bytes, a run
  being one block and BTCNT sixteen bits (refused at compile time). A
  bus error on a block (TERR, the channel disabled by the silicon,
  25.6.2.8) is a block lost: abandoned, counted in `dma_faults()`, the
  next run started.
- **RX fills the ring in blocks of half the ring at most, and the tail is
  asked for.** The receive engine writes straight into the ring's free
  run, and nothing is visible to the consumer until a publish: at a
  block's completion, in the DMAC's handler, which publishes the run and
  hands the channel the next one; or at `harvest()`, the consumer's verb,
  which publishes what has landed of a block still filling - this silicon
  has no idle-line flag and no receiver time-out, so the tail of a burst
  shorter than the block waits for the consumer to ask (a line protocol at
  its terminator's expected time, a stream at its end, a time event).
  `harvest()` reads the count with no suspend (dmac.md's rule forbids
  one) and with interrupts enabled, beside the number of the block it
  read (`DmaRxEngine::block()`); under the mask it compares the number -
  unchanged, no completion retired that block and started the next in
  between - reads STATUS, takes the landed beats and publishes them: the
  decision alone, the reading outside it - 57 instructions masked on the
  clean path in the release listing of `test_samc_uart` (38 inline and
  the ring's publish, 19, out of line), the reading - `observe()`, 54
  more - unmasked before it; the cycles are not timed. AN ERROR IS
  REPORTED AFTER ITS CHARACTER: STATUS's errors describe the character at
  the head of the receiver and stay set until written (31.6.2.6.2,
  31.8.9), so one found at a publish may belong to a character still
  standing in the receiver or riding a beat the count has not reached -
  reported before that character is published, the skip lands short of it
  and the character is handed out after the skip as clean data. So the
  completion, whose channel is idle until its re-arm, publishes the block,
  reads DATA until RXC is clear - 31.6.2.6.2's own way of emptying the
  receiver - and clears the errors, asking RXC again after the clear, and
  reports the loss only then: what stood in the receiver is dropped with
  the hit character. And `harvest()`, behind an error, publishes nothing
  at once: unmasked it polls until RXC is clear and the channel has
  nothing pending or moving (`DmaRxEngine::moving()`: PENDCH and BUSYCH,
  25.8.12-25.8.13), at most 64 polls of 18 to 22 instructions, some 30 to
  37 cycles each before the flash's wait states, about 2000 to 2400 cycles
  when the bound is reached (a channel that does not take a standing
  character) and one or two polls otherwise; then under the mask it takes
  the errors, counting them there, asks the receiver and the channel
  again, and only when both are still reads the count, publishes the
  landed beats and reports the loss behind them - about 180 instructions
  masked in the release listing, observe(), the ring's publish and the
  report among them, about 50 when it keeps the errors. Not still - a character arriving in the gap, or the block
  over with its completion waiting - it keeps the errors and publishes
  nothing, and the next look settles them: the
  next `harvest()`, or the completion. While errors are kept no run is
  published without the report behind it. It never retires a block: a finished one
  reads its whole count, and its completion publishes and re-arms it in
  the handler. STATUS is read at each publish, and
  an error found there - an overflow, a frame or parity error - is
  reported to the receive ring as a loss after the run is published, so
  the consumer's next look discards everything queued, the run with it:
  per-byte attribution is what a receive engine trades away, and a
  console that wants it keeps the interrupt receiver. A full ring leaves
  the channel idle, the stall counted once in `rx_overruns()` however
  often the owner asks while the ring stays full (the re-arm that starts
  a block ends it), and the consumer's next look starts it again - an
  empty look included: one that skipped past a loss emptied the ring, and
  a consumer handed nothing releases nothing, so `read_byte()` and
  `read_span()` re-arm on their empty path too.
- **A held vector loses no lap unseen.** The engine has no lap: each
  block is the ring's free run, so the channel never writes over a byte
  the consumer has not read. A block that fills while the DMAC's vector
  is held off leaves its channel idle, the receiver's two levels fill
  behind it and the next character overflows. With IBON off, the
  default, BUFOVF travels with the data: the completion's STATUS read,
  when the vector runs, finds nothing yet, and the flag appears once the
  re-armed block's first beats have taken the two characters standing in
  the receiver. The next STATUS read - the next completion's, or
  `harvest()`'s - counts it in `hw_overruns()` and reports the loss to the
  ring after publishing the run that reaches past it, in the same handler
  or masked section, so the consumer's next look skips that run whole - a
  skip, not a tear. What a circular ring has to infer from its half and
  full marks (docs/design/ring.md, "A handler held past half a lap") is
  the receiver's own overflow here. Letter x stages exactly this hold,
  every run (Bench findings, "A receive re-arm held past the receiver's
  three frames").
- **The receive channel first, and the rate it holds.** A filled receive
  block leaves its channel idle until the handler's re-arm, and the
  receiver's two levels and its shifter are all that covers the gap: the
  block's last beat empties the buffer, and a third character completing
  with both levels full overflows (31.6.2.6) - three frames after that
  beat, 480 core cycles at 3 Mbaud, 720 at 2 Mbaud, 1440 at 1 Mbaud. So
  `dma_isr()` asks the receive channel first and again after each turn, a
  transmit completion's work never ahead of a re-arm already pending. What
  the order cannot help is a receive completion that rises while a
  transmit completion's work runs, and on the loop it does at every
  boundary the two blocks share: the transmit block ends two or three
  frames before the receive block it feeds. Measured on the vector in the
  flash (`test_samc_uart` letter u, each entry timed from the vector, the
  timing's own loads in it): an entry that finds no flag 146 cycles, the
  transmit completion's 411 to 413, the receive completion's 422 - some
  270 and 280 cycles of work beyond the entry's own -, so a receive
  completion behind a transmit one waits about 500 cycles for its
  re-arm, the 3 Mbaud window and no less. Measured: from the flash the
  pair is exact at 115200 (8 KB), 1 Mbaud and 2 Mbaud (16 KB each) in 100
  runs of 100 and loses one burst at 3 Mbaud in 4 to 12 runs of 100 (one
  BUFOVF and the stream 11 bytes short, the same in every such run), the
  loss moving between block boundaries with a
  few tens of cycles added to the vector; with `DMAC_Handler` placed in
  SRAM (platform.md, "A handler in SRAM") 3 Mbaud was exact in 100 runs
  of 100. For ten minutes at 1 Mbaud beside the console on its interrupt,
  59,999,738 bytes exact (letter 2). With the receive completion served
  after the transmit one, one byte was lost in each 1 KB block at
  3 Mbaud.
- **The standing request, and why nothing kicks.** DRE is a level -
  "my transmit buffer is free" (31.6.4.1) - and the channel serves it as
  it finds it: standing when the channel is enabled, or when `arm()`
  selects the trigger onto it, it fires the block's first beat at once.
  So the enable fires the first beat by itself, and a software kick on
  top of it is a second beat when the first has started (PEND clears as
  a beat starts, 25.8.23) - measured: a transmit kick doubled a byte
  into a full DATA (Bench findings). The channel keeps nothing across
  its own disable: a DRE that rose and fell while it was disabled fires
  no beat at the next enable ([dmac.md](dmac.md), "A released
  requester").
- **The dead-block predicate, on the refused-byte path.** A transmit
  channel that waits enabled with no trigger pending and no beat moving
  while DRE - its trigger - and TXC both stand cannot be running, so the
  block is abandoned and counted in `dma_faults()`. Inside the rule the
  one known cause is another channel disabled mid-block beside this one,
  which loses this one's pending trigger (dmac.md, "The rule"); every
  suite judges `dma_faults()` zero. The channel is asked and not the
  engine's own "in flight", which stays true from a block's last beat
  until its completion is heard and is true again for a block the
  handler has just started: with main context preempted for a character
  time across a completion, that test abandoned live blocks at 2 Mbaud
  with one channel in the image (Bench findings). The three readings are
  taken under the mask. A writer that waits for room instead of writing
  reaches the predicate through an empty run at each turn of its wait
  (util/line_writer.hpp; the next item). The predicate needs TXC, which
  only a frame's departure raises, so a block that dies before its first
  beat - the first after `init()` - never meets it: the launch looks at
  the channel itself, once, right after the enable (waiting with DRE
  standing, then 64 more looks at growing spacings that no frame period
  holds still), and a block born dead is abandoned, counted and launched
  once more on the reset channel; one masked pair and one load a block on
  the clean path.
- **A refused byte still nudges.** `write_byte()` returning false is
  the state in which nothing is draining the ring, and `print()`
  answers that false by trying again for ever - so the refusal path
  arms DRE (or pumps the engine) instead of returning silently, and
  `write_bulk()` does the same when nothing fitted. An empty run
  through `write_bulk()` is a legal call for exactly this: it queues
  nothing and takes the same path, which is how a loop waiting for the
  ring to drain still gives the transport its push.
- **`release()` lets the transmit block end first.** A channel is
  disabled only at its block's end or when no other channel runs
  (dmac.md, "The rule"), and another transport's channel may be
  running, so `release()` waits for the block in flight to end - the
  channel disabled by the silicon, so it needs no vector and holds under
  a mask - bounded by that block's time on the wire (thirteen bits a
  frame, the bit's length read back from BAUD), and disables a block
  that outlives the bound anyway. The receive channel goes after it,
  the pair leaving no other channel running. What the rings still held
  is dropped.

## How to use it

```cpp
constexpr brio::UartPads console_pads{
    .tx = brio::SercomPad::pad0,          // PB30 - the silicon's choice
    .rx = brio::SercomPad::pad1,          // PB31
    .tx_pin = {'B', 30, brio::PinFunction::d},
    .rx_pin = {'B', 31, brio::PinFunction::d},
};
using Serial = brio::Uart<5, console_pads>;
constexpr Serial serial;

extern "C" void SERCOM5_Handler() {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}

int main() {
    SysClock::init();
    Serial::init(clock, 115200);
    brio::enable_interrupts();
    brio::print(serial, "hello", brio::crlf);
}
```

The transmitter on the engine, the receiver on its interrupt:

```cpp
using Serial = brio::Uart<5, console_pads, 64, 256, brio::DmaTxEngine<0>>;

extern "C" void SERCOM5_Handler() {     // the receiver
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
extern "C" void DMAC_Handler() { (void)Serial::dma_isr(); }   // the transmit blocks
```

Both directions on the engines, the receive side published at each
completion and its tail on `harvest()`, which the line-reading active
object asks at its own cadence:

```cpp
using Link = brio::Uart<1, link_pads, 1024, 1024, brio::DmaTxEngine<0>, brio::DmaRxEngine<1>>;

extern "C" void DMAC_Handler() {
    if (Link::dma_isr()) { brio::post<LinkLines>(brio::RxActivity{}); }
}
```

The completion in SRAM, for a program that keeps the DMAC's vector in
the flash - util/placement.hpp's `InRam` after the engines, the
completions and the next blocks' launches one instance in `.fast_text.brio`
(a program that places the vector itself in `.fast_text` leaves this at
`InFlash`, the default: the body inline in a placed vector is faster
than the call, [platform.md](platform.md)):

```cpp
using Serial = brio::Uart<5, console_pads, 64, 256, brio::DmaTxEngine<0>, brio::NoDmaEngine, brio::InRam>;
```

A synchronous host on a crystal generator - the resource, configured once,
polled (XCK's pin is the caller's to mux):

```cpp
constexpr brio::UartPads link_pads{
    .tx = brio::SercomPad::pad2, .rx = brio::SercomPad::pad0,   // XCK on PAD[3]
    .tx_pin = {'A', 18, brio::PinFunction::c},
    .rx_pin = {'A', 16, brio::PinFunction::c},
};
using Link = brio::Sercom<1>;
Link::bus_clock(true);
(void)Link::core_clock(2);                       // generator 2 on the 24 MHz XOSC
(void)Link::configure<brio::SercomUartConfig{
    .pads = link_pads,
    .baud = brio::sercom_sync_baud_reg(24'000'000, 1'000'000).value(),   // 11
    .synchronous = true}>();
(void)Link::enable(true);
```

An asynchronous rate on whichever generator lands nearer it, and the
receiver switched off and on under the running instance:

```cpp
constexpr auto b = brio::sercom_closest_baud(24'000'000, 3750).value();  // fractional, 400.0
(void)Link::configure({.pads = link_pads, .baud = b.reg, .sampling = b.sampling});
(void)Link::enable(true);
(void)Link::enable_rx(false);                   // buffer flushed, errors cleared
(void)Link::enable_rx(true);
// A pad that must carry no driver is TAKEN, not disabled:
brio::Pin<'A', 18>::release();                  // TxD's pad back to PORT
```

RS485 with three bit times of guard, TxD on PAD[0] and TE on PAD[2] -
the pinout and GTIME in the configuration, TE's pin muxed like TxD's:

```cpp
(void)Link::configure({.pads = {.tx = brio::SercomPad::pad0, .rx = brio::SercomPad::pad0,
                                .tx_pin = {'A', 16, brio::PinFunction::c},
                                .rx_pin = {'A', 16, brio::PinFunction::c}},
                       .baud = b.reg, .sampling = b.sampling,
                       .pinout = brio::UartPinout::rs485, .guard_time = 3});
brio::Pin<'A', 18>::function(brio::PinFunction::c);   // TE
(void)Link::enable(true);
```

A LIN header, the whole of it on one strobe, and a LIN client learning the
rate from a foreign break and sync (both 16x fractional):

```cpp
(void)Link::configure({.pads = link_pads, .baud = frac, .sampling = brio::UartSampling::x16_fractional,
                       .form = brio::UartForm::lin_host, .lin_break = 1, .lin_header_delay = 1});
(void)Link::enable(true);
(void)Link::lin_command(brio::LinCommand::header_on_write);
Link::data(0x3C);                                    // break, 0x55, then 0x3C

(void)Link::configure({.pads = link_pads, .baud = fallback, .sampling = brio::UartSampling::x16_fractional,
                       .form = brio::UartForm::auto_baud});
(void)Link::enable(true);
// ... INTFLAG.RXBRK, then Link::baud_reg() holds the learned BAUD and FP
```

A one-wire bus with collision detection: the clocks stated, the APB's the
higher (erratum 1.17.12):

```cpp
(void)Link::configure({.pads = wire_pads, .baud = b.reg, .sampling = b.sampling,
                       .collision_detect = true},
                      brio::SercomClocks{.apb_hz = 48'000'000, .core_hz = 24'000'000});
```

A loop with no wire, for a test: one pin named for both directions.

```cpp
constexpr brio::UartPads loop_pads{
    .tx = brio::SercomPad::pad0, .rx = brio::SercomPad::pad0,
    .tx_pin = {'A', 16, brio::PinFunction::c},
    .rx_pin = {'A', 16, brio::PinFunction::c},
};
using Loop = brio::Uart<1, loop_pads>;
```

## Bench findings

- The arithmetic is byte-exact on the wire: BAUD(48 MHz, 115200) =
  63019, and the hardware's own readback through `actual_baud`
  reports 115219 Hz - exactly what the inverse arithmetic predicts
  from that register value, to the hertz.
- A full duplex round-trip at 115200 over the board's CH340: banner,
  command parsing, replies, timed responses coherent with the
  SysTick timebase; error counters all zero after the exchanges.
- The DORD fact above is measured, not deduced: right baud,
  bit-reversed bytes, every other register verified over SWD in one
  halt-and-dump.
- The enable-clears-TXEN/RXEN clause and the pull-down-only clause are
  both verified against the data sheet text verbatim - neither is
  folklore.
- The engined transport, live on the console port's SERCOM5: print()
  through the TX engine is byte-exact on the wire (a six-line banner
  went out as seven DMA blocks - the ring wrap served as two spans,
  exactly as designed).

**THE TWO SHAPES, BYTE FOR BYTE** (suite `test_samc_uart` with
`brio stress` at the other end; the pattern is a 32-bit
xorshift both ends generate, so a lost byte is located and not merely
counted). Interrupt on both directions, or the DMA transmitter beside
the interrupt receiver, as an echo of 8384 bytes at 115200 in a 1.2 s
window:

  | transport      | received    | notes                                    |
  |----------------|-------------|------------------------------------------|
  | irq TX + irq RX| 8384        | byte-exact both ways                     |
  | DMA TX + irq RX| 8384        | byte-exact both ways, 20 of 20, no block abandoned |

- **The interrupt receiver's edge and its skip, on the loop** (letter
  r): two polled bursts of 256 at 1 and at 3 Mbaud, each published by
  ONE edge from the vector, 512 of 512 byte-exact, no loss; then a
  consumer held back at 1 Mbaud - 700 sent into the 511 the ring holds:
  511 held, 189 counted in `rx_overruns`, no hardware overrun, the skip
  epoch unmoved until the consumer looks; its first look finds the ring
  discarded and the epoch moved by exactly one, and the next 128 arrive
  exact.
- **An eager and a lazy consumer** (letter n, a host sink at 115200, the
  ring read in place a run a look): eager, 10688 delivered with no gap;
  lazy - 150 ms looking, 100 ms held, five holds each overflowing the
  ring - five gaps, every one announced by the skip epoch before the run
  after it, no silent join.
- **One owner a channel**: the console's engined Uart and the loop's
  name channel 0 for two requests, so `test_samc_uart` is two images, the
  loop's (SERCOM1 owning both channels) and the console's (SERCOM5 owning
  channel 0); the letters that would have handed the channel between
  them are the family's negative fixtures (dmac.md, "One owner a
  channel").

- **The duplex link at speed**, the transmit engine beside the
  interrupt receiver, letter h: at 1 Mbaud 64000 bytes each way,
  byte-exact on the board's side every run, no hardware overrun; at
  2 Mbaud 105000, the receiver taking every level an entry and
  overrunning in hardware in about half the runs by one to three
  characters (counted in `hw_overruns`: another handler - the transmit
  engine's completion, the tick - held it past two frames), and no
  transmit block abandoned in any run of either rate. At 2 Mbaud the
  echo also finds its transmit ring full now and then - 0 to 18
  characters a window in six runs, counted in `dropped` - consistent
  with the board sending back slower than the bridge sends in: OSC48M
  is half a per cent off nominal on this board
  ([../boards/samc21j.md](../boards/samc21j.md)), and half a per cent of
  105000 is the ring's 511. The host's own view of the echo above 115200 is the
  bridge's and is not judged: the plain transport's echo at 1 Mbaud,
  byte-exact on the board, reached the host 635 bytes short.

- **Rates, through the interrupt transport, echoing:** 115200 and
  1 Mbaud are byte-exact; at 3 Mbaud the RECEIVER keeps the stream - no
  hardware overrun, every level an entry - and the echo loses in the
  software ring instead (`rx_overruns`), ACCOUNTED FOR rather than
  silent: the echo's transmitter feeds one character an entry, longer
  than a 160-cycle frame (letter u's uart.tx: x 2.05 at 3 Mbaud), so the
  receive ring fills behind it. On the loop, a polled sender at the
  wire's rate, the interrupt receiver takes 400 characters of 400 at
  3 Mbaud (letter t).
- **Frame formats, against a host that can speak them:** 8E1, 8O1, 8N2,
  7E1 and 7N2 all carried the stream byte-exact both directions with no
  receive error raised. Frames narrower than eight bits carry only their
  low bits, and both ends mask accordingly.
- **The error paths, provoked and counted.** A host at 57600 into a
  115200 receiver raises framing errors (47 in a 1135-character window)
  and the stream comes back byte-exact at the right rate afterwards.
  THE FRAME MISMATCH IS ASYMMETRIC, which the chapter does not say: a
  host at 8E1 into an 8N1 receiver raises framing errors freely (198 in
  1210 characters - the extra parity bit lands where the receiver's stop
  bit belongs), while the reverse - a host at 8N1 into an 8E1 receiver -
  raises NOTHING AT ALL: 2432 characters arrived with frame and parity
  counters both zero. The receiver reads the sender's stop bit as the
  parity bit and finds the idle line where its own stop bit belongs, and
  nothing about that is illegal. A UART cannot be trusted to notice that
  its peer is missing a bit; it notices an extra one.

**How fast the link really goes, and what it costs**, throughput
reported by the board while the host checks every byte. The
measurements are of the BENCH LINK - an ADuM1201 isolator and a CH340
bridge between the pads and the PC - as much as of the driver.

- **3 Mbaud works**, which is the generator's own ceiling at 48 MHz
  (16x oversampling, BAUD 0). A raw polled transmit - no ring, no
  interrupt, no DMA - moved 64 KB byte-exact at 299251 B/s, 99.75% of
  nominal. So neither the isolator nor the bridge is the limit.
- **2.5 Mbaud is a hole, not a ceiling**: it fails while both 2 M and
  3 M are byte-exact. The bridge's divisor arithmetic has no exact
  2.5 M and the nearest is some 4% off, outside what a UART tolerates.
  A failure at one rate says nothing about the rate above it.
- **The transmitter's shapes, measured on the loop** (`bench_samc`
  letter u, 4096 bytes, the wall from the first call to the last stop
  bit): through the interrupt transport one DRE entry a byte, 194-198
  cycles between the bench's stamps (about 140 the body), so the wire is held
  to 1 Mbaud (x 1.02) and not at 3 Mbaud (x 2.05, 146 kB/s: the entry
  outlasts the 160-cycle frame); through the transmit engine x 1.00 at
  every rate, 298 kB/s at 3 Mbaud, six completions and 2 per cent of the
  CPU - the copy into the ring and the idle loop's turns. The engine's
  blocks are half the ring: a block of the whole ring left a producer
  longer than the ring waiting for the wire to go idle (measured, x 1.06
  at 3 Mbaud).
- **The copy into the ring** (letter u's `uart.copy`: `write_bulk()`
  timed at twelve lengths with the ring's head at each of its four
  offsets from a word, the source aligned alike and on a word, the call
  and the transmit engine's pump included): the inline byte loop costs
  about nine and a half cycles a byte behind two wait states (457 cycles
  for 8 bytes, 553 to 563 for 16, 589 to 601 for 20; some 50 less in
  another image, the loop's address behind the wait states); the
  runtime's `memcpy`, past its fixed cost, about one cycle a byte when
  the two ends share their alignment and three to three and a half when
  they do not. At 24 bytes `memcpy` takes 491 cycles with both ends on a
  word, 537 to 545 aligned alike at the other three heads and 624 to 632
  with the source on a word and the head off it (three head bytes at a
  head of one), against the loop's 627 to 639 carried on from 20: ahead
  by a hundred one time in four and within ten of the loop otherwise,
  and from 32 bytes ahead at every pair of offsets (654 to 656 against
  703 to 715). So a run of 24 bytes or more goes through `memcpy` at
  any alignment, the rest through the loop: a 1024-byte run 1530 cycles
  aligned alike, 3562 to 4050 across alignments.
- **The receiver's shapes, measured on the loop** (letter u, bursts
  of 16 and 256 from the transmit engine): the interrupt receiver one
  entry a character up to 1 Mbaud, 207-218 cycles between the bench's
  stamps, and at 3 Mbaud 0.34 to 0.37 entries a character (two or three
  levels an entry, 110-116 cycles a character - the bench's own stamps
  on every vector, the tick's included, cost it one character of 256 in
  five runs of six; the suite, unmetered, none) where one level an entry
  loses most of a burst (245 of 256, 53 overruns, measured).
- **The edge's latency** (letter u's `uart.edge`, the cycles from the
  sender's TXC to the ring holding the burst's last byte): the
  interrupt receiver 424 cycles after a pended RXC (the handler's entry
  and body, the stamp's own 65 inside).
- **The data sheet's own receive sequence, beside it** (a scratch
  program: a bare handler reading RXC, STATUS and DATA, one character an
  entry, 31.6.2.6, on the same loop and meters): 154 cycles a character
  up to 1 Mbaud against this driver's 207-218 - a gap of some 60 cycles:
  the shared vector's question (INTENSET read beside INTFLAG: DRE is a
  condition), the level loop's last RXC read, and the ring's full test
  and the edge; at 3 Mbaud it lost 241 of 256 (115 error entries) where
  this driver's level loop kept them.
- **`tx_idle()` on the pad** (letter q, the loop's receiver read by the
  probe itself, its handler held off): the receiver's flag for the last
  character and TXC rise within one turn of the probe at every rate -
  either first -, and `tx_idle()` answers within that turn of the last
  byte, through the interrupt transport at 115200 and 1 Mbaud and
  through the engine at 115200, 1 and 3 Mbaud. A channel's beat into
  DATA clears TXC as a CPU write does, so an engined block never
  answers on a TXC its previous frame left.
- **No byte is taken by a clear** (letter s, the host sending 256
  characters at 8E1 into an 8N1 receiver - every zero parity bit lands
  on the receiver's stop sample): 126 delivered in order, each with an
  odd number of ones, and 130 counted - exactly the characters whose
  parity bit is zero, the count the letter predicts from its pattern and
  judges - three runs of three: STATUS clears by being written, never by a read of DATA.
- **The skip epoch, provoked**: letter s's 130 frame errors moved it
  130 times, once a dropped character, the consumer reading faster than
  the characters land so that every skip found the ring empty (three
  runs of three); the echo of letter h at 2 Mbaud moved it once for its
  one hardware overrun.
- **The console** (`console`, the interrupt transport under the line
  assembler, a 64-byte receive ring at 115200): HELP, ERR and forty
  `LED TOG` lines back to back answered forty OKs, every counter zero;
  forty HELP lines back to back - each reply eight times its command,
  printed blocking from the thread that drains the ring - filled the
  ring, 111 characters dropped and counted in `rx_overruns`, 18 replies.
- **The console's print** enters 149 cycles a byte between the bench's
  stamps (`bench_samc` letter p, 4096 bytes at 115200: 4097 SERCOM5
  entries), its transmit and receive paths inline in the vector.
- **The vector in SRAM** (`bench_samc_ram`, the vectors in `.fast_text`,
  [platform.md](platform.md)): with no call left on a clean
  character's path, either direction, the whole entry runs from SRAM, a
  third off every figure - the print 100 cycles an entry against 149,
  the loop's transmitter 124 against 189 and its receiver 135 against
  203 a character, the transmit completion 145 against 220, and at 3
  Mbaud the transmitter x 1.32 where it is 2.03 from the flash, the
  receiver 0.65 entries a character with no overrun.
- **The driver's placement, behind a vector in the flash** (a variant
  of `bench_samc` with the engined port `InRam`, its own flash build
  beside it): the transmit completion 197 cycles against 220 - the
  launch is long enough to pay for the call through the long-branch
  veneer and its frame. The per-byte `isr()` as an instance measured
  181 against 185 a transmitted byte and 207 against 202 a received one
  - the veneer and the frame eat what the fetch saves - so it takes no
  placement: the program places the vector.
- **A both-engines echo that turned the transmit channel into a writer of
  the SERCOM's own registers** was a suspend's doing, not the pair's: the
  transport's receive side then read its channel's count by suspending
  it, and a suspend of a running channel corrupts the other channel's
  live descriptor ([dmac.md](dmac.md), "The rule"). Halted over SWD, the
  echo sat in SERCOM5_Handler re-entered without end, INTENSET reading
  0xAE, the transmit channel's write-back holding the RECEIVE
  descriptor's BTCTRL 0x0809 with DATA as both addresses, while its
  first-descriptor slot was intact - nineteen echoes of twenty so. The
  same pair with the count read by no suspend is clean (64 MB, zero
  faults), and putting the suspend back reproduces the failure (1,263 of
  1,855 windows): the receive engine reads with no suspend.
- **A receive re-arm held past the receiver's three frames is told, and
  nothing is joined across it** (letter x, three runs, the same each run):
  interrupts masked within eight beats of a receive block's end until the
  block was over and six frames more, three times in 8192 bytes at 1 Mbaud
  on the pair, the wire running through each hold - three holds, three
  moves of the skip epoch, the consumer's stream found again after each
  (418 positions jumped in all), no silent join, the stream handed out to
  its last byte. The 3 Mbaud loss of the vector in the flash is this path.
- **A receive engine stalled with a loss behind it starts again from the
  owner's empty look** (letter v, a byte-a-look consumer of each form):
  the empty look's re-arm in `read_byte()` and `read_span()`, the stall
  counted once however often the owner asks while the ring stays full -
  ten runs or more, all green. Letters u, v and x run over `harvest()`'s
  narrowed mask (the reading taken unmasked, the block's number compared,
  STATUS read and the landed beats published under the mask).
- **`tx_room()` and `tx_drained()`, with and without the transmit
  engine** (letter 5, ten runs of ten, on the loop): the room reads the
  capacity (511) idle, 463 after 48 bytes written under the mask, the
  capacity after the wire; the drained edge false before and under the
  mask, then true once; the 48 bytes back in order - plain, and with the
  transmit engine, where the block holds its run in the ring until its
  completion and the completion that empties the ring is the edge.
- **The three repairs of a transmit block that lost its trigger** (letter
  o, a leg each, the trigger source cleared by hand): the launch's look
  ending the first block after `init()` born dead, and, on a block
  launched past that look with DATA held full by hand, the refused
  write's predicate under `write_bulk()` and a LineWriter's wait handing
  the transport an empty run each turn (util/line_writer.hpp; the host
  case in test/test_line_writer runs it over a scripted transport) - ten
  runs or more, all green.
- **The dead-block predicate, asked of the engine alone, fired on live
  blocks.** Tested as the engine's `busy()` and the two flags, unmasked,
  it abandoned blocks in nine runs of twenty of letter h's 2 Mbaud echo,
  up to four in one - with the transmit engine's the only channel in the
  image, so with no erratum in reach. Instrumented, every firing caught
  found the channel DISABLED with nothing pending - a block already
  over, read as in flight across its completion while the receive
  interrupt entered every 240 cycles. Asked of the channel - enabled, no
  PEND, no BUSY - and decided under the mask, it fired in none of twenty.
- **THE RATE ON THE WIRE, which the loop cannot tell** (its receiver
  samples on the divisor its transmitter shifts on): every loop letter
  and every rate the suite sets times a run of frames through the
  transmit engine - a hundredth of a second of frames, 16 at least and
  1024 at most, the receiver unserved - from the first block's start to
  TXC on the ticker's cycle count, against the run's wire time at the
  rate ASKED. The ruler and the generator share OSC48M, so the reading
  judges the divisor. Letter a's ladder: 9600 baud 998 to 999
  thousandths of the wire, 115200 to 2 Mbaud 999 to 1000, 3 Mbaud 1002
  to 1003 (the run's fixed cost of some tens of cycles in 163840);
  letter b's frames at 115200, from 8N1's ten bits to 8O2's twelve and
  5N2's eight, 999 to 1000; letters q, r, t and w at their own rates the
  same, 999 to 1003. The window
  is -1 % to +3 % ([../design/overview.md](../design/overview.md), "A
  loop proves the bytes, never the rate"), and the divisor's rounding is
  0.14 % at 9600 and less above.
- **The resource's regimes on the loop** (letter g, polled - DATA fed
  whenever DRE stands, every frame read back as it lands - on generator
  0, OSC48M, so the reading judges the divisor): 16x arithmetic at
  115200 (BAUD 63019) 1000 thousandths of the wire, 16x fractional at
  3750 (800.0) 1000 and at 115200 (26.0, the fractional step +0.16 %)
  998, 8x arithmetic at 2 Mbaud (43691) 1003 to 1004, 8x fractional at
  2 Mbaud (3.0) 1005, 3x arithmetic at 2 Mbaud (57344) 1003 to 1004 -
  every frame byte-exact through the pad. Past 2 Mbaud the run is the
  polled turn's and not the wire's: 3 Mbaud read 1007 to 1015 and
  4 Mbaud 1031 to 1034 whatever the regime (8x or 3x).
- **A synchronous host hears itself through the pad**: at 1 MHz (BAUD
  23, f_ref / (2 x 24)), CPOL 0 and 1, 256 frames of 256 byte-exact, 1001
  to 1002 thousandths of the wire, the internal XCK with no pin muxed.
- **The two directions at run time**: `enable_rx(false)` takes nothing
  (four frames sent, none received), `enable_rx(true)` takes every frame
  after it. `enable_tx(false)` sends nothing - and its pad stays DRIVEN:
  PA18 under the mux's pull-down read high with TXEN and RXEN both off,
  low with the instance disabled (the pull is live), low when handed to
  PORT under the same pull, and high again when handed back to the SERCOM
  with the transmitter still off. A byte written while the transmitter
  was off went out when it came back.
- **The IrDA coder's sense on the pad** (9600): TxD idles LOW, and a
  0x00 frame read high in 15 to 16 per cent of its samples - nine 0 bits
  each a HIGH pulse of 3/16 of a bit is 17 per cent - and the coder's own
  receiver, which takes a LOW pulse as a 0, reads nothing clean of it
  through the pad. A far IrDA receiver that expects low pulses on an
  idle-high line reads this transmitter only inverted.
- **ACROSS THE WIRE, against an AVR64EA48's USART1** (`test_avr_serial`'s
  two-board letters, SERCOM1 on the crossed pair, generator 2 on the
  24 MHz crystal, each rate on the generator closest to it; ten runs):
  every rate from 2400 baud to 1 Mbaud at 16x and 2 Mbaud at 8x
  (fractional, 3.0) echoed byte-exact with no error at either end; 5N1,
  6O2, 7E1, 8O2, 8E2, 9N1 and 9E1 the same at 115 200; a start bit at
  9600 2083 to 2084 ticks of the far 20 MHz quartz against 2083.3, and
  nine-bit lows at 4000 baud 45004.9 far ticks against 45000.0 - -108
  to -111 ppm, five of the far ruler's 22-ppm ticks: the two crystals'
  own offset, which this board's letter K reads too (below). The
  synchronous CLIENT took the far host's 8 frames exact at 100 kHz and
  1 MHz with CPOL 0 and 1 (the far INVEN followed by CPOL), and the HOST
  put XCK on PA19 at 100 kHz and 1 MHz exact - one run of letter q's
  thirty-one delivering one extra frame at 100 kHz
  ([../avrxt/usart.md](../avrxt/usart.md)) - and at 10 MHz, past the far
  client's own CLK_PER/4 ceiling, its frames corrupted there as that
  chip's data sheet says. The IrDA RECEIVER took the far coder's six
  frames (low pulses on an idle-high line) clean at 115 200; the far
  receiver read this coder's frames only with its RxD pin inverted
  (above).
- **On an external clock the enable does not complete until XCK runs**:
  a synchronous client's `enable(true)` timed out on SYNCBUSY.CTRLB
  every time with the far host not yet clocking - while SYNCBUSY.ENABLE
  had cleared and the client went on to receive every frame the host
  clocked. The direction enables are synchronized in XCK's domain; a
  caller on an external clock bounds that wait short and judges
  `enabled()`.
**THIS SERCOM AS THE DUT, ACROSS THE WIRE** (`test_samc_uart`'s second
set, `y`: SERCOM1 on the four wires against an AVR64EA48's USART1 on its
20 MHz quartz, this board's core on generator 2 - its own 24 MHz
crystal -
unless a figure says otherwise; the far end times characters on its
crystal, and a pad log - a masked loop counting its own turns, calibrated
by the signal's own bit edges - times this board's pads):

- **The rate, judged by a foreign receiver** (letter K): a gapless burst
  of 300 ms (30000 frames at most) per rung, its span on the far crystal
  against the run's length at the rate asked, beside the error the
  register predicts plus the two crystals' offset - read first, on the
  1 Mbaud fractional rung (exact, 32.0), -82 to -87 ppm (twenty-two
  runs): 2400 baud +1242 to +1333 ppm (+1358 predicted), 9600 -1104 to
  -1113 (-1026), 3750 on the fractional generator -93 to -97 (0), 115200
  arithmetic -115 to -121 (-32) and fractional +1512 to +1518 (+1602),
  921600 -91 to -96 (-7), 1 Mbaud arithmetic -76 to -80 (+7), 2 Mbaud at
  8x arithmetic -45 to -82 (+7) and fractional -79 to -86 (0), 3x
  arithmetic at 1 and 2 Mbaud -79 to -88 (0) - every rung within the
  clocks' budget and the far stamping grain of the prediction with the
  offset added, and every rung's eight echoes back clean; 1.5 and 3
  Mbaud the far USART cannot make on 20 MHz and refuses. On generator 0,
  OSC48M, the console's 115200 reads -6044 to -6420 ppm: that oscillator
  is 0.60 to 0.64 % slow against the far clock on this board
  ([../boards/samc21j.md](../boards/samc21j.md)), inside table 31-3's
  recommended 2 %.
- **The frame matrix** (letter L) against the far USART, echoed both ways
  at 115200: 5N1, 6O2, 7E1, 8O2, 8E2, 8N2, 9N1 and 9E1 clean, one stop bit
  receiving two and two received by one; CTRLA.DORD = 0 receives a far
  LSB-first byte bit-reversed and sends MSB first.
- **Errors with known causes** (letter M): odd parity into an even
  receiver raises PERR on every frame and the data still reads; a 20-bit
  break arrives as one 0x00 with FERR. A gapless flood of eight read late
  leaves three: the two oldest in the two buffer levels, the newest in the
  shift register (0xB0, 0xB1, 0xB7) - under IBON 0 STATUS.BUFOVF appears
  as the second read makes room (31.6.2.6.2's "after the received data is
  read"), under IBON 1 it stands before any read.
- **Start-of-frame detection** (letter M): with SFDE, RXS rises 9.29 to
  9.39 bit times ahead of RXC (the start bit's edge against the stop bit's
  vote); without it, no RXS.
- **The operational range** (letter N), frames of zeros from the far
  USART at 9600 off by a whole per cent: clean from -4 % to +5 %, broken
  from -5 % (every frame FERR) and from +6 % (frames lost, the last data
  bit voted in the stop bit) - table 31-3's 96.00 % to 105.26 % for D = 8,
  to the per cent.
- **The receiver's votes, measured on the pad** (letter N): a frame of
  zeros whose cell 5 the far bit-banger stretches reads clean up to a low
  run of 9.332 to 9.438 bits and raises FERR from 9.398 to 9.438 - the
  stop bit decided between 9.33 and 9.44 bits from the start edge, the
  bracket of one run never wider than two samples, and two runs closer
  than a sample coming out in either order once in twenty-two (9.438 clean,
  9.398 broken: the sample the decision moves by with the start edge's
  phase); a lone low pulse is a start bit from 0.40 to 0.46 of a bit
  under SAMPA 0 (decided at 0.38 to 0.45) and from 0.65 to 0.72 under
  SAMPA 2 (0.64 to 0.70) - four samples later, to the sample of
  synchronization 31.6.3.10's note allows each frame.
- **Auto-baud from a foreign sender** (letter O): the far board's break,
  0x55 and four payload frames at 9600, 57600, 115200 and 123456 baud,
  this receiver starting from the rate itself and from three fifths of
  it: BAUD and FP learned as 156.125, 26.0, 13.0 and 12.125 - 8 f_ref /
  (16 f_baud) to the eighth below - and the payload read at the learned
  rate.
- **What auto-baud can learn from below** (letter O's fallback swept, 20
  legs a point at 9600, 57600 and 115200, then the far bit-banger's sync,
  whose cells run long, read back through the BAUD it taught): the sync
  is taken only when its bits outlast half of the receiver's bit at the
  BAUD it listens with, a step that 31.6.3.4 does not state. Sync bits of
  0.508 and 0.525 of the receiver's bit taught BAUD in every leg, 0.503 in
  half of them, 0.482 and 0.487 in none: ISF and ERROR rose and BAUD kept
  its fallback. The start bit alone does not decide it - lengthened by a
  fifth under bits of 0.49 the sync is still refused, shortened by a tenth
  under bits of 0.52 still taken - and a start bit shortened to 0.42 of the
  receiver's bit fails half the legs, near the lone pulse's threshold in
  the receiver's votes above. So a receiver can learn a rate up to just
  under twice the one it listens with, and a fallback of exactly half the
  far rate sits on the step: its outcome is the two crystals' ratio
  (measured: 6 legs of 120 at half the rate failed). Below 0.42 of the
  rate a 26-bit break is under 31.6.3.4's 11 nominal bits and RXBRK never
  rises. A sync of
  0x53 raises ISF with ERROR and leaves BAUD at its fallback; a low of 10
  bit times is no break, 12 is. On this die (revision F) a sync whose stop
  bit is missing - the bit-banger's last data bit stretched over it -
  raises ISF: erratum 1.17.2 does not apply.
- **The LIN header, on its own pad** (letter O, 19200): the break 13.01 to
  13.05, 16.99 to 17.02, 21.00 to 21.07 and 25.99 to 26.07 bits for BRKLEN
  0 to 3; from the break's end to the sync 0.98 to 1.02, 3.98 to 4.02,
  7.99 to 8.02 and 13.99 to 14.04 bits for HDRDLY 0 to 3, as 31.8.3 says;
  and from the sync's stop bit to the identifier 0.00 to 0.02, 3.00 to
  3.03, 6.99 to 7.05 and 12.96 to 13.04 bits - ONE LESS THAN THE
BREAK-TO-SYNC DELAY AT EVERY HDRDLY, where 31.8.3's table gives the
  sync-to-identifier delay as 1, 4, 4 and 4 (`lin_sync_to_id_gap_bits()`
  speaks the silicon). STATUS.TXE stands once the header is out; the far
  plain receiver takes the break as one 0x00 with FERR, then 0x55 and the
  identifier - the same under LINCMD 0x1, the sync and identifier written
  by software.
- **The synchronous roles** (letter Q): as the host at 100 kHz and 1 MHz,
  CPOL 0 and 1, eight frames into the far client exact; as the client on
  the far host's XCK at 100 kHz, 1 MHz and its nearest to 4 MHz (CLK_PER/6,
  3.33 MHz), eight frames exact at each - and at its fastest, CLK_PER/2
  (10 MHz), the same, unjudged.
- **IrDA** (letter S, 115200): both ways clean - the far receiver inverts
  its own pin for this coder's high pulses; RXPL against the far coder's
  3/16 pulse (nominally 39 core cycles; 32 or 33 cycles of the far 20
  MHz, 38.4 or 39.6 here) takes it up to RXPL 36 and refuses it from 38
  in thirteen runs of twenty-two, up to 34 and from 36 in nine; against
  its fixed 60-cycle pulse up to 56 and from 58 in every run - a pulse is a 0 while it
  lasts RXPL + 2 core cycles (31.8.5), to the cycle the asynchronous edge
  gives. The coder cannot be read by a plain receiver, nor a plain
  transmitter by the decoder.
- **Hardware handshaking** (letter C): the far board holds its XCK pad at
  a level (usart_link.hpp's hold_pad - its synchronous host's XCK would
  run while the instance is enabled), the level confirmed against this
  end's opposite pull (200 of 200 readings) and by the far pad's own
  readback: CTS held HIGH holds the frame (STATUS.CTS 1, no TXC within a
  millisecond), CTS held low lets it go; CTS low on this end's own pull-down
  lets a frame go too, CTSIC unraised; RTS reads low while the receiver
  has room and high once it is disabled.
- **RS485** (letter R, on the shared wire): TE rises with the start bit
  and falls GTIME bit times after the stop bit's end - 0.00, 0.99, 2.97,
  6.98 bits for GTIME 0, 1, 3, 7 at 19200, the same on both generators
  (2.97 to 3.02 and 6.98 to 7.06 run to run), 6.99 to 7.02 at 9600,
  7.09 at 57600 (a log turn is a twelfth of a bit there) -,
  TXC rises as TE falls, and TE stays up across four gapless frames.
- **The one-wire bus and collision detection** (letter W, on the shared
  wire): half duplex at 19200 against the far onewire, every frame heard
  back on this end's pad and answered, COLDEN raising nothing on the clean
  exchange. Against the far collide at 250 kbaud (the far end pulling the
  wire low into this board's frame of ones): COLL and ERROR rise at the
  colliding bit and TXEN is cleared - and, unlike 31.6.3.7's steps 2 and 5,
  TXC does not rise and DRE stays low: the frame waiting in DATA never
  leaves, and the transmitter stays wedged - re-enabling TXEN does not
  restart it, nor clearing COLL and ERROR and cycling TXEN; disabling the
  instance and enabling it again (configure(), enable()) does.

- **The engine's level, read back** (letter d): CHCTRLB.LVL 2, with
  CTRL.LVLEN2 set - the block enables levels 2 and 3 together
  ([dmac.md](dmac.md)).
- **The kick, measured and retired.** A scratch probe started 400
  messages a run through the transmit engine in four shapes - after a
  full drain at once, after 30 us, after 1.8 ms of standing DRE, and
  back to back - reading CHSTATUS and DRE right after each enable: over
  3376 block starts the first beat (and the second, the first byte gone
  straight to the idle shifter) had ALWAYS landed by the next register
  read, never once a block waiting with nothing pending, and with no
  kick at all every message arrived intact, no stall and no fault. With
  the kick and `write_bulk()` built `[[gnu::flatten]]` - which brings the
  DRE read into the first beat's window - a letter printing lines through
  the engine lost the second byte of a line in four runs of four;
  without it, 708 lines of 708 in four runs. Reading CHSTATUS before the
  kick would narrow that window and not close it - a beat can start
  between the read and the kick - so nothing kicks.

**The transmit engine under the worst public DMA load** (item 7b,
`test_samc_spi` letter x, ten runs of ten): the loop Uart's transmit
engine at 250 kbaud on channel 1 beside the SPI write of 65535 frames
from the flash on channel 0 - the busiest other transmit engine, the
winner of equal-level ties ([spi.md](spi.md)) -, at BAUD 1 and BAUD 0,
20 s each: 500096 bytes sent and read back in order on the loop's
receiver, 2930 DMAC entries (between sent / 256 and sent / 64), no block
abandoned on either channel, the ring drained. The receiver is the
instrument and is judged too, overrunning nothing: its margin is two
frames, 80 us at 250 kbaud against at most some 56 us of handlers ahead
of its entry; at 1 Mbaud, 20 us, it overran.

## Not covered yet

Driver gaps (not built):
- A RECEIVE ENGINE WITHOUT THE TRANSMIT ENGINE: declined - the pair
  holding the whole budget is what lets the transport disable its
  receive channel with no other channel running ([dmac.md](dmac.md), "The
  rule"); the interrupt receiver takes every level of the buffer an
  entry and keeps 3 Mbaud.
- AN ENGINED DIRECTION LENT AT RUN TIME to another transport while this
  one stays up: not built, no program asks for it ([dmac.md](dmac.md),
  "Not covered yet", with its measurements).
- THE ENGINES ACROSS A STANDBY: a channel has RUNSTDBY = 0,
  which 25.6.7 makes software's to suspend before standby; nothing does
  (dmac.md). Born with the first program that sleeps to standby with an
  engined Uart.
- Within USART, the TASK on any generator but 0, another sampling
  regime, synchronous, a pinout beside TxD, a LIN form, collision
  detection or start-of-frame detection - the task is the console's, and
  the resource carries those configurations; 9-bit data uses of the task
  (its rings are bytes); the start-of-frame WAKE from standby - the
  resource writes SFDE and its row, the sleep is a power chapter's; a
  verb that restarts the transmitter after a collision - only a
  reconfiguration does (Bench findings), born with the first one-wire
  program; DBGCTRL policy (1.17.4: DBGSTOP does not actually halt
  transmission - the field is exposed, the erratum named).
- A per-package pad table (which pins reach which pads): the same
  device-table job [port.md](port.md) leaves open, born with its first
  user.

Implemented but not bench-verified:

- **A receive error reported after its character under the engine**
  ("RX fills the ring in blocks", above): letter P stages a hit character
  standing in the receiver at a block's end three times over the held
  completion and three times with `harvest()` asked inside the hold, in
  a stream of 60000 frames at 500 kbaud carrying 3529 parity errors (the
  far AVR's link peer sending 8N2 into this end's 8E1), `harvest()`
  asked in a tight loop between the holds, and judges the hold's race
  against the receiver's overflow, that no byte with an even number of
  ones is handed out, one parity error and one move of the skip epoch a
  hit, no silent join; it prints how each error was settled
  (`rx_settles()`): an even byte after settles at `harvest()` would say
  the channel's count was not current behind BUSYCH (25.6.2.5 puts the
  count's decrement at the channel's next grant), one after settles at a
  block's end that PERR rose after the channel's read; not run yet.
  Letters u, v, x and 2 run the same engine and are owed a run on it,
  and letter u's vector figures above (146, 411 to 413 and 422 cycles)
  a re-measure: the receive completion now also reads the errors a look
  kept, and the suite's DMAC vector dispatches one more pair.
- The console's CPU share at 115200, through the interrupt transport
  and with one engine, and the per-byte plateau through the bridge:
  `serial_speed`'s occupancy and throughput, whose host side - the
  checker of every byte at every rate - is not in `cli/`.
- The asynchronous mode on an external clock (its first user).
- Erratum 1.17.2's affected revisions (B to E): `sercom_autobaud_checks_stop()`
  says they do not flag a missing stop bit; the desk's die is revision F,
  where letter O measures that it does.
- Collision detection's failing clock pairing (erratum 1.17.12, an APB
  clock not above the core clock): refused at configuration, so never run.
- `commit()` (no dynamic clock exists on this target to drive it);
  nine-bit frames (this transport's rings are bytes); the USART
  personality on SERCOM0, 2, 3 and 4 (SERCOM5 runs the console, SERCOM1
  the loop's letters; SERCOM3 runs the I2C personality on silicon,
  [i2c.md](i2c.md)).
