# I2C, versions 2 and 3 of ST's block

This page is for a programmer who needs a device on an I2C bus - a sensor
read, a register written, several devices sharing two wires through the bus
arbiter ([design/i2c-bus.md](../design/i2c-bus.md) is the model) - or whose
chip answers on such a bus as a target. The block is ST's I2C with a timing
register, a byte counter and an automatic STOP. Version 2 is on the STM32G0
and the STM32G4, and on some STM32F4 as the one instance they call FMPI2C;
version 3, on the STM32H5, is version 2 with three more bits of CR1. One
driver, `brio/st/i2c_v2.hpp`, serves them all ([README.md](README.md) says
what a version is and how its description is proven). Section numbers 32.n on
this page are RM0444's, the STM32G0's manual; the other manuals hold the same
chapter under other numbers (the table in "Documents of record").

What a chip decides around the block - which instances it has, their
addresses, clock gates, kernel clocks, interrupt lines, DMA requests, pads,
the 20 mA drive - and what was measured on it is on the family's page: [the
STM32G0's](../stm32g0/i2c.md), [the STM32G4's](../stm32g4/i2c.md), [the
STM32H5's](../stm32h5/i2c.md) and [the STM32F4's](../stm32f4/fmpi2c.md).

**Version 3 has passed on an STM32H562RGT6; no chip of version 2 has run this
driver in this form**, which has run on that version's model alone ("The
suite" below). A figure on a family's page was measured on the
chip it names, with that family's own host over the same registers.

A program includes its family's `i2c.hpp` (`fmpi2c.hpp` on the STM32F4) and
writes the names that header gives: `I2c<n>` is the instance, one function
per register fact; `I2cHost<n, pins, TxEngine, RxEngine>` the host task
`util/i2c_bus.hpp` drives (a task, in brio, is a driver layer with state of
its own, served from its peripheral's interrupts); `I2cClient<n, pins>` the
target role. The manual's controller and target are this page's host and
client too. On the STM32F4 the same types are `FmpI2c<1>`, `FmpI2cHost` and
`FmpI2cClient`, because that family has an older I2C whose driver holds the
plain names.

The smallest use, a register read from a sensor behind the arbiter (the pads
and the vector's name are the STM32G0B1's):

```cpp
constexpr brio::I2cPins bus_pins{
    .scl = {'B', 8, brio::PinFunction::af6},
    .sda = {'B', 9, brio::PinFunction::af6},
};
using I2cHw = brio::I2cHost<1, bus_pins>;
using Sensors = brio::I2cBus<I2cHw, P, 4, brio::BusPassThrough,
                             brio::ticks_from_ms<P>(20)>;

extern "C" void I2C1_IRQHandler() {
    if (I2cHw::isr()) { brio::post<Sensors>(brio::TransferDone{I2cHw::status()}); }
}

// In main(), after the clock task's init() and before the kernel runs:
if (!I2cHw::init(clock, brio::I2cClock::hsi16)) {   // independent of the core rate
    // not even 100 kHz at the kernel clock, or the filters refused: no bus
}

// In a handler of MyAo: read a register, a write and a read joined by a
// repeated START. The two bytes are static: they are lent until I2cDone.
static uint8_t reg = 0x0F;
static uint8_t id = 0;
brio::post<Sensors>(I2cHw::Request{
    .addr = 0x1D,
    .tx = brio::lend<brio::Lease::reply>(&reg), .tx_len = 1,
    .rx = brio::lend<brio::Lease::reply>(&id),  .rx_len = 1,
    .reply = brio::reply_to<MyAo, brio::I2cDone>(),
    .speed = brio::I2cSpeed::fast_400k,
});
```

An excerpt: it assumes the program's platform `P`, its clock object `clock`
and an active object `MyAo` that handles `I2cDone`, whose `status` field is
`i2c_ok` or the code that says what the wire did. `4` is the arbiter's queue
of requests and `BusPassThrough` the failure policy that hands every status
to the requester and retries nothing. One request is one tenure: the bus held
from one START to its STOP. Where the chip gives the block two interrupt
lines, a second vector calls `error_isr()` in the same shape (the STM32G4,
the STM32H5 and the STM32F4).

What decides correctness even there:

- **Pull-ups and pads.** Pull-up resistors on both wires are the board's; the
  two pads are named with the alternate-function numbers the data sheet gives
  for that instance, which the build checks on some STM32H5 parts alone. Where
  the pads' own pull-ups are all there is (`internal_pull_up` in the setup),
  `init()` turns them on and does not wait: 40 kOhm on a wire of 100 pF is
  above the input's threshold after some 5 us, and a request made before that
  finds a line low and is answered `i2c_line_held`. Let 20 us pass between
  `init()` and the first request.
- **`init()` after the clock task's, with a kernel clock chosen.** TIMINGR is
  solved from the rate the clock type claims. A kernel clock of its own (the
  HSI) keeps the bus rate whatever the core does; at 16 MHz it cannot make
  1 MHz ("The kernel clock's floors" below).
- **Every vector bound.** The host's `init()` enables the instance's interrupt
  lines and states them as the program's to bind: the link step refuses an
  image that leaves one at the start-up code's default. The client states none:
  it arms nothing until the program calls `interrupt()`, and a program that
  arms it without binding its vectors is not refused.
- **The buffers.** A request's buffers are lent until the reply arrives
  ([design/kernel.md](../design/kernel.md), the loans).
- **The timeout.** The per-bus timeout given to the arbiter ends a tenure a
  wedged device holds in its middle, which raises no error on this silicon. It
  must sit above the longest legal tenure: the 20 ms here fits requests of
  some 200 bytes at 100 kHz, nine periods a byte, and a longer one or a device
  that stretches wants more ([design/i2c-bus.md](../design/i2c-bus.md)).
- **What the host refuses.** A speed the kernel clock cannot make
  (`speed_ok()` says so beforehand), an address outside 0x08..0x77 (the
  general call and the 10-bit prefixes among them) and `dma` on a host with no
  engines are answered `i2c_rejected`, nothing on the wire.
- **After a failure.** Every failed tenure leaves the host idle and the
  arbiter starts the next queued request; a retry is the requester's, by
  posting again. `i2c_timeout` says no completion came inside the timeout: the
  arbiter has already called `recover()`, which stops the block and keeps its
  configuration. That does not free a device holding the wire: if the next
  request fails the same way, `unstick()` (nine clock pulses and a STOP by
  hand) is the program's step, from main context, with SysTick running (its
  half bit is a wait on that counter) and with no tenure in flight.
- **`i2c_dma_fault`**, under `dma` alone: a channel reported a transfer error
  or a read's byte is missing. The buffer is void and the requester posts
  again, with no `recover()`. A transfer error wants a buffer no DMA master
  reaches, and a missing byte a program's own read of RXDR inside a tenure.
- **The 20 mA drive.** Fast-mode Plus on a bus whose pull-ups draw more than a
  normal pad sinks wants `fast_plus_drive(true)`, which nothing turns on by
  itself: after `init()`, which starts with the drive down, and with no tenure
  in flight, since on version 3 it takes a PE cycle and does nothing inside
  one. `fast_plus_drive()` reads back whether it is up.

**A wire that is not free is answered at once.** `start()` reads BUSY and both
pads before it writes the START. BUSY (32.9.7: it rises on a START and falls
on a STOP or with PE) standing is watched for at least 100 us, twenty half
bits of standard mode, as a count of polls at the core rate and no timer read,
so a tickless program watches the same. Then:

| what the watch sees | what `start()` does |
|---|---|
| BUSY falls: this host's own STOP landing, or another tenure's | the START goes |
| a line moves or reads low: another controller's tenure, or a held SDA that fell under a high SCL, which the block takes for a START | `i2c_bus_busy` |
| the lines still and high for all of it: a BUSY no tenure explains | a PE cycle in place, counted in `unwedges()`, and the START goes |
| BUSY clear and a line low: a held line after a PE cycle | `i2c_line_held` |

Nothing goes on the wire in the two refusals and nothing needs recovering: on
`i2c_bus_busy` the request may be posted again, and on `i2c_line_held` freeing
the wire is the program's (`unstick()`, or the client's power). On a free bus
the check is one load of ISR and one of each pad. `lines_high()` offers the
pad read to a program.

## Documents of record

| Family | The chapter | The implementation table | The erratum that floors the kernel clock |
|---|---|---|---|
| STM32G0 (version 2) | RM0444 Rev 6, 32 | table 165 | ES0548 Rev 3 2.10.1 |
| STM32G4 (version 2) | RM0440 Rev 9, 39 | table 352 | not read |
| STM32F410, F412, F413/F423, F446, the FMPI2C (version 2) | RM0390 Rev 6, 23 (the F446's) | table 127 | ES0298 Rev 8 2.12.2 |
| STM32H5 (version 3) | RM0481 Rev 6, 53 | table 578 | ES0565 Rev 9 2.14.1 |

The other errata the driver answers are in "The errata". Driver:
`brio/st/i2c_v2.hpp`, over the register descriptions
`brio/st/regs/i2c_v2.hpp` and `brio/st/regs/i2c_v3.hpp`, both held against
ST's headers and register files; the names a family with one I2C gives in
`brio/st/i2c_v2_names.hpp`. The bus vocabulary above it is
`util/i2c_bus.hpp`. Test suite: `test/st/i2c_v2_suite.hpp`, one for every chip
that carries the block ("The suite" below).

## What the silicon does

**The timing register is the chapter.** TIMINGR's five fields set the SCL
period, the data hold time and the data setup time, and 32.4.5 gives each an
inequality against the I2C standard's numbers and the bus's own edges:

- **tSCL is not tSCLL + tSCLH.** 32.4.9 adds tSYNC1 + tSYNC2: the edges'
  slopes, the filters and two to three kernel periods of synchronization at
  each edge. Every term but the slopes has a floor, and only the slopes are a
  fact of the bus. So **a requested rate is a ceiling**: unless told the
  wire's measured tSYNC (`I2cBusTiming::sync_ns`), the solver
  (`i2c_timing_for()`) charges that floor alone, the fastest any wire can
  make, and a real wire runs slower. Told it, the bus runs nearer the rate
  asked. On the STM32G0B1, the STM32F446 and the STM32H562 no measured rate
  passed the one asked; the families' pages have the figures.
- **SDADEL has no +1 and the other three do**: tSDADEL = SDADEL x tPRESC,
  while tSCLDEL, tSCLL and tSCLH are (field + 1) x tPRESC (32.9.5).
- **A period is split low to high** 5 to 4 in standard mode, 5 to 2 in fast
  mode and 2 to 1 in Fast-mode Plus, above the standard's two minima. A
  target's SCLL and SCLH are not used, and its `speed` names the row its two
  delays are solved for, not a rate.

**The kernel clock's floors.** 32.4.3 asks tI2CCLK < (tLOW - tfilters)/4 and
tI2CCLK < tHIGH, and the erratum of the table above asks 4, 10 and 20 MHz for
the three speeds: below it the block may sample the previous SDA. The solver
refuses a speed below either, and a deep digital filter takes Fast-mode Plus
away by the first. The erratum's floor is applied on the STM32G4 too, whose
sheet was not read.

**PE = 0 is the only disable, and it is a reset.** Clearing PE releases both
lines, resets the state machines, clears CR2's START, STOP, NACK and PECBYTE
and every flag, and keeps the configuration (32.4.6). The chapter asks for
write 0, read 0, write 1; `disable()` is the first two and there is no raw
clear of PE in the driver. It is also the chapter's own escape from a deadlock
(32.4.9), which `recover()` is built on. One thing it does not reset, a DMA
request no channel has answered, is in "The two mechanisms".

**The write gates are four and not one**: PE = 0 for TIMINGR, NOSTRETCH,
ANFOFF, DNF, PECEN and version 3's FMP (the manual does not list it: measured
on the STM32H562); START = 0 for CR2's address, direction and byte count;
OA1EN = 0 and OA2EN = 0 for the two own addresses; TIMOUTEN = 0 and TEXTEN = 0
for the halves of TIMEOUTR. The verbs refuse on the first two (false, nothing
written) and lower the enables themselves for the others.

**The controller is a byte counter.** CR2 carries the address, the direction,
NBYTES and the end policy in one word. With AUTOEND the hardware NACKs a
read's last byte and sends the STOP when NBYTES runs out; with AUTOEND clear
the transfer ends on TC with SCL held low, and START set there is the repeated
START. **That must be one CR2 store**: a store that raises AUTOEND ahead of
START at TC is read as a request to end, and the STOP goes out.

**A NACK is an event and not an error.** The controller sends the STOP by
itself after it (32.4.9), so a tenure nobody answers ends by itself and STOPF
is the edge of every shape. NACKF and STOPF are microseconds apart: a handler
that served the first and then swept the flags would lose the second.

**The clear register does not reach every flag.** `I2C_ICR` has bits for ADDR,
NACKF, STOPF and the six errors. TXIS, RXNE, TC and TCR fall by an access (a
data-register read or write, a START, a STOP, an NBYTES write) or with PE, so
a handler that meets one it does not own must take its enable down.

**A byte waits in TXDR through a NACK.** TXDR takes a write only when TXE is
set (32.9.11). The byte a failed tenure left there would go out ahead of the
next write, whose last byte would then be the one missing, so the host flushes
TXDR ahead of every write.

**A held SDA is a park and not an error.** The START waits for a free bus
(32.4.9), and a low SDA under a high SCL is a START the bus monitor has seen,
so BUSY stands and nothing completes. After a PE cycle BUSY is clear, and a
START then goes out into the held line and loses its address: `i2c_arb_lost`.
`start()` writes neither ("A wire that is not free", above).

**A START that waits stays asked for**, and CR2 may not move under it (32.9.2).
PE takes it away. So does a write of ADDRCF by 32.9.8, which held on one
STM32F446 and not on one STM32G0B1: there `start()`, which opens with that
write, answers `i2c_bus_error` and leaves CR2 as it is, and `recover()` frees
the block. **A START asked for while SCL is held low** went further on one
STM32H562: the block takes the bus, BUSY up, and holds both lines low itself
after the other party has let go. `start()` answers `i2c_bus_busy` and
`recover()` frees the lines. Only a program that starts transfers by the
resource's own verbs beside a host meets either: `start()` refuses a held line
first.

**Stretching.** A receiver holds SCL low when a byte completes while RXNE
still stands, a transmitter when TXDR is empty after the acknowledge (32.4.7),
a target from its address match until ADDR is cleared (32.4.8). The match is
told before the acknowledge: ADDR rises and SCL is held at the address's last
bit, and the ninth bit is given once ADDR is cleared. (CR2.NACK set there
refuses the first data byte, not the address.) So a late
handler or a starved DMA channel slows the bus and loses nothing, but for a
read's last byte, which has no next one to hold ("The receive channel at the
STOP"). With NOSTRETCH a late target raises OVR and 0xFF goes out in the
missing byte's place.

**A target transmitter is asked for one byte more than the controller takes.**
TXIS rises as soon as TXDR empties, so the byte loaded behind the last one
never reaches the wire: `flush()` drops it. **A target late by a byte can find
TXIS still up after the NACK or the STOP.** Nothing but a store into TXDR
takes TXIS down, so its handler gives a byte and then flushes it, before the
next match; a byte left there leads the next read.

**ADDCODE is the header in 10-bit addressing, not the address** (32.9.7):
11110 and the address's two upper bits.

### The two versions

Version 3's CR1 adds three bits to version 2's (RM0481 53.9.1). Every other
field of the eleven registers has the same place and meaning.

| bit | what it does | in the driver |
|---|---|---|
| FMP (24) | the 20 mA drive, the instance's own; it keeps its value while PE is set | `fast_plus_drive()`, a PE cycle around the write; on version 2 the drive is a system register's, with the same verb |
| ADDRACLR (30) | the address match clears itself and holds nothing, so a target with one address can move its data on the DMA with no CPU action; the direction and the matched address can no longer be read | `I2cClient::auto_clear()`, which version 2 does not have; the host declines it |
| STOPFACLR (31) | the STOP clears itself: a NOSTRETCH target gets no OVR on the next tenure's first byte, and no handler sees the end of a tenure | the same verb |

### The errata

| what goes wrong | where it is listed | the driver's answer |
|---|---|---|
| SDA sampled wrong when tSU;DAT is under a kernel period | ES0548 2.10.1, ES0418 2.11.1, ES0298 2.12.2, ES0565 2.14.1 | the 4 / 10 / 20 MHz floors, refused by the solver |
| a spurious BERR in controller mode, the transfer unharmed | ES0548 2.10.2, ES0418 2.11.2, ES0298 2.12.3, ES0565 2.14.2 | cleared, counted (`spurious_bus_errors()`) and never an answer; a client's BERR is reported |
| a transmission stalls after its first byte when that byte was not in TXDR in time and the APB runs at 1.5 to 3 times the kernel clock | ES0418 2.11.6 (the STM32G071), ES0298 2.12.8 | the first byte is in TXDR before the START, on every path of the host; `i2c_transmit_stall_risk()` says whether a ratio is in the band, for a client's first byte and for a program on the resource |
| the last byte received in reload mode is lost | ES0298 2.12.4 | the host never sets RELOAD |
| a NACKed 10-bit header leaves NACKF and START standing | ES0298 2.12.1 | the host's requests are 7-bit; the resource says so (`ten_bit_nack_stuck()`) and `cycle()` is the way out |
| SDA may stay held after an SMBus time-out in target mode | ES0565 2.14.3, ES0298 2.12.9 | `I2cClient::smbus_timeout_release()` |

## The silicon's offer, and what the host takes

| offer (section) | taken? | why |
|---|---|---|
| NBYTES with AUTOEND (32.4.9) | yes | one CR2 store starts a tenure; its frame costs no interrupt but the STOP's |
| TC with AUTOEND clear (32.4.9) | for a write-then-read alone | the repeated START is the CR2 store at TC; TCIE is up for that shape only |
| RELOAD and TCR past 255 bytes (32.4.9) | the resource only | a Request's lengths are eight bits on every target, and ES0298 2.12.4 loses a receiver's byte there |
| the first byte written before the START (TXE stands at rest, 32.9.7) | yes, under both mechanisms | its TXIS never rises, so a write of N takes N interrupts and not N + 1; and it is the stall erratum's first workaround |
| a TXDR flush by writing TXE (32.9.7) | yes, ahead of that store | above |
| the last byte of a read left in RXDR | yes | the controller NACKs it and stops: RXIE goes down after the second-to-last and the STOPF entry reads it |
| NACKIE | declined | a STOP follows every NACK by itself; the STOPF entry reads NACKF |
| the enables at their flags' bit positions (32.9.1, 32.9.7) | yes | the pending mask is CR1 masked, no test per enable |
| one CR1 store for a tenure's enables | yes | `start()` writes what the shape asks, the tenure's end puts back the error interrupt alone |
| TXDMAEN and RXDMAEN (32.7) | yes, two engine parameters | the program names the mechanism per request |
| a DMA channel's completion interrupt | declined | STOPF is the edge; the channels interrupt for an error alone |
| ADDRACLR, STOPFACLR | declined by the host | STOPF ends every one of its tenures |
| the independent kernel clock, both filters, the 20 mA drive | offered | none bears on a transfer's cost but the filters' share of the SCL period |
| the wake from Stop | the client's, `wake_from_stop()` | refused where 32.4.16's conditions are missing |
| the SMBus addresses, the PEC, the alert, the three time-outs | the resource's | no Request asks for them |

## Types and verbs

**The resource**, `I2c<n>`: `bus_clock()`, `reset()`, `kernel_clock()`;
`enable()`, `disable()`, `cycle()`, `enabled()`, `restart()` (the RCC's reset
with every setting written back); behind PE, `configure()`, `timing()`,
`filters()`, `no_stretch()` and, on version 3, `fast_plus()`;
`byte_control()`, `general_call()`, `wake_from_stop()`, and on version 3
`auto_clear()`;
`addresses()`; the controller's `transfer()`, `transfer_now()` (CR2 with START
in one store), `start()`, `stop()`, `reload()`, `nack_next()`, `pec_byte()`,
`pec()`; `data()`, `flush_tx()`; `flags()`, `clear()`, `busy()`,
`host_reads()`, `matched_address()`; `interrupt()`, `enables()` (the seven
interrupt enables and the two DMA enables in one store), `pending()`,
`pending_events()`, `pending_errors()`; `dma_transmit()`, `dma_receive()`;
`timeouts()`; `release()`. The constants `index`, `event_irq`, `error_irq`,
`one_line` (the two are one), `has_smbus`, `wakes_from_stop`,
`has_auto_clear`. A verb of a feature the instance does not have answers false
and writes nothing, and so does `configure()` asked for an SMBus bit or for the
wake there. These are register accesses for setup, or for the one task
that owns the instance; none masks interrupts, and only `disable()` and
`cycle()` wait, for PE to read back, bounded.

**The host**, `I2cHost<n, pins, TxEngine = NoDmaEngine, RxEngine =
NoDmaEngine>`:

- `Request`: `addr`, `tx`, `tx_len`, `rx`, `rx_len`, `reply`, `speed`
  (standard mode unless it names another) and `engine` (the interrupt unless
  it names `dma`). One request is a write, a read, a write then a read behind
  a repeated START, or, with both lengths zero, the empty probe.
- `init(clock, kernel, filters, bus)`, or `init(clock, setup)` with the same
  fields by name and `internal_pull_up`: main context, after the clock task.
  False when standard mode cannot be made, when the filters are not valid or
  when the kernel clock is not running.
- `start(r)`, the arbiter's call: false when the wire moves, true when the
  request is already over and `status()` holds the answer.
- `isr()`, `error_isr()`, `dma_isr()`: the bodies of the event line (the one
  line, where there is one), the error line and the two channels. The first
  two answer true on the tenure's end. `dma_isr()` never does: a channel's
  error ends the tenure on the wire, and its completion is the STOP's.
- `recover()`: the PE cycle, and the channels stopped. `unstick()`: the pulses
  a held SDA took, 0 when nothing holds it, or `i2c_unstick_short`,
  `i2c_unstick_clock_held`, `i2c_unstick_untimed` (`util/i2c_bus.hpp`).
- `speed_ok()`, `scl_hz()`, `timing_of()`, `kernel_hz()`, `idle()`,
  `lines_high()`, `fast_plus_drive()`, `spurious_bus_errors()`,
  `late_reads()` (reads whose channel was still running at the STOP),
  `unwedges()`, `claim_smba_pad()`, `release()`, `has_dma`.

**The client**, `I2cClient<n, pins>`: `init(clock, addresses, speed, kernel,
filters, no_stretch)`; `addressed()`, `host_reads()`, `matched_address()`,
`answer_address()`; `data_ready()`, `take()`; `data_wanted()`, `give()`,
`flush()`; `answer_byte()` under byte control; `stop_seen()`,
`host_nacked()`, `overrun()` and their clears; `general_call()`,
`byte_control()`, `auto_clear()` (version 3); `wake_from_stop()`;
`smbus_timeout_release()`; `isr()` and `error_isr()`, the pending flags as a
word, or `service()` and `error_service()`, one `I2cClientEvent` a call with
the flag consumed. A client is a protocol and the protocol is the
application's, so this half decides nothing.

**The arithmetic** is `constexpr`: `i2c_timing_for()` solves TIMINGR for a
speed, `i2c_scl_hz()` prices a word, `i2c_setup_ok()`, `i2c_hold_ok()` and
`i2c_hold_upper_ok()` judge one written by hand, `i2c_timeout_code_for()` and
`i2c_timeout_us()` are the SMBus time-outs both ways. On the STM32F4 each is
spelled `fmpi2c_...`. RM0444's example tables (172 to 174 for TIMINGR, 177 to
179 for the time-outs) are held at the bottom of `brio/st/i2c_v2.hpp`, checked
at every build.

## The two mechanisms

The host moves a tenure's data by the mechanism the request names, and never
chooses by itself. Under `interrupt` one entry of the vector moves one byte;
under `dma` two channels do. On either, a write of N takes its first byte
before the START and a read its last at the STOP:

| tenure | interrupts under `interrupt` | under `dma` |
|---|---|---|
| probe | 1 | 1 |
| write of N | N | 1 |
| read of N | N | 1 |
| write of M, read of N | M + N | 2 |

Under `dma` a write of one byte starts no channel. A half with no buffer (a
null pointer and a length) stays on the interrupt: a write sends 0xFF for each
byte, a read discards what it receives. Which mechanism costs the core less at
a length is measured on each family's page: from two or three bytes up it is
the DMA, on the three families measured. A channel is this host's alone
([../design/dma.md](../design/dma.md)). Both arm at the level of a channel
that only slows its transfer when starved, which that page defines.

**How a refused write is told apart.** TXE set at the STOP: the byte left, so
a data byte was refused. TXE clear: either the first byte never left TXDR and
the address was refused, or the mechanism refilled it behind the byte refused;
the pump's position, or the transmit channel's count, says which. TXE alone or
the count alone is wrong in some case.

**The receive channel at the STOP.** STOPF says the wire is over, not that the
channel is: the last byte stretches nothing, and the channel still has the
DMA's arbitration to win. So the entry asks the channel first, one register
read. A channel still running is late: the entry takes RXDMAEN down, puts the
byte standing in RXDR at its place by hand or gives a beat under way a bounded
time to land, stops the channel, and answers `i2c_dma_fault` if a byte is
still missing, never `i2c_ok` over a short buffer. The enable goes down first
because RXDR read with RXDMAEN up leaves the block's request standing, and the
next paragraph is what follows (measured on the STM32G0B1, the STM32F446 and
the STM32H562).

**The block remembers a DMA request until a channel answers it.** TXIS with
TXDMAEN up raises one, RXNE with RXDMAEN up the other. On the STM32H562 a
request left standing outlives its enable, the channel's stop and the PE
cycle, and the next block then starts with one beat too many: a write's goes
over the byte waiting in TXDR, so the target hears one byte less and the host
waits for ever; a read's brings in the last tenure's byte, and the read ends
`i2c_ok` with every byte one place late. A store by the core into TXDR does
not take it away either; a beat of the channel does, and so does the RCC's
reset. So a tenure that ends with a flag up and its channel stopped - a
channel's transfer error in a write, a `recover()` while other channels hold
the host's off - marks the block, and the next `start()` that finds the wire
free restarts it (`restart()`: the reset and its settings written back, CR1
with every bit a program set through the resource, both own addresses,
TIMINGR and TIMEOUTR). The program does nothing. A program that runs its own
channel on the resource's requests owes the same: `restart()` after a block
cut short with TXIS or RXNE up.

**A channel's transfer error ends the tenure on the wire.** `dma_isr()` stops
the channels, lets the buffers go and asks for the end: a write with STOP, a
read by moving its count to the next byte with STOP, since STOP alone does not
end a read whose counter still counts (measured on the STM32H562). The tenure
completes `i2c_dma_fault` at its STOP, and a PE cycle clears what the late
STOP request may have left. A write's failed beat is a request nobody
answered, above.

**A channel held off for good holds the tenure.** SCL waits for a write's byte
and for a read's next one, so nothing is lost and nothing ends: the arbiter's
timeout is the way out. Whether it can happen is the DMA's arbitration
([gpdma_v1.md](gpdma_v1.md) for the STM32H5, whose highest class is served
before every other for as long as it asks; "Bench findings" has the figure).

## Under a dynamic clock

A host or a client whose program uses a `DynamicClock` must be among that
clock's users, or its `init()` does not compile. On a kernel clock of its own
nothing is written at a switch. On one that moves with the core:

- **the host** answers busy to `prepare()` while a tenure is in flight, and at
  the commit solves its three speeds again and writes the one in force, a PE
  cycle on an idle bus. A speed the new rate cannot make is refused per
  request from then on.
- **the client** answers `cannot` where its row has no TIMINGR value at the
  new rate, and busy while the bus is busy, while an event the program has not
  read stands or, with NOSTRETCH, while a byte waits in TXDR: the PE cycle
  would clear them. Its commit writes TIMINGR inside the cycle and puts back
  the NACK the program had asked for. A NOSTRETCH target keeps a byte in TXDR
  by duty, so it answers busy to every round until the program flushes it,
  makes the round and gives it again.

A host or a client that does not hold its instance - never brought up,
released, or a host on an instance configured as a target - answers ready and
is left alone, so one clock can list both roles. A controller that addresses
the client during the cycle is not acknowledged; nothing holds it off.

## How to use it

**A bus whose edges are known.** Each speed is a ceiling the wire stays under.
A board that has measured its wire - the period less the register's tSCLL +
tSCLH - states it and runs nearer the rate asked:

```cpp
if (!I2cHw::init(clock, brio::I2cClock::pclk, {},
                 brio::I2cBusTiming{.rise_ns = 300, .fall_ns = 300,
                                    .setup_ns = 100, .sync_ns = 430})) {
    // not even 100 kHz on these edges at this kernel clock: no bus
}
```

**The DMA engines.** An excerpt in the smallest use's setting, the engined
host in the place of `I2cHw` and an arbiter of its own in the place of
`Sensors`; the I2C vector stays bound as above. The channels and their vectors
are the STM32G0's:

```cpp
using Engined = brio::I2cHost<1, bus_pins, brio::DmaTxEngine<1, 1>,
                              brio::DmaRxEngine<1, 2>>;
using Memories = brio::I2cBus<Engined, P, 4, brio::BusPassThrough,
                              brio::ticks_from_ms<P>(20)>;
static_assert(Engined::has_dma);   // or `dma` is answered i2c_rejected at run time

// The channels interrupt for a transfer error alone.
extern "C" void DMA1_Channel1_IRQHandler() {
    if (Engined::dma_isr()) { brio::post<Memories>(brio::TransferDone{Engined::status()}); }
}
extern "C" void DMA1_Channel2_3_IRQHandler() {
    if (Engined::dma_isr()) { brio::post<Memories>(brio::TransferDone{Engined::status()}); }
}

// In a handler of MyAo: an EEPROM page of three bytes, static because it
// is lent until I2cDone.
static uint8_t page[3] = {0x00, 0x10, 0x5A};
brio::post<Memories>(Engined::Request{
    .addr = 0x50,
    .tx = brio::lend<brio::Lease::reply>(page), .tx_len = 3,
    .rx = {}, .rx_len = 0,
    .reply = brio::reply_to<MyAo, brio::I2cDone>(),
    .speed = brio::I2cSpeed::fast_400k,
    .engine = brio::I2cEngine::dma,
});
```

**A target.** An excerpt: `peer_pins` is an `I2cPins`, `store()` and `next()`
are the program's, the byte taken and the byte to give. `init()` arms nothing,
so the program arms what its handler serves:

```cpp
using Peer = brio::I2cClient<2, peer_pins>;
extern "C" void BRIO_STM32G0_I2C2_HANDLER() {
    switch (Peer::service()) {
        case brio::I2cClientEvent::byte_received: store(Peer::take()); break;
        case brio::I2cClientEvent::byte_wanted:   Peer::give(next()); break;
        case brio::I2cClientEvent::nacked:        // the byte loaded behind the last one
        case brio::I2cClientEvent::stop:          Peer::flush(); break;
        default: break;
    }
}

// In main(), after the clock task's init():
if (Peer::init(clock, {.own = 0x42}, brio::I2cSpeed::fast_400k)) {
    Peer::interrupt(brio::I2cInterrupt::addr | brio::I2cInterrupt::rx | brio::I2cInterrupt::tx |
                    brio::I2cInterrupt::nack | brio::I2cInterrupt::stop, true);
}
```

**The SMBus time-outs**, sized from the kernel clock in force, after `init()`:

```cpp
const uint32_t ker = I2cHw::kernel_hz();
const auto idle = brio::i2c_timeout_code_for(ker, 50u, true);      // tIDLE
const auto ext  = brio::i2c_timeout_code_for(ker, 8'000u, false);  // tLOW:EXT
if (idle && ext) {                      // nullopt: too long for this kernel clock
    // False on an instance without the SMBus half.
    (void)brio::I2c<1>::timeouts(*idle, true, true, *ext, true);
}
```

The host arms none of its own and sweeps their flag: a time-out does not end a
tenure here, the arbiter's timeout does.

## The suite

One suite judges the driver for every chip that carries the block,
`test/st/i2c_v2_suite.hpp`. It is written against the block's description, the
manual's and the registers', and it asks nothing of the core that runs it: a
time is judged in the block's own kernel clock, with its bound worked out
beside it, and what an operation costs the core is printed and fails nothing.
**Version 3 has passed it on an STM32H562RGT6**, I2C1 with I2C2 at 100 kHz over
the pads' own pull-ups: two faster speeds, the alert line and a second chip on
the wires were left out. Version 2 has run on the block's model only.

Its bus is two instances of one chip on two wires, the first the host and the
second the client. A letter is one group of verdicts, and on a board one
command key of the console:

| Letter | What it judges |
|---|---|
| `a` | every instance, no wire: the reset values, every writable bit at one and at zero, the clock gate and the reset; `configure()` refusing the SMBus half or the wake where the instance is without it |
| `b` | what each verb of the resource writes, `configure()` read back, every refusal the chapter asks for; on version 3 the three bits more |
| `c` | the clock on the wire: the period against each of TIMINGR's fields and the digital filter, each a difference of two periods on the same wires |
| `d` | the host's five shapes under each mechanism, byte for byte at the far end, the repeated START and the STOP counted there; what it refuses |
| `e` | every status: the address and each data byte refused, the arbitration lost, a bus error, and the request behind each |
| `f` | the resource past the byte counter: 255 and 256 bytes under RELOAD, both ways |
| `g` | 10-bit addresses and their repeated START, the second address under each mask, the general call |
| `h` | who holds SCL and for how long: the match ahead of its acknowledge, a full RXDR, an empty TXDR, TC |
| `i` | NOSTRETCH: the overrun, the underrun and its 0xFF, a byte loaded in time |
| `j` | `service()`'s events in their order, and a START or a STOP out of place inside a tenure |
| `k` | a wire somebody holds: what `start()` answers, a START that stands, over a free bus or holding both lines, `recover()`, `unstick()` and its codes |
| `l` | two controllers: the arbitration lost on an address and on a data byte, the winner's tenure whole |
| `m` | SMBus: the three time-outs, the host, default and alert addresses, where both instances have them |
| `n` | SMBus: the checksum of a frame against a software reference, checked at both ends |
| `o` | `commit()`, `prepare()`, a second `init()`, and what `release()` leaves |
| `p` | version 3: ADDRACLR and STOPFACLR |
| `q` | a DMA channel that fails on the bus, in a write and in a read: `i2c_dma_fault`, one match and one STOP at the far end, both lines let go, the next request exact |
| `r` | reads of 1, 2 and 8 bytes on the engines beside copies on channels ranked above them: every byte, one end a request; how many last bytes came late is printed |

A chip with one instance runs the same suite with its own GPIO as the third
party on the wires: the letters that need a far end that answers skip and say
so.

**On a PC** the wires, the DMA and the interrupts are simulated too, and the
model of the block (`brio/host/sim_i2c_v2.hpp`) drives and reads both lines
bit by bit. It is written from the manual, and its opening comment says what
it does as a chip was measured to and what it chose where the manual is
silent. The suite runs on it as version 2 on a
kernel clock that is the core's, as version 3 on a kernel clock of its own,
and with one instance, with engines and without, at up to four core speeds;
the model lists each rule of the manual the driver breaks on the way, and one
is a failure. The two versions run it once more on slow wires: 60 pF on SCL
and 130 pF on SDA, charged by the pads' own pull-ups, so that each line rises
in its own time. Beside the letters the program stages what no board can: a
DMA channel that fails at a beat of the test's choice, is held off at a
read's last byte for as long as the test likes or until `recover()` drops the
tenure, a vector as late as the wire
allows, a bus error out of nothing, a kernel clock that does not run, a
request in the middle of another controller's tenure. What this proves is the
driver against the description, not the silicon.

The suite's own strength was measured by breaking the driver on purpose: of
149 changes, each in a place a person gets wrong, seven are refused by the
checks the driver's header makes of itself, the suite and those cases tell
134, and the other eight change nothing a program meets: a STOP asked for
beside AUTOEND's own; an interrupt enabled for a byte, or for an end, the
block never reports; a STOP served one entry later; either of the two ways
RXDR is emptied after a channel's error, where the other is enough; a claim
that closes a window between two instructions, where the PC has no time to
pass; and the mark of an unanswered request kept through an `init()`, which
costs one restart more.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_i2c_v2)
build-cmake/host/test_st_i2c_v2
```

**On a board** the suite is the application `test_st_i2c_v2` of the family's
project. It wants two jumpers, SCL to SCL and SDA to SDA between two instances
(on the STM32F4, between the one instance and two pads the suite drives by
hand), and no resistor:
the pads' own pull-ups carry standard mode, and the letters say that they skip
the faster speeds. The application names the nets `scl` and `sda` of the board's
table of wires (`test/st/nets_<family>.hpp`), which has their pads, and states the
edges those pull-ups make, a rise of 3 us, which the timing is solved for:
resistors on the wires make them faster and every verdict stands. `brio flash`
writes it, and `brio run <board> z` runs every letter and counts the verdicts.

**What it leaves out**: the costs; a second chip at the far end, which the
families' `twi_peer` gives the preemptive suites; the arbiter, judged on its
own; the clock switch of a `DynamicClock`; the 20 mA drive's effect; a Stop.
Letter `r` does not promise a late read: whether another channel's copy delays
a read's last byte is the bus matrix's affair, and the PC stages the worst
case, a channel held off there for good. Letter `q` leaves out the write on
the STM32F4, where no address is known that the core reads and DMA1 does not.

## Bench findings

On an STM32H562RG, I2C1 the host and I2C2 the client (or the suite's own hand
on the wires), 100 kHz on the pads' pull-ups, the kernel clock the 32 MHz HSI,
the core at 250 MHz; cycles are the core's, 7.8 to a kernel clock. Each is a
point the manual leaves open or can be read two ways.

- **The match and its acknowledge.** ADDR rises and SCL is held 50 to 80
  cycles after the fall that ends the address's eighth bit, SDA still high.
  ADDRCF brings the acknowledge within some 40 cycles and SCL's release SCLDEL
  later. With NOSTRETCH ADDR rises at the same place and the acknowledge goes
  out by itself. The first byte of a 10-bit address is acknowledged with no
  ADDR and no stretch. A time-out on that stretch (TIMEOUTB) lets SCL go and
  the acknowledge goes out.
- **The first START after PE.** It waits SCLL + 1 prescaled clocks from PE, as
  after a STOP: 12609 cycles where 101 x 16 kernel clocks are 12625. After
  that, a START goes within 42 cycles of its store. So the first request after
  `init()`, a change of speed or `recover()` leaves up to half a bit later.
- **What a probe lasts.** Ten lows of SCLL and eleven highs of SCLH. BUSY rises
  as the START is launched and SDA falls SDADEL later, as it does after each
  fall of SCL, so SDADEL counts eleven times where it outlasts SCLL. The
  digital filter delays each of the 22 edges the block counts from: 2454 to
  2629 cycles for the 2578 of 22 x 15 kernel clocks.
- **The checksum.** PECR at TC holds the checksum itself, at the sender and at
  the receiver: its own byte is not taken in.
- **Two controllers.** Two STARTs stored 20 to 28 cycles apart, each block past
  the wait after its PE, met on the wire 8 times of 8: the lower address went
  to its end, the other block ended with ARLO alone. Asked for sooner, each
  START leaves at the end of its own block's wait, as far apart as the two
  enables were.
- **A START into a held SCL.** BUSY, and both lines held low by the block until
  PE is cleared; START stands through it.
- **A 10-bit header nobody acknowledges** leaves START clear (ES0298 2.12.1 is
  the STM32F446's).
- **`unstick()` seen from the client.** Fourteen clients abandoned in a zero of
  a byte: all were told a STOP, eight a refusal as well, and six a bus error.
- **The SMBus time-outs.** TIMEOUTA at 9 came after 159688 cycles for 160000,
  TIDLE at 0xFFF after 127760 for 128000.
- **The engines beside copies** of the highest class on the same controller, 30
  reads of 1, 2 and 8 bytes each: beside one copy and beside two, all exact and
  none late; beside three, all exact, 17 to 26 with the last byte taken by hand;
  beside four, 5 still waited after 3 ms, and beside six every read of 2 and 8
  bytes did, all of them exact once the copies ended. Six copies one class
  below changed nothing, nor did eight of the highest on the other controller.
  A program that gives a memory copy the class above the host's takes the bus
  away from it for as long as the copies last.

## Not covered yet

Driver gaps, each with its reason:

- **10-bit addressing, the general call and more than 255 bytes in a
  Request**: the shared Request has a 7-bit address and eight-bit lengths on
  every target, and `start()` refuses address 0x00
  ([design/i2c-bus.md](../design/i2c-bus.md)). The resource and the client
  have the first two, the resource the third.
- **The SMBus as a protocol**: the PEC, the addresses, the alert and the
  time-outs are the resource's verbs; a task with the protocol's vocabulary is
  born with its first device.
- **A client on the DMA**: `I2cClient` has no engine slots. A program moves a
  target's data on the DMA through the resource.
- **A target served from an active object.** A handler that posts "the
  controller reads" and leaves SCL held until a dispatch gives the byte: no
  util service serves a target that way.
- **A change of speed while another controller holds the bus.** `start()`
  reads the wire first, so BUSY refuses the request; but the PE cycle a new
  TIMINGR needs clears BUSY, and a tenure that opens between the two is not
  seen. On a bus with one controller it cannot happen.
- **The host and Stop**: the host takes no part in the power manager's vote,
  so a program must not enter Stop with a tenure in flight.
- **ADDRACLR's one address** is the program's duty: with a second address or
  the general call enabled nothing refuses it.

Implemented, not bench-verified:

- **This driver, on any board.** The suite on two jumpers would run it. Of
  what the model had to choose where the manual is silent, how long a START
  waits behind a STOP is not measured.
- **Version 2 in the points of "Bench findings"**: where the manuals say the
  same of both versions the model gives version 2 what version 3 was measured
  to do, the match ahead of its acknowledge, the wait after PE, the checksum
  and the DMA request among them.
- **The wake from Stop.** The bits, the conditions and the refusals are judged
  on the model; the wake itself needs a chip in Stop and a second one that
  addresses it, and no program of this repository stages it with this driver.
- **A transfer error ended on the wire** on a version-2 chip, and the PE cycle
  behind it: judged on the model alone. The suite's letter `q` stages it.
- **The client under a dynamic clock on the STM32G0 and the STM32G4**, and
  both roles' round over a wire in use: the verbs are judged on the model.
- **The SMBus alert on a pad**: no letter wires SMBA.
- **The filters against a glitch, and the 20 mA drive's edge**: each wants an
  instrument on the wires.
- **The errata**: the stall after the first byte was looked for on the
  STM32G0B1 and seen on the STM32F446, neither with this driver; the setup
  floor has not been reproduced.
