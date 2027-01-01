# I2C, version 1 of WCH's block

This document is for a programmer who needs a device on an I2C bus from a
CH32 - a sensor read, a register written, several devices sharing two wires
through the bus arbiter ([design/i2c-bus.md](../design/i2c-bus.md) is the
model) - or whose CH32 answers on such a bus as a target. It covers the block
the CH32V003, the CH32V006, the CH32V203, the CH32V303 and the CH32X035 carry:
one byte of buffer, no byte counter, and transfers that advance by sequences
of software, with SCL held low until each is done. What a family decides around
the block, and every figure measured on one of its chips, is on the family's
page: [CH32V00x](../ch32v00x/i2c.md), [CH32V203 and
CH32V303](../ch32vx03/i2c.md), [CH32X035](../ch32x035/i2c.md).

**No board has run this driver in this form: it has run on the block's model
alone** ("The suite" below). The measurements this page and the families' quote
were made on the same sequences with 16-bit accesses to the registers; the
driver reaches them as 32-bit words, the upper half reserved. No manual forbids
it.

A program includes its family's header and writes the family's names. A
TENURE is the bus held from one START to its STOP, and one request is one
tenure. The smallest use, one byte written and two read back, behind the
arbiter:

```cpp
#include "ch32vx03/i2c.hpp"              // or ch32v00x/i2c.hpp, ch32x035/i2c.hpp

using Bus = brio::I2cHost<1>;            // I2C1 on its first column of pads
using Arb = brio::I2cBus<Bus, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(20)>;

BRIO_CH32_VECTOR(i2c1_ev_handler) {      // the event vector
    if (Bus::isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}
BRIO_CH32_VECTOR(i2c1_er_handler) {      // the error vector
    if (Bus::error_isr()) { brio::post<Arb>(brio::TransferDone{Bus::status()}); }
}

// In main(), after the clock task's init() and before the kernel runs:
if (!Bus::init(clock)) { /* no timing at this clock, or no such pads */ }

// In a handler of Probe, an active object. out and in are lent until the reply.
brio::post<Arb>(Bus::Request{
    .addr = 0x2C,
    .tx = brio::lend<brio::Lease::reply>(out), .tx_len = 1,
    .rx = brio::lend<brio::Lease::reply>(in),  .rx_len = 2,
    .reply = brio::reply_to<Probe, brio::I2cDone>(),
    .speed = brio::I2cSpeed::fast_400k,
});

// In Probe's dispatch, on the reply: in holds the two bytes only on i2c_ok.
//     [](const brio::I2cDone& d) { if (d.status == brio::i2c_ok) { ... } }
```

An excerpt: it assumes the program's platform `P`, its clock object `clock`,
`Arb` in the kernel's list of active objects, and two static buffers. `4` is how
many requests may wait behind the one in flight, `BusPassThrough` hands every
outcome to the requester and retries nothing, and the last argument is the
per-bus timeout in kernel ticks.

What decides correctness even there:

- **Pull-ups.** The block drives its pads open drain and never high, so the
  resistors on the two wires own the idle level. They are the board's.
- **`init()` after the clock task's.** FREQ and the divider are computed from the
  rate the clock type claims, never read back from the hardware: a chip still at
  its reset rate runs the bus slower than asked, and nothing refuses it.
- **`init()`'s answer read.** It is false, the block's clock gate closed again,
  where not even 100 kHz is legal at the clock (the window of FREQ, below), for a
  rise time the register cannot hold, for a column of pads the instance has not,
  or one the debug port or the USB holds now, and on a chip whose lot has no I2C.
  A `start()` after a refused `init()` is not a use the driver guards.
- **Both vectors bound**, and both channels' on a host with engines. An unbound one
  runs the start-up code's spin loop at its first interrupt; `brio check` looks for a
  host's in every image, and for a client's it does not.
- **The buffers.** They are lent from the post to the reply
  ([design/kernel.md](../design/kernel.md), the loans): the vectors read and
  write them in place, and nothing checks it.
- **The ticker running.** The bounded waits count on the core's counter (the
  STK), which the kernel's ticker starts. Before it, they are counts of polls,
  longer than named, and `unstick()` answers `i2c_unstick_untimed` with the pads
  untouched.
- **The timeout.** It ends a tenure a wedged device holds in its middle: this
  block raises no error for one. It must be longer than the longest legal tenure:
  a write-then-read of 255 + 255 bytes is 46 ms of wire at 100 kHz, more with a
  device that stretches.
- **An address of 0x08 to 0x77.** `start()` answers any other `i2c_rejected`,
  nothing on the wire. It is more than tidiness here: a first byte of the form
  1111 0xx0 goes out as a 10-bit header, and the address phase then ends on ADD10
  and not on ADDR.
- **`start()` waits in its caller**, which behind the arbiter is the arbiter's
  handler: up to 5 ms for the last tenure's STOP to leave the wire, then up to
  100 us for a bus that reads busy ("How a tenure starts").
- **A device whose read has an effect, under `dma`.** A read of three bytes or
  more can clock one byte more off the target, the reply exact and `i2c_ok`, when
  a DMA channel of higher priority holds this one off from the last byte but one
  to past the last one's acknowledge (measured on the CH32V203). A device that
  pops a FIFO has lost a byte. Name `interrupt` for that read, or keep memory
  copies at their default priority, below the host's channels.

## Documents of record

Four reference manuals describe the block, in the same words but where this page
says so. A section cited by number alone is the first one's:

| Manual | Chapter | Its registers | Parts |
|---|---|---|---|
| CH32FV2x_V3xRM V2.3 | 19 | 19.12 | CH32V203, CH32V303 |
| CH32V00XRM V1.5 | 15 | 15.10 | CH32V006 |
| CH32V003RM V1.9 | 13 | 13.11 | CH32V003 |
| CH32X035RM V1.8 | 15 | 15.9 | CH32X035 |

Code: the driver [brio/wch/i2c_v1.hpp](../../brio/wch/i2c_v1.hpp), the registers'
description [brio/wch/regs/i2c_v1.hpp](../../brio/wch/regs/i2c_v1.hpp), held
against WCH's headers, the names a program uses
[brio/wch/i2c_names.hpp](../../brio/wch/i2c_names.hpp), and a table for each
family, its `i2c.hpp`. The register map is the one the STM32F1 has; what the
silicon does behind a DMA channel and behind a repeated START is not what was
measured on an STM32F4, so the STM32's driver does not serve here, and nothing
here was tried on an STM32.

## What the silicon does

**A transfer is a set of software sequences**, and SCL is low meanwhile (19.3,
19.4). There is no clear register: the access that consumes a flag is the one
that moves the transfer on.

| event | the flag | what clears it, and goes on |
|---|---|---|
| EVT5 | SB: the START is out | STAR1 read, the address written into DATAR |
| EVT9 | ADD10: a 10-bit header is out | STAR1 read, the address's low byte into DATAR |
| EVT6, EVT1 | ADDR: the address acknowledged, or this target's matched | STAR1 read, then STAR2 |
| EVT8, EVT3 | TXE: DATAR is empty | DATAR written |
| EVT8_2 | TXE and BTF: the last byte is out | a STOP or a repeated START |
| EVT7, EVT2 | RXNE: a byte is in DATAR | DATAR read |
| EVT4 | STOPF: a STOP seen by a target | STAR1 read, then CTLR1 written |

**A read has a procedure per length**, because the acknowledge of a byte is
decided before the byte is read. One byte: ACK cleared before ADDR is, the STOP
set right after. Two: POS set with ACK before the address goes out, ACK cleared
after ADDR, and the pair read behind one BTF. Three or more: RXNE until three
remain, then BTF twice; the first clears ACK and reads the byte before the last
two, the second sets the STOP and reads those. The wire waits at each BTF, so no
handler is ever too late.

**Two registers make the rate, three on the larger chips.** CTLR2.FREQ states the
bus clock in whole megahertz, a target's too, for the block's own set-up and hold
times. CKCFGR.CCR is the period: 2 x CCR bus periods in standard mode, 3 x CCR
in fast mode, or 25 x CCR at a duty of 16 to 9. RTR is the longest rise of SCL in
bus periods plus one, six bits, on the CH32V203 and the CH32V303 alone: the others
have no such register, although 15.3 of the CH32V006's manual names one. The solver
rounds CCR up: **a requested rate is a ceiling**. FREQ has a window, and the clock
has to be inside it:

| Parts | FREQ | What follows |
|---|---|---|
| CH32V003, CH32V006 (13.11.2, 15.10.2) | 8 to 48 MHz | no I2C below 8 MHz of HCLK |
| CH32X035 (15.9.2) | 4 to 60 MHz | none below 4 MHz of HCLK |
| CH32V203, CH32V303 (19.12.2) | 4 to 60 MHz | none where PB1 is above 60 MHz |

**The STOP has no event for a controller.** STOPF is the target's. A tenure is
complete here when its STOP is requested, about a bit before the condition is on
the wire.

**BUSY is the wire** (19.12.7): up on a low line, down on a STOP. A tenure whose
STOP the block did not see leaves it up over an idle bus, 19.12.1's own case for
SWRST.

**What was measured, and decides the driver's order.** The families' pages have
the measurements; each holds for the parts named and for no other:

| What the silicon does | Measured on |
|---|---|
| The last byte written before a repeated START is lost, in silence, when that START is asked for after BTF and one core serves the host's vectors and polls the target | CH32V303VCT6 and CH32V203C8T6, each with its own two controllers on one bus. Not with the target on its own vector, nor with a CH32V203C8T6 on another board |
| A START asked for cannot be taken back behind a refused byte: clearing it and setting STOP races the START | lost on the CH32V203C8T6 with the core at 8 MHz, won at 48 and 96; lost on the CH32V006 at 400 kHz, won at 100 |
| BTF stays down behind a repeated START asked for | polled on the CH32V203C8T6 and the CH32V303VCT6; on the CH32V006, no interrupt of it seen |
| BTF, once up, stays up under the bytes a DMA channel stores behind it: the channel reads no STAR1 | CH32V00x, CH32V203, CH32V303, CH32X035 |
| A START set into a busy bus goes out at a moment the block chooses, loses, or stays pending | a different answer on each family, on its page |
| The STOP alone does not clear ADD10; a store into DATAR behind it does | CH32V303VCT6, a CH32V203C8T6 answering 0x7A |
| A DMA request raised under DMAEN stays raised after DMAEN and PE are down, and the block's reset drops it | CH32V203 |
| CKCFGR and FREQ take a write with PE up, whatever 19.3's order says | CH32V00x, CH32X035, CH32V203, CH32V303; RTR too on the last two |
| TXE reads down in an idle client, with a byte waiting in DATAR or without | CH32V203, CH32V303 |

## What the block offers, and what the host takes

| offer (section) | taken? | why |
|---|---|---|
| two bytes at ADDR, one in DATAR and one in the shifter (figure 19-4, EVT8_1) | yes | a write of one or two bytes, or a register's index, costs no interrupt for a byte |
| a repeated START asked for while the last byte shifts (19.12.1) | yes | after BTF that byte can be lost (above) |
| START cleared by the program (19.12.1) | no | it races the block (above) |
| the STOP asked for at the last written byte's TXE | no | the write's end waits for BTF, so that the last byte's refusal is this request's and not the next one's |
| ITBUFEN, the buffer's interrupt (19.12.2) | while the interrupts have bytes to move | TXE and RXNE would otherwise enter the vector at every byte |
| DMAEN and LAST, POS for a read of two (19.9, 19.12.1) | where the request names `dma` | every phase with a length rides its channel |
| a read's NACK and STOP on the second-to-last RXNE | no | it has a deadline, the last byte's acknowledge, that no program's handler guarantees |
| SWRST (19.12.1) | in `recover()`, and in `start()` for a BUSY over an idle wire | the section's own case for it |
| the packet error check, SMBus, ARP, the alert (19.7, 19.10) | the resource only | no request has their shape |
| ten-bit addresses (19.3) | the resource and the client | the shared Request has seven bits |
| the general call, the second address (19.12.3, 19.12.4) | the client | the same |

## Types and verbs

**The resource**, `I2c<n>`: every register field as a verb, and it decides
nothing. `bus_clock()`, `reset()`, `bus_hz(clock)`, `remap()`; `solve()`,
`timing()`, which clears PE and leaves it down; `addresses()`, which answers false
and writes nothing for a set the registers cannot hold; `enable()`, `disable()`,
`enabled()`, `pe_cycle()`, `software_reset()`; `start()`, `starting()`, `stop()`,
`stopping()`, `ack()`, `pos()`, `general_call()`, `no_stretch()`, `pec()`,
`pec_next()`, `pec_value()`; `dma()`, `interrupts()`, `event_interrupt()`,
`buffer_interrupt()`, `error_interrupt()` and `control2()`, the whole of CTLR2 in
one store; `data()`, `status1()`, `status2()`, `flag()`, `busy()`, `host()`,
`transmitting()`, `second_address_matched()`, `general_call_matched()`; the
clearing sequences `clear_addr()`, which returns STAR2, `clear_stopf()` and
`clear_errors()`; `holds_target()`, `data_address()`. Where the part has them:
`smbus()`, `alert()`, `smbus_host_matched()`, `smbus_default_matched()` (CH32V203,
CH32V303), `arp()` (those and the CH32X035), `present()` (CH32X035). None waits;
`pe_cycle()` alone masks interrupts.

**The host**, `I2cHost<n, pins, TxEngine, RxEngine>`, and on the CH32X035 one
parameter more, where the event vector's body lives (`InFlash`, `InRam`):

- `Request`: `addr`, `tx`, `tx_len`, `rx`, `rx_len`, `reply`, `speed`
  (`standard_100k` unless it names `fast_400k`) and `engine` (`interrupt` unless it
  names `dma`). It is a write, a read, a write then a read behind a repeated
  START, or, with both lengths zero, the empty probe: the acknowledge on the
  address is the answer.
- `init(clock, duty)`, and where there is a rise-time register `init(clock, duty,
  rise_ns)`: main context, after the clock task. It solves both speeds.
- `start(r)`, the arbiter's call: false when the wire moves, true when the
  request is already over and `status()` holds the answer.
- `isr()`, `error_isr()`, `dma_isr()`: the bodies of the event vector, the error
  vector and both channels' vectors. Each answers true on the tenure's end.
- `recover()`: the channels stopped, SWRST, the configuration again. The arbiter
  calls it behind its timeout. It frees the block, not the wire.
- `unstick()`: frees the wire. Both pads become the program's, SCL is pulsed up to
  nine times until SDA reads high, and a STOP is made by hand. It answers the
  pulses it took, 0 when nothing was held, or `i2c_unstick_clock_held`,
  `i2c_unstick_short`, `i2c_unstick_untimed` ([util/i2c_bus.hpp](../../brio/util/i2c_bus.hpp)).
  Main context, no tenure in flight, some 100 us of busy waiting at most.
- `release()`: waits up to 5 ms for the last STOP to leave, then gives back the
  channels, the two lines, the block by its reset, and the pads. A program that
  turns the instance from a host into a client, or initializes its host again,
  calls it first: a block reset with its STOP still to leave lets both lines rise
  together, which is no STOP (measured on the CH32V203C8T6 and the CH32V006K8U6).
- `speed_ok()`, `timing_of()`, `scl_hz()`, `reference_hz()` (the bus clock the
  timings were solved for), `lines_high()`, `unwedges()` (how many BUSY over an
  idle wire `start()` has reset), `busy()`, `status()`, `has_dma`.

**The client**, `I2cClient<n, pins>`: `init(clock, addresses, options)`, the
options being `no_stretch` and `interrupts`, false for a client the loop polls;
`addressed()`, `answer_address()` (true when the host reads),
`second_address_matched()`, `general_call_matched()`; `data_ready()`, `take()`;
`data_wanted()`, `give()`; `acknowledge()`; `stop_seen()`, `host_nacked()`,
`overrun()` and their clears; `flags()`; `flush()`; `service()` and
`error_service()`, one `I2cClientEvent` a call; `host_reads()`; `release()`. What
the bytes mean is the application's.

**The arithmetic** is `constexpr`: `i2c_timing_for()` solves a speed over the
family's window, `i2c_scl_hz()` prices it. `i2c_pins_valid()` and the family's
`i2c_pins_for()` or `i2c1_pins_for(code)` name a column of pads. **The two pads
of an instance are one column of the AFIO**: a pair that is not, or a pad the
package does not bring out, does not compile.

## How a tenure starts

`start()` sets no START into a bus that is not free, and answers at once:

| what it finds | what `start()` does |
|---|---|
| the last tenure's STOP still asked for after 5 ms: a target holds SCL behind its last acknowledge | `i2c_timeout`, that STOP left to go out when the target lets go |
| BUSY falls within 100 us and both lines are high: this host's own STOP landing | the START goes |
| BUSY stands for 100 us, a line moves: another controller's tenure | `i2c_bus_busy` |
| BUSY stands, the lines still, one low: a target holding SDA, a held clock | `i2c_line_held` |
| BUSY stands, and no look in those 100 us found a line low | the block's software reset in place, counted in `unwedges()`, and the START goes |
| BUSY down, a line low | `i2c_line_held` |

After a refusal nothing has gone on the wire and nothing needs recovering. On
`i2c_bus_busy` the request may be posted again, and on `i2c_line_held` freeing the
wire is the program's (`unstick()`, or the client's power). On a free bus the
check is a load of CTLR1, of STAR1, of STAR2 and of the pads.

**Why those two bounds.** 5 ms is for a client that digests a write with the clock
held: a fifth of SMBus's 25 ms limit on a low clock, and under a 20 ms per-bus
timeout with room for the tenure behind it. 100 us is for this host's own STOP, a
bit at 100 kHz, and is twice SMBus's 50 us ceiling on the clock's high phase, so a
tenure another controller clocks shows a low line inside it. A foreign clock under
5 kHz is taken for an idle wire.

What another controller, or a DMA channel served late, left standing in STAR1 is
cleared there too: a level would enter the event vector before the START.

On a bus with a second controller its START can still land between that look and
this host's own. The START then waits in the block, and only the arbiter's timeout
ends it: name such a host `OnSharedWire<Host>`, whose arbiter must have one
([design/i2c-bus.md](../design/i2c-bus.md)). While it waits the tenure has not begun:
an error the other controller's bytes raise is cleared and ends nothing.

## How a tenure runs

**The event vector is the tenure's**: `start()` raises its enable and the end
takes it down. Its flags are levels, and the BTF a STOP was asked at stands until
that STOP is out.

**The first two bytes of a write go in at ADDR**, one through DATAR into the empty
shifter and one behind it: a write of one or two bytes, or a register's index
before a read, costs no interrupt for a byte.

**The repeated START is asked for while the last written byte shifts**, on the TXE
that says it went into the shifter, and the block sends it when the byte ends. The
manual's order waits for BTF (figure 19-4); the first row of the measurements above
is why this driver does not. Behind a TXE served more than a byte late it is the
manual's order all the same.

**A refused last byte is closed from that repeated START.** Its NACK finds the
START still asked for, and nothing is written there. The START goes out and is
answered with the address, the write bit and a STOP: a void write, one address
byte more on the wire, only when a device refuses a byte. Then the tenure reports
`i2c_nack_data`. An arbitration lost in that place, its START still standing, ends
the same way with `i2c_arb_lost`; that case has run on the model alone.

**How a tenure ends**, the host idle again and the lines let go:

| `status()` | What happened | What the program does |
|---|---|---|
| `i2c_ok` | every byte moved | reads its buffer |
| `i2c_nack_addr`, `i2c_nack_data` | nobody at the address; a byte refused. The host has sent the STOP | asks again, or gives up |
| `i2c_arb_lost` | another controller won, or a line was held under the address | posts again |
| `i2c_bus_error` | a START or a STOP inside a byte (19.5.1), or an address phase that ended in no ADDR | posts again; behind a read, frees the wire if it is held (below) |
| `i2c_rejected` | the speed, the address, `dma` with no engines; or the arbiter's queue was full | changes the request |
| `i2c_bus_busy`, `i2c_line_held` | the wire was not free (above) | posts again; frees the wire |
| `i2c_timeout` | no end came inside the arbiter's timeout, which has called `recover()`; or a STOP never left (above) | posts again, and if it fails the same way calls `unstick()` |
| `i2c_dma_fault` | a DMA transfer error, or a target that held SCL while a late channel's write was being ended | posts again; behind a read on the CH32V203 and the CH32V303, `recover()` first (below) |

**A tenure ends with ACK down.** OADDR1 has no enable and zero is an address: with ACK
up between tenures the block would answer another controller's general call and hold
SCL at its ADDR. So a read's end on its DMA channel takes ACK down in the store that
asks for the STOP, and a refusal, an error or a lost arbitration takes it down too.

**A read that ends early refuses a byte before its STOP.** Behind an acknowledged
byte the target drives the first bit of the next one, and where that is a zero no
STOP can be made over it.

- **A channel that fails**: its vector takes ACK down, empties DATAR, waits up to 15 us,
  a bit and a half at 100 kHz, for a byte whose acknowledge had begun already, and asks
  for the STOP behind it. The wire comes free by itself, wherever in a byte the vector
  finds the read. One case is left to the program: a target that stretches the clock
  inside that one acknowledge, past the 15 us. What the program then does is what it
  does after a bus error.
- **A bus error**: the vector takes ACK down and asks for the STOP at once. An error
  that falls beside an acknowledge already on the wire leaves the target sending, and a
  zero there holds SDA. The next request is then answered `i2c_timeout`, its START never
  sent, and the program owes `recover()` and `unstick()`.

Both ways have run on the model alone.

After a channel's error in a read the CH32V203 and the CH32V303 have one thing more. A
byte that came before the channel's vector ran has raised a DMA request, which outlives
DMAEN there and keeps the next read on that channel from starting; `recover()` lets it go, by
the block's software reset (both measured, [../ch32vx03/dma.md](../ch32vx03/dma.md), "A
released requester"). Call it once the STOP has left, `Resource::stopping()` false.

## The two mechanisms

The program names who moves the data of every request, and the host never chooses
by itself. Under `interrupt` one entry of the event vector moves one byte. Under
`dma` every phase with a length, one byte included, rides its channel. Interrupts
per tenure, the event vector's and, behind the plus sign, the channels':

| tenure | `interrupt` | `dma` |
|---|---|---|
| probe | 2 | 2 |
| write of 1 or 2 | 3 | 3 + 1 |
| write of N, from 2 | N + 1 | 3 + 1 |
| read of 1 or 2 | 3 | 2 + 1 |
| read of N, from 2 | N + 1 | 2 + 1 |
| write of 1, read of 1 | 5 | 5 + 2 |
| write of 3, read of 5 | 10 | 5 + 2 |

What an entry costs the core, and from which length `dma` costs it less, is on each
family's page; so is the price of the sleep. Under `interrupt` the core can sleep between
two bytes. Under `dma` it stays awake while a channel works on the CH32V003, the
CH32X035, the CH32V203 and the CH32V303, where a sleeping core stops the DMA; on the
CH32V006 the DMA works through Sleep, and the core can sleep there too.

- **The channel is the request.** An engine named on any other channel than the
  instance's does not compile, and a channel has one owner
  ([../design/dma.md](../design/dma.md)).
- **A late channel stretches the bus and loses nothing**: BTF is up and SCL low
  until it is served. So both channels arm below one that would lose data.
- **The end of a write** is the event vector's: the channel's completion takes the
  requests off and waits for BTF, or for the TXE behind which the repeated START is
  asked for. A completion that finds BTF already up cannot believe it (the fourth
  row of the measurements), and ends the write in its own entry, watching TXE and
  then the condition itself: about two bytes, in the vector.
- **The end of a read** is the receive channel's completion. LAST has the block
  refuse the byte after the one the channel moved next to last; a read of two takes
  POS and a read of one its ACK down before the address, both set before a byte
  moves.
- **A block the channel refuses**, a run across a 64 KB boundary on the CH32V303's
  DMA1, goes on by the event vector, and the request completes.
- **A channel that never serves** is answered by the arbiter's timeout alone: no
  flag tells it from one that is held off.

## Under a dynamic clock

A host or a client whose program uses a `DynamicClock` must be among that clock's
users, or its `init()` does not compile.

- **The host** answers busy to `prepare()` while a tenure is in flight or its STOP
  is still to leave. At the commit it solves both speeds again and writes the one
  in force, a PE cycle on an idle bus. A speed the new rate cannot make is refused
  per request from then on; on the CH32V203 and the CH32V303 a rate at which
  neither is legal does not compile. When a crystal fails, `fail_over()` ends a
  tenure in flight, and `clock_lost()` tells the program once to post
  `clock_lost_status` to its arbiter.
- **The client** follows with FREQ alone, the one field a target's timing depends
  on, written with the block up: no flag, address or setting moves. It answers ready
  always.

A host or a client that does not hold its instance - never brought up, released, or
the instance the other's now - is left alone, so one clock can list both roles.
Which one holds it is read from the block: a target is one with an own address, a
second one or the general call, so a client whose only address is 0x00 reads as
none.

## How to use it

**The DMA engines.** The two I2C vectors are bound as above, over `Engined`. Channels 6
and 7 are I2C1's on every one of these parts. The CH32V203 and the CH32V303 name the
controller first, `DmaTxEngine<1, 6>`, and the pads `i2c_default_pins<1>`:

```cpp
using Engined = brio::I2cHost<1, brio::i2c1_default_pins,
                              brio::DmaTxEngine<6>, brio::DmaRxEngine<7>>;
using Memories = brio::I2cBus<Engined, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(20)>;
static_assert(Engined::has_dma);         // or `dma` is answered i2c_rejected

BRIO_CH32_VECTOR(dma1_channel6_handler) {
    if (Engined::dma_isr()) { brio::post<Memories>(brio::TransferDone{Engined::status()}); }
}
BRIO_CH32_VECTOR(dma1_channel7_handler) {
    if (Engined::dma_isr()) { brio::post<Memories>(brio::TransferDone{Engined::status()}); }
}
```

The request then says `.engine = brio::I2cEngine::dma`.

**A target**, in its vectors. `store()` and `next()` are the program's:

```cpp
using Peer = brio::I2cClient<1>;
BRIO_CH32_VECTOR(i2c1_ev_handler) {
    switch (Peer::service()) {
        case brio::I2cClientEvent::byte_received: store(Peer::take()); break;
        case brio::I2cClientEvent::byte_wanted:   Peer::give(next()); break;
        default: break;
    }
}
BRIO_CH32_VECTOR(i2c1_er_handler) {
    if (Peer::error_service() == brio::I2cClientEvent::nacked) {
        (void)Peer::flush();             // the read is over: drop the byte nobody took
    }
}

// In main():
if (!Peer::init(clock, {.own = 0x42})) { /* the clock, the address or the pads */ }
```

- **A transmitter is asked for one byte more than the host takes**, because DATAR
  empties into the shifter before the acknowledge. What stays in DATAR goes out
  first in the next read unless `flush()` drops it, at the host's closing NACK.
- **The two vectors stay at one priority**: a `byte_wanted` served behind the flush
  would leave a byte again.
- `service()` tells a program that comes late the last byte, then the STOP, then the
  next match, the order of the wire. A read's refusal is the error vector's, and one
  found beside the next match is told after it. The `flush()` it asks for is a PE cycle
  and cuts the tenure already matched: its host sees a written byte refused, or ones for
  the bytes it reads, and has to ask again.
- With `no_stretch` a byte not in DATAR in time, or one not taken, is an overrun
  (19.5.4), told as `error`.
- A START and a STOP with no clock between them raise a `stop` of their own
  (measured on the CH32V203C8T6 and the CH32V303VCT6).

**Two roles on one instance**: `release()` of the one, then `init()` of the other.

## The suite

One suite judges the driver for every chip that carries the block,
`test/wch/i2c_v1_suite.hpp`. It is written against the manuals and the registers'
description, and it asks nothing of the core that runs it: the block holds SCL until
software has served it, so bytes, flags and their order are the same on any core.
What an operation costs is printed and fails nothing. **No board has run it: it has
run on the block's model alone.**

Most of these parts have one I2C, so the suite asks for one instance and two wires,
SCL and SDA each to a free pad of the same chip. On those pads the program itself
is the far end: it clocks a frame, answers one, holds a line or breaks a byte. Where
the two free pads are a second instance's, three letters more have the block at both
ends at 100 and 400 kHz.

| Letter | What it judges |
|---|---|
| `a` | the reset values, every writable bit, the clock gate and the reset; no wire |
| `b` | what each verb of the resource writes, and what each refuses |
| `c` | the clock on the wire: CKCFGR in its three shapes, timed |
| `d`, `m` | the host's shapes, byte for byte at the far end: by the event vector, by the engines |
| `e`, `v` | every status of a refusal: the address, each data byte, the last one before a repeated START, and the request behind each; the same two ways |
| `f`, `w` | arbitration lost at each place, the same two ways; in `f`, a START and a STOP inside a byte |
| `g` | the seven-bit address against the others, the second address, the general call, ten bits |
| `h` | who holds SCL, and when, at both ends |
| `i` | no stretching: the overrun, the underrun, a byte in time |
| `j` | the client's events in their order, from its vectors and polled |
| `k` | a wire somebody holds: what `start()` answers, `recover()`, `unstick()`, its codes and its pulses, one to nine |
| `l` | a STOP the wire holds back: `start()`'s bound, `prepare()`, `fail_over()` |
| `n` | SMBus: the time-out and the default addresses, on the CH32V203 and the CH32V303 |
| `o` | the checksum, sent and checked |
| `p` | `init()`, the clock's verbs, `release()` of a host |
| `q` | a client's lives, and what the two roles leave each other on one instance |
| `r` | a DMA channel that fails on the bus, in a write and in a read: `i2c_dma_fault`, a STOP, both lines let go, the next request exact; and one that refuses a run |
| `s` | two instances: every shape at 100 and 400 kHz, on both mechanisms |
| `t` | two instances: a request into another's tenure, two STARTs at once, a target left inside a byte |
| `u` | two instances: a repeated START asked for after the last byte's end, printed |

**On a PC** the wires, the DMA and the interrupts are simulated too, and the model
of the block (`brio/host/sim_wch_i2c_v1.hpp`, over the one of
`brio/host/sim_i2c_v1.hpp`) drives and reads both lines bit by bit. It follows the
manual, and the measurements above where the silicon does otherwise; its opening
comment says what it chose where both are silent, and the suite passes with each of
those choices either way. It lists each rule of the manual the driver breaks, and
one is a failure. The suite runs on it as three parts, at several core speeds, on
slow wires and without engines. Beside the letters the program stages what no board
can: a channel that fails at a beat of the test's choice, its vector served at any
quarter of a bit behind it, one that is held off or never serves, a bus error at each
bit of a read, a vector as late as the test likes, a START that does not come out, a
crystal that fails, `release()` and `recover()` at every instant of a tenure.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_wch_i2c_v1)
(cd test && ctest --preset host -R test_wch_i2c_v1)
```

The suite's own strength was measured by breaking the driver on purpose: of 161
changes, made one at a time, the suite and the program around it refuse all but four.
Three of the four change nothing a program or a wire can tell: ACK left set in the
store that takes PE down, where the block holds it at 0; LAST asked for in a read of
two whose NACK POS and ACK have placed already; and DMAEN left up while the end of a
late write is waited for, which a model whose requests are levels does not show. The
fourth is the mask of `fail_over()`, which covers two accesses of memory: the model's
time moves with the accesses of a register alone.

**On a board** the suite is the application `test_wch_i2c_v1` of the three families'
projects. Their sources name the pads and the resistors. `brio flash` writes it, and
`brio run <board> z` runs every letter and counts the verdicts.

**What it leaves out**: the costs, which each family's page has; a second chip at
the far end; the arbiter, judged on its own; the clock switch of a real
`DynamicClock`, whose verbs letter `p` calls with the clock standing still. On a part
with one instance no byte travels at 100 or 400 kHz, and a tenure of another
controller is not staged: the far end is a program, which follows the slowest clock
the block has.

## Not covered yet

Driver gaps, each with its reason:

- **The byte more that a read of three or more can clock** under `dma` ("What
  decides correctness even there"). POS has no equal past two bytes, and the
  chapter's own procedure for the last three behind a shorter block would cost every
  such read two interrupts more.
- **10-bit addresses on the host's side**: the shared Request has seven bits on every
  target. The resource has the mode and the client matches such an address.
- **The general call as a request**: `start()` refuses address 0x00
  ([design/i2c-bus.md](../design/i2c-bus.md)).
- **PEC as a shape of tenure, and the SMBus above its bits**: the resource has the
  bits. Born with the first device that wants them.
- **A client on the DMA**, and a target served from an active object, its vector
  posting "the host reads" and leaving SCL held: no service does either.
- **A wake on an address match**: no register of these parts asks for one.
- **`release()` with a STOP held back past its bound** resets the block all the same,
  and that STOP never goes out. Nothing reports it.
- **The last byte of a read when its RXNE never comes**: the wait inside the vector is
  100 000 polls, then `i2c_bus_error` and that byte of the buffer as it was. Behind a
  BTF the byte is already in the shifter, so a correct program does not reach it.

Implemented, not run on silicon in this form: **all of it**. The suite on two wires
would run it, on one part of the small form (a CH32V006 or a CH32X035) and on one of
the whole form with two instances (a CH32V203C8). What the manuals leave open and a
board would settle first: whether a STOP clears the BTF behind a reception, how many
clocks a read of two runs on past a channel that is late, and whether a START asked for
outlives a lost arbitration. The letters print these answers and pass on either.
