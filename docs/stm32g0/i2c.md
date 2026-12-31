# I2C (STM32G0)

This document is for a programmer who needs a device on an I2C bus: a
sensor read, a register written, several devices sharing two wires
through the bus arbiter ([design/i2c-bus.md](../design/i2c-bus.md) is
the model), or this chip answering as a target. `brio/stm32g0/i2c.hpp`
is RM0444 chapter 32 as three types: `I2c<n>`, the resource, one function per
register fact; `I2cHost<n, pins, TxEngine, RxEngine>`, the host task, which
`util/i2c_bus.hpp` drives (a task, in brio, is a driver layer with state of its
own, served from its peripheral's interrupts; `TxEngine` and `RxEngine` name the
DMA channels bound to the host, its engines); and `I2cClient<n, pins>`, the target
role (the manual's controller and target are this page's host and client too).
`I2cHost`'s Request has the fields of `avrxt/twi.hpp`'s and
`samc21/i2c.hpp`'s, so `util/i2c_bus.hpp` and `util/bus_master.hpp` drive
this host as they are written, and one more, `engine`, which names the
mechanism that moves the data (`util/i2c_bus.hpp`): the interrupt, what a
request naming nothing gets, or the DMA channels bound to the host.

The smallest use, a bus of sensors behind the arbiter:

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

An excerpt: it assumes the program's platform `P`, its clock object
`clock` and an active object `MyAo` that handles `I2cDone`, whose `status`
field is `i2c_ok` or the code that says what the wire did. `4` is the arbiter's
queue of requests and `BusPassThrough` the failure policy that hands every status
to the requester and retries nothing. One request is one tenure: one START to its
STOP, the bus held for one request. `init()`
answers whether there is a bus at all, and the empty branch is where a
program decides what it does without one; `start()` is the arbiter's to
call and to answer, so the active object reads the outcome in its
`I2cDone`, a request the host refuses included (`i2c_rejected`).

What decides correctness even there:

- **Pull-ups and pads.** Pull-up resistors on both wires are the board's and not
  the chip's; the two pads are named with the alternate-function numbers the
  datasheet gives for that instance, which nothing in the code can check.
- **`init()` after the clock task's, with a kernel clock chosen.** HSI16 keeps the
  bus rate whatever the core does, and at 16 MHz it refuses Fm+ (below).
- **The vector.** The instance's vector is bound to `isr()`, with the completion
  posted to the bus active object as above.
- **The buffers.** A request's buffers are lent until the reply event arrives
  ([design/kernel.md](../design/kernel.md), the loans).
- **The timeout.** The per-bus timeout given to the arbiter is what ends a tenure
  a wedged device holds in its middle, which raises no error on this silicon. A
  line already held when a request starts is answered by `start()` itself,
  `i2c_bus_busy` or `i2c_line_held`, with nothing on the wire (the paragraph before
  "Documents of record").
  It must sit above the longest legal tenure: the 20 ms here fits requests of some
  200 bytes at 100 kHz, nine periods a byte, and a longer one or a device that
  stretches wants more ([design/i2c-bus.md](../design/i2c-bus.md)).
- **After a failure.** Every failed tenure leaves the host idle, and the arbiter starts
  the next queued request; a retry is the requester's, by posting again. `i2c_timeout`
  says no completion came inside the timeout: the arbiter has already called `recover()`,
  a PE cycle that releases both lines and keeps the configuration. That does not free a device
  holding the wire: if the next request fails the same way, `unstick()` (nine clock pulses
  and a STOP by hand) is the program's step, from main context, with SysTick running (its
  half bit is a wait on that counter: without it the answer is `i2c_unstick_untimed` and
  nothing is done) and with no tenure in
  flight, which is the program's to know, no verb saying whether the arbiter's queue is
  empty. `i2c_dma_fault`, under `dma` alone, says a channel reported a transfer error or a
  read's byte is missing: the channel is stopped ahead of the reply, the cells it reached
  hold their bytes and the rest what they held before the request, and `I2cDone` does not
  say where that line falls, so the buffer is void and the requester posts again. A correct
  program is not expected to see it: a transfer error wants a buffer no DMA master reaches,
  and a missing byte a program's own read of RXDR inside a tenure ("The receive channel at
  STOPF" below says what was not staged).

The chapter is built whole and measured on the STM32G0B1RE: on the Nucleo's own
self-link and, on the same bus, against an STM32F446RE, the host
under the preemptive kernel too; the pair the peer letters run on, an STM32G0B1CB and an
STM32H523CE, has its own section ("On the STM32G0B1CB"). The two smaller parts have run the suite's peer
letters against a second STM32G0, not today's suite (the sections on those parts);
what is not covered is listed at the end, with the reason in each case.

**A wire that is not free is answered at once.** `start()` reads BUSY and
both pads (IDR, the pads left in their function) before it writes the
START. BUSY (32.9.7: it rises on a START and falls on a STOP or with PE)
standing is watched for at least 100 us, twenty half bits of standard mode -
a count of polls at the core rate, no timer read, so a tickless program
watches the same: falling in
it - this host's own STOP landing after a transfer error ended a tenure
before STOPF, or another tenure's STOP - lets the START go; the lines moving
or one held low in it - another controller's tenure, or a held SDA that fell
under a high SCL, which the block takes for a START - answer `i2c_bus_busy`;
the lines still and high for all of it - a BUSY no tenure explains, which a
synchronous answer would otherwise leave for ever - take a PE cycle in place
(counted in `unwedges()`) and the START goes;
BUSY clear with a line low - a held line after a PE cycle (`recover()`, or
the one a change of speed makes before its timing write) - is answered
`i2c_line_held`. Nothing goes on the wire and nothing needs recovering: on
`i2c_bus_busy` the request may be posted again, and on `i2c_line_held`
freeing the wire is the program's (`unstick()`, or the client's power)
before the next request ([design/i2c-bus.md](../design/i2c-bus.md), "A wire that is not free"). On a free bus the check is one ISR load
and one IDR load (one register when the pads share a port); `lines_high()`
offers the pad read to a program.

## Documents of record

- RM0444 Rev 6 chapter 32 (I2C), and 5.4.21 for the kernel-clock
  multiplexer, 8.1.1 for the fast-mode-plus drive bits and table 65 for
  the wake lines.
- DS13560 Rev 5: tables 13..16 for the alternate functions, table 11 for
  the pad options (`_f` = Fm+ capable, `_s` = supplied from VDDIO2
  only), table 74 for the minimum kernel clock and table 75 for the
  analog filter's delay.
- ES0548 Rev 3 items 2.10.1 and 2.10.2, both live on this die's
  revision, and 2.2.4 from outside the chapter (it bites the wake). ES0418
  Rev 5 item 2.11.6, listed on the STM32G071's sheet and not on the G0B1's or the
  G031's; the other parts' sheets have not been read ("On the STM32G071RB" below).

## What the silicon does

**The three instances are not copies of each other**, and table 165's
split is the one fact the whole driver is shaped around. Every instance
does 7- and 10-bit addressing at all three speeds; the **independent
clock**, the **wake from Stop** and the **SMBus half** belong to I2C1
always, to I2C2 only on the G0B1/G0C1 class, and to I2C3 nowhere. The
device header cannot be asked: all twelve headers of the pack declare
the same 253 `I2C_*` macros with the same values, so `WUPEN`, `SMBHEN`
and the whole of `TIMEOUTR` are there on the G030 as on the G0C1. What
the header does distinguish is `RCC_CCIPR_I2C2SEL_Pos`, which exists on
exactly the parts whose I2C2 has the independent clock - so the reserve
(`stm32g0/device_tables.hpp`, the table of what each part has, read off
the device header) derives all three rows from that one probe, and the silicon is asked as
a second opinion (below).

**TIMINGR is the chapter.** Five fields set the SCL period, the data
hold time and the data setup time, and 32.4.5 gives each an inequality
against the I2C standard's own numbers and the bus's own edges. Three
things about it decide the code:

- **tSCL is not tSCLL + tSCLH.** 32.4.9 adds tSYNC1 + tSYNC2 - the edge
  slopes, the filters and two to three kernel periods of synchronization
  - and the example tables charge 250..1000 ns of it. Every term but the
  slopes has a floor - tAF(min) (DS13560 table 75: 50 ns), DNF x tI2CCLK
  and two kernel periods, per edge - and only the slopes are a fact of the bus.
  So **a requested rate is a ceiling**: unless told the wire's measured
  tSYNC (`I2cBusTiming::sync_ns`), the chooser (`i2c_timing_for()`, which
  solves TIMINGR for a speed) charges that floor alone,
  the fastest any wire can make, and a real wire only adds its slopes and
  runs slower; told it, the bus runs nearer the rate asked (within a per
  cent, measured on the 100 kHz rung; the findings have the others).
- **SDADEL has no +1 and the other three do**: tSDADEL = SDADEL x
  tPRESC, while tSCLDEL, tSCLL and tSCLH are all (field + 1) x tPRESC.
- **The kernel clock has three floors and all three bind**: 32.4.3's
  tI2CCLK < (tLOW - tfilters)/4 and tI2CCLK < tHIGH; DS13560 table 74's
  2 / 9 / 18 MHz; and ES0548 2.10.1's 4 / 10 / 20 MHz, **which is the
  strictest in every mode**. The chooser refuses below the erratum's and
  below 32.4.3's, and states the datasheet's as a constant.

**PE = 0 is the only disable, and it is a reset.** 32.4.6: clearing PE
releases both lines, resets the state machines, clears CR2's START,
STOP, PECBYTE and NACK and every ISR flag - and **keeps** every
configuration register. The chapter asks for write-0 / read-0 / write-1
and `disable()` is that sequence; there is no raw PE clear in the file.
It is also the chapter's own deadlock escape (32.4.9), which is what
`recover()` is built on.

**The clear register does not reach everything.** `I2C_ICR` has a bit for
ADDR, NACKF, STOPF and each of the six errors and nothing else: TXIS,
RXNE, TC and TCR are cleared by an access (a data-register read or
write, a START, a STOP, an NBYTES write) or by PE. On a level-driven
vector that is a trap: a handler that meets one of those flags and
cannot clear it must disarm its interrupt - see the findings.

**The vector is shared** where the part has an I2C3: I2C2 and I2C3 sit
on `I2C2_3_IRQn`, so an app binds `BRIO_STM32G0_I2C2_HANDLER` and calls
both instances' bodies. I2C1's line is its own everywhere - and it is
also EXTI line 23, the wake, so arming the wake needs the EXTI's mask
and not just WUPEN.

**What the chapter offers a controller's transfer, and what the host
takes** - the inventory every cost below is read against:

| offer (section) | taken? | why |
|---|---|---|
| NBYTES with AUTOEND (32.4.9) | yes | one CR2 store starts a tenure and the hardware NACKs a read's last byte and sends the STOP; the tenure's frame costs no interrupt but the STOPF |
| TC with AUTOEND clear (32.4.9, 32.9.2) | yes, for a write-then-read alone | the repeated START is the CR2 store at TC; every other shape never raises TC and its enable stays down |
| RELOAD and TCR past 255 bytes (32.4.9) | resource only | the Request's lengths are eight bits on every target (below, "Not covered yet") |
| one TXDR and one RXDR, no FIFO (32.9.10, 32.9.11) | the silicon's | one interrupt per data byte, called the pump on this page; the DMA engines below carry a longer run |
| the first byte written before the START (TXE stands at rest, 32.9.7) | yes, under `interrupt` and under `dma` | the TXIS for that byte never rises (the TXIS events count NBYTES, 32.4.9): a one-byte write is the STOPF alone, the vendor's library does the same; and it is ES0418 2.11.6's first workaround, in the band or out of it (below) |
| a TXDR flush by writing TXE (32.9.7) | yes, at every start() with a write half | a byte a failed tenure left in TXDR refuses the preload (32.9.11) and is sent in its place, the write's last byte never (measured, "A refused write" below) |
| the last byte of a read left in RXDR | yes | nothing follows it - the controller NACKs it and stops under AUTOEND - so RXIE goes down after the second-to-last and the STOPF entry reads it: a one-byte read is one interrupt |
| NACKIE (table 181) | declined | a STOP follows every NACK by itself (32.4.9), so the STOPF entry reads NACKF from the status register and one entry serves a refused tenure |
| the six enables at their flags' bit positions (table 181, 32.9.7) | yes | the pending mask is CR1 masked and shifted, no test per enable |
| TXDMAEN and RXDMAEN (32.7) | yes, two engine parameters | the program names the mechanism per request (`Request::engine`, below): under `dma` a read half with a buffer rides a channel at any length, a write half past its preloaded first byte, and neither takes a data interrupt; a half with no buffer stays on the pump |
| the receive channel's count at STOPF (RM0444 10.6.4) | yes, one register read at the STOPF entry of a read on a channel | STOPF says the wire is over and not that the channel is ("The receive channel at STOPF" below) |
| the independent kernel clock, the Fm+ drive, the wake, SMBus, the PEC, both filters | yes, measured (below) | none of them bears on a transfer's cost but the filters' share of the SCL period |

## Types and verbs

`I2c<n>` carries the whole register description: the enable and 32.4.6's
disable, the configuration (TIMINGR, both filters, NOSTRETCH, SBC, the
general call, the wake, the SMBus enables and the PEC), the two own
addresses with OA2's seven mask codes, the controller's transfer
(`transfer()`, `transfer_now()`, `start()`, `stop()`, `reload()`), the
data registers, the flags with their W1C clears, the interrupts, the two
DMA enables, `enables()` - the seven interrupt enables and the two DMA
request enables (`I2cDmaEnable`) as one word in one store -, the SMBus
time-outs and `smbus_probe()`, the wake with its EXTI line, and the
fast-mode-plus drive in both of SYSCFG's flavours.
Every field the register description gates is a verb that refuses, and
the gates are not one rule but four: PE = 0 for TIMINGR, NOSTRETCH,
ANFOFF, DNF and PECEN; START = 0 for CR2's address, direction and
NBYTES; OA1EN = 0 and OA2EN = 0 for their own registers; TIMOUTEN = 0
and TEXTEN = 0 for the two halves of TIMEOUTR.

The timing arithmetic goes both ways and is `constexpr` throughout:
`i2c_timing_for(kernel_hz, speed, filters, bus)` solves 32.4.5's
conditions for a register value, `i2c_scl_hz(kernel_hz, timing, filters,
bus)` prices one on a bus (the ceiling when `bus` carries no measured
tSYNC, the rate itself when it does) and `i2c_scl_hz(kernel_hz, timing,
sync_ns)` against a budget charged as given (the manual's tables),
`i2c_sync_floor_cycles` / `i2c_sync_cycles` name the floor and what is
charged, and `i2c_scll_ns` / `i2c_sclh_ns` /
`i2c_scldel_ns` / `i2c_sdadel_ns` / `i2c_min_stretch_cycles` name the
four field times and 32.4.8's minimum stretch. `i2c_setup_ok()` and
`i2c_hold_ok()` judge a hand-written TIMINGR against the chapter's two
inequalities. The SMBus time-outs have the same pair,
`i2c_timeout_code_for()` and `i2c_timeout_us()`.

`I2cHost<n, pins, TxEngine, RxEngine>` is the host task: one Request is one
bus tenure in the four shapes I2C devices use (write, read,
write-then-read joined by a repeated START, and the empty probe),
asynchronous whenever the wire moves, with the `i2c_*` codes produced
on the wire; the failures that move nothing - a speed this kernel
clock cannot produce, an address outside 0x08..0x77 (`i2c_rejected`;
the general call and the 10-bit prefixes are refused by every host,
[../design/i2c-bus.md](../design/i2c-bus.md)) and `dma` on a host with
no engines bound (`i2c_rejected` too) - complete inside `start()` and reach
the requester through the arbiter all the same. A START still standing completes
there too, as `i2c_bus_error`; only a program's own use of the resource can leave
one, because the arbiter's `recover()` takes a parked one.
`init(clock, kernel, filters, bus)`, `commit(hz)` (a ClockUser, which
re-solves the three speeds and re-applies the one in force only while the
block is the host's: its bus clock open and OA1EN, OA2EN and GCEN clear,
each zero after the RCC reset `init()` starts from and none set by a
controller (32.9.1, 32.9.3, 32.9.4); a host never brought up, released, or
whose instance an `I2cClient` holds answers `prepare()` ready and its
`commit()` and `fail_over()` touch nothing),
`speed_ok()`, `scl_hz()`, `start()`, `isr()`, `dma_isr()`, `status()`,
`recover()`, `unstick()`, `fast_plus_drive()` and
`spurious_bus_errors()`. A tenure writes its interrupt and DMA enables
in one store at `start()` and puts them back to ERRIE alone at its end,
so nothing one tenure armed or dropped reaches the next. The two DMA
engine parameters default to `NoDmaEngine` and every DMA branch folds away,
and `has_dma` says which a host is; one engine of two does not compile. Named,
they carry the data of a
tenure (32.7: the address cannot be moved by DMA) when the Request says
so in `engine`, and the host never chooses: `interrupt`, the default,
runs both halves on the pump at any length; `dma` runs them on the
engines at any length - 32.7.1 loads TXDR whenever
TXIS is set and 32.7.2 empties RXDR whenever RXNE is, and neither names a minimum
length. A half is a request's written bytes or its read bytes. A write half's first
byte goes into TXDR before the START on either value, so its channel starts on the
second byte and a write of one byte starts none; a read of one starts its channel.
The Request does not offer a half with no buffer (a null pointer and a length) as a
use; if one comes it stays on the pump under `dma` too: a write sends 0xFF for each
byte, a read discards what it receives, and the request completes. A channel
is this host's alone ([../design/dma.md](../design/dma.md), the ownership
rule), so `start()` does not ask it whether it started. `dma` on a host
with no engines is refused like the address above (`i2c_rejected`,
nothing on the wire). Which to name is the program's: "Which engine, by
the cycles" below gives the length from which `dma` costs the core fewer
cycles. The byte the field takes sits in the
padding after `speed`: `Request` is 28 bytes with it and without it, a
`static_assert` beside it says so. Both engines are armed for their
errors alone, so a tenure takes the I2C's interrupts and no DMA one. On a write
half the STOP after NBYTES proves every byte went through TXDR, and the tenure's one
exit (`finish()`, run by the vector that ends it: the status set, the enables put
back, the flags swept) closes the transmit engine's DMA block on that proof
([dma.md](dma.md), "Two moments"). On a read half it proves only the wire: the STOPF
entry reads the receive channel's count and settles a channel that has not finished
("The receive channel at STOPF" below), so the requester has every byte or the status
`i2c_dma_fault`. A channel's transfer
error is the one DMA event the host takes: `dma_isr()`, the body the
program binds to the channels' vectors, ends the tenure with a STOP and
the status `i2c_dma_fault` (a DMA channel reported an error mid-tenure)
and returns true, and that vector posts `TransferDone` as the I2C
vector does. Both engines arm at DMA priority `high` ([the DMA design
page](../design/dma.md)):
a byte the receive channel has not taken leaves RXNE up and holds the
next in the shift register with SCL stretched until RXDR is read, and a
byte the transmit channel has not written stretches SCL after the ninth
pulse until TXDR is (32.4.7) - a starved channel slows the bus and loses
nothing. The last byte of a read has no next one to hold: the STOP goes out
whatever the channel has done, and the STOPF entry settles it. The resource's `release()` - the host's and the client's -
disables the peripheral and gates its clock, no reset pulse; the tasks'
`init()` start from the reset line, so a DMA enable a tenure left set
cannot raise its request again when the clock returns
([dma.md](dma.md), "A released requester holds nothing here").

`I2cClient<n, pins>` is the target: `init(clock, addresses, speed,
kernel, filters, no_stretch)`, `addressed()`, `host_reads()`,
`matched_address()`, `answer_address()`, `take()`, `give()`, `flush()`,
`answer_byte()` for byte control, the STOP/NACK/overrun flags,
`wake_from_stop()` and the ISR body. A client is a protocol and the
protocol is the application's, so this half decides nothing.

## How to use it

The smallest use above is the host with no engines: the arbiter, the
vector and one request. Each speed asked is a ceiling the wire stays at
or under. A bus whose tSYNC has been measured (letter `d` of the suite,
below, prints it: the period less the register's tSCLL + tSCLH) states it,
and runs nearer the rate asked (the findings give how near):

```cpp
if (!I2cHw::init(clock, brio::I2cClock::pclk, {},
                 brio::I2cBusTiming{.rise_ns = 300, .fall_ns = 300,
                                    .setup_ns = 100, .sync_ns = 430})) {
    // not even 100 kHz on these edges at this kernel clock: no bus
}
```

A request is the complete script of one tenure, as the smallest use's
shows: a write names `tx` alone, a read `rx` alone, and a request with
neither probes the address.

On a host with engines bound a request names `dma` when its data should
ride the channels - a frame or an EEPROM page, or any half of two bytes or
more, which costs the core fewer cycles there (below); a request that
names nothing runs on the interrupt. An excerpt, in the smallest use's
setting (`P`, `clock`, `MyAo`, `bus_pins`), the engined host taking the
place of `I2cHw` and an arbiter of its own the place of `Sensors`; its
`init()` and its I2C1 vector are the smallest use's with these two names, and
the program makes no DMA call of its own: arming an engine opens the DMA
controller's clock.
`init()` enables both channels' interrupt lines for a transfer error, so both
vectors are bound: an unbound one is the crt's silent spin. DMA1's channel 1
has a vector of its own on every part of the family and
channel 2 shares one with channel 3 (RM0444 table 61), so a program that
gives channel 3 to another driver calls that driver's body there too:

```cpp
using Engined = brio::I2cHost<1, bus_pins, brio::DmaTxEngine<1, 1>,
                              brio::DmaRxEngine<1, 2>>;
using Memories = brio::I2cBus<Engined, P, 4, brio::BusPassThrough,
                              brio::ticks_from_ms<P>(20)>;
static_assert(Engined::has_dma);   // or `dma` is answered i2c_rejected at run time

// A channel's transfer error ends the tenure i2c_dma_fault: posted as
// every completion is.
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

A target answers on its own vector. An excerpt: it assumes the pads
`peer_pins` (an `I2cPins` like `bus_pins`) and the program's own
`store()` and `next()`, the byte taken and the byte to give; `init()`
leaves the interrupt line enabled with nothing armed, so the program
arms what its handler serves:

```cpp
using Peer = brio::I2cClient<2, peer_pins>;
extern "C" void BRIO_STM32G0_I2C2_HANDLER() {
    const uint32_t f = Peer::isr();
    if (f & brio::I2cFlag::addr)  { Peer::answer_address(); }
    if (f & brio::I2cFlag::rxne)  { store(Peer::take()); }
    if (f & brio::I2cFlag::txis)  { Peer::give(next()); }
    if (f & brio::I2cFlag::stop)  { Peer::clear_stop(); }
}

// In main(), after the clock task's init():
if (Peer::init(clock, {.own = 0x42}, brio::I2cSpeed::fast_400k,
               brio::I2cClock::hsi16)) {
    Peer::interrupt(brio::I2cInterrupt::addr | brio::I2cInterrupt::rx |
                    brio::I2cInterrupt::tx | brio::I2cInterrupt::stop, true);
} else {
    // I2C2 takes HSI16 on the G0B1/G0C1 class alone, or the timing or
    // the address was refused: there is no target
}
```

A program that writes its own handler over `I2c<n>` should know that **a
pump must be able to silence everything it is asked about.** ADDR,
NACKF, STOPF and the errors go through the ICR; RXNE is cleared by
reading RXDR; TC and TCR have no clear at all outside a START, a STOP or
an NBYTES write - so a handler that meets one it does not own must
disarm its interrupt. The driver's own idle sweep does exactly that and
the reason is in the findings.

## Bench findings

Measured by `test_stm32_i2c` on the Nucleo-G0B1RE, 233 verdicts
in two sets, `z` green in three runs, `w` in three, letters `c`, `u`, `v`
and `B` in ten each and `C` and `D` in fifteen each
(the letters named below are the suite's console keys, each the group of
verdicts it runs). The findings ahead of "The peer bus" are the self-link's (I2C1 host
PB8/PB9, I2C2 client PA11/PA12, both AF6, 2.2 kOhm pull-ups): `z`,
letters `a`..`m`, `u`, `v`, `B`, `C` and `D`, **198 verdicts** and five checks skipped by
name (a glitch source, the target's PEC check, the SMBus ALERT, the Stop on the self-link and
ES0548 2.10.1's wrong sampling: no pad or wire here gives them), the cost sections
`bench_stm32`'s on the same link. The ones under "The peer bus" are a
second chip's, an STM32F446RE running `twi_peer` on the STM32G0B1RE's same two nodes:
the second all-key `w`, letters `n`..`t` and `E`, **38 verdicts**.

**The driver refuses the four PE-gated fields with PE set; what the silicon
does with such a write is printed, not judged.** 32.9.1 and 32.9.5 make
TIMINGR, NOSTRETCH, ANFOFF and DNF the programmer's to write with PE clear and
say nothing of a write with PE set. On the bench's STM32G0B1RE a raw write
with PE set lands on none of the four, where that die's SPI was measured
taking every such write of 35.5.7 ([../st/spi_v3.md](../st/spi_v3.md)) - one
die each, recorded as a reading and not a property of the part.

**The silicon names its own column of table 165.** 32.9.6 makes
`I2C_TIMEOUTR` "reserved, and its bits are forced by hardware to 0" on an
instance without SMBus, so a write that reads back is the peripheral
saying which column it is in: I2C1 yes, I2C2 yes, I2C3 **no** - exactly
what the reserve's stated table says, on a question the device header
cannot answer.

**A repeated START must be one CR2 store, START included.** 32.9.2 gives
START two meanings and says nothing about the order of the two writes it
takes to get there, but the order decides: at TC the previous transfer
is finished and unterminated, so a store that raises AUTOEND before
START is read as a request to end that transfer - the peripheral sends
the STOP at once and START, a cycle later, opens a new tenure instead of
restarting this one. On the ISR trace: TC then STOPF with **no
second address match at the client**, where a repeated START owes two.
Written as one store, the client sees two matches and one STOP.

**RXNE must be served before STOPF.** They stand together - the last
byte of a read is in RXDR at the instant the automatic STOP goes out -
and RXNE is cleared only by reading RXDR. A handler that serves STOPF
first loses that byte and leaves RXNE standing on a level-driven vector,
which is an endless handler that starves the program so completely that
nothing can report it.

**NACKF and STOPF are two events microseconds apart.** The STOP the
peripheral sends by itself after a NACK raises its own flag later; an
entry that served NACKF and then swept the status register would clear
that STOPF the moment it set, and the tenure would keep its status, lose
its flags and never complete, and the symptom would look like an order
dependency between letters. The host takes no NACK interrupt at all: the STOPF
entry reads NACKF, which
stands until cleared, and names the refusal ("A refused write" below says
how).

**Three flags no branch owns.** PECERR, TIMEOUT and ALERT ride the one
ERRIE a plain I2C host arms for BERR and ARLO. They are swept at the
bottom of the handler, and the sweep touches nothing a branch owns: a
flag that sets between the handler's read of the status and the sweep -
a TXIS, a byte in RXDR, the TC that ends a write-then-read's write half -
is the next entry's to serve. What a sweep cannot reach is disarmed, and
inside a tenure that is TCR alone, which only RELOAD raises and which the
host never asks for. TC is never disarmed there: RM0444 32.4.7 keeps
SCL stretched as long as TC stands, so a disarmed TCIE would be a lost
repeated START and a tenure left to the per-bus timeout. ERRIE is never
disarmed either: all six error conditions have a clear bit, so an error
that sets after the handler's read is cleared on the next entry, and
for the life of the program ARLO goes on being reported and BERR counted
(ES0548 2.10.2, below). TCIE is
armed afresh by every tenure's `start()`.

**A held SDA is a park and not an error**, the same answer the AVR DA/DB
and the SAM C21 give. A controller whose SDA is held low by
another device raises no ARLO and no BERR: 32.4.9 makes the START wait
for a free bus, a low SDA under a high SCL is a START the monitor has
already seen, so BUSY stands (host ISR `0x8000`, BUSY alone), the
request is parked and there is no completion to report - unless a PE
cycle came first ("The two signatures", below). Which is why
`util/i2c_bus.hpp`'s per-bus timeout is the arbiter's on every target.
`start()` writes no such START: BUSY standing, it answers `i2c_bus_busy`,
and after a PE cycle over the held line `i2c_line_held` - letter c judges
both, its run owed.

**ES0548 2.10.1 costs more than the datasheet's floor, and the
independent clock is the cure.** The erratum's 4 / 10 / 20 MHz beats
table 74's 2 / 9 / 18 in every mode. Measured on the ladder: at a 64 MHz
core all three speeds are reachable on PCLK; at 16 MHz Fm+ is refused; at
**2 MHz no speed is legal on PCLK at all** - and the same bus runs
byte-exact at 100 kHz with the instance's kernel moved to HSI16. That is
what the independent clock is for, on the wire.

**And the wake and Fm+ are mutually exclusive**, which no table says: a
target's SDADEL and SCLDEL are solved against the fastest bus it expects,
so a client is subject to the same 20 MHz floor - and HSI16 is 16 MHz,
while the wake from Stop accepts HSI16 and nothing else (32.4.16).

**A requested rate is a ceiling, and the rate of ST's timing utility would not
be.** This
wire's own tSYNC, measured as the difference between a tenure's average
period and the register's own tSCLL + tSCLH (a 32-byte tenure, duration /
(9 x 33), the target in NOSTRETCH so it holds the clock for nothing, at
64 MHz on PCLK), is **451, 402 and 396 ns** at the three speeds on the bench's
wire (the self-link's two nodes shared with two more boards' taps,
2.2 kOhm pull-ups) - against the 1000 / 750 / 500 ns the manual's tables
charge, so a chooser solved against those runs this wire fast: 105.1 kHz
for 100, 464 kHz for 400, 1.12 MHz for 1 (the register halves of that
budget, 9062 / 1750 / 499 ns, plus the measured delay). The default therefore charges the floor
under tSYNC - two kernel periods, tAF(min) and DNF x tI2CCLK an edge,
10 kernel cycles (156 ns) at 64 MHz with the analog filter on - and the
three rungs become 100 / 400 / 1000 kHz at most on any wire; on this one
letter `d` measures 97.1, 364.3 and 807.1 kHz, none above its speed.
Stated to `init()`, the measured delay brings the 100 kHz rung to the
re-chosen register's own period on this wire - 99.6 kHz, its halves
rounded up into prescaler units - judged to the synchronizer's jitter
(32.4.9's third kernel period on either edge) and the chooser's rounding
of the stated delay, 43 ns at 64 MHz, and never above the rate asked; the arithmetic gives 400 and
970 kHz for the other two - the last held under the rate by table 171's
tLOW, which the chooser keeps with the floor's edge rather than trust a
split of the stated delay between the two edges.

**The rate asked, judged on the wire.** A self-link's target follows the
controller's clock, so it carries every byte whatever TIMINGR made of
the rate, and only the stopwatch can see a wrong one: every letter that
sets an SCL rate times its tenure (9 SCL periods a byte and the address,
START, STOP and the request's own cost inside the reading) against the
speed the request named and judges it never above it: the chooser
rounds both halves up and charges the least detection delay any wire
can have, and the stopwatch (SysTick on HCLK) shares the kernel's
oscillator, so what is left is the reading's own truncation - 1001
thousandths at most. How far below the rate a wire lands is its rise
and a stretching target's, which no document of this board bounds, so
the floor is the framework's window for an I2C clock, a quarter below
the rate asked (750 thousandths; docs/design/overview.md, "A loop
proves the bytes, never the rate"), a reading under it a finding to
explain. On the STM32G0B1RE, in thousandths of the rate asked:

| letter | tenure | rate asked | reading |
|---|---|---|---|
| `d` | 32 bytes, the target in NOSTRETCH, 64 MHz core on PCLK | 100 k, 400 k, 1 M | 971, 910, 807 |
| `d` | 32 bytes on the 64 MHz and the 16 MHz rung, PCLK | 100 k | 973, 929 |
| `h` | 300 bytes through RELOAD | 400 k | 933 |
| `h` | 64 bytes on the transmit engine | 400 k | 921, 922 |

Each lands under its speed by this wire's tSYNC, which the default
charges at its floor - the gap a stated `sync_ns` closes (the 100 kHz
rung brought within a per cent, above); the 16 MHz rung's 929 is the
same register shape on a kernel a quarter as fast, its fixed costs a
larger share. At a 2 MHz core the stopwatch cannot time SCL: with the
kernel on HSI16 the tenure's rate reads 0.64 of the 100 kHz asked because the
controller holds SCL low until its TXIS entry refills TXDR and the
target stretches until its own entry reads RXDR (32.4.9, 32.4.17), both
served by the one 2 MHz core - and no pad is spare for SCL's edges. That
rung's rate rests on the register instead: its TIMINGR on HSI16 is
0x1091222B, the very word the 16 MHz rung timed at 929 on a 16 MHz
kernel, and the letter checks the identity.

**ST's own arithmetic, the reference for the choice above, errs fast.** The HAL
takes a precomputed TIMINGR; ST computes it in CubeMX and in the timing
utility its STM32Cube examples ship (`I2C_GetTiming()`, the
`i2c_timing_utility.c` of STM32CubeH7's and STM32CubeU5's I2C examples,
and the same function in their boards' BSP bus files). That method
charges each half tAF(min) (50 ns, fixed in the source for every part) +
tDNF + 2 x tI2CCLK, plus a "typical" rise and fall of 640 + 20 ns (Sm),
250 + 100 (Fm) and 60 + 100 (Fm+), and keeps the candidate closest to the
rate asked inside a band of plus or minus 20 per cent - so it lands on
either side of the rate on its own model, and on a wire with faster edges
than it assumes, above it. At 64 MHz it answers 0x60702729, 0x10A11626
and 0x00610E1A: on the fastest wire 109.6 kHz, 477.6 kHz and 1.23 MHz;
on this one (its halves plus the measured 451, 402 and 396 ns) 106.2 kHz,
427.4 kHz and 950 kHz - two rungs of three above the rate asked, the Fm+
one below it because this wire's 396 ns exceed the 322 its typical edges
make. It also answers an Fm+ word at 16 MHz, where ES0548 2.10.1 asks
20. The two methods agree on everything but that charge -
the setup and hold bounds and the 32.4.3 conditions are the same
inequalities - and `i2c_scl_hz()` pins ST's words at the bottom of
`brio/stm32g0/i2c.hpp`.

**At 1 MHz this core cannot serve a NOSTRETCH target.** The window is
nine microseconds - the byte before the one being missed - and an
interrupt-driven target does not always make it: 32.4.17's automatic
NACK on an overrun follows, and the controller reads `i2c_nack_data`.
With the target stretching, the same 1 MHz bus is byte-exact.

**Clock stretching is linear and free of the data.** Commanded holds of
20 / 50 / 100 us per event lengthen an 8-byte read by TEN holds a step:
the address event, the eight TXIS that load the bytes, and the TXIS the
eighth byte's handoff to the shifter raises (32.4.8: TXIS whenever TXDR
empties), whose byte is never clocked - the tenure ends at the host's
completion, a vector of the same priority as the client's, which waits
behind that tenth hold. From 20 to 50 us the tenure grew 299 to 301 us
against 300, from 50 to 100 by 498 to 500 against 500, byte-exact
throughout. The suite judges the step from 50 to 100 us, where no hold
is shorter than the byte in the shifter and the STOP (25 us at
400 kHz) and so none can hide, to 8 us: the readings' truncation,
`delay_us()`'s poll turn on each of the ten holds and the SysTick
handlers a millisecond's tenure meets. At holds of 20, 50 and 100 us a
tenure runs 306 or 307, 606 or 607 and 1105 or 1106 us, short of the
baseline plus ten holds by the client's own turnaround, its ISR's entry
and read, which already stretch SCL in the unstretched baseline and
which the step cancels. With NOSTRETCH set, a
late target raises OVR and **0xFF goes out in the missing byte's place**,
exactly as 32.4.8 says, while the tenure itself completes - an underrun
is not a fault the controller sees.

**Whose hold does each time-out police?** With a control on each side:
the host's own unserved hold trips TIMEOUTA at a 4 ms limit (ISR
`0x1023`), and a **peer's 6 ms hold does not trip it** - nor does
TIMEOUTB, which 32.9.6 makes this controller's own cumulative stretch
(tLOW:MEXT). So at these limits, on this die, 32.4.12's "if SCL is tied low" reads
as this controller's own hold, and **no silicon time-out tripped on a wire a client
wedged**. The SAM C21's differ, a client's stretch of SCL ending there
under its armed time-outs, and neither sees a held SDA
([../design/i2c-bus.md](../design/i2c-bus.md), "The per-bus timeout"). TIDLE = 1 is
accepted and reads back, but bus idle detection did not raise TIMEOUT on
a bus idle for 2 ms against a 50 us limit - recorded, not judged. The
FMPI2C of the STM32F446RE, this register file, reads otherwise on both counts
([../stm32f4/fmpi2c.md](../stm32f4/fmpi2c.md)); what separates them is not
established, and the second list below says what would.

**The PEC is the standard's CRC-8, pinned against a bitwise reference**:
hardware `0x3D` against `0x3D` computed with C(x) = x8 + x2 + x + 1 over
the address byte and the four data bytes, with the checksum travelling as
a fifth byte the target receives.

**RELOAD past 255 works as the chapter describes**: a 300-byte write goes
out in one tenure (one address match) through exactly one TCR reload,
byte-exact. With AUTOEND clear, TC stands with no STOP on the wire and a
software STOP ends it.

**10-bit addressing**: acknowledged and byte-exact, and **ADDCODE is the
header and not the address** - `0x79` for the 10-bit address `0x155`,
which is 11110 plus the address's two MSBs (32.9.7). A client with
several addresses cannot simply compare ADDCODE with its own.

**OA2's mask is a real range**: OA2 = 0x50 with `low_2` answers 0x50,
0x51, 0x52 and 0x53 and stops at 0x54, and ADDCODE names the address
that matched.

**The digital filter is hold delay.** A deeper DNF never asks for more
SDADEL - 32.4.5 subtracts it from the bound - and at 400 kHz on a 64 MHz
kernel SDADEL falls 7, 7, 5, 3 for DNF 0, 1, 4, 8 with the SCL period
unmoved. A filter deep enough to eat the low period is refused by
32.4.3's own condition, not by an arbitrary bound.

**unstick() reads the wire before it clocks it**: 0 on a healthy bus,
`i2c_unstick_short` (0xFF) when nine clocks and a STOP leave SDA still low (a
short, not a client), and 0 again once the pad is given back. Its two other
codes (`util/i2c_bus.hpp`) are `i2c_unstick_clock_held` (0xFE), SCL held low,
and `i2c_unstick_untimed` (0xFD), the half bit not timed and nothing done: the
latter is what SysTick stopped gives, judged on the STM32G0B1CB
(`test_stm32_wait` letter b, twenty runs, no failure: both pads still the
peripheral's, and 0 with SysTick running).

**`util/i2c_bus.hpp` over this host**: four tenures queued through
`I2cBus` come back in order with the NACK delivered in its place as a
reply; what will not fit the queue is rejected on the spot and every
request is still answered exactly once; an idle bus votes for the sleep
and a busy one against it; and a tenure into a wedged wire is answered
**i2c_timeout at 20 ms, the arbiter's own limit, with SDA still low at
the reply** (judged no later than two ticks past the limit: one tick
boundary can fall between the post and the arming, one between the
maturity and the reply) - after which `recover()`'s PE cycle lets the same arbiter
carry the next tenure to `i2c_ok`.

**ES0548 2.10.2 did not fire once.** The spurious master BERR was swept 0
times across a whole `z` run. The driver counts it and never reports it -
the erratum's own workaround - so `i2c_bus_error` from the host is
`start()`'s answer below and never a flag this erratum can forge.

**A START still standing is not taken by the ICR on the bench's die.** 32.9.8 says
writing ADDRCF "also clears the START bit", and `start()` opens with that write.
Letter `c` parks a START behind a held SDA with `I2c<n>`'s own verb, with ADDR not
set: the START stands through the write, where the same sequence on the
STM32F446RE's FMPI2C takes it at once ([../stm32f4/fmpi2c.md](../stm32f4/fmpi2c.md)).
So the CR2 store at the end of `start()` can refuse (32.9.2 forbids moving CR2 while
START stands), and the host answers `i2c_bus_error` with nothing on the wire and CR2
unmoved; the first byte stays in TXDR, and under `dma` the channels stay started until
`recover()` stops them. One die of each part, and nothing written says which is right:
the letter prints which this die does and judges the driver's answer under either.
No request through the arbiter meets this: a parked tenure is
timed out, and `recover()`'s PE cycle, which the letter also judges, takes the START.

### The host's cost (bench_stm32 letter i)

Letter `i` of `bench_stm32` runs every tenure shape on the self-link
(I2C1 the host on PB8/PB9, I2C2 the client at 0x42 on PA11/PA12 from
its own vector, both kernels on PCLK at 64 MHz, 2.2 kOhm pull-ups):
writes and reads of 1, 2, 16 and 255 bytes, the register read (one
written, a repeated START, 1, 2 and 16 read), the probe answered and
not, a write to the address nobody answers - through the pump and
through the engines (DMA1 channels 2 and 3), at the three speeds, the
data judged after every run. `wire` is the bus's own time at the SCL
period measured as the slope of two engined writes (255 and 16 bytes),
nine periods a byte with the address and one for the START and the
STOP; `the rest` = wall - wire is the fixed cost of a tenure, the
instrument's own share inside it (a stamp pair a handler, an idle turn
or two, the ruler read in the Stopwatch: about 400 cycles, the same in
every column). The vendor's column is ST's HAL v1.4.7 on the same board
and the same client (`HAL_I2C_Master_Transmit_IT`,
`_Receive_IT`, `Mem_Read_IT`, a zero-length transmit as the probe, the
DMA variants), CubeMX's G0 handler shape on the vector. A rung is one of the three
speeds. This table is the 400 kHz rung, 374.4 kHz on the bench's wire under brio's
ceiling default; the HAL's column ran on its TIMINGR words solved against the
manual's budgets:

| tenure | the rest (cycles), interrupts: brio | ST HAL |
|---|---|---|
| write 1 | 1039, 1 | 1362, 1 |
| write 2 | 1044, 2 | 1361, 2 |
| write 16 | 1052, 16 | 1374, 16 |
| read 1 | 1225, 1 | 1545, 2 |
| read 16 | 1239, 16 | 1560, 17 |
| register read 1 + 1 | 1657, 2 | 2289, 4 |
| register read 1 + 16 | 1666, 17 | 2313, 19 |
| probe answered | 1156, 1 | 1393, 1 |
| probe not answered | 832, 1 | - |
| write 255 through the engines: wall over wire, no cycles | x 1.00 | x 1.00 |

- **The interrupts are the silicon's floor.** N for a write or a read of
  N bytes, two for a one-byte register read, one for a probe either
  way: the preload, the last byte at the STOP and the NACK at the STOP
  each took one out, and the engines take every other data byte - an engined
  tenure is one interrupt (two for a register read), the STOPF (and the
  TC).
- **The pump's entry is 123 cycles a written byte and 133 a read one** on
  this engineless host: the slope from the 2- to the 16-byte rows is 165
  and 175 cycles between the meter's stamps (the bench's two reads of its
  timer around each entry), and 42 of those are the
  stamps' own (`bench_stm32` letter `r`, in another group image of the same
  source, the letter `i` image not carrying it). ST's entry is 168 by the same
  reckoning. The core's own exception entry and return, which no stamp
  sees, comes on top of both (about 35 cycles, below). At 400 kHz a byte
  is 1538 cycles of wire, so the pump costs about a tenth of the core and
  keeps the wire's pace (x 1.00 at 255 bytes). The decode is one mask
  from CR1 (the six enables sit at their flags' positions) and one test
  for the six errors.
- **`start()` is about 233 cycles for a write on the engineless host.** The letter's
  stopwatch (its ruler) reads 292, and one read of it costs 59 (`bench_stm32` letter
  `r`, the other group image again): the tenure copies the five
  fields its entries read and not the whole Request, and the CR2 word is built
  inline. The engined host's `start()`, timed the same way under "Which engine"
  below, reads 325 to 353 cycles naming `interrupt` (the writes 346 to 353, the
  reads 325 and 332) and 352 to 429 naming
  `dma`. The 61 cycles it adds under `interrupt` (353 against 292, both writes, the
  same ruler in both) are its own code: the engine
  field's compares, the two engine flags cleared, and a function about
  twice the engineless one's size (596 bytes against 316
  in this image) that keeps more of its state on the stack.
- **The engines' fixed cost** is measured whole under "Which engine, by
  the cycles" below. On the wire a 255-byte write or read through them
  runs at x 1.00 at every rung.
- **At the 1 MHz rung the pump keeps the wire too**: a byte is 674 cycles
  of it on the measured 854 kHz, and both ends of the self-link together
  spend about 300 of them in this core's handlers - a 255-byte write at
  x 1.00, as the engines.
- **Against ST's HAL**: brio ahead on every shape, by 17 to 28 per cent of
  the HAL's figure - the HAL preloads too, but its entry is the generic `I2C_Master_ISR_IT` (168
  cycles a byte, 403 for its STOPF entry against 231), it reads a
  one-byte read through an RXNE entry, and its register read takes four
  interrupts to this host's two.
- **The pump takes no placement** ([platform.md](platform.md), "Code in
  SRAM", which defines `InRam` and `.fast_text`): its entry through
util/placement.hpp's trampoline - built and
  measured in a scratch build, the same letter, a 255-byte tenure at
  100 kHz - took a written byte 167 cycles as an `InRam` instance behind
  the vector in the flash against 161 flattened inline in it, and a read
  one 176 against 178 (both of that build, whose flash figures are not the 165 and
  175 above): the veneer and the instance's own frame eat what
  the fetch saves on a body this short, so `I2cHost` has no placement
  parameter and an `InRam` given to it does not compile. The engined
  tenure's STOPF entry, once a tenure, came out 39 cycles shorter from
  SRAM. A program that wants the pump out of the flash places its
  vector in `.fast_text`, where the inline pump runs whole with no call:
  124 cycles a written byte and 137 a read one against 169 and 176 from
  the flash (`bench_stm32` with its vectors in `.fast_text`, a scratch
  build, those two flash figures its own).
- **The rungs are measured as the slope**: 98.3 kHz, 374.4 kHz and
  854.0 kHz on the bench's wire under the ceiling default; the HAL's
  column was taken at the words solved against the manual's 1000 / 750
  / 500 ns of tSYNC, 106.5 kHz, 482.8 kHz and 1.216 MHz on the same
  board. `the rest` is a handler's and a channel's cost and the wire's
  share is taken out of it, so the two columns compare across the
  rungs.
- **The 1 MHz rung is not claimed as Fm+.** Released from low, SCL
  reaches the input's threshold 8 cycles and SDA 12 cycles after the
  same steps on a line already high (125 and 190 ns at 64 MHz, to one turn of the
  polling loop) - on an RC edge about 90 and 130 ns from
  30 to 70 per cent, the second over the 120 ns Fm+ allows a rise. The
  data is byte-exact at that rung all the same, on this short link.

### Which engine, by the cycles (bench_stm32 letter i, `i2c.cost`)

The figures a program names its mechanism by: one Request on one engined
host, a write and a read of 1, 2, 3, 4, 8 and 16 bytes, its `engine` field
the only change between `interrupt` and `dma`, each side `start()` alone
(masked, one ruler read in it), the host's vector and the DMA's metered in
the same run, the run of eight with the smallest sum kept, the client's
vector outside it and the data judged every run. The figures are identical
at 100 kHz, 400 kHz and 1 MHz, to the cycle:

| half | `interrupt`: start + vector (entries) | `dma`: start + vector (entries) | `dma` - `interrupt` |
|---|---|---|---|
| write 1 | 346 + 298 (1) | 352 + 298 (1) | +6 |
| write 2 | 353 + 468 (2) | 429 + 325 (1) | -67 |
| write 3 | 353 + 638 (3) | 429 + 325 (1) | -237 |
| write 16 | 353 + 2848 (16) | 429 + 325 (1) | -2447 |
| read 1 | 325 + 338 (1) | 417 + 300 (1) | +54 |
| read 2 | 332 + 518 (2) | 423 + 300 (1) | -127 |
| read 3 | 332 + 691 (3) | 423 + 300 (1) | -300 |
| read 16 | 332 + 2940 (16) | 423 + 300 (1) | -2549 |

A write of one under `dma` is the pump's preload and the pump's STOPF, its
channel never started: it pays 6 cycles in `start()` and no more. From two bytes
the channel carries the rest.

On this peripheral the engines cost the core fewer cycles than the pump from
the smallest length N where E - F <= (N - 1) x b ([the I2C bus design
page](../design/i2c-bus.md)): E is what the engines spend on a half,
F what the pump spends on it beyond its bytes, b the pump's cost of a
byte, and N - 1 because a half's first byte takes the pump no interrupt -
the write's is preloaded, the read's taken at the STOPF.

- **E - F for a write half** is the write of two with the extra entry taken out:
  the difference of -67 has one entry fewer on the engines, 170 cycles of slope
  between the stamps, so **103** (76 at `start()`, the channel's program; 27 at
  the STOPF, closing the transmit engine's DMA block). **For a read half**, the
  one-byte row, one entry on each side so the stamps cancel: **54** (92 at `start()`;
  -38 at the STOPF, where the channel's count is read and the pump's last byte is
  not).
- **b** is the slope of this engined host's pump, 170 cycles written and
  173 read between the stamps (the engineless host's 165 and 175 above
  are another body behind the same vector: the last item of this list); less
  the stamps' 42 (`bench_stm32` letter `r`, the other group image), that is 128 and 131. The core's own
  exception entry and return, which no stamp sees, comes on top: about
  35 cycles, an estimate and not a measurement - the Cortex-M0+'s entry
  latency is 15 cycles at zero wait states (ARM's figure, which the
  RP2040 datasheet 2.4.3.6 reproduces: the copy of the Cortex-M0+'s
  figures at hand), the return unstacks the same eight words, and
  this flash adds two wait states to the vector's fetch. So b is **about
  165 both ways**, and 128 at the least.
- **So N = 2 in both directions, at every speed**: 103 and 54 are both under
  128 at N - 1 = 1. A read of one costs the core 54 cycles more on the engines
  and a write of one 6; any half of two bytes or more costs it fewer, and the
  saving grows by about 165 cycles with every byte past the second. A
  channel's two bus beats a byte are not in E: the core sleeps through
  them, and a running program would lose a few cycles of contention at
  most, against the slack the choice at two bytes has: 165 less 103 is 62
  cycles written, 165 less 54 is 111 read.
- **A register read names one mechanism for both halves.** The letter's own rows
  at 400 kHz, `start()` and the vector between the stamps, the pump's on the
  engineless host: at 1 + 1, 283 + 442 against 437 + 485, two entries each, so
  the pump by 197; at 1 + 2, 284 + 623 and three entries against 443 + 485 and
  two, the pump by 21 on the stamps with an entry more; at 1 + 16, 284 + 3073
  against 443 + 485, the engines by 2429. The letter has no such row naming
  `interrupt` on the engined host, whose `start()` reads about 60 cycles longer, so
  on one host these would read about 137, -39 and 2489. Either way a one-byte index
  with a read of two or more names `dma`.
- **The speed changes neither figure.** The pump does not stretch at the
  top rung: SCL stretches only when TXDR is still empty or RXDR still full
  a whole byte after TXIS or RXNE rose (32.4.7), which at 64 MHz is at
  least nine periods of 64 cycles, 576, against a byte's entry of about
  165 cycles all told (b above; x 1.00 on the wire, above) - so another
  vector may hold the core some 400 cycles before the pump stretches, and
  a program with a longer one names `dma`. A stretch costs the wire's
  time and no core cycle.
- **The core sleeps while a channel works.** `idle()` is DSB and WFI and
  asks no channel anything (`stm32g0/platform.hpp`), and in Sleep the DMA
  stays clocked (RM0444 table 27, and 5.4.18's DMA1SMEN and DMA2SMEN are set
at reset and written by no verb here). A Stop stops the DMA (table 27), and
  a busy bus votes against one (the arbiter answers the `PrepareSleep` round,
  [design/power.md](../design/power.md)).
  So on this family `dma` costs no sleep, only its fixed cycles.
- **The choice itself costs `start()` one byte load and two compares**
  (the release listing): the first refuses `dma` on an engineless host
  and a value past the enumeration, the second skips the engines' launch
  under `interrupt`; the two engine flags are cleared whichever value is
  named. The vector's byte branches hold no call. A write half's preload is
  the same flush, load and store under both values. Against a channel carrying the
  whole run it costs `dma` some fifteen instructions: the byte's load and store, the
  pump's position `pos_`, and the run's address and length moved on a byte. On the
  cycles, 27: `start()`'s difference between a write of two and a read of two, one
  image against itself, is +6, and -21 with TXDR left empty.
- **The same instructions placed elsewhere cost differently**: two
  builds whose I2C vector is the same instruction for instruction, 20
  bytes apart in the flash, ran this letter's pump about 10 cycles an
  entry apart (the two wait states' prefetch, by inference: not
  isolated). With `settle_late_read()`'s 436 bytes taken out from ahead of the vector, no
  instruction of the engineless host's body changing, its STOPF entry reads 242 where it
  reads 231 and its written byte 169 where it reads 165. The engined host's pump and the
  engineless one's, the same byte branches in two bodies at two addresses, differ by
  5 cycles a written byte and -2 a read one; whether the placement or the code
  around the branches accounts for it is not isolated. The rows above are one
  image's, and a difference between two rows of one image is what N
  rests on.

### The receive channel at STOPF (`test_stm32_i2c` letters C and D)

With no completion entry STOPF is a `dma` read's one edge, and it says the wire is over.
The last byte stretches nothing: RXNE rises and the controller NACKs and stops under
AUTOEND whether or not RXDR was read, while the channel still has the DMA controller's
arbitration (10.4.4) and the bus matrix's round robin (10.4.1) to win. RM0444 gives no bound
on a channel's lag. So the STOPF entry reads the receive channel's count, one register read:

- **Zero, the on-time path.** A beat is a read, a write and then the count (10.4.3); the
  count "is decremented after each single DMA 'read followed by write' transfer"
  (10.6.4). Letter `C` polls the count until it reads zero and reads the memory cell in the
  next instruction: 6000 rows over fifteen runs, half of them under a copy at `very_high`, no
  stale cell.
- **Not zero, NACKF up.** The address was refused, there is no byte, and `finish()` stops
  the channel behind the enables.
- **Not zero, NACKF clear: the channel is late.** `settle_late_read()` runs, cold and out
  of line. RXDMAEN goes down, as 10.4.5 asks of an abort ("the application can first
  disable the peripheral in DMA mode"). The count is read ahead of any stop, since 10.4.5
  says a stopped channel's count "may not correctly reflect the remaining data transfers".
  With RXNE up the byte goes at `rx_len - remaining`; with RXNE down a beat is under way and
  the entry gives the count `late_beat_turns`, 16 reads of it, to fall. Then CCR.EN goes
  down, a store with no read-back, ahead of the reply. A byte still missing after that is
  `i2c_dma_fault`, never `i2c_ok`, and the opening's "After a failure" says what the buffer
  holds then.

**The cost on the on-time path is one register read and no wait.** In the release
listing a read on a channel loads the host's flag for it, tests NACKF, loads CNDTR and compares,
and does not test RXNE: the entry reads 300 cycles between the meter's stamps, 2 more than the
same entry with RXNE's test in those places, and a write's, which loads the flag and no count,
pays 1. A pump's last byte on the engined host pays the flag's test too. The late path, on
another ruler (two reads of SysTick around the body, not comparable with the stamps), is 401
cycles, and 663 when the 16 reads run out and the status says so (letter `C`, the same in
fifteen runs).

**A load makes a channel late by itself.** A load, here, is other DMA traffic. Letter `D`: the
host's channel at `high`, a level no program names (`arm_engines()` fixes it), the load's channels
at `very_high` above it on the same controller, each block a thousand beats, a word from one cell
into another, the blocks started again once all of them have run out. The figures are over fifteen
runs, reads of 1, 2 and 8, 750 each, on a 64 MHz core. Late is the count not at zero at the vector's
first read of it.

| load | late at 400 kHz, reads of 1, 2, 8 | late at 1 MHz |
|---|---|---|
| nothing else | 0, 0, 0 | 0, 0, 0 |
| a paced channel (a timer's update), a request every 64, 16 or 4 cycles | 0, 0, 0 | 0, 0, 0 |
| two paced, every 16 or every 4 | 0, 0, 0 | 0, 0, 0 |
| three paced, every 16 | 0, 0, 0 | 0, 0, 0 |
| three paced, every 8 | 750, 11, 0 | 750, 0, 0 |
| three paced, every 6 | 750, 0, 0 | 750, 0, 750 |
| three paced, every 4 | 750, 469, 0 | 750, 0, 0 |
| one copy (MEM2MEM) | 0, 0, 0 | 0, 0, 0 |
| two copies | 750, 0, 18 | 750, 0, 7 |
| three copies | 750, 16, 0 | 750, 0, 0 |
| three copies at `low`, `DmaCopyEngine`'s default | 0, 0, 0 | 0, 0, 0 |
| a paced channel every 8 and two copies | 750, 0, 0 | 750, 0, 133 |

The levels of a program's own channels are its to choose, and the row at `low` is what leaving the
copies at their default buys. Starting the three timers 1 to 3 turns of a delay loop apart takes
the 750 as low as 700 and the reads of two as high as 335, so a zero in a loaded row is what that
phase gave; why reads of one are late where reads of two are not is not established. No single
channel of either kind made one late: a copy is re-arbitrated between single transfers
(10.4.4). On a core at 16 MHz and at 2 MHz, 400 kHz on HSI16: 0 of 2250 reads with nothing else, and
under three copies 15 of 2250 each, all reads of one. Every one of the 99000 reads was exact, in
the vector, its channel stopped and no cell moved across 40 turns of a delay loop behind the
completion. No load here starves the channel outright, as the FMPI2C's does (the second list below).

**The control: the entry changed to store at the pump's position and stop nothing.** With the DMA
request taken away for the last byte (RXDMAEN held down), 20 of the 30 reads at each speed had the
last byte over the first and the last cell stale, every one `i2c_ok`, and all 30 left the channel
running. Under letter `D`'s loads, one run: 1013 reads of 6600 wrong under `i2c_ok`, none on a load
the table has at zero and none with the core at 16 or 2 MHz, most of them reads of two and eight with
the count at zero at the vector, behind a read of one that was right. That reads as a stray beat (a
beat the next DMA block's start takes with nothing on the wire, "A request a stopped channel never
served" below) carried from one tenure to the next; it was not isolated row by row.

**How near, polled.** The vector's line off, the DMA request held down until RXNE rises and
then let up, a masked poll dates the count's zero and STOPF in one tenure, 600 tenures a row, good
to a turn of the poll, at most 102 cycles. On 64 MHz STOPF came no sooner than 357 cycles after the
let-up at 400 kHz and 194 at 1 MHz. The count's zero came within 36 cycles with nothing else, one
channel or one copy, within 116 under two paced channels or three every 16, and as late as 7151 under
three every 8, 5117 under two copies and 7898 under a paced channel every 8 and two copies. RM0444
states no such bound, so these are what was seen and not a margin.

**What the silicon does with a stop**, letter `C`'s sweeps, fifteen runs:

- **The DMA request taken down just after it rises.** RXDMAEN up, then down 0 to 23 turns
  of a delay loop later, 7200 rows: the count at zero at the first read and the cell right, every
  one. No row caught a beat under way, so `late_beat_turns` rests on the arithmetic in its
  comment in `brio/stm32g0/i2c.hpp` and not on a beat seen (the second list below).
- **EN cleared against a beat, the DMA request up.** 7200 rows: the clear first with the byte still
  in RXDR 150, the byte in memory and the count at zero 6900, the byte in memory and the count
  still up 150, the byte lost none. The 150 with the count up are 10.4.5's warning, on the silicon.
- **A beat landing inside the entry.** The DMA request let up in the entry under 1 to 48 beats of
  three channels above it, so that the beat lands across the body, 192 reads a run at each of
  400 kHz and 1 MHz: all exact, none left running, a read of eight, a write of eight and a refused
  write whole behind them. Another 96 reads a run let up 0 to 23 turns ahead of the body read the same.
- **The DMA request taken away for the last byte.** Reads and write-then-reads of 1, 2 and 8 at
  100 kHz, 400 kHz and 1 MHz, 30 at each speed a run: every entry found the channel running and
  RXNE up, every byte was at its place, the requests behind them whole.
- **A byte nobody has.** RXDR read away in the vector ahead of the body, 20 reads a run:
  `i2c_dma_fault` every time, the channel stopped, the requests behind them whole. No correct
  program reads RXDR inside a tenure; the stage is what runs that branch.

**A DMA request a stopped channel never served is remembered, in one order: the stray beat.** A
stray beat is one the next DMA block's start takes with RXDMAEN clear and nothing on the wire, its
count one down. Letter `C`, over a byte in RXDR, 1500 rows of each order; the manual describes
neither case:

| the channel stopped first, then RXDMAEN up, then | a stray beat at the next block's start |
|---|---|
| RXDR read with RXDMAEN still up | 1500 |
| RXDMAEN down, then RXDR read | 0 |

A channel a load is holding is the other case: RXDMAEN down does not take its DMA request back.

| the channel held by a load, the core's order | moved a beat behind the load | a stray beat |
|---|---|---|
| RXDR read, RXDMAEN up, EN up | 1499 of the 1499 the load held | 0 |
| RXDMAEN down, RXDR read, EN up | 1500 | 0 |
| RXDMAEN down, RXDR read, EN down | 18 | 0 |
| EN down, RXDMAEN down, RXDR read | 11 | 0 |
| RXDMAEN down, EN down, RXDR read | 4 | 0 |
| `recover()` over the standing request | 9 | 0 |

The count is read before the order and again behind the load, so a row in the last four says the
count moved across a window with the clear inside it and not on which side of the store the beat
landed. So the entry takes RXDMAEN down first and EN last, and a beat let through in between reads
the same RXDR into the same cell.

### Refused writes, ES0418's band and the mechanism named (letters v, B and u)

**A refused write, position by position** (`test_stm32_i2c`'s letter `v`, on the self-link,
11 verdicts, ten runs of ten). I2C2 NACKs through its target byte control the
data byte the letter names; an address nobody answers is not acknowledged.
Nineteen rows - the address under writes of one, two and sixteen and under a 1+4
and a 2+4; a write of one, alone and as a 1+4; the first byte of two, of a 2+4 and
of sixteen; the second of the same three; the third of three and of sixteen, the
seventh and last of sixteen, the 200th and last of 255 - on PCLK and HSI16, at 100
and 400 kHz, each followed by a write of sixteen naming either mechanism, with no
`init()` and no PE cycle between: either would flush TXDR. Each is judged on
`status()`, the client's count and bytes, and the next request byte for byte with
its entries exact: 152 rows under `interrupt` and 152 under `dma`, a run.

| refused, under `dma` | rows in ten runs | right |
|---|---|---|
| the address | 400 | 400, `i2c_nack_addr` |
| a write of one | 160 | 160, `i2c_nack_data` |
| the first byte of two or more | 240 | 240 |
| the second | 240 | 240 |
| a later byte | 480 | 480 |
| a write of two, the address or either byte (counted above too) | 480 | 480 |

The 1520 rows under `interrupt` and the 380 on the engineless host are right too,
and every next request is whole. How the STOPF entry tells them apart, in three
cases:
- **The address refused.** The preload never left TXDR, so TXE is clear, and no
  TXIS rose (32.4.9), so nothing moved: on the pump `pos_`, under `dma` the
  channel's count.
- **A data byte refused, TXDR refilled.** TXE reads clear too, the channel or the
  vector having refilled TXDR behind the byte on the wire, and the count has moved.
- **A data byte refused, the channel not served yet.** The count stands, but the
  byte left: TXE is set. Eight rows beyond the 152 take TXDMAEN away just after
  `start()` to stage this one, and answer `i2c_nack_data`.

TXE alone fails the second case and the count alone the third: in a scratch build of
each, TXE alone got 0 of 24 first-byte rows right, and the count alone got all eight
starved rows wrong.

**Nothing of a failed request reaches the next one**, because `start()` flushes
TXDR ahead of every write half. A byte stays there through the NACK and the STOP:
the preload an address nobody answered, or the next byte a channel or the vector
loaded ahead of a refusal. With no flush the next write sends it first and the
NBYTES count drops that write's last: the letter's own control, a write of two by
the resource's verbs after a NACKed first byte, puts the channel's byte at the
client ahead of its own, and a scratch build with the flush left out fails the
next-request verdicts under both mechanisms. TXIS is not a second trap here, though
a refusal can leave it standing with no store to clear it (32.9.7, and the starved
rows leave it eight times of eight): `start()` stores the first byte before it arms
TXIE or TXDMAEN in one store, so a standing TXIS is gone before either can see it.

**ES0418 2.11.6's band, by name** (`test_stm32_i2c`'s letter `B`, 5 verdicts, ten runs of ten). The
STM32G071's sheet lists "Transmission stalled after first byte transfer": with the
first byte not in TXDR and written within two kernel cycles of its request, and
PCLK over the kernel clock between 1.5 and 3, the peripheral stalls until a PE cycle
(the STM32G071RB's section below). The G0B1's and the G031's sheets do not list it.
The letter runs HSI16 against PCLK at 44 MHz, a ratio of 2.75, where two kernel
cycles are 5.5 cycles of the clock the channel runs on (this family pins HPRE and
PPRE at 1); a tenure with no completion inside four times its wire time plus 3 ticks
is a stall, and a channel taken away after `start()` shows the letter sees one. Over
ten runs, at 100 and 400 kHz:

| writes on | tenures | stalled |
|---|---|---|
| the host's `dma`: 2, 16 and 255 bytes | 6200 | 0 |
| the host's `dma`: writes of one | 4000 | 0 |
| the host's `interrupt`: 16 bytes | 2000 | 0 |
| TXDR left empty by the resource's verbs, the channel on the whole run | 6200 | 0 |

Every byte of every row is at the client. **The last row is the erratum's own
sequence and it does not stall this die**, at this ratio: under 0.05 per cent at 95
per cent confidence (three over 6200). That says this die and this sequence, not why:
nothing here times a channel's first store against the 5.5 cycles, and on the
STM32F446RE, a core four times its APB's clock, the same sequence on a stream stalls
14 per cent of the time ([../stm32f4/fmpi2c.md](../stm32f4/fmpi2c.md)).
The host's preload makes the question moot for its own path on any part.

**What judges the mechanism named, `test_stm32_i2c`'s letter `u`.** An exact count of the host
vector's entries, a half of m bytes on the pump taking m (m - 1 TXIS or
RXNE, and the STOPF), a half on the engines the STOPF alone and no DMA
vector; and because one byte costs the pump one entry too, the channel's
memory address, zeroed with the channel stopped before each tenure, which
`DmaChannel::restart()` alone writes: naming this tenure's run afterwards
means the engine was started for it. Both identities, no tolerance. At
400 kHz and at 1 MHz, the same paths: a Request naming nothing on the pump,
a write and a read of two, 2 entries and no channel; `interrupt` on 64
bytes both ways, 64 entries; `dma` on a write of two, the channel started on its
second byte, the STOPF alone; a write of one, its preload, no channel; a read of
one, its channel; a register read of one and one, the preload and the receive
channel, the TC and the STOPF;
`dma` on a write and a read with no buffer, the pump's 0xFF and drain, 3
entries each. The refusal is judged on the engineless host with
the Request naming the client's own address, so anything on the wire would
raise ADDR at the client within 28 us (a START and nine periods at the
slowest rate letter `d` reads at this speed): over 400 us, no address match,
no entry on either vector, no BUSY.

### The peer bus (letters n..t and E)

The same two nodes carry a peer board running `twi_peer`, the suites' scriptable
target - an STM32F446RE, its I2C1 on PB8/PB9 (`ident` fw 0x0400) - beside I2C2's
taps, so this bench carries the self-link and the peer at once and the
suite runs both. Letters b..l, u, v, B, x and y (fourteen of them in `z`, `x` and
`y` run by name) skip only when the boot probe finds no self-link, and so do the
peer letters `t` and `E`, whose client is I2C2. The peer
letters, under their own all-key `w`, fail when nobody answers, so `z` runs with
the far board on its dark console, a program that stays off the bus. The two do
not disturb each other: the peer's command client answers 0x6B
alone, which no self-link letter sends, and I2C2 is released while a
peer letter runs, but for `t` and `E`, which arm it as the client the peer
writes to (0x42).

**The wire format is one command protocol shared by every architecture's
peer.** Here **one command is two tenures of the host
under test** - a write carrying the frame, then a read collecting the
answer - so the command channel is itself a measurement of this driver.
Ten of ten round trips, and `ident` names the peer's unique-ID word and
its `twi_peer` sanity byte.

**Every tenure shape against a real second chip.** A write, a read whose
bytes are the peer's own pattern byte-exact, and the combined
write-then-read - which the peer counts as **four address matches for
two tenures**, the repeated START seen from the far end exactly as the
self-link's letter `b` sees it from I2C2 - with the peer accounting
every byte, 12 received and 12 served. A write to 0x7A and one to the
general call are answered true and `i2c_rejected` by `start()`, and the
peer's client, answering the general call, takes only the write to its
own address that follows - one match, two bytes (letter `o`); on the
self-link the client armed for the general call matches nothing of the
two (letter `b`).

**The vocabulary is real statuses across two architectures**: a client
parked where nobody calls answers `i2c_nack_addr` both to a write and to
the empty request an address scanner sends, and a commanded refusal of
the third data byte answers `i2c_nack_data`. Commanded stretching is
priced against its own baseline - eight 8-byte tenures unstretched in
about 6 ms, one 8-byte tenure at 2 ms a byte judged at least 15895 us
(eight holds and two byte times, below, with this end's stopwatch on an
HSI16 1.75 % slow, DS13560 table 44's two rows), completing `i2c_ok`: the
controller simply waits, which is what flow control means.

**The rate asked, between two chips** (letter `q`): the write's SCL at
**950 and 859 thousandths** of 100 and 400 kHz in each of `w`'s three runs -
never above the rate and inside the quarter below it, which is what the
verdict judges; how far under is the peer target's stretch and the
request's own cost inside the reading. All three speeds carry a write and a
read byte-exact, Fm+ included - at **722..723 thousandths of 1 MHz**,
which is the far end's doing and not this controller's: the peer's
target is a 400 kHz peripheral that stretches every byte, so the verdict on
the Fm+ rung claims only that the kernel clock can produce it. **And
one target configuration serves all three rungs** on a target of this
family: a target's `speed` names the row its SDADEL and SCLDEL are
solved against and not a rate it generates (32.4.8), so a G0 target
solved for Fm+ is byte-exact on the Sm and Fm rungs too.

**The arbiter measured against a second chip.** Letter
`r` runs `I2cBus` (= `BusMaster`) over `I2cHost` with the peer answering:
four tenures queued come back in order with the NACK from an address
nobody answers delivered in its place, the sixth of six posted into a
four-deep queue is rejected on the spot, an idle bus votes for the sleep
and a busy one against it - `util/i2c_bus.hpp` and `util/bus_master.hpp`
exactly as they are written.

**And the wedge has a second signature when a foreign chip holds the
wire.** The self-link's letters `c` and `l`
measure a client of this same die holding SDA down: the silicon sees a
park and raises nothing (BUSY alone, no ARLO, no BERR), and the
arbiter's `i2c_timeout` at 20 ms is the whole answer. With the peer told
to hold SDA from its own GPIO for 300 ms, the same tenure comes back
**`i2c_arb_lost` in 0 ms, with SDA still low at the reply** - the host
reporting a wire code of its own where the other arrangement reported
nothing at all. What separates the two is a PE cycle before the START:
this letter's request runs at 400 kHz after commands at 100 kHz, and
the speed change cycles PE, which clears BUSY - measured under the
preemptive kernel below, where the same hold met at the speed in force
parks and times out and met after a speed change or a `recover()` loses
its address at once. Either way the requester is answered in its place, never
with silence and never with `i2c_ok`, at the arbiter's limit or sooner, and
the same arbiter carries the next tenure to `i2c_ok` once the line comes
back. That is a START written into the held wire; `start()` writes none: it
reads the wire first and answers `i2c_bus_busy` or `i2c_line_held` (the
paragraph before "Documents of record"), which the held-wire letter of the
preemptive suite accepts beside the codes above - its run is owed.

**Two controllers asked into one busy bus are both refused** (letter `s`,
ten runs). The third node is this board's I2C2, whose pads tap the same
bus: it opens a tenure nobody answers at about 2 kHz (4.7 ms busy), and
inside it this controller is asked for a tenure and the peer, told by
`arb` to wait for BUSY and a lead-in, asks its own host for one. Neither
writes a START: this controller's `start()` answers `i2c_bus_busy` inside
the call, the request made on SCL's falling edge so that the first look
at the wire reads a line low, and the peer's host answers `i2c_line_held`
(its block re-initialized after the ack and BUSY clear there, the line
low) - in ten rendezvous of ten, at either address order, every one
ending on the third node's own STOP, no arbitration lost. A START written
behind the busy bus is held (32.4.9) and released by the STOP: with both
controllers' STARTs held that way, a sampled trace of both lines (8 core
cycles a sample) put this controller's START **5.75, 2.0 and 0.75 us**
after the STOP at 100, 400 and 1000 kHz and the peer's within about 2 us,
the second controller seeing the first's START and going second, in
twelve rendezvous over the three rates - a START no host writes into a busy bus.
A live arbitration is in the second list below.

**A rate change on a busy bus sends the START into the other's tenure.**
TIMINGR is PE-gated (32.9.5), so a request at a rate other than the one
in force costs `I2cHost` a PE cycle - and PE = 0 clears BUSY (32.9.7), so
this controller forgets that another one holds the bus and the START
that follows goes out at once. Measured in letter `s`'s staging: a
request at 400 kHz or 1 MHz, made while the rendezvous tenure ran with
100 or 400 kHz in force, put this controller's START into I2C2's
tenure in eight stagings of ten in one sweep and in every single run
before it - I2C2 left mid-tenure with both lines low (BUSY, no STOPF),
the peer reporting a lost arbitration. A START requested at the rate
already in force waits behind the busy bus as 32.4.9 says, every time. The letter therefore
carries its commands at the rate it contends at; the driver has no answer
yet (the first list below).

**The wake from Stop, by another chip's address** (letter `t`). I2C2 -
the instance whose kernel is HSI16 and whose EXTI line 22 is direct - is
the client; the peer's `arb` writes four bytes to it 50 ms after this
board's own rendezvous tenure made the bus busy, and by then this board
is asleep. In Sleep first (the wake source proven in the shallower mode)
and then in **Stop 1**, the address wakes the core: the RTC on the LSE,
which is also the one-second backstop that never fired, reads the Stop
at **46..50 ms against 50 due** over `w`'s three runs (its unit 3.9 ms), and the
four bytes the address opened are taken whole, the peer's write
completing `i2c_ok` - the client stretched SCL through the wake. The
three conditions of 32.4.16 (HSI16 kernel, DNF 0, stretching on) are
the ones `wake_from_stop()` grants on, and HSIDIV is 0 at the fast rung
(ES0548 2.2.4).

**The far controller's STOP, one event behind the bytes** (letter `E`, five
rounds a run). The peer's `arb` writes six bytes at 100 kHz to I2C2 behind
this board's rendezvous tenure, and its program then initializes the same
instance as a target again; I2C2's vector logs each STOP event with the
address matches and the bytes taken when it came. The rendezvous, aimed at
an address nobody answers, raises none on I2C2 - a target's STOPF wants the
target addressed in the transfer (32.9.7) - and the peer's tenure raises
exactly one, behind the sixth byte, in 230 rounds of 230 (forty runs of
the letter and six of `w`), and in the 115 where it was counted BUSY was
down at both instances 2 ms later every time. What the letter judges is the
far host: with the peer's program initializing its target straight after
the completion, no STOP event came in 25 rounds of 25, BUSY standing at
I2C2 in all 25 and at I2C1 in 17
([../stm32f4/i2c.md](../stm32f4/i2c.md), "A tenure completes before its
STOP is on the wire").

**Two things a target of this family does that its tally must know**,
both measured from the peer's side and both a property of the target
rather than of the verdict counting it. First, **a target transmitter is
always asked for one byte more than the controller takes**: TXIS rises as soon
as TXDR empties, so while the controller clocks byte k the target has
already loaded k+1, and the byte standing in TXDR when the closing NACK
arrives never reaches the wire - 32.4.8's own `flush()` is what throws
it away, and an instrument that counts it reports nine bytes served
for eight clocked. Second, **the last data byte's stretch falls outside
the controller's own tenure**: a controller's write is over once its
last byte is in the shifter, so a target that holds SCL before every
data byte lengthens the tenure by N-1 holds and not N. The address match
is a stretch too (ADDR holds the clock exactly as RXNE and TXIS do), so
an instrument that spends its commanded hold at ADDR as well puts the
full N back inside the measured window - which is how 2 ms a byte
prices an 8-byte write at eight holds, 16 ms, plus the two byte times no
hold overlaps (the address and the first byte; every later byte shifts in
during the hold before the previous take, the block being one byte
deep), the floor letter `p` judges.

### The stack under the preemptive kernel (`test_stm32_rubato_i2c`)

Measured by `test_stm32_rubato_i2c`: `util/i2c_bus.hpp`'s arbiter
(pending depth 4, the per-bus timeout at 20 ms) over the engined
`I2cHost<1>` on PB8/PB9 (DMA1 channels 1 and 2, PCLK under the static
PLL at 64 MHz) inside Rubato, the preemptive kernel type, against the same
STM32F446RE `twi_peer`, while TIM14 posts to the highest of the suite's active
objects (together, the pack) every 97, 193 or 389 us
and its dispatch spins 300 or 3000 cycles - at 97 us x 3000, 48 % of
the core. Every letter runs once with TIM14 silent and six times under
it; **202 verdicts, green in three runs of `y`**. The pack, the command
channel through the arbiter and the letters are the I2C suites' shared body, whose header describes
them, and [platform.md](platform.md) places the suite among the
preemptive kernel's.

**Where a preemption can reach this host: before the START, never inside
a tenure.** `start()` writes the tenure's enables and then the one CR2
store that carries START, so a dispatch above the arbiter that lands in
it delays the START: a gap between tenures. Inside a tenure every byte
decision is the vector's, and a late vector is a held SCL (32.4.8,
32.4.9). Letter `x` counts it on 400 writes of 16 bytes on the engines:
`start()` takes 443 cycles with TIM14 silent, the suite's naming of the
mechanism (below) included; under 97 us x 3000 the interrupt landed inside
it once in one run of three and not at all in the other two, against the 28 that
independent ticks would give in each (400 x 443 / 6208). Nothing the thread does
after the START store, `start()`'s last register write with the engines armed
before it, can reach the wire: the tenure on the wire is the vector's from its
first bit.

**The tenure cycle appears to lock to the pressure's period.** Were the ticks
independent of the tenures, about 28 of each 400 would land inside
`start()`; one did in three runs. That reads as the loop of one tenure - the
write, its STOPF, the reply up the pack and the next request down -
settling at one phase of the tick's period, a phase at which a tick seldom falls
inside `start()`. The letter times no phase, so the lock is inferred and which
step of that loop would set it is not established. A program's
own periodic interrupt and its bus traffic may lock the same way, at a
phase its own path's lengths decide; the cost to the program is at most
one dispatch's length added to each tenure a tick meets, and nothing on
the wire.

**Every shape under `interrupt` and under `dma`, under every pressure as in the
control.** The shared body's Requests name no mechanism, so the suite names it in a
wrapper around `start()`: `dma` when either half carries two bytes or
more, `interrupt` otherwise. Letter `o`, at 400 kHz against one serve (the
peer's commanded turn as a target) counted to its last byte: the probe, reads of 1 (the pump, the byte taken
at STOPF) and of 2, 3, 8 and 32 (the receive engine), write-then-reads of
1+1 (both halves the pump), 1+2 (the written byte the preload, the read on the
receive engine) and 2+8 (the preload and both engines), writes of 1 (the
preload alone) and of 2, 3, 8 and
32 (the preload and the transmit engine) - every one `i2c_ok`, every read byte-exact, the
peer's count, sum and address matches exact (a write-then-read is two).
A shape's post-to-reply under pressure is the control's plus at most one
dispatch and the path behind it: the 32-byte write 827 or 828 us silent and at
most 884 under pressure, the probe 58 and at most 115, over three runs. Letter `p`: a read of 16,
a 1+4 and a write of 16 byte-exact at 100 and 400 kHz (the write of 16
at best in 1600 and 442 us against the wire's 1530 and 382), and the peer's
commanded stretch of 1000 us a byte priced from below - a read of 8 in
9868 to 9969 us against its nine holds, a write of 8 in 8244 to 8316 us
against its eight (the address's and one before every byte the peer
takes or gives, the write's last falling after its tenure), under the
20 ms timeout.

**The vocabulary under pressure, and a NACKed byte on the transmit engine.**
Letter `q`: a deaf client - the peer's client parked at twi_link's
`deaf_addr`, 0x5D - answers the probe and a four-byte write
`i2c_nack_addr` (TXE clear and the transmit channel's count unmoved), and the
probe of 0x5D `i2c_ok`; a write to 0x7A and one to the general call
answer `i2c_rejected`, the peer, answering the general call, matching
only the probe that follows; the third byte of six refused answers
`i2c_nack_data` - a write of six rides the transmit engine, so this is
the NACK named mid DMA block ("A refused write" above), its untransmitted
tail abandoned and counted - the peer reporting the refusal and two
address matches, the tenure's and the probe's after it; the last written
byte of a 2+4 refused answers `i2c_nack_data` with the controller let
go, the peer counting one address match for that tenure, one for the
probe after it and no byte served - no repeated START followed. The next
tenure is `i2c_ok` after each.

**The arbiter with three requesters of three priorities.** Letter `w`:
the suite's requester above the arbiter (20 write-then-reads of 1+6, the preload and the
receive engine, two outstanding), a requester below it (10 writes
of one byte, the preload), and in a pressure pass the preempting object
itself (8 probes posted from its tick): every reply `i2c_ok`, to its
requester, in its order - the upper requester's slot k complete and slot k+1
untouched at reply k, which Rubato makes exact because the requester
above the arbiter runs its reply inside the arbiter's own dispatch,
before the next waiting request starts - nothing rejected, no timeout,
the peer's tallies exact, in 6.2 to 7.8 ms a pass.

**The two signatures of the held wire are one mechanism: the PE cycle.**
Letter `h` has the peer hold SDA low for 60 ms. A tenure posted at the
speed in force parks behind the BUSY its own monitor saw and is answered
`i2c_timeout` by the arbiter at 20 ms (19946 to 20077 us from its
`start()`, 18 of 21 passes). In the other 3 a probe the preempting object
had posted first parked instead and timed out. The arbiter's
`recover()`, 32.4.6's PE cycle, cleared BUSY (32.9.7), and the arbiter then
started the held tenure, so its START went out at once into the held line
and lost its address's first one bit: `i2c_arb_lost`, 59 to 113 us from
its `start()` and 20021 to 20257 us from its post. The same tenure posted
at 400 kHz after the commands at 100 kHz costs `start()` a PE cycle
before the START (`apply()`, the step that writes the speed's TIMINGR,
which only PE = 0 lets through, and does nothing when the speed is the
one in force), and is answered `i2c_arb_lost` in 38 us,
every run. The peer-bus letter `r` above meets its hold
the second way (its request at 400 kHz after commands at 100): that is
the second signature, and the self-link's park the first. Under the
flood - after its first probe, one at a tick only when the suite's console
object has turned since the last, which on this core is most ticks: 180 to 722 a
pass, 547 to 550 of the 972 ticks at 97 us x 3000 - every request was
answered exactly once: while held `i2c_rejected` (the FIFO full),
`i2c_timeout` or `i2c_arb_lost`, after the release `i2c_ok`, or
`i2c_nack_addr` in the moment the peer's client was not yet back (3 of
18 pressure passes, one probe each); a request arrived in the arbiter's
draining window, between a timeout's `recover()` and the marker after
it, in 4 of 18 - the interleaving only a requester above the arbiter
can make. After the release the next tenure was `i2c_ok` and the arbiter
voted idle with nothing waiting, every pass. That is a START written into
the held wire; `start()` writes none: it reads the wire first and answers
`i2c_bus_busy` or `i2c_line_held` (the paragraph before "Documents of
record"), which the held-wire letter of the preemptive suite accepts beside
the codes above - its run is owed.

**Dark, everything at rest at the end** (letter `i`): every object idle, the arbiter's vote for the
sleep, no time event armed, TIM14 stopped, the host between tenures with
ERRIE alone and both DMA request enables clear, the transmit engine
holding nothing, BUSY clear and PB8 and PB9 reading high on their pads.
ES0548 2.10.2's spurious BERR counted 0 over the runs above.

## On the STM32G0B1CB

`test_stm32_i2c` and `twi_peer` build for WeAct's STM32G0B1CB board
([../boards/weact-g0b1cb.md](../boards/weact-g0b1cb.md)): the die is the
G0B1RE's and the LQFP48 bonds both links' pads (DS13560 table 12). The
self-link's second node, I2C2 on PA11/PA12, is wired on that board to
the USB-C connector's data lines and to no header pin, so the self-link
cannot be fitted and its letters skip on the probe's answer, and so do
the peer letters `s`, `t` and `E`, whose node is I2C2; the other peer
letters run over I2C1's PB8/PB9, the pair's wires.

THE PARTNER IS AN STM32H523CE (peer kind 0x0A, the pair header
`stm32g0_pair.hpp`'s)
running the stm32h5 `twi_peer` on its I2C1 (PB6 SCL, PB7 SDA at AF4),
11 cm of wire and 1.5 kOhm pull-ups. The `w` set ran green twenty
times of twenty. What this partner measures
that the STM32F446RE could not:

- **Fm+ against an Fm+ target.** The H523's I2C is an Fm+ peripheral
  whose target solves its delays for the row it is told, so letter `q`
  serves each rung on its own row: the write's SCL at 952 to 953, 866
  and 730 to 731 thousandths of 100 kHz, 400 kHz and 1 MHz, every byte
  exact both ways. Served on the Sm row, the same Fm+ write ran at 419
  thousandths: that row's SCLDEL stretches each byte the target
  acknowledges.
- **The stretch model against a crystal.** The H523's holds are counted
  on its 8 MHz crystal, so letter `p`'s 8-byte tenure at 2 ms a byte took
  16245 to 16254 us against the floor of 15895 (this end's HSI16 at its
  slowest).

THIS BOARD'S `twi_peer` AS THE STM32H5 SUITE'S TARGET
([../stm32h5/i2c.md](../stm32h5/i2c.md), "The STM32H523CE against an
STM32G0B1CB", twenty runs of twenty): for an STM32H5 host the peer
serves that suite's serve with what this I2C has - the row its delays
are solved for, a 10-bit OA1, OA2 masked whole with the general call,
the Fm+ drive on PB8, PB9 and the instance - and a host read from its
own I2C1, and refuses the rest with a report that says it never ran
(I2C4, the automatic clears, the CSI). Measured from that side: this
client at Sm, Fm and Fm+ on its own rows never stretched a 255-byte
write (the period the address phase's); a 10-bit OA1 of 0x2C5 answers
writes, reads and HEAD10R reads, ADDCODE 0x7A; with every address
acknowledged, the far host's sixteen reserved addresses never reached
it (one match, the legal address); and its hold of SCL for 60 ms and of
SDA for 200 ms are the held lines of that suite's letter `h`.

## On the STM32G071RB

`test_stm32_i2c`'s peer letters have run on the Nucleo-G071RB (DEV_ID
0x460, REV_ID 0x2000) with the Nucleo-G0B1RE as its peer, the roles of the
G0-to-G0 link exchanged. The self-link letters skip after the probe, as on
the G0B1RE. The suite as it stands today has not run here, and no verdict
count is claimed (the second list at the end).

**Table 165's column moves with the part, and the silicon says so.**
There is no I2C3 (`i2c_present(3)` false, `I2c<3>` does not compile), and
- the finding that matters - **this part's I2C2 has no independent
clock**: the header declares no `RCC_CCIPR_I2C2SEL_Pos`, so
`i2c_has_independent_clock(2)`, `i2c_has_smbus(2)` and
`i2c_wakes_from_stop(2)` are all false, and `smbus_probe()` - 32.9.6's
own question, a TIMEOUTR write that does not read back - answers **I2C1
yes, I2C2 no** where on the G0B1RE both answer yes. The wake line follows:
`i2c_exti_line(2)` is 0xFF here and 22 there. Letter `a`'s roster,
selector and wake-line checks are the reserve's statement for the part,
asserted at compile time for each part the suite builds for, and its SMBus
verdict asks the silicon.

**And the three refusals move with it.** The verbs that must refuse on an
instance without the independent clock - `kernel_clock()`, `timeouts()`,
`wake_from_stop()` - are put to I2C3 on a part that has one and to I2C2
on a part that has not, which is the same claim about the same column
asked of whichever instance is in it.

Read on this board from the peer letters: the three speeds byte-exact both ways, the
tenure shapes
with the repeated START counted from the far end as two address matches,
the whole vocabulary on the wire, commanded stretching at 2 ms a byte
costing eight holds and two byte times for a write of eight, and the kernel letter running `I2cBus`
with an `i2c_timeout` recovered and the next tenure `i2c_ok`.

ES0418's I2C items: **2.11.1** (the tSU;DAT floors) is the G0B1's 2.10.1
and is the driver's refusals, identical on both; **2.11.2** (a spurious
BERR) is the G0B1's 2.10.2 and letter `m` counts none; 2.11.3, 2.11.5 and
2.11.7 need the multi-master, NOSTRETCH-target and SMBus-target roles the
self-link carries, so they are not staged on this board. **2.11.6** (a transfer
stalled after its first byte, PCLK/I2CCLK between 1.5 and 3) is in reach of any
program on this part: I2C1 on HSI16 with the core at 24 to 48 MHz is inside the
band (PCLK is the core's rate on this family). The host answers it on its one
path, in the band or out of it: a write half's first byte is in TXDR before the
START, which is the sheet's first workaround, so the first clause cannot arise.
Letter `B` judges that path on the STM32G0B1RE, whose sheet does not list the
item. It has not run on this part (the second list at the end).

## On the STM32G031K8

`test_stm32_i2c`'s peer letters have run on the wire on the Nucleo-G031K8
(DEV_ID 0x466, REV_ID 0x1003) **in both roles**: this board hosting against
a Nucleo-64 running `twi_peer`, and this board running the peer while the
G0B1RE hosts. The suite as it stands today has not run here, and no
verdict count is claimed (the second list at the end). Nothing is compiled
out here for a package, unlike the SPI
suite's self-link: the LQFP32 bonds every pad of both links - I2C1's
PB8/PB9 and I2C2's PA11/PA12, which are the Nucleo-32's own A5 and A4 -
so this board asks the wire at boot like any other (`self-link probe:
SCL 0 SDA 0` with the peer link fitted) and its self-link letters
skip on that answer, claiming nothing. The suite builds as three group images on this
part (its groups line: the self-link's letters, the peer's, and `v`, `B`, `C` and `D`,
55.0, 28.1 and 38.1 KiB of the part's 64 in the flash).

**Table 165's column again, one part further down.** This part's I2C2
has no `RCC_CCIPR_I2C2SEL`, so - as on the G071 - it has no independent
clock, no SMBus and no wake, and `smbus_probe()` says so on the silicon:
32.9.6 forces TIMEOUTR to zero on an instance without SMBus, and every
instance the reserve's column grants it answers while every instance it
does not is forced to zero. There is no I2C3 here either, so the "must
refuse" verbs are asked of I2C2.

The timing arithmetic, ES0548 2.10.1's floors (4, 10 and 20 MHz for Sm,
Fm and Fm+) and the enable-protection rule - which on this chapter is
real, unlike the SPI's - all hold as they do on the LQFP64 parts. The
console is **LPUART1** on PA2/PA3 at AF6, for [clock.md](clock.md)'s
reason.

## Not covered yet

Driver gaps:

- **This chip as the bus's target, served from an active object, under
  the preemptive kernel.** A target whose bytes come from an object (its
  vector posting "the host reads" and leaving SCL held, a dispatch giving
  the byte) is the one place a held-off reader would stretch the clock;
  no util service serves a target that way (`I2cClient` is served from
  its vector), and the STM32F446RE's `twi_peer` has no `host_read` to read
  from this board's target (the STM32H523CE's has, which no letter here
  asks yet). Born with the first util target object.

- **No client engine parameters.** `I2cClient` has none, as `SpiClient`
  has none, and a pair waits for a device-shaped user. The target
  side of a DMA tenure is therefore not measured at all: letter `h`
  runs the host's two engines against a client on its byte pump, which
  proves the host's half and says nothing about the client's.
- **The Request is 7-bit**, as on every target - 10-bit addressing
  lives at the resource level and `design/i2c-bus.md` records that the
  arbiter's descriptor has no shape for it.
- **The general call as a host verb**: `start()` refuses address 0x00
  with every reserved address ([../design/i2c-bus.md](../design/i2c-bus.md));
  a broadcast is a feature of its own, born with its first user.
- **A tenure longer than 255 bytes is not a Request either**: the
  lengths are `uint8_t` on every target, so RELOAD is a resource
  feature and the suite drives it directly.
- **No SMBus task.** The host and alert addresses, the PEC and the
  time-outs are resource verbs; a `SmbusHost` with the protocol's own
  vocabulary is born with its first device.
- **A rate change while another controller holds the bus.** `start()`
  at a rate other than the one in force cycles PE for TIMINGR, which
  clears BUSY, and the START then goes out into the other controller's
  tenure (measured, the peer bus above). A fix could wait for BUSY
  first, bounded, as the vendor's library does before a blocking
  transfer (25 ms), or answer the request as lost to another controller;
  neither is chosen. On a bus with one controller the hazard cannot
  arise.

Implemented but not bench-verified:

- **The host's clock round over a client of its own instance**: letter F of
  `test_stm32_i2c` releases both I2C1 hosts, brings an `I2cClient` up on I2C1 and
  judges its TIMINGR, PE and OA1EN unmoved across a round to 16 MHz and back; it
  is written and has not run, and its runs on any G0 board would measure it.
- A wire that is not free answered by `start()`: letter c judges a request into a held SDA (the client's own pad) `i2c_bus_busy` with CR2 unmoved and no vector entered, the next after a PE cycle `i2c_line_held`, and a START parked by the resource's own verb answered `i2c_bus_busy` too; its run on any G0 board would establish them.
- `unstick()` reads the clock first and at every release: SCL low answers
  `i2c_unstick_clock_held` (util/i2c_bus.hpp), the pulses stopped and no STOP.
  No letter of this target holds the clock while `unstick()` runs; a partner's
  `twi_peer` stretching a byte (its `hold_us`) during the call would measure it.
- **The client's general call** (`general_call`, GCEN): written and read
  back, not taken on the wire - every brio host refuses address
  0x00, this chip's own and the peer board's. A controller that sends a
  general call would measure it.

- **The held request of an I2C.** `test_stm32_dma` letter `r` measures a
  released requester on USART1, SPI1 and TIM3 with no wire; an I2C's
  TXIS or RXNE stands only inside a tenure on a wire, so no letter there
  can raise one, and the claim that `init()`'s reset pulse withdraws
  it rests on what that letter measures of the other three requesters
  ([dma.md](dma.md), "A released requester holds nothing here") - the
  self-link's engined letters pass with the pulse in place. A
  tenure abandoned mid DMA block, then released and initialized again, would
  measure it.
- **I2C3** - present on the STM32G0B1RE, exercised in the family fixture and
  in letter a's refusals, but its pads carry no wire here.
- **The suite as it stands on the two smaller parts.** It is built for the
  STM32G071RB and the STM32G031K8 and today's verdict counts are the
  STM32G0B1RE's alone (198 and 35). Letters `u`, `v`, `C` and `D` and the figures of "Which engine"
  are measured on the STM32G0B1RE only; those letters on a self-link on those two
  boards, and `bench_stm32`'s letter `i` there, would measure them. The STOPF entry is the
  one host's on all three, and its late path has run on neither smaller part: their DMA1 is
  the same design (RM0444 10.3.1), seven channels on the STM32G071 as here and five on the
  STM32G031 (table 49), and nothing but that says it behaves alike. The suite's
  key `w` against a peer on each board, on the STM32G031K8 through its group
  images, would measure the rest.
- **A load on the second DMA controller.** The STM32G0B1RE's DMA2 shares the bus matrix with
  DMA1 and no arbitration, and letter `D` loads DMA1 alone. Copies on DMA2 in letter `D` would
  measure it.
- **A beat under way at the STOPF entry, and a load that starves the channel outright.** No row of
  letters `C` or `D` caught RXNE down with the count standing, so `late_beat_turns` is arithmetic,
  and a beat granted ahead of EN's clear and held past the reply is not excluded by a read-back
  here, the worst it can write on `i2c_ok` being the byte already there. By 32.4.7 a read of two or
  more under a load that never serves the channel stays stretched until the arbiter's timeout. A
  master holding the bus matrix across a beat, or letter `D` with a load past what the bus takes,
  would measure them; DMA2 above is the nearest candidate.
- **The stray beat on the other transports here.** Letter `C` asks it of I2C's
  receive; the SPI's does not remember one
  ([../st/spi_v3.md](../st/spi_v3.md), measured). A stage of the same orders
  on a USART's receive channel would say whether that peripheral does.
- **ES0418 2.11.6 on the part whose sheet lists it.** Whether the STM32G071RB
  stalls on TXDR left empty, and whether the host's path is clean there: letter `B`
  on a self-link on that board prints the first rate and judges the second. On the
  STM32G0B1RE the same letter reads no stall on either.
- **The two time-outs against the FMPI2C's reading.** Here a peer's 6 ms hold
  does not trip TIMEOUTA at a 4 ms limit, and TIDLE did not raise TIMEOUT on a bus
  idle for 2 ms against 50 us; on the FMPI2C a peer's 40 ms hold trips it at 25 ms,
  and TIDLE raises it at 51 us. The register file is the same and the limits are
  not. `test_stm32_i2c`'s letter `i` with the FMPI2C's own limits and hold would say
  whether the two dies differ or the limits do.
- **The HAL's column on the same wire as brio's.** The cost table's two
  columns were not taken in one session; a re-run of ST's library against the
  same client would put them on one wire.
- **The LQFP32's own self-link.** The STM32G031K8 bonds both ends of
  it (I2C1 on PB8/PB9, I2C2 on PA11/PA12), so the self-link
  letters are compiled there and probe for it at boot - but that board
  carries the peer link on the same two pads, the probe answers no, and
  I2C2 as a client has never run on that die. Two jumpers from CN3-11
  and CN3-13 to CN4-7 and CN4-8, with the peer wires off, would run
  them.
- **The target half of the PEC**, which table 176 makes "SBC = 1,
  RELOAD = 0, PECBYTE = 1" - the check rides target byte control, whose
  NBYTES the suite's pump does not re-arm.
- **The SMBus ALERT**, which needs a wire to an SMBA pad.
- **The last-resort sweep inside a tenure.** Letter `i`'s staged PECERR
  (on the self-link) is what takes the handler's last resort. Two of
  its promises are staged by no letter: ERRIE surviving it (an ARLO reported
  or a BERR counted by a tenure after it), and a flag that sets between the
  handler's read and the sweep - the TC of a write-then-read above all -
  served by the next entry instead of being disarmed or read away. The
  second needs the sweep to run in the middle of a tenure, which only a
  spurious BERR (ES0548 2.10.2, swept 0 times in a whole `z` run) or an
  SMBus flag makes it do, and a flag to land in the handler's few
  microseconds: a self-link letter raising an SMBus flag inside a
  write-then-read's write half, repeated until a TC lands there, would
  measure it.
- **The self-link roles on the STM32G071RB and the STM32G031K8**: the
  self-link letters - the own-address match, the NOSTRETCH
  target, 10-bit addressing both ways, the PEC, the time-outs, the wake
  from Stop, the whole stretching census, and with them ES0418's 2.11.3,
  2.11.5 and 2.11.7 - skip on those boards because their PB8/PB9 carry
  the peer link and the probe answers no (above). All are measured on
  the STM32G0B1RE.
- **Arbitration lost against a real second controller.** ARLO is
  seen on silicon (letter `r`'s wedge, held by the peer from its own
  GPIO), but a live race - two controllers driving addresses at once and
  the smaller byte winning - is not staged: two STARTs held behind one
  STOP serialized (the second sees the first's START and waits, 0.75 to
  5.75 us after the STOP against the peer's 2 us, the finding above), so a
  race wants one START committed inside the other's detection window, a
  fraction of a microsecond that nothing on this bench can aim. A peer
  whose START is released by software at a delay the DUT sweeps would
  measure it.
- **The filters' suppression itself.** A glitch needs a source on the
  net, and both ends of both wires are alternate functions with no third
  pad on either: a third pad on the net would stage it. The filters' effect
  on the timing is arithmetic and is measured.
- **ES0548 2.10.1's wrong sampling.** Reproducing it means a
  transmitter whose tSU;DAT is under one kernel period, a bit-banged sender
  on a pad of its own. The erratum is carried as the refusal it is instead.
- **SCL at a 2 MHz core.** A tenure there is paced by the controller's
  and the target's vectors on the one core (the 0.64 above), so the
  stopwatch times the software and not the clock; a timer capture of
  SCL's edges on a pad of its own would time it, and both ends of the
  wire are alternate functions. The rate is carried by the register
  instead - the 16 MHz rung's own TIMINGR on the same 16 MHz kernel.
- **The Fm+ drive's electrical effect.** With the drive on and off the
  measured SCL period reads 1248 to 1251 ns and 1240 to 1243 ns, under one
  per cent apart, printed and not judged; 8.1.1 makes the drive a pad
  property and the period is TIMINGR's, so what the 20 mA buys is the edge,
  which an oscilloscope on the pads would see and no instrument on this
  board can.
