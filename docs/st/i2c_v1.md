# I2C, version 1 of ST's block

This page is for a programmer who needs a device on an I2C bus - a sensor
read, a register written, several devices sharing two wires through the bus
arbiter ([design/i2c-bus.md](../design/i2c-bus.md) is the model) - or whose
chip answers on such a bus as a target. The block is ST's first I2C: one byte
of buffer, no byte counter, and transfers that advance by sequences of
software, a status register read and another register written, with SCL held
low until each is done. The STM32F4 carries it as I2C1 to I2C3. One driver,
`brio/st/i2c_v1.hpp`, serves every chip that carries it ([README.md](README.md)
says what a version is and how its description is proven). Section numbers 27.n
on this page are RM0090's; the other manuals hold the same chapter under other
numbers (the table in "Documents of record").

What a chip decides around the block - which instances it has, their
addresses, clock gates, bus clocks, interrupt lines, DMA requests, pads - and
what was measured on it is on the family's page, [the
STM32F4's](../stm32f4/i2c.md).

**No board has run this driver in this form: it has run on the block's model
alone** ("The suite" below). A figure on the family's page was measured on the
chip it names, with that family's own host over the same registers, but where
it says otherwise.

A program includes its family's `i2c.hpp` and writes the names that header
gives: `I2c<n>` is the instance, one function per register fact;
`I2cHost<n, pins, TxEngine, RxEngine>` the host task `util/i2c_bus.hpp` drives
(a task, in brio, is a driver layer with state of its own, served from its
peripheral's interrupts); `I2cClient<n, pins>` the target role. The manual's
controller and target are this page's host and client too.

The smallest use, a register read from a sensor behind the arbiter (the pads
and the vectors' names are the STM32F4's):

```cpp
constexpr brio::I2cPins bus_pins{
    .scl = {'B', 8, brio::PinFunction::af4},
    .sda = {'B', 9, brio::PinFunction::af4},
};
using I2cHw = brio::I2cHost<1, bus_pins>;
using Sensors = brio::I2cBus<I2cHw, P, 4, brio::BusPassThrough,
                             brio::ticks_from_ms<P>(20)>;

extern "C" void I2C1_EV_IRQHandler() {
    if (I2cHw::isr()) { brio::post<Sensors>(brio::TransferDone{I2cHw::status()}); }
}
extern "C" void I2C1_ER_IRQHandler() {
    if (I2cHw::error_isr()) { brio::post<Sensors>(brio::TransferDone{I2cHw::status()}); }
}

// In main(), after the clock task's init() and before the kernel runs:
if (!I2cHw::init(clock)) {
    // not even 100 kHz at the instance's bus clock: no bus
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
from one START to its STOP.

What decides correctness even there:

- **Pull-ups and pads.** Pull-up resistors on both wires are the board's; the
  two pads are named with the alternate-function numbers the data sheet gives
  for that instance. Where the pads' own pull-ups are all there is
  (`internal_pull_up` in the configuration), `init()` turns them on and does
  not wait: some 40 kOhm on a wire of 100 pF is above the input's threshold
  after some 5 us. A request made before that is refused, with no other
  controller on the wire: `i2c_bus_busy` where the lines rise while `start()`
  watches them, `i2c_line_held` where one is still low at the end. Let 20 us
  pass between `init()` and the first request.
- **`init()` after the clock task's.** FREQ, CCR and TRISE are computed from
  the bus rate the clock type claims, never read back from the hardware. On a
  chip still at its reset rate the bus runs slower than asked, and nothing
  refuses it.
- **Both vectors bound.** The host's `init()` enables the event line and the
  error line and states both as the program's to bind: the link step refuses
  an image that leaves one at the start-up code's default. The client's
  `init()` arms both lines too and states neither, so a program that brings a
  client up without binding its vectors is not refused.
- **The buffers.** A request's buffers are lent until the reply arrives
  ([design/kernel.md](../design/kernel.md), the loans). A half with a length
  needs its buffer: `start()` does not look, and the vectors would read or
  write through a null pointer.
- **The timeout.** The per-bus timeout given to the arbiter ends a tenure a
  wedged device holds in its middle, which raises no error on this silicon. It
  must sit above the longest legal tenure: the 20 ms here fits requests of
  some 200 bytes at 100 kHz, nine periods a byte, and a longer one or a device
  that stretches wants more ([design/i2c-bus.md](../design/i2c-bus.md)).
- **What the host refuses.** A speed the bus clock cannot make (`speed_ok()`
  says so beforehand), an address outside 0x08..0x77 and `dma` on a host with
  no engines are answered `i2c_rejected`, nothing on the wire. The address is
  more than tidiness here: a first byte of the form 1111 0xx0 goes out as a
  10-bit header, and the address phase ends on ADD10 and not on ADDR (27.3.3).
- **`start()` waits in its caller**, which behind the arbiter is the arbiter's
  handler: at least 5 ms (`stop_drain_us`) for the last tenure's STOP to leave
  the wire, then at least 100 us (`bus_free_us`) for BUSY to fall. A STOP takes
  about a bit, so the first is paid whole only when a target holds SCL after a
  tenure's last acknowledge; the request is then answered `i2c_timeout` with
  nothing on the wire, that STOP goes out when the target lets go, and the next
  request runs. Both waits are counts of polls at the core rate, no timer read,
  so a tickless program waits the same; a poll that costs more than the count
  assumes makes them longer, never shorter.
- **After a failure.** Every failed tenure leaves the host idle and the
  arbiter starts the next queued request; a retry is the requester's, by
  posting again. `i2c_timeout` from a tenure on the wire says no completion
  came inside the arbiter's timeout: the arbiter has already called
  `recover()`, which resets the block and writes its configuration again. That
  does not free a device holding the wire: if the next request fails the same
  way, `unstick()` (nine clock pulses and a STOP by hand) is the program's
  step, from main context, with no tenure in flight and with the counter its
  half bit is timed on running (SysTick on the STM32F4).
- **`i2c_dma_fault`**, under `dma` alone: a stream reported a transfer error,
  which wants a buffer no DMA master reaches. The buffer is void and the
  requester posts again, with no `recover()`.
- **A device whose read has an effect, under `dma`.** A read of three bytes or
  more ends by LAST ("The two mechanisms"). A stream held off from the last
  byte but one until the last is on the wire has that last byte acknowledged,
  and one byte more is clocked off the target; the reply is exact and
  `i2c_ok`. A device that pops a FIFO has lost a byte. Read it by `interrupt`,
  or two bytes at a time, if the program's DMA load can hold a stream for a
  byte's time.

**A wire that is not free is answered at once.** `start()` reads BUSY and both
pads before it writes the START. BUSY (27.6.7) rises on a START and on a line
low, and falls on a STOP. Standing, it is watched for at least 100 us, twenty
half bits of standard mode. Then:

| what the watch sees | what `start()` does |
|---|---|
| BUSY falls and both lines are high: this host's own STOP landing, or another tenure's | the START goes |
| BUSY stands, a line moves: another controller's tenure | `i2c_bus_busy` |
| BUSY stands, the lines still, one low: a target holding SDA, a held clock | `i2c_line_held` |
| BUSY stands, the lines still and high: a line that went low and back with no STOP | the block's software reset in place, counted in `unwedges()`, and the START goes |
| BUSY clear, a line low | `i2c_line_held` |

Nothing goes on the wire in the refusals and nothing needs recovering: on
`i2c_bus_busy` the request may be posted again, and on `i2c_line_held` freeing
the wire is the program's (`unstick()`, or the client's power). On a free bus
the check is one load of SR1, one of SR2 and one of each pad. `lines_high()`
offers the pad read to a program.

## Documents of record

| Parts | The chapter | Its registers | The errata sheet |
|---|---|---|---|
| STM32F405/407/415/417, F427/429/437/439 | RM0090 Rev 22, 27 | 27.6 | ES0182 2.10, ES0206 2.10 |
| STM32F446 | RM0390 Rev 6, 24 | 24.6 | ES0298 2.11 |
| STM32F411 | RM0383 Rev 4, 18 | 18.6 | ES0287 2.9 |
| STM32F469/479 | RM0386 Rev 6, 29 | 29.6 | ES0321 2.12 |

The STM32F413's sheet, ES0372, lists the same items as 2.11. Driver:
`brio/st/i2c_v1.hpp`, over the register description `brio/st/regs/i2c_v1.hpp`,
held against ST's headers and register files. The bus vocabulary above it is
`util/i2c_bus.hpp`. Test suite: `test/st/i2c_v1_suite.hpp`, one for every chip
that carries the block ("The suite" below).

## What the silicon does

**A transfer is a set of software sequences**, and SCL is low meanwhile (27.3.2
and 27.3.3). There is no clear register: the access that consumes a flag is
the one that moves the transfer on, so the driver's handler is written phase by
phase and not flag by flag.

| event | the flag | what clears it, and goes on |
|---|---|---|
| EV5 | SB: the START is out | SR1 read, the address written into DR |
| EV9 | ADD10: a 10-bit header is out | SR1 read, the address' low byte into DR |
| EV6, EV1 | ADDR: the address acknowledged, or this target's matched | SR1 read, then SR2 |
| EV8, EV3 | TXE: DR is empty | DR written |
| EV8_2 | TXE and BTF: the last byte is out | a STOP or a repeated START |
| EV7, EV2 | RXNE: a byte is in DR | DR read |
| EV4 | STOPF: a STOP seen by a target | SR1 read, then CR1 written |

SB, ADDR, ADD10 and the first empty DR behind ADDR hold SCL at once. TXE and
RXNE hold it only when they are served late, that is when the next byte is over
too and BTF is up.

**A read has a procedure per length** (27.3.3), because the acknowledge of a
byte is decided before the byte is read:

- One byte: ACK cleared before ADDR is, the STOP set right after; the byte
  lands on RXNE.
- Two bytes: POS set with ACK before the address goes out, ACK cleared after
  ADDR; BTF says both bytes are in, and the STOP goes before they are read.
- Three or more: RXNE until three remain, then BTF twice. The first clears ACK
  and reads the byte before the last two, the second sets the STOP and reads
  those.

In the two that wait for BTF the wire waits with them, so no handler is ever
too late. The chapter's faster path, the NACK and the STOP set on the RXNE
before the last, must be served inside one byte and is declined.

**Three registers and a rise time make the rate.** CR2.FREQ states the bus
clock in whole megahertz, and the block builds the data set-up and hold times
from it, a target's too: 2 to 50 MHz, from 4 MHz for fast mode (27.3.2,
27.6.2). CCR is the period: 2 x CCR bus periods in standard mode, 3 x CCR in
fast mode at duty 2, 25 x CCR at duty 16/9. TRISE is the longest rise of SCL in
bus periods plus one: at the end of that window the block looks whether SCL is
high, and stops its high phase until it is, so a rise longer than stated slows
the bus. The solver rounds CCR up: **a requested rate is a ceiling**. 400 kHz
comes out exact where the bus clock is a multiple of 1.2 MHz at duty 2 or of
10 MHz at duty 16/9.

**Three gates.** CCR, TRISE and the filters are written with PE clear alone
(27.6.8 to 27.6.10). CR1 is not written while START, STOP or PEC stands:
27.6.1 warns of a second STOP, START or PEC request. SR2 is not read with STOPF
up unless ADDR was seen (27.6.7).

**The STOP has no event for a controller.** STOPF is the target's. So a tenure
is complete here when its STOP is requested, about a bit before the condition
is on the wire, and the next `start()` waits for CR1.STOP to fall. A program
that needs the STOP out - to gate a clock, to sleep, to give the pads another
use - reads `Resource::stopping()`, or calls `release()`, which waits for it.

**BUSY watches the block's input**, which reads low while no pad is routed to
it (measured on the STM32F4), and a START waits for BUSY to fall. A block
configured before its pads comes up busy over an idle wire and never sends a
START. `init()` hands the pads over first and pulses SWRST after them, 27.6.1's
verb for a BUSY that stays.

**A START that waits stays asked for** (27.3.3), and only PE or SWRST takes it
away. `start()` writes none into a bus that is not free ("A wire that is not
free", above).

**After the STOP the block keeps its settings.** OAR1 has no enable bit and
zero is an address: a block that was never given one answers address 0, the
general call, while ACK is up. Another controller's general call would then be
acknowledged and SCL held at its ADDR until the next `start()`. So the host
ends a tenure with ACK down: where a read ends by a stream, is refused or loses
the arbitration, ACK falls in the store that asks for the STOP or right before
the end. A program that raises ACK through the resource between tenures has the
call answered, and `start()` clears what it left.

**A target holds the clock** from its address match until ADDR is cleared, and
at each byte served late. With NOSTRETCH a byte not in DR in time goes out as
the one before it, and a byte not taken is lost, both under OVR (27.3.4). **A
target transmitter is asked for one byte more than the controller takes**,
because DR empties into the shifter before the acknowledge: what stays inside
goes out first in the next read. `flush()`, a PE cycle, drops it, and is owed
at the close of every read.

**Errors** (27.3.4, 27.6.6). AF: a byte refused, the STOP still the
controller's to send. ARLO: the lines already released, the block a target. In
controller mode BERR changes nothing on the wire. TIMEOUT is SMBus's: SCL low
for 25 ms, or stretched past 10 ms by a controller or 25 ms by a target. All
seven error flags fall by a zero written to them, and a one leaves a flag
alone, so a clear that writes ones everywhere else loses nothing raised
meanwhile.

### The errata

The same six items are in every sheet of the table above; the numbers are
ES0206's.

| what goes wrong | item | the driver's answer |
|---|---|---|
| a spurious BERR in controller mode, the transfer unharmed | 2.10.1 | cleared, counted (`spurious_bus_errors()`) and never an answer; a client's BERR is reported |
| SMBus not fully supported: an invalid byte or command cannot be refused | 2.10.2 | none: the protocol above, with the alert or host notify, is the program's |
| no START comes out after a misplaced STOP | 2.10.3 | the workaround is SWRST, which is what `recover()` does: the arbiter's timeout brings the bus back |
| the set-up time of a repeated START violated between 88 and 100 kHz, when SCL is stretched or rises in more than 300 ns | 2.10.4 | `repeated_start_setup_at_risk(speed)` says so; fast mode, or a slower standard mode, is the program's to choose |
| a target with NOSTRETCH sends a byte late and wrong with no OVR | 2.10.5 | the client stretches unless told otherwise |
| the rise times violated on a bus above ((VDD + 0.3) / 0.7) V | 2.10.6 | a board's fact |

## The silicon's offer, and what the host takes

| offer (section) | taken? | why |
|---|---|---|
| the first two bytes behind ADDR (EV8_1, 27.3.3) | yes, under `interrupt` | DR empties into the shifter at once, so the entry that clears ADDR loads both: a write of one or two, and a register index, cost no interrupt for a byte |
| the repeated START asked for while the last written byte shifts (27.3.3) | yes | the block turns the bus around with no stretch of the host's. A byte written into DR behind the request keeps BTF down, which would otherwise hold the vector until the START is out; the address replaces it |
| START withdrawn when that last byte is refused (27.6.1) | declined | it is a write of CR1 with START standing. The repeated START goes out and is answered with the address, the write bit and a STOP: one address byte more on the wire, only when a device refuses a byte |
| the STOP asked for at the last byte's TXE (27.3.3) | declined | no event would mark the end; the write ends at BTF |
| the event interrupt between tenures | declined | BTF stands until the STOP is on the wire, and a level holds the vector. ITEVTEN is up from `start()` to the completion alone, and down while a stream carries a phase |
| ITBUFEN | only while the byte pump wants TXE or RXNE | BTF carries the ends of a write and of a read |
| the DMA requests, with LAST (27.3.8) | yes, two engine parameters | the program names the mechanism per request; a read of two takes none ("The two mechanisms") |
| the noise filters (27.3.5) | offered, `I2cHostConfig::filter` | the reset state unless the program asks; refused on a chip whose block has no FLTR. `digital_filter_max()` is table 122's advice |
| 10-bit addresses, the general call | the resource's and the client's | a Request's address is seven bits |
| SMBus: the mode, the alert, the PEC | the resource's | no Request asks for them |

## Types and verbs

**The resource**, `I2c<n>`: `bus_clock()`, `reset()`; `timing()`, which clears
PE and leaves it down, `filter()`, `addresses()`; `enable()`, `disable()`,
`enabled()`, `pe_cycle()`, `software_reset()`; `start()`, `starting()`,
`stop()`, `stopping()`, `ack()`, `acknowledging()`, `pos()`,
`acknowledge_as()` (ACK, POS and a START or a STOP in one store), `general_call()`,
`no_stretch()`; `smbus()`, `alert()`, `pec()`, `pec_transfer()`,
`pec_pending()`, `pec_value()`; `dma()`, `data_address()`; `data()`,
`status1()`, `status2()`, `flag()`, `busy()`, `host()`, `transmitting()`,
`second_address_matched()`, `general_call_matched()`, `smbus_host_matched()`,
`smbus_default_matched()`; the clearing sequences `clear_addr()` (which returns
SR2), `clear_stopf()`, `clear_errors()`; `event_interrupt()`,
`buffer_interrupt()`, `error_interrupt()`, and `control2()`, the whole of CR2 in
one store; `holds_target()`. The constants `number`, `event_irq`, `error_irq`,
`has_filter`. `filter()` and `addresses()` answer false and write nothing where
the chapter forbids what is asked. These are register accesses for setup, or
for the one task that owns the instance; none waits, and `pe_cycle()` alone
masks interrupts, for nine accesses.

**The host**, `I2cHost<n, pins, TxEngine = NoDmaEngine, RxEngine =
NoDmaEngine>`:

- `Request`: `addr`, `tx`, `tx_len`, `rx`, `rx_len`, `reply`, `speed`
  (standard mode unless it names `fast_400k`; the block has no Fast-mode Plus)
  and `engine` (the interrupt unless it names `dma`). One request is a write, a
  read, a write then a read behind a repeated START, or, with both lengths
  zero, the empty probe.
- `init(clock, config)`: main context, after the clock task. The `I2cHostConfig`
  holds the duty, the wire's two rise times, the filters and
  `internal_pull_up`. False when standard mode cannot be made or when a filter
  is asked of a block that has none.
- `start(r)`, the arbiter's call: false when the wire moves, true when the
  request is already over and `status()` holds the answer.
- `isr()`, `error_isr()`, `dma_isr()`: the bodies of the event line, the error
  line and both streams' lines. Each answers true on the tenure's end.
- `recover()`: the streams stopped, SWRST, the configuration again.
  `unstick()`: the pulses a held SDA took, 0 when nothing holds it, or
  `i2c_unstick_short`, `i2c_unstick_clock_held`, `i2c_unstick_untimed`
  (`util/i2c_bus.hpp`).
- `speed_ok()`, `scl_hz()`, `timing_of()`, `reference_hz()` (the bus clock),
  `idle()`, `lines_high()`, `digital_filter_max()`,
  `repeated_start_setup_at_risk()`, `spurious_bus_errors()`, `unwedges()`,
  `claim_smba_pad()`, `release()`, `has_dma`.

**The client**, `I2cClient<n, pins>`: `init(clock, addresses, config)`, or
`init(clock, addresses, no_stretch)`; `addressed()`, `answer_address()` (true
when the controller reads), `second_address_matched()`,
`general_call_matched()`; `data_ready()`, `take()`; `data_wanted()`, `give()`;
`acknowledge()`; `stop_seen()`, `host_nacked()`, `overrun()` and their clears;
`flush()`; and `service()` and `error_service()`, one `I2cClientEvent` a call
with the flag consumed; `host_reads()`; `release()`. `init()` arms every
interrupt of the block. A client is a protocol and the protocol is the
application's, so this half decides nothing.

**The arithmetic** is `constexpr`: `i2c_timing_for()` solves the three
registers for a speed, `i2c_scl_hz()` prices them, `i2c_digital_filter_max()`
is table 122, `i2c_repeated_start_at_risk()` the erratum's window. The
chapter's own examples are held at the bottom of `brio/st/i2c_v1.hpp`, checked
at every build.

## The two mechanisms

The host moves a tenure's data by the mechanism the request names, and never
chooses by itself. Under `interrupt` one entry of the event vector moves one
byte; under `dma` two streams do. Interrupts per tenure, the event vector's
and, under `dma`, the streams' behind the plus sign:

| tenure | `interrupt` | `dma` |
|---|---|---|
| probe | 2 | 2 |
| write of 1 or 2 | 3 | 3 + 1 |
| write of N, from 2 | N + 1 | 3 + 1 |
| read of 1 | 3 | 2 + 1 |
| read of 2 | 3 | 3 |
| read of N, from 3 | N + 1 | 2 + 1 |
| write of 1, read of 1 | 5 | |
| write of 2, read of 1 | 6 | |
| write of 3, read of 5 | 10 | 5 + 2 |
| write of 3, read of 2 | | 6 + 1 |

The suite counts these on the model. What an entry costs the core, and from
which length `dma` costs it less, is measured on the family's page: from three
bytes on the STM32F4. A stream is this host's alone
([../design/dma.md](../design/dma.md)). Both arm at the level of a channel that
only slows its transfer when starved, which that page defines: a late stream
leaves BTF up and SCL low, and loses no byte.

**The end of a write** is BTF under either mechanism: the stream's completion
takes the requests off and lets the event vector wait for the last byte.

**The end of a read** under `dma` is the receive stream's completion. Every
byte is in memory by then, and a completion served late holds the bus with no
byte clocked past the refused one. LAST has the block refuse the byte that
follows the stream's taking of the last but one (27.3.8). For a read of two
that would be the first byte, and a stream a little late there would let a
third in, so a read of two takes the chapter's own procedure on the event
vector, at the same number of interrupts. A read of one has its ACK cleared
before the address, as 27.3.8 asks.

**A refused last byte before a repeated START.** The refusal finds START
standing, and CR1 must not be written. So the host waits for the repeated
START, answers it with a void write, the address and a STOP, and then reports
`i2c_nack_data`. An arbitration lost at that place ends the same way,
`i2c_arb_lost`.

**A stream's transfer error.** A write is ended by its STOP. A read must refuse
a byte first: behind an acknowledged byte the target drives the next one's
first bit, and where that is a zero it holds SDA and no STOP can be made. So
the host clears ACK, reads what stands and sets the STOP at the next byte,
which was refused; near the end, where LAST may have refused the last byte
already, it asks the stream's count and, two bytes from the end, waits one bit
in the handler to tell the two cases apart. The tenure answers `i2c_dma_fault`.

## Under a dynamic clock

A host or a client whose program uses a `DynamicClock` must be among that
clock's users, or its `init()` does not compile.

- **The host** answers busy to `prepare()` while a tenure is in flight and while
  its STOP is still to leave. At the commit it solves both speeds again and
  writes the one in force, a PE cycle on an idle bus. A speed the new rate
  cannot make is refused per request from then on. When a crystal fails,
  `fail_over()` ends a tenure in flight, and `clock_lost()` tells the program
  once to post `clock_lost_status` to its arbiter.
- **The client** follows with FREQ alone, the one field a target's timing
  depends on (27.6.2 puts no condition on PE on it), written with the block up:
  no flag, address or setting moves and a tenure under way goes on. It answers
  ready always, and `serves()` refuses at compile time a clock with a rate
  outside FREQ's window. Between the switch and the commit FREQ still states
  the old rate, and a byte moved then has the old rate's set-up and hold times.

A host or a client that does not hold its instance - never brought up,
released, or a host on an instance configured as a target - answers ready and
is left alone, so one clock can list both roles.

## How to use it

**A wire whose edges are known**, and the other duty. An excerpt in the
smallest use's setting, its `init()` replaced:

```cpp
if (!I2cHw::init(clock, {.duty = brio::I2cDuty::ratio_16_9,
                         .standard_rise_ns = 400, .fast_rise_ns = 120,
                         .filter = {.analog = true, .digital = 1}})) {
    // no 100 kHz at this bus clock and rise time, or no filters on this chip
}
```

**The DMA engines.** An excerpt, the engined host in the place of `I2cHw` and
an arbiter of its own in the place of `Sensors`; the two I2C vectors are bound
as above. The streams and their vectors are the STM32F4's I2C1's:

```cpp
using Engined = brio::I2cHost<1, bus_pins, brio::DmaTxEngine<1, 6, 1>,
                              brio::DmaRxEngine<1, 0, 1>>;
using Memories = brio::I2cBus<Engined, P, 4, brio::BusPassThrough,
                              brio::ticks_from_ms<P>(20)>;
static_assert(Engined::has_dma);   // or `dma` is answered i2c_rejected at run time

extern "C" void DMA1_Stream6_IRQHandler() {
    if (Engined::dma_isr()) { brio::post<Memories>(brio::TransferDone{Engined::status()}); }
}
extern "C" void DMA1_Stream0_IRQHandler() {
    if (Engined::dma_isr()) { brio::post<Memories>(brio::TransferDone{Engined::status()}); }
}

// In main(), before Engined::init(): the controller, once for all its drivers.
brio::Dma<1>::init();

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
are the program's, the byte taken and the byte to give. TXE stands behind a
read's last byte until the refusal is flushed, so the buffer interrupt goes
down when the program has nothing to give:

```cpp
using Peer = brio::I2cClient<2, peer_pins>;
extern "C" void I2C2_EV_IRQHandler() {
    switch (Peer::service()) {
        case brio::I2cClientEvent::byte_received: store(Peer::take()); break;
        case brio::I2cClientEvent::byte_wanted:   Peer::give(next()); break;
        default: break;
    }
}
extern "C" void I2C2_ER_IRQHandler() {
    if (Peer::error_service() == brio::I2cClientEvent::nacked) {
        Peer::flush();   // the read is over: drop the byte loaded behind the last
    }
}

// In main(), after the clock task's init():
if (!Peer::init(clock, {.own = 0x42})) {
    // a bus clock outside 2 to 50 MHz, or an address of more than seven bits
}
```

A late event vector can find a read's refusal beside the next match, and then
`service()` answers `nacked` itself: a program whose vectors may be late calls
`flush()` there too. That `flush()` cuts the tenure already matched, whose
`addressed` is then never told: its controller sees a written byte refused, or
ones for the bytes it reads, and has to ask again. **`give()` belongs inside a read tenure alone**: a byte
written into DR outside one wedges the next read, SCL low and no flag up
(measured on the STM32F4).

## The suite

One suite judges the driver for every chip that carries the block,
`test/st/i2c_v1_suite.hpp`. It is written against the block's description, the
manual's and the registers', and it asks nothing of the core that runs it: the
block holds SCL until software has served it, so bytes, flags and their order
are the same on any core; a time is judged in the bus clock the block divides,
with its bound worked out beside it, and what an operation costs the core is
printed and fails nothing. **No board has run it: it has run on the block's
model only.**

Its bus is two instances of one chip on two wires, the first the host and the
second the client. A letter is one group of verdicts, and on a board one
command key of the console:

| Letter | What it judges |
|---|---|
| `a` | every instance, no wire: the reset values, every writable bit, the clock gate and the reset |
| `b` | what each verb of the resource writes, and what each refuses |
| `c` | the clock on the wire: CCR in its three shapes, timed |
| `d` | the host's shapes under each mechanism, byte for byte at the far end; the vector entries of a 255-byte write are printed |
| `e` | every status of a refusal: the address, each data byte, the last one before a repeated START, and the request behind each; what `start()` refuses of a request |
| `f` | arbitration lost at each place, a START and a STOP inside a byte |
| `g` | the seven-bit address against all the others, the second address, the general call, ten bits in both roles |
| `h` | who holds SCL, and when, at both ends; every byte with a client late at every event |
| `i` | NOSTRETCH: the overrun, the underrun, a byte in time |
| `j` | `service()`'s events in their order, a frame that breaks, a low of SCL shorter than the digital filter |
| `k` | a wire somebody holds: what `start()` answers, `recover()`, `unstick()` and its codes |
| `l` | a STOP the wire holds back: `start()`'s bound, `prepare()`, `fail_over()`, `release()` |
| `m` | two controllers on one bus |
| `n` | SMBus: the time-outs, the default addresses, the alert, on a third wire where the desk has it |
| `o` | SMBus: the checksum, sent and checked by both ends |
| `p` | `commit()`, `prepare()`, `fail_over()`, a second `init()`, and what `release()` leaves |
| `q` | a stream that fails on the bus, in a write and in a read: `i2c_dma_fault`, both lines let go, the next request exact |
| `r` | the engines beside copies on other streams, every byte exact |

**On a PC** the wires, the DMA and the interrupts are simulated too, and the
model of the block (`brio/host/sim_i2c_v1.hpp`) drives and reads both lines bit
by bit. It is written from the manual, and its opening comment says what it
chose where the manual is silent and which of those choices are switches: the
suite passes with each switch either way. The model lists each rule of the
manual the driver breaks on the way, and one is a failure. The suite runs with
engines and without, at several core speeds, and on slow wires, charged by the
pads' own pull-ups, so that each line rises in its own time. Beside the letters
the program stages what no board can: a stream that fails at a beat of the
test's choice or is held off, a vector as late as the test likes, a bus error
out of nothing, a START that does not come out until SWRST, a crystal that
fails at any cycle of a tenure. What this proves is the driver against the
description, not the silicon.

The suite's own strength was measured by breaking the driver on purpose: of
159 changes, each in a place a person gets wrong, nine are refused by the checks
the driver's header makes of itself, the suite and those cases tell 143, and the
other seven make no difference there. Four change nothing a program meets: the
RCC's reset at `init()`, where SWRST follows; a speed the clock cannot produce,
whose old row stays; a status set before a tenure has one; LAST beside the clear
ACK of a read of one. The other three keep an order whose harm the model does
not show: the DMA requests off before the stream is stopped, where one store
takes them off a few accesses later; the byte `request_restart()` does not write
behind a START already leaving; and the client's SWRST once its pads are routed,
where the model takes the two pads' rise for a STOP and lets BUSY fall.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_i2c_v1)
build-cmake/host/test_st_i2c_v1
```

**On a board** the suite is the application `test_st_i2c_v1` of the family's
project. It wants two jumpers, SCL to SCL and SDA to SDA between two instances,
and no resistor: the pads' own pull-ups carry standard mode, and the letters
say that they skip fast mode. They are the nets `scl` and `sda` of the board's
table of wires (`test/st/nets_stm32f4.hpp`), and on the STM32F429I-DISC1 two
jumpers put in for this suite. SDA's jumper must not be the longer one: where
SCL was held, the block lets it go one set-up time behind SDA. A third jumper,
`alert` in the table, carries the SMBus alert; it joins two other nets, so it is
put in for this suite alone, and without it the last verdict of `n` is
skipped. `brio flash` writes it, and
`brio run <board> z` runs every letter and counts the verdicts.

**What it leaves out**: the costs; a second chip at the far end, which the
families' `twi_peer` gives the preemptive suites; the arbiter, judged on its
own; the clock switch of a real `DynamicClock`, whose verbs letter `p` calls
with the clock standing still; a stream held off at a read's last bytes, which
the PC alone stages.

## Not covered yet

Driver gaps, each with its reason:

- **The byte more that a read of three or more clocks** when its stream is late
  at the last byte but one ("What decides correctness even there"). 27.3.3's
  own procedure for the last three bytes behind a stream of N - 3 would close
  it, at two more interrupts on every such read.
- **10-bit addressing and the general call in a Request**: the shared Request
  has a 7-bit address on every target, and `start()` refuses address 0x00
  ([design/i2c-bus.md](../design/i2c-bus.md)). The resource and the client have
  both.
- **The SMBus as a protocol**: the PEC, the addresses, the alert and the
  time-outs are the resource's verbs; a task with the protocol's vocabulary is
  born with its first device, and the block is not a full SMBus one (2.10.2 of
  the errata).
- **A client on the DMA**: `I2cClient` has no engine slots. A program moves a
  target's data on the DMA through the resource.
- **A target served from an active object.** A handler that posts "the
  controller reads" and leaves SCL held until a dispatch gives the byte: no
  util service serves a target that way.
- **The host and sleep**: the host takes no part in the power manager's vote,
  so a program must not stop the bus clock with a tenure in flight. No version-1
  block wakes a chip.
- **`release()` with a STOP held back past its bound** disables the block all
  the same, and that STOP never goes out. Nothing reports it.

Implemented, not bench-verified:

- **This driver, on any board.** The suite on two jumpers would run it. What
  the manual leaves open, and a board would settle first: whether a target that
  refused its last byte is told the STOP, whether an address that matches with
  ACK down raises ADDR, and whether a START asked for outlives a lost
  arbitration. The letters print each answer and pass on either.
- **Address 0 at a host's block.** With ENGC down the manual has "Address 00h is
  NACKed" (27.6.1), and OAR1, which has no enable, holds 0 (27.6.3): which of the
  two wins is not said. The model takes the match, and a host's tenure leaves ACK
  down, so the host does not depend on the answer.
- **A transfer error ended on the wire**: judged on the model alone. The
  suite's letter `q` stages it.
- **Both roles' round under a real clock switch**: the verbs are judged with
  the clock standing still.
- **The analog filter against a glitch**: it wants an instrument on the wires.
- **The errata**: none has been reproduced with this driver.
