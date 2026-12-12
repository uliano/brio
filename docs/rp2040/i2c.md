# I2C (RP2040)

This document is for a programmer who has an I2C device on an RP2040 -
a sensor, a converter, an EEPROM - and wants to talk to it through the
bus arbiter ([design/i2c-bus.md](../design/i2c-bus.md) is the model),
or who wants this chip to answer as a client on someone else's bus.
The chip's two I2C peripherals are Synopsys's DW_apb_i2c, so the driver is
written once in the IP stratum (`brio/dw_apb_i2c/`) and this stratum
supplies the chip's part and the public names: `DwApbI2c<n>` the
instance, `I2cHost<n, pins, ...>` the host `util/i2c_bus.hpp`
drives, `I2cClient<n, pins>` the client role. The arbiter, `I2cBus`,
is an active object (a component of a brio program with its own event
queue, served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)): other active
objects post it requests, it runs them one tenure at a time on the host - a tenure
being one START to its STOP - and replies to each.

The smallest use, a register read through the arbiter:

```cpp
constexpr brio::I2cPins pins{.scl = 13, .sda = 12};
using Bus = brio::I2cHost<0, pins>;
using I2c = brio::I2cBus<Bus, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(20)>;

if (!Bus::init(clock)) {
    // no bus: a clock under 2.7 MHz, or the peripheral did not come up
}

Bus::Request r{};
r.addr = 0x48;
r.tx = brio::lend<brio::Lease::reply>(reg);   r.tx_len = 1;    // the register
r.rx = brio::lend<brio::Lease::reply>(value); r.rx_len = 2;    // then its value
r.speed = brio::I2cSpeed::fast_400k;
r.reply = brio::reply_to<Sensor, brio::I2cDone>();
brio::post<I2c>(r);

extern "C" void isr_i2c0() {
    if (Bus::isr()) { brio::post<I2c>(brio::TransferDone{Bus::status()}); }
}
```

An excerpt: it assumes the program's platform `P`, its clock task's tag
`clock`, `static uint8_t reg[1]` and `static uint8_t value[2]`, and an
active object `Sensor` that handles `I2cDone`; `init()` runs in `main()`
and the post in one of `Sensor`'s handlers.

Line by line: `pins` names I2C0's SCL and SDA pads, GP13 and GP12, which
table 279 gives the instance (a pin it does not give does not
compile); `Bus` is the host over I2C0; `I2c` the arbiter over it
- four requests able to wait while one is in flight, `BusPassThrough`
the failure policy (a failed request is answered to its requester as it
failed, never retried), and a 20 ms timeout after which
a tenure that never completed is answered `i2c_timeout` and the host
recovered (a request of 255 bytes is 23 ms of wire at 100 kHz, 5.8 ms at
400 kHz, so the figure must exceed the program's longest request at its
speed) - listed like any active object in the program's `Tenuto`, the
cooperative kernel ([../design/kernel.md](../design/kernel.md));
`init()` takes the clock task's tag ([clock.md](clock.md)) and solves
the three speeds' SCL counts from clk_sys; the request writes one byte
(the register's address) to the device at 0x48 and reads two back in
the same tenure, at 400 kHz, and names `Sensor` as the active object
that receives the `I2cDone` reply; `isr_i2c0` is I2C0's handler under
the pico-sdk's name, and it tells the arbiter when the host's tenure
completes.

What decides correctness even there. The bus needs external pull-up
resistors on both wires: the pads take the internal pull-up the chapter
asks for, and that does not do the pulling. The request lends its buffers
(`brio::lend<Lease::reply>`): `reg` and `value` belong to the tenure
from the post until `Sensor` receives its `I2cDone`, and stay
untouched and in scope until then, which nothing checks. An `i2c_timeout`
hands them back too: `recover()` stops the channels before the arbiter
answers, so nothing still writes them, short of an abort whose poll runs out
([../dw_apb_i2c/README.md](../dw_apb_i2c/README.md), "The receive channel at the
STOP"). `init()` after
the clock task's: the counts are computed from the rate the clock type
claims for clk_sys, and `init()` answers false when that rate cannot
reach the standard speed (under 2.7 MHz) or the peripheral does not come up;
a request for a speed the clock cannot reach is answered `i2c_rejected`
and moves nothing on the wire, and so is one whose address lies outside
0x08..0x77 - the general call and the 10-bit prefixes among them, which
every host refuses ([../design/i2c-bus.md](../design/i2c-bus.md)) - and
one that names `I2cEngine::dma` on a host with no DMA engines bound, as
this `Bus` is. The vector is the program's to bind: the
crt gives `isr_i2c0` a weak alias to `Default_Handler`'s spin, so an
unbound vector parks the core there at the host's first interrupt. And a bus
without a timeout (`I2cBus`'s last argument 0) waits for ever on a
tenure whose completion never comes, a client holding SCL among the
causes ("Bench findings", the timed bus).



**A held line is answered at once.** `start()` reads both pads (SIO's
GPIO input, the pads left in their I2C function) before its first command,
the one that puts the START on the wire, and answers a line low
`i2c_line_held`, nothing on the wire and no source armed. After a tenure
that ended on its own STOP the pads are read before the disable cycle, as
close to the STOP as the request comes, so two hosts starting on one STOP
both read it free and race for the bus; after any other end (an abort, an
engine's completion, a `recover()`) they are read after the disable, which
completes once the block has sent that tenure's STOP. The DesignWare block
shows a program no state for another controller's tenure, so it never
answers `i2c_bus_busy`: a foreign tenure met with a line low is
`i2c_line_held`, and one met with both high - its START sent while this
block was disabled, so the block never saw it - goes out and is
arbitration's. A foreign tenure whose START the enabled block sees, one
that begins after the pads were read, holds this host's until its STOP (4.3.8: no master takes a bus another holds), so a wire
shared with another host is named `OnSharedWire<Host>` and its arbiter
needs a timeout (`shared_wire_needs_timeout`). On
`i2c_line_held` freeing the wire is the program's (`unstick()`, or the
client's power) before the next request ([design/i2c-bus.md](../design/i2c-bus.md), "A wire that is not free"). The check is two pad reads.

## Documents of record

The RP2040 datasheet (build 3184e62), 4.3 (the
Synopsys DW_apb_i2c: 4.3.5 the behaviour - START and STOP generation,
the combined formats -, 4.3.7 the transmit FIFO and the RESTART / STOP
bits of a command, 4.3.10 the operation modes - the slave flows on
RD_REQ and RX_FULL, the master's command stream, the disable
procedure, the abort -, 4.3.11 the spike filter, 4.3.12 fast-mode-plus,
4.3.14 the SCL counts with their floors and the cycles the peripheral adds,
4.3.15 the DMA interface, 4.3.16 the interrupt table, 4.3.17 the
registers), 2.19.2 (table 279: the pins), 2.1.4 (narrow writes
replicated across a register); docs/design/i2c-bus.md for the Request
and the vocabulary. The driver is Synopsys's and not this chip's, so it
lives in the IP stratum: `brio/dw_apb_i2c/i2c.hpp` holds the resource,
the host and the client
([../dw_apb_i2c/README.md](../dw_apb_i2c/README.md)), and
`brio/rp2040/i2c.hpp` holds what this chip owes it - the pin table of
table 279 with its pad configuration, the `I2cPad` type that adds the
two open-drain verbs to a `Pin`, the `Rp2040DwApbI2c` chip traits over
`pin.hpp`, `resets.hpp`, `nvic.hpp`, `delay.hpp` and `dma_engine.hpp`,
this chip's device description held against the bits the IP file spells
itself, and the public names `DwApbI2c<n>` (the resource), `I2cHost`
(the host `I2cBus` drives) and `I2cClient` (the other end), this
chip's aliases of the three templates there. The reference suite:
`test_rp2040_i2c`, first the peripheral with nothing on the wire and then the
wire to a second board, the partner: I2C1 on GP2 (SDA) / GP3 (SCL) with 1.5 kOhm to this
board's 3V3 on each, to the WeAct RP2350A (the RP2350B's plan uses the
same pads at this end)
([../boards/weact-rp2040.md](../boards/weact-rp2040.md)), whose test firmware,
the peer, is commanded over the bus under test; that
board's own suite, `test_rp2350_i2c`, judges this chip's peripheral as that
peer. A suite's letter is one command key of its console and the group
of verdicts it runs; `z` runs letter `a`, the block alone, whatever the
partner runs, and `w` every two-board letter with the partner on
`twi_peer`, each proving its peer first by a ping `twi_peer` alone
acknowledges.

## What the silicon does

Two DW_apb_i2c controllers on clk_sys, each a host or a client and
never both, standard, fast and fast-mode-plus (no high-speed mode),
7-bit addresses on both sides and 10-bit ones, two FIFOs of sixteen
entries, one interrupt line per instance with thirteen sources, a DMA
request per FIFO. The component parameter register that would report
the FIFO depths is not implemented and reads zero: the depth is the
chapter's word, and measured.

The host is a command FIFO. Every IC_DATA_CMD entry is a byte to write
or a read command, with a RESTART bit and a STOP bit: the first entry
after idle issues START and the address in IC_TAR, a direction change
(or the RESTART bit) a repeated START, the STOP bit a STOP after that
entry. A transmit FIFO that runs empty with no STOP holds SCL low and
stalls the bus until the next entry (4.3.7). There is no address-only
entry: START, the address and STOP with no data cannot be issued, so
the probe is a one-byte read. Every failure - a NACK on the address
or on a byte, a lost arbitration, an abort asked for - is one
interrupt, TX_ABRT, with the reason in IC_TX_ABRT_SOURCE, and both
FIFOs stay flushed until IC_CLR_TX_ABRT is read. IC_CON, the counts,
the addresses and the hold times take a write only with ENABLE clear;
a disable completes when the bus activity does (IC_ENABLE_STATUS says
when), and a host mid-command with no STOP never disables - the abort
is the chapter's way out (the driver's `recover()` takes the reset, which also
leaves the peripheral configured anew). TX_EMPTY and RX_FULL are levels against IC_TX_TL and
IC_RX_TL, set and cleared by the hardware; the other eleven sources
clear by reading their own register.

The SCL timing is two counts per speed in ic_clk cycles (HCNT, LCNT;
the standard pair and the fast pair, fast-mode-plus using the fast
pair), the spike filter (SPKLEN), and the SDA hold and setup. The
peripheral adds to what is programmed: the low period is LCNT + 1, the
high period HCNT + SPKLEN + 7 (4.3.14.1), and the floors are HCNT at
least SPKLEN + 5 and LCNT at least SPKLEN + 7 - table 450's own rows
sit exactly there. The specification's minimum high and low times
(4000 / 4700 ns, 600 / 1300, 260 / 500) bound the split, and a clock
too slow to meet them makes the speed unreachable: 2.7 MHz for
standard, 12 for fast, 32 for fast-mode-plus.

The client answers IC_SAR and then: a written byte lands in its
receive FIFO (RX_FULL), a read raises RD_REQ and holds SCL until a byte
is given - the clock stretch is the peripheral's own -, the host's NACK at
the end of a read is RX_DONE, a repeated START while addressed is
RESTART_DET, the STOP is STOP_DET (for its own tenures alone under
STOP_DET_IFADDRESSED). Bytes queued beyond what the host takes are
flushed at its NACK and reported as an abort (ABRT_SLVFLUSH_TXFIFO). A
full receive FIFO holds SCL instead of overflowing
(RX_FIFO_FULL_HLD_CTRL): the client holds SCL as a transmitter, at an
empty transmit FIFO, and as a receiver only with its receive FIFO full.
IC_SLV_DATA_NACK_ONLY makes the client refuse every data byte, written
with the peripheral disabled and the client idle; a refusal mid-tenure is a
disable, which "stops the current transfer at the end of the current
byte and does not acknowledge" (4.3.17, IC_ENABLE) and leaves
SLV_RX_DATA_LOST set. A general call raises GEN_CALL and no STOP_DET
under STOP_DET_IFADDRESSED (the note on IC_CON bit 7). There is no
address-match event.

Two hosts (4.3.8): a host's START waits while the bus is busy - a START
on the wire not yet closed by its STOP - so two hosts whose STARTs wait
on one STOP leave together and the wired-AND decides, the loser aborting
with ARB_LOST. STOP_DET is raised in host mode for every STOP on the
wire, another host's included.

The pins are fixed per instance under function 3 (table 279): I2C0
has SDA on GPIO 0, 4, 8, 12, 16, 20, 24, 28 and SCL on 1, 5, 9, 13,
17, 21, 25, 29; I2C1 has SDA on 2, 6, 10, 14, 18, 22, 26 and SCL on
3, 7, 11, 15, 19, 23, 27. The pads take the pull-up, the slew limit
and the Schmitt trigger 4.3.1.3 asks for; the board's pull-ups do the
pulling. A narrow write to IC_DATA_CMD is replicated across the word
(2.1.4): a command is written as a halfword, never as a byte.

The bus clear of 4.3.13 (nine clocks and a STOP by the master) has no
enable in this chip's IC_CON: the unstick is by hand.

## Types and verbs

- `I2cPins` (scl, sda) with `i2c_sda_pin` / `i2c_scl_pin` as table 279 and
  `i2c_pins_valid`, and `i2c_pad_config`, are this chip's. The speed vocabulary,
  `I2cTiming` and `i2c_timing_for`, `I2cConfig`, the command entries, the flags and
  the abort sources are the IP stratum's, spelled the same on every family that
  carries the peripheral ([../dw_apb_i2c/README.md](../dw_apb_i2c/README.md), "What
  lives here").
- `DwApbI2c<n>`: `reset` / `hold` / `released`, `enable`, `disable`
  (bounded on IC_ENABLE_STATUS), `running`, `abort`, the two facts a
  disable reports about a cut client tenure, `configure`, `timing`
  (both the write of a speed's counts and the readback), `sda_rx_hold`,
  `target` (with the general call), `own_address`, `ack_general_call`,
  `nack_data`, the two thresholds, `command_block`, the flags and
  the FIFO counts, `push` / `pop` / `first_data_byte` / `flush_rx`,
  the interrupt mask, the raw and masked status, `clear_pending` (the
  read-to-clear sources by mask), `clear_all`, `abort_source` /
  `flushed_entries` / `clear_abort`, `isr()` (the raised-and-enabled
  sources, nothing cleared), `dma_requests`, `dma_levels`,
  `dreq_tx` / `dreq_rx`, `irq()`.
- `I2cHost<n, pins, TxEngine, RxEngine, Placement>`: the host `I2cBus`
  (= `BusMaster`) drives. Its `Request` is the other strata's: `addr`,
  `tx` / `tx_len`, `rx` / `rx_len`, `reply`, `speed`, and `engine`
  (`I2cEngine::interrupt` by default, or `I2cEngine::dma`); `has_dma` says
  whether engines are bound.
  `init(clock)`
  (clk_sys, the three speeds solved), `commit(hz)`, `speed_ok`,
  `timing_of`, `scl_hz`, `reference_hz`, `idle` (the host's phase),
  `start` (false when the wire moves; true for the refusals that
  move nothing, i2c_rejected for an unreachable speed, an address
  outside 0x08..0x77 or `dma` with no engines bound, and i2c_bus_error
  for a peripheral that would not disable to take the address), `isr()`, `dma_isr()`, `status()`, `unstick()` (the pulses
  it took, 0 for a healthy wire, 0xFF for one that stays low),
  `recover()` (the channels stopped, the peripheral reset and reconfigured),
  `release()`, and the
  two levels the pump runs at, `tx_level` and `rx_level` (half a FIFO
  each). The pump is the host's interrupt moving the bytes: it writes a run into the room the transmit FIFO has and
  refills on TX_EMPTY at its half, takes eight bytes an interrupt on
  RX_FULL and the tail at the STOP, and ends every tenure on its
  STOP_DET (or on the abort); the address and the speed go into the
  peripheral only when they move. The engine parameters take a
  `DmaTxEngine<ch, uint16_t>` and a `DmaRxEngine<ch>` on any two
  channels, both or neither, and serve the read phase of a request that
  names `dma`, at any length: the bytes collected by a receive engine
  armed to report a bus error alone; from three bytes the plain read
  command poured from a fixed cell between the first entry (RESTART) and
  the last (STOP), both the pump's; a read of one or two bytes on the
  receive engine alone. A write phase stays on the pump under either
  value and completes: a byte beat from the request's buffer reaches
  `IC_DATA_CMD` replicated across the word (2.1.4, and the DMA's one
  transfer size for both sides, 2.5), its copy in bit 8 a read
  command.
- `Placement`, the last parameter: util/placement.hpp's tag, `InFlash`
  by default, `InRam` making `start()`, the vector's body and the DMA
  line's one flattened instance each in SRAM, with what they call
  ([../dw_apb_i2c/README.md](../dw_apb_i2c/README.md), "What `InRam` promises";
  [platform.md](platform.md), "A handler in SRAM").
- `I2cClient<n, pins>`: `init(clock, Config)` (address, 10-bit, the
  general call, the fastest speed it will see, the hold at a full receive
  FIFO - on by default; false when the peripheral does not come up or the speed
  cannot be met), `events` (the sources
  `service()` reports on), `interrupts(mask, on)` (those sources enabled in one
  word), `data_ready` / `take`, `data_wanted` /
  `give` / `writable` / `clear_read_request`, `stop_seen` /
  `clear_stop`, `host_nacked` / `clear_nack`, `overrun`,
  `general_call_seen`, `acknowledge(on)` (a disable/enable pair),
  `flush_tx`, `service()` (one `I2cClientEvent` per call:
  byte_received, byte_wanted, stop, restart, nacked, general_call -
  once a call, GEN_CALL masked from its report to the call's first data
  byte -, flushed, overrun, error), `host_reads`, `release`.

## How to use it

The host on the interrupt is the code that opens this page.

With the engines (the DMA channels a host may be given): `I2cHost<0, pins, DmaTxEngine<4, uint16_t>,
DmaRxEngine<5>>`, `brio::Dma::init()` before `Bus::init()` ([dma.md](dma.md)),
the DMA line's handler below, and every request that should ride them naming
`dma` (an excerpt: the request
above on that host, reading 64 bytes into a buffer `data` of
the program's, lent like `value`):

```cpp
r.rx = brio::lend<brio::Lease::reply>(data); r.rx_len = 64;    // a read worth the engines
r.engine = brio::I2cEngine::dma;                               // the read half on the DMA channels
```

```cpp
extern "C" void isr_dma_0() {   // line 0: an engine's default interrupt line
    if (Bus::dma_isr()) { brio::post<I2c>(brio::TransferDone{Bus::status()}); }
}
```

`dma_isr()` answers true when a bus error on a channel has just ended the tenure,
`i2c_dma_fault` in `status()`; the transmit DMA block's end, its usual entry,
answers false, and the STOP then ends the tenure on `isr_i2c0`. **This vector
must be bound.** `init()` arms the engines, and that enables the line, and the crt
gives `isr_dma_0` the weak alias `isr_i2c0` has. Left unbound, a read of one or two
bytes completes, the receive engine reporting errors alone; the first read of
three bytes or more parks the core in `Default_Handler`'s spin at the transmit DMA
block's end, where no timeout can answer.

The program chooses, request by request. A request that names nothing runs on the host's
interrupt, at any length, and touches no channel; one that names `dma`
has its read half (the bytes it reads) on the engines at any length - the
receive engine collecting every byte, the transmit engine pouring the commands of a
read of three bytes or more - while its write half, which the engines
cannot carry, stays on the interrupt and the request completes. On a host
with no engines bound, `dma` is answered `i2c_rejected`. On a host with
engines a wrong choice costs core cycles or a sleep (below), no load measured here
costing correctness,
so the choice is the program's by what it knows: the length, and what else the
core must do meanwhile.

The table gives the core cycles each costs at 125 MHz: `bench_rp2040` letter i's
`i2c.cost` lines, `start()` and the vectors together, each line the least of
five, at 400 kHz, the same at 100 kHz and 1 MHz over five runs. The rows "the host in SRAM" are
`bench_rp2040_ram`'s, whose host is `InRam` and whose vectors are placed
([platform.md](platform.md), "A handler in SRAM"). The rows "from the flash" are the default
image's. The core executes the flash through the XIP cache, two-way, so a tenure's paths can
evict each other by where the link leaves them; that image aligns the host's vector to 4 KB, half
a way of the cache (the bench's source says why), and a tenure there reads at most two XIP misses. That
holds for this link and is not a bound: letter i prints the count, and a figure here that doubles is
the place to look. These lines run on the host
with engines bound, the table under "The host's cost" on the host with none, so
that table's handler cycles (598 for a read of 16, against 643 of the row `interrupt`, from the flash)
are not a part of these figures.

| read of | 1 | 2 | 3 | 8 | 9 | 16 | 64 | 255 |
|---|---|---|---|---|---|---|---|---|
| `interrupt`, the host in SRAM | 602 | 620 | 646 | 776 | 1016 | 1198 | 4154 | 15 912 |
| `dma`, the host in SRAM | 635 | 639 | 999 | 898 | 906 | 906 | 1100 | 1100 |
| `interrupt`, from the flash | 671 | 689 | 715 | 845 | 1071 | 1253 | 4136 | 15 606 |
| `dma`, from the flash | 718 | 722 | 1061 | 959 | 970 | 970 | 1149 | 1149 |

F, b and E are [the design page's](../design/i2c-bus.md) ("Which to name, by the
cycles"): the pump's fixed cost and its cost a byte, and the engines' fixed cost.
From sixteen bytes up the pump costs F + b x n, F about 210 cycles from SRAM and 290 from the flash and b about
60 a byte, in steps of eight (one entry for each half FIFO). The engines
cost E, about 900 cycles from SRAM and 970 from the flash for a read of nine to sixteen bytes and
1100 and 1149 from sixty-four (a third entry, the transmit DMA block's end finding no room
for the STOP entry). The host in SRAM is the cheaper warm at the short lengths, by 49 to 83 cycles, because its
`start()` is: 270 against 362 for a one-byte write, the placed one writing the `Request` out where the
default's calls `memcpy` in the flash. It costs about 10 cycles more an entry, so the long reads
on the pump go the other way. Beyond that the cache serves a warm path at the SRAM's pace.
SRAM buys the cold path and independence from the link
([platform.md](platform.md), "A handler in SRAM").

So `dma` costs the core fewer cycles from **nine bytes**, from the flash and from SRAM alike (the
pump's second entry). A read of one or two costs the same within
fifty cycles either way. A read of
three to eight costs the engines a second entry (the transmit DMA block's end), and
at three and four `start()` itself reads 100 cycles more than at eight: a DMA block
of one or two beats ends before `start()` returns, so the DMA line's entry falls
in its span (inferred from those lengths, not counted apart).

A write takes the same path under either value, the pump; no line of the letter
prices the two apart. Under either value the core waits in its sleep instruction
between entries, and the chip's SLEEP state asks in addition that the DMA have
no outstanding transfer on any channel (2.11.2), which a `dma` read's channels
hold for the read: what that costs is not measured ("Not covered yet").

A client (an excerpt: `clock` as above, and `heard()`, `next_answer()` and
`tenure_over()` the program's, each short, since it runs in the vector and no
handler nests over another):

```cpp
constexpr brio::I2cPins client_pins{.scl = 15, .sda = 14};
using Client = brio::I2cClient<1, client_pins>;
if (!Client::init(clock, {.address = 0x42, .speed = brio::I2cSpeed::fast_400k})) {
    // no client: the peripheral did not come up, or the clock cannot meet the speed
}
Client::interrupts(Client::events, true);
extern "C" void isr_i2c1() {
    switch (Client::service()) {
        case brio::I2cClientEvent::byte_received: while (Client::data_ready()) { heard(Client::take()); } break;
        case brio::I2cClientEvent::byte_wanted:   Client::give(next_answer()); Client::clear_read_request(); break;
        case brio::I2cClientEvent::stop:          tenure_over(); break;
        default: break;
    }
}
```

## Bench findings

The reference suite is `test_rp2040_i2c`, green on the WeAct board
against the WeAct RP2350B's peer over the I2C wires between the two, on either
of that chip's architectures: **81 verdicts** over its two keys, `z` (the block alone) and `w`
(the two-board letters). The same peripheral as the peer, the RP2040 the
far end, is judged by `test_rp2350_i2c` ([../rp2350/i2c.md](../rp2350/i2c.md)), so every
client finding below is measured from both sides. The cost figures are
`bench_rp2040` letter i's, against the same peer. A letter below with no suite
named is `test_rp2040_i2c`'s.

- The peripheral's reset state is a host with its client half disabled at
  the fast speed code with restarts enabled (IC_CON 0x65), the spike
  filter at 7, the hold at 1, and the component parameter register
  at zero. The transmit FIFO measured under TX_CMD_BLOCK is sixteen
  deep: full at sixteen, TX_OVER on the seventeenth, flushed by the
  disable. Configuration, timing, target and own address are refused
  while enabled; the disable of an idle peripheral is reported within a
  few microseconds.
- **The wire.** The scan of 0x08..0x77 finds the peer's 0x6B alone; an address
  not acknowledged is `i2c_nack_addr` in 110 to 111 us at 100 kHz - the address's 94
  us of wire, the disable cycle a new address pays, and `start()`, the handler and
  the suite's own wait, some 9 us more. The three speeds
  run byte-exact both ways against the second chip and measure, on the
  system timer over a 64-byte tenure, 99, 392 or 393 and 962 to 966 kHz
  for 100, 400 and 1000 asked (the counts give 100, 399.4 and 1000 on an
  ideal wire); the bench's SCL period at 400 kHz is 315.9
  cycles against the counts' 313, the 1.5 kOhm pull-ups' rise adding 23
  ns a period at every speed.
- **The tenure shapes** against a second chip: a write, a read, a
  write-then-read whose repeated START the peer counts as a tenure of its
  own (RESTART_DET), the probe, reads of 1, 2, 17 and 40 bytes across the
  peer's refills, and a 200-byte write in one tenure through the pump in
  **24** interrupts - ceil(184 / 8) refills at half the FIFO and the
  STOP. The peer's tally (count, sum, first byte, tenures) agrees with
  every one.
- **The reserved addresses**, refused by the host itself both ways. A Request to 0x7A or to the
  general call is answered true and `i2c_rejected` by `start()`, no
  entry written, and the peer's client, answering the general call,
  takes only the write to its own address that follows - one tenure,
  two bytes (letter `e`). Commanded to write a general call at this
  board's client, the peer's host refuses it the same way and this
  client, IC_ACK_GENERAL_CALL on, hears nothing (letter `l`).
- **The vocabulary:** a deaf client is `i2c_nack_addr` on a write, the probe
  and a read; a client refusing from its first data byte
  (IC_SLV_DATA_NACK_ONLY) and from its third (a disable once the second
  is taken, which refuses the byte in flight and sets SLV_RX_DATA_LOST)
  is `i2c_nack_data`, with nothing and two bytes stored. **The client's
  stretch is a read's:** 100 us held before each of eight bytes given
  lengthens this host's read by 744 to 749 us - eight holds less the
  host's own 6 us low phase each overlaps - and leaves a write under the
  same client within 7 us of the plain one (the peripheral holds SCL as a
  receiver only with its receive FIFO full).
- **The engines** against the second chip (letter g, every request naming
  the mechanism): a 64-byte read under `dma` at 400 kHz in 1492 to 1503 us
  (389 to 392 kHz) with two host interrupts - the second engined read
  in a row; the first is the XIP cache's fill, below -, a
  write-then-read of 2 + 32, a deaf client on an engined read, and eight
  255-byte reads at 1 MHz byte-exact with TX_OVER never raised. The
  shortest reads under `dma`, one byte and two: on the receive engine,
  its run the length and every byte of it moved, the transmit engine
  never started, one host entry, no DMA line entry. Writes of 1 and 32
  under `dma` (the half the engines cannot carry) complete on the
  interrupt, no DMA line entry, the 32 in three host entries, the peer's
  count and sum exact. `interrupt` at 64 bytes on the engined host
  touches no channel - no DMA line entry, the receive run and its
  channel's write address unchanged - in eight host entries. A write-then-read of
  6 + 16 under `dma` whose third written byte the client refuses - the
  read half already on the engines - is `i2c_nack_data`, two bytes
  stored, and the next engined read exact. Fifteen runs of the
  letter (twelve alone, three in `w`), the same verdicts in each.
- **The engines' fault path** (letter g): a 64-byte engined read whose
  receive run points into a hole in the map (0x40100000) is a bus error
  on the receive channel; `dma_isr()` aborts the tenure and answers
  `i2c_dma_fault` with no host interrupt, and the next engined read is
  clean. The peer had served 6 bytes by the abort in those fifteen
  runs, at the top of the letter's derived bound of one to six (the handler cold, under
  four byte times, then the byte under way and the next). The RP2350 reads 3 on
  the same letter; no XIP counter was read around it, so why this handler comes
  later is not established.
- **I2cBus over I2cHost:** four queued tenures, the NACK in its place, the
  arbiter's rejection of what a four-deep queue cannot hold, the bus's two answers
  to a sleep vote (an idle bus for it, a busy one against), and **the timed bus** -
  the peer holding SCL 30 ms before the first byte of a read
  - answered `i2c_timeout` at the arbiter's 20 ms with SCL still held,
  the recovered host carrying the next two tenures.
- **The stuck bus:** the peer holding SDA until its fourth SCL fall is freed by unstick() in exactly four pulses; a line nine pulses cannot free is
  0xFF in 115 to 117 us (twenty waits of 5 us on SysTick's delay, and the pads
  handed over), the bus working after the far end lets go.
- **Two hosts** (4.3.8), measured both ways: both STARTs written while a
  START made by hand holds the bus busy, released by the one STOP that
  closes it - this host aiming at 0x6B loses the wired-AND to the peer's
  0x2C at its first address bit (`i2c_arb_lost`), and aiming at 0x11 it
  keeps the bus and the peer reports the loss. A host's STOP_DET is every
  STOP on the wire, so this host requires its transmit FIFO empty, its host
  state machine idle and no TX_ABRT standing at the STOP
  ([../dw_apb_i2c/README.md](../dw_apb_i2c/README.md), STOP_DET). The last test is
  letter `k`'s: an engined read of 16 aimed at the higher address inside the
  window. A control build without it ended that read `i2c_ok` with the host's code
  cold in the XIP cache (`k` first after a boot, four boots of four), `i2c_ok` in six
  runs of `w` of six, the cache's state there not counted, and `i2c_arb_lost` with
  that code just run (twelve of twelve). With `IC_RAW_INTR_STAT` read last,
  `i2c_arb_lost` in every run: letter `k`
  first after a boot three times of three, run again three of three, and
  in ten runs of `w`. A new address written while another node holds
  the bus costs a disable of 94 us at 100 kHz.
- **This peripheral as the peer host's client:** six bytes written to it exact
  with their STOP; two reads of six served one byte a read request, the
  peer's count, sum and both first bytes those of the run given it, nothing flushed.
- **The client's edges** (letter m, the peer's host at 100 kHz): without the
  hold, 24 bytes written into a receive FIFO nobody drains are all
  acknowledged, the first 16 kept exact and eight `overrun` events
  raised, one a byte lost; with the hold the same write stretches until
  the vector drains it, all 24 exact. A disable after the fourth byte of
  a write refuses the fifth - the far host's data NACK - with
  SLV_DISABLED_WHILE_BUSY and SLV_RX_DATA_LOST both set. A disable at a
  read request the client holds SCL for never completes: IC_EN stays 1
  through 2 ms and 50 ms more, a byte written after it untaken, neither
  bit set; `release()` lets SCL go and the far host's read finishes on the
  pull-up ([../dw_apb_i2c/README.md](../dw_apb_i2c/README.md)). Ten
  runs of z, the same counts in each.
- **The first engined read is the XIP cache's fill.** Letter g's first
  64-byte read at 400 kHz takes 1608 to 1664 us inside the key `w`, whose other
  letters run before it (three runs), with one host interrupt. The read right after
  it takes 1492 to 1503 us with two. The same
  read with every line of the XIP cache flushed first (the letter's third,
  printed) takes 1664 to 1675 us with one. Letter g run alone reads its first in
  1513 to 1551 us, two interrupts in twelve runs of twelve. The difference is
  the host's `start()`, its vector's and the DMA line's code fetched out of the
  flash, which the flushed read reproduces. A read with one interrupt is a handler
  late enough that the transmit DMA block's end finds room for the STOP entry, so no
  TX_EMPTY entry follows it. The placement takes part of it away: `bench_rp2040` letter i's
  16-byte engined read at 400 kHz reads 49 564 cycles warm from the
  default image, and cold 58 246 with the hosts InRam, 61 758
  with the vectors placed, 51 730 with both and 72 326 from the
  default image ([platform.md](platform.md), "A handler in SRAM"). The
  letter judges the second read.
- **TX_EMPTY is masked before the push** ([../dw_apb_i2c/README.md](../dw_apb_i2c/README.md),
  the transmit threshold): the second of letter g's engined reads takes two entries in
  fifteen runs of fifteen, and masked after the push it took a third,
  reading IC_INTR_STAT zero, in seven passes of seven.
- **The host's cost**, `bench_rp2040` letter i against the peer's client,
  the host's vector in the flash (the default image, warm), nothing of
  the far end on this core. Each line of the letter is the best of
  five, and each figure here its range over five runs, in clk_sys cycles at
  125 MHz. The fixed cost is wall less the wire's time; busy is every cycle the
  core was not idle, the handlers' among them
  ([../design/benchmark.md](../design/benchmark.md)):

  | at 400 kHz | wall | interrupts | handler cycles | busy | fixed cost |
  |---|---|---|---|---|---|
  | write of 1 | 6862 (x 1.11) | 1 | 169 | 753 | 732 |
  | write of 255 | 729 232 (x 1.00) | 31 | 9123 | 15 213 | 728 |
  | read of 16 | 49 669 (x 1.01) | 2 | 598 | 1503 | 879 |
  | read of 255 | 729 370 (x 1.00) | 32 | 13 222 | 19 103 to 19 395 | 866 |
  | register read, 1 + 1 | 13 055 (x 1.06) | 1 | 223 | 862 | 795 |
  | read of 255 under `dma` | 729 280 (x 1.00) | 3 | 621 | 2397 to 2543 | 776 |

  A read of half a FIFO or less, and a write of a FIFO or less, is one
  interrupt, its STOP; a long read is one every eight bytes. A spread in the handler's column is the
  XIP cache's. A step of 146 cycles in the busy column with the handler's
  unmoved is a tick's wake landing in the run (inferred from its size and from
  its coming and going at other lengths). The fixed cost is the same at the three
  speeds (732 at each for a one-byte write) because the address and
  the speed stay in the peripheral between tenures: the cycle of disable,
  IC_TAR and enable, which a new address still pays (`i2c.write.readdr`),
  costs 957 cycles more at 100 kHz, 175 at 400 kHz and 62 at 1 MHz - the
  disable waits on the peripheral's own shutdown, which follows the bus
  timing. The longest host entry on this host is 433 cycles, a 255-byte
  read's, at the three speeds, a 16-byte read's 321 and a write-then-read of 1 + 16's 345
  at 400 kHz; on the engined host 200 on a read under `dma`, warm. Cold,
  the same one-byte write's `start()` reads 12640 cycles and its entry
  6382 with both in the flash ([platform.md](platform.md), "A handler in
  SRAM").
- **The vendor's tenure on the same wire:** the pico-sdk 2.3.1's polled
  `i2c_write_blocking` / `i2c_read_blocking` (its `i2c.c` compiled from
  the pinned archive, `clock_get_hz` answered with clk_sys, brio's crt,
  clock, console and ruler around it) on I2C1, GP2/GP3, against the same peer, commanded once to answer a run of bytes
  that holds each tenure; the SDK's own `i2c_init`, then
  brio's counts written over its own, so the SCL period measures the
  same (316.0 cycles at 400 kHz, letter i's 315.9). At 400 kHz,
  fixed cost, the SDK against brio's default image: a one-byte write 398
  against 732, a 255-byte write 388 against 728, a 16-byte read 1053
  against 879, a 255-byte read 16 442 (x 1.02) against 866 (x 1.00), a
  register read of 1 + 1 66 against 795; an address not acknowledged 383 against
  829. The write's gap, some 330 cycles (84 % over the SDK's fixed cost, 4.9 % of a
  one-byte write's wall), is what the SDK does not do: it takes no interrupt and no wake
  from the idle loop - and holds the core for the whole wire, busy 6528
  cycles against 753. Its fixed cost for a register read of 1 + 1 is near zero because
  `i2c_read_blocking` returns at the last byte, before the NACK and the
  STOP are on the wire; its long read keeps one read command in flight,
  the bus held a loop turn every byte, where the pump pours them by the
  FIFO.

- **A released DMA request, the same owner again** (letter r, ten runs of four rounds,
  the second chip serving): the host released the worst way, both DMA enables of IC_DMA_CR
  set, its channels stopped, the transmit FIFO empty and so its DMA request standing, the
  peripheral held in reset. Then `init()`: a channel bound on the transmit DMA request, pouring
  into a cell of RAM and not into the peripheral, moves none of four in 20 us, and after `init()`
  again an engined read of 16 bytes at 400 kHz is exact. The control, the reset removed: the
  peripheral disabled and enabled with the enables left set, the same channel moves one item at
  once, the DMA request standing, and no more, since a cell of RAM gives the peripheral nothing
  to clear the request with;
  nothing of the control reaches the wire. That is the DMA request a reset at `init()` withdraws
  ([dma.md](dma.md)).

### The receive channel at the STOP (`test_rp2040_i2c` letters `u` and `s`)

A `dma` read has no completion of its own: the receive engine reports errors alone, and
STOP_DET ends the tenure. STOP_DET says the wire is over and not that the channel is, so the STOP's
entry reads CTRL.BUSY, one load, and a channel still counting is stopped by the abort and what
stands in the FIFO taken by hand ([../dw_apb_i2c/README.md](../dw_apb_i2c/README.md), "The receive
channel at the STOP"). The same entry runs here. **Late** below is BUSY up at the vector's first load.
On this chip no load left the channel more than a beat behind. The RP2350's channel, under the same
words on the DMA controller's arbitration (2.5.7, its 12.6.10), falls far further behind, and why is not
established.

**From the flash, no load reached it.** Letter `u` (reads of 1, 8, 16, 64 and 255 at each speed, thirty
of each a run; beside copies, each a `DmaCopyEngine`'s block of bytes started again as it runs out, at
HIGH_PRIORITY and at normal in SRAM, an APB register read across the bridge
at HIGH_PRIORITY, copies out of the uncached flash at both, and core 1 writing SRAM beside some): BUSY
down at the vector's first load in all 81000 reads of 12 runs, every byte exact. A rate of zero is
not a bound, and the next paragraph is why.

**With the host and its vectors in SRAM, one did.** `test_rp2040_i2c_ram` puts them there, so a
vector's way in does not wait on the flash a load is reading. The flash loads then find the channel a
beat behind, at 400 kHz and 1 MHz, the SRAM loads never. Late reads of 1500 in a cell of this table:

| load, the host and its vectors in SRAM | late at 100 kHz | at 400 kHz | at 1 MHz | most beats owed |
|---|---|---|---|---|
| nothing else; every load in SRAM or across the bridge | 0 | 0 | 0 | 0 |
| one HIGH byte copy, uncached flash | 0 | 0 | 457 | 1 |
| two HIGH byte copies, uncached flash | 0 | 0 | 1022 | 1 |
| four HIGH byte copies, uncached flash | 0 | 396 | 960 | 1 |
| two normal byte copies, uncached flash | 0 | 0 | 925 | 1 |
| four HIGH, uncached flash, core 1 in SRAM | 0 | 1 | 514 | 1 |

4275 of 67500 reads over 10 runs, all exact, and never more than one beat against the
sixteen the FIFO could hold. A control, a build whose entry reads no channel, one run: 351 of 6750 late at the
vector's first load, every byte right at the test thread's first load behind the reply, and nothing
moving. So no load showed a read wrong on this chip even with the entry's read taken out: the beat had
landed by that load. A requester's own way back, through the kernel, comes later than that load.
The transmit channel's BUSY reads down at every STOP entry of letter `u`, on both images.

**The stage** (letter `s`, 12 runs). The same eight shapes, four tails and three speeds as
[the RP2350's](../rp2350/i2c.md): the DMA request taken down for the tail, the channel's EN taken down,
EN let up behind the reply, a byte popped ahead of the host's body, each followed by a read of
eight and a write of eight. The control: every read staged wrong under `i2c_ok`, 139 bytes at each speed,
every channel left running with its bytes in the FIFO and the read behind wrong, and with EN let up
behind the reply every read moved after it, by the one or two beats a banked request leaves. The entry: every
byte at its place in the vector, the channel stopped,
FIFO empty, the requests behind whole, and the byte nobody has `i2c_dma_fault`. So on this chip the late path
is proved past one beat by the stage alone. BUSY polled down and TRANS_COUNT polled to zero ("updating automatically each time a
write transfer completes", 2.5.7's register list), then the buffer's last byte: stale in none of 400 trials
each. A channel paused over a read of four shows one banked request (one the channel has not yet issued) in its debug
counter behind `IC_DMA_CR` going down, and one or two beats run when EN comes up (2.5.3.2), the second unaccounted
for, and `IC_DATA_CMD` read over a stopped channel with the
request up or down, 200 trials of each, moved nothing at the next DMA block's start.

A read of seventeen at 100 kHz fills the FIFO at its block's end, and TX_EMPTY then brings the entry with
the STOP. On the RP2350 a `start()` overtaken by that end loses the arm under its own write of the mask, so
the host looks at it behind that write ([../rp2350/i2c.md](../rp2350/i2c.md)). This chip did not reach
that order in the control even staged, TX_CMD_BLOCK holding the first entry and the XIP cache emptied over
`start()`: 100 of 100 reads answered, the block's end inside `start()` but behind the write. The look runs
here because the code is shared; the host suite is what shows it working here.

**What it costs here.** One load of the channel's CTRL, a test and a branch at the STOP of every engined
tenure, and one load and a test in `start()`: with the host in SRAM 17 cycles of a read's `dma` figure
and 12 of `interrupt` on that same engined host, from a control build on an image before `start()` wrote the
`Request` out (742 for one byte against 725, 1018 from nine to sixteen against 1001, 706 against 694). The table
above holds them.

The late path is out of line, its abort polling BUSY behind the routes lifted as
[erratum E13](dma.md) asks. In the flash its figure comes from the stage: at most 10 204 cycles
between stamps in the vector over letter `s` (82 us, the path cold in the XIP cache). The flash image's channel was
never late, so its late path under a load is not measured; its on-time body there reads up to 10 120 cycles
(81 us) beside the uncached flash copies.

**With the host in SRAM the late path runs from SRAM** (`InRam`; one more instance, 496 bytes, with the
abort and the channel's rebind inline in it and nothing from the flash on it in the release listing): at most
653 cycles on the stage, and at most 535 (4.3 us) under the uncached flash copies, the one load that makes a channel
late here. Called out to the flash from that same host it read 21 566 (172 us), the path fetching from the flash that
load reads.

These are the most seen in ten runs and five, not a bound. What the code bounds is the abort's poll, at most
100 000 reads of BUSY and as many again in the channel's rebind; the beat it waits for waits on the DMA's turn at the
bus, and 2.5 does not bound that. No other interrupt nests over that vector meanwhile.

### The stack under the preemptive kernel (`test_rp2040_rubato_i2c`)

Measured by `test_rp2040_rubato_i2c`: `util/i2c_bus.hpp`'s arbiter
(pending depth 4, the per-bus timeout at 20 ms) over the engined
`I2cHost<1>` on GP2/GP3 (DMA channels 4 and 5 on DMA_IRQ_0, clk_sys at
125 MHz) inside `Rubato`, brio's preemptive kernel
([../design/kernel.md](../design/kernel.md)), on core 0, against the WeAct RP2350B's
`twi_peer`, while PWM slice 7's wrap posts to the highest of the suite's five
active objects
every 97, 193 or 389 us and its dispatch spins 300 or 3000 cycles - the pressure, at
97 us x 3000 25 % of the core; letter `s` adds a dispatch that spins 160 us every
389 us. Every letter runs once with the slice
silent and six times under it, and letter `c` runs letter `o` again with
every pressure fed by core 1's doorbell ([multicore.md](multicore.md)).
**237 verdicts in the key `y`, green in ten runs of ten; the letters `x`, `e`
and `s`, outside it, green in fifteen runs each.** A letter in this section is this
suite's. The five objects, the command channel
through the arbiter and the letters are the I2C suites' shared
body (`avrxt/src/apps/rubato_i2c.hpp`, whose header describes them);
what the two Raspberry Pi chips share over this peripheral - the paths, the
peer's arithmetic, the stretch instrument, letter `s` - is
`rp2040/src/apps/rp_rubato_i2c.hpp`, whose header derives every bound.

**A preemption can land inside `start()`'s fill, and it stretches the tenure
only past two byte times.** `start()`'s first entry starts the
tenure, and the peripheral clocks the address and that byte while the fill
goes on: a preemption after the k-th entry leaves it (1 + k) byte
times before it needs the next, and only a longer one empties the
command FIFO with no STOP in it - the peripheral then holds SCL until
`start()` resumes, the bytes unchanged
([../dw_apb_i2c/README.md](../dw_apb_i2c/README.md), "The host").
Letter `s` measures the fill, on `start()` as the suite wraps it (one
copy of the Request and one or two compares to name the mechanism,
`rp_rubato_i2c.hpp`'s `EngineByLength`) with the host in the flash, over
fifteen runs. `start()` takes 722 to 839 cycles for a one-byte write and 1135
to 1225 for a write of sixteen, and by the run the difference, the fifteen entries
after the first, is 354
to 467 cycles (23 to 31 an entry). 400 writes under ticks of 97 us independent of
them would land there 11 to 15 times. The slice's landings count `start()`'s whole
span, the part before the first entry included, in 400 writes a run:

| pressure | bus | landings in `start()` | with the host active | stretched |
|---|---|---|---|---|
| 97 us x 3000 | 400 kHz | 91 to 119 | 27 to 41 | none |
| 97 us x 3000 | 1 MHz | 60 to 82 | 28 to 48 | 0 to 4 a run (32 in 6000 writes) |
| a 160 us spin at 389 us | 1 MHz | 32 to 54 | 10 to 25 | 4 to 12 a run (122 of the 292 with the host active) |

Under 97 us x 3000 the longest preemption of `start()` is 4570 to 5130 cycles,
against two byte times of 5625 at 400 kHz and 2250 at 1 MHz. The 160 us spin
is longer than a whole sixteen-byte write at 1 MHz. A stretch is found only where
a landing found the host active, which the letter judges; where in the fill the
other landings fell is not counted. Every
write `i2c_ok` and the peer's tallies exact, stretched or not. A stretch
is read on the pad: the host active, its FIFO empty and SCL low for
10 us, longer than any low half this host clocks (6 us at 100 kHz) - an
empty FIFO alone is the peripheral still clocking the entry it took. The key
`y`, whose letter `p` runs 1 MHz, stretched 16 tenures in ten runs.

**The slice and the doorbell land about as often.** Letter `x`, 400 writes of
sixteen at 400 kHz (`start()` 1173 to 1199 cycles on average, silent): under the
slice at 97 us x 3000 the landings in `start()` are 77 to 101, against the 38 or
39 independent ticks would give, 27 to 43 with the host active. Letter `e`, the
same with every tick a doorbell from core 1 ([multicore.md](multicore.md)), reads
91 to 110, 74 to 82 with the host active, and `start()` averages 3694 to 3943
cycles there against 3006 to 3307 under the slice. Both land two to three times
as often as independent ticks would; which part of the tenure cycle makes it, and
why the doorbell finds the host active more often, is not established. No stretch
in either, at 400 kHz.

**The held wire parks the START, across a new address and a new speed.**
Letter `h`: the peer holds SDA low 60 ms, and the suite's requester's write into
it, whose `start()` first takes the disable, IC_TAR and enable cycle for
its address, is answered `i2c_timeout` 20.1 to 20.2 ms after its
`start()` in every pass of ten runs - its START parked behind the
hold, the re-enabled peripheral still knowing the bus busy; met at 400 kHz
after commands at 100 kHz, the same, ten of ten. The preempting object's flood
of probes is answered `i2c_rejected` while the arbiter's queue is full,
one probe a pass `i2c_timeout` (parked behind the hold in its turn), and
after the release `i2c_ok`, or `i2c_nack_addr` for the one probe a pass
that meets the peer before its client is back. **The one-entry tenure and
another node's STOP:** a build whose STOP test asked for the transmit FIFO empty
alone ended the probe parked at the release `i2c_bus_error` on the release's STOP,
in 15 of 24 passes under pressure: its one entry was still in the FIFO at the vector's
entry (IC_TXFLR 1, MST_ACTIVITY clear), and the peripheral took it by the time the
handler read TFE. This host requires the state machine idle too, and the probe ends
on its own STOP, `i2c_nack_addr`, in 60 passes under pressure of 60 (the test's cost:
[../dw_apb_i2c/README.md](../dw_apb_i2c/README.md), STOP_DET). That is a
START written into the held wire; `start()` writes none: it reads the wire
first and answers `i2c_bus_busy` or `i2c_line_held` (the paragraph before
"Documents of record"), which the held-wire letter of the preemptive suite
accepts beside the codes above - its run is owed.

**Every shape, and three requesters, read under every pressure as in the
control.** Letter `o` at 400 kHz against one commanded run of bytes from the peer, counted to its end:
the probe, reads of 1 (the pump), 2 (the receive engine) and 3, 8 and
32 (both engines), write-then-reads of 1+1 (the pump), 1+2 and 2+8
(their read on the engines), writes of 1, 2, 3, 8 and 32 (the pump) -
the suite naming `dma` for a request with a half of two bytes or more,
`interrupt` otherwise - every one `i2c_ok`,
every read byte-exact, the peer's count, sum and seventeen address
matches exact (a write-then-read is two). Post to reply over ten
runs, the control's and the worst under pressure: the probe 100 to 136
and 95 to 167 us, the 32-byte write 769 to 772 and 776 to 818, the
32-byte read 778 to 783 and 783 to 820. Letter `w`: the suite's requester's 20 write-then-reads
of 1+6 (two outstanding), a requester below the arbiter with 10 writes
of 2, and in a pressure pass the preempting object's 8 probes - every
reply `i2c_ok`, to its requester, in its order, nothing rejected, no
timeout, the peer's tallies exact, 5.8 to 7.1 ms a pass. Letter `p`: a
read of 16, a 1+4 and a write of 16 byte-exact at 100 kHz, 400 kHz and
1 MHz, and the peer's commanded stretch of 1000 us a byte on a read of 8
in 8818 to 8868 us against the 8762 its eight holds take at least.
Letter `q`: the deaf client's probe and write `i2c_nack_addr`, a write to
0x7A and one to the general call `i2c_rejected` with the peer, answering
the general call, matching only the probe that follows, the third
byte of six refused `i2c_nack_data`, the last written byte of a 2+4
refused `i2c_nack_data` with no read half after it, the next tenure
`i2c_ok` after each.

## Not covered yet

Driver gaps, each with its reason:

- 10-bit addressing on the host side: the resource has the mode and
  IC_TAR takes ten bits; the Request's `addr` is 7 bits on every
  stratum, and a 10-bit device is the first user.
- The START byte and the general call as host verbs: `target(addr,
  general_call)` is in the resource, and `start()` refuses both
  addresses with every reserved one
  ([../design/i2c-bus.md](../design/i2c-bus.md)); a broadcast is a
  feature of its own, born with its first user.
- A write phase on the DMA engines, by silicon: an entry is the request's
  byte with the command bits above it clear, and this chip replicates a
  narrow write across the word (2.1.4) with the DMA's one transfer size
  for both sides (2.5), so a byte beat from the request's buffer lands
  with its copy in bit 8, a read command. It has no alias against that,
  where the RP2350 has one and rides it
  ([../rp2350/i2c.md](../rp2350/i2c.md)), so `dma` leaves the write half on
  the interrupt. A halfword staging copy the size of the request is
  declined: its RAM against the pump's busy cycles, 2 % of the core during
  a write of 255 at 400 kHz (the table under "The host's cost").
- The client on the DMA engines: the requests exist; a streaming
  client is born with a program that needs one.
- The receive-side hold (`sda_rx_hold`) and a client's `ten_bit`: a
  verb and a field, waiting for a wire that asks for them.
- Two clients on one address with a third party reading: the suites' wire has
  no third node, and a DesignWare peripheral is a host or a client, never both.
- This chip as the bus's target, served from an active object, under
  the preemptive kernel: a target whose bytes come from an object (its
  vector posting "the host reads" and leaving SCL held, a dispatch giving
  the byte) is the one place a held-off reader would stretch the clock,
  and no util service serves a target that way (`I2cClient` is served
  from its vector). The partner's `twi_peer` could read it (its
  `host_read`). Born with the first util target object.

Implemented but not bench-verified, each with what would measure it:

- A held line answered by `start()`: letter i judges a request into the peer's held SDA answered `i2c_line_held` inside `start()` in under 50 us, the host idle; letter k races the two hosts on one STOP, each `start()` written after the window and never inside it, the peer's too. Their runs on the desk's RP2040 and RP2350A pair would establish them; the arbitration rounds may now miss when one host's START lands before the other reads the wire, a rate the run would state.
- The client's general call (`ack_general_call`): GEN_CALL stood through
  the address's acknowledge when a host's general call reached this
  peripheral - a read of IC_CLR_GEN_CALL while the bit stood did not clear it, the
  line re-entering in the 8 us after the address at 100 kHz, how many times not
  established - and no STOP_DET followed (STOP_DET_IFADDRESSED, the note on
  IC_CON bit 7), which is why `service()` masks the source until the
  call's first data byte and reports one event. No brio host sends a general call, the partner's included, so no suite reaches it; a
  controller that sends one would measure it.

- `commit()`: this stratum has no dynamic clock yet; measured when the
  clock chapter grows one, a tenure exact after a switch.
- BUSY's fall as the last byte in memory at a write stall: RP2350 12.6.1 has the RP2040's channel
  complete on the first cycle of its last write's data phase, earlier than its end when the write
  stalls. BUSY polled down then the byte read stale in none of 400 trials, but BUSY was down at the
  first poll in each, so they hardly test it; a stall staged behind the last beat would.
- The late path beside a load from the flash image: no load made a channel late there. A load that
  does, read by letter `u`'s stamp, would measure it.
- What a `dma` read costs the chip's SLEEP state: a meter on the rail, the same
  read under either value, would measure it.
