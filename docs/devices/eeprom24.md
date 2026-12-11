# A 24Cxx EEPROM on an I2C bus

This document is for a programmer who keeps data in a 24Cxx serial
EEPROM - a small nonvolatile memory on the I2C bus, written in pages and
rewritten in place - from any family brio supports. `Eeprom24` in
`devices/eeprom24.hpp` is an active object (a component with its own
event queue, served one event at a time by the kernel) that reads and
writes runs of bytes for every other active object of the program: a
requester posts a read or a write naming an address, a buffer of its own
and a length, and gets one answer back when the whole run is over. In
between, the object cuts the run at the part's page ends, sends each
page through the program's I2C bus arbiter (`I2cBus`, a shared queue in
front of the family's I2C host), waits out the part's self-timed write
cycle by polling its address, and answers. It knows no family. The part
is a traits type - a struct of constants a template reads, never an
object - from `devices/eeprom24_parts.hpp`, named by the board file.

The smallest use, on a board whose board file states its EEPROM (an
excerpt: `Bus` is the program's `I2cBus` over its family's host, whose
completion vector the program binds as every I2C program does, and
`App` an active object of the program that takes `EepromDone`):

```cpp
#include "board.hpp"
#include "devices/eeprom24.hpp"

using Eeprom = brio::Eeprom24<board::I2cEeprom, Bus>;

uint8_t cfg[16];   // the requester's, lent until the answer

// in App's dispatch:
brio::post<Eeprom>(brio::EepromWrite{.at = 0x0100,
    .from = brio::lend<brio::Lease::reply>(cfg),
    .len = sizeof cfg, .reply = brio::reply_to<App, brio::EepromDone>()});

// later, in App's dispatch: the answer
[](brio::EepromDone d) {
    if (d.status != brio::EepromStatus::ok) { /* d.moved bytes are written */ }
    return handled();
}

// in main():
brio::Tenuto<P, App, Eeprom, Bus>::run();
```

`Eeprom` is the object: `board::I2cEeprom` states the device in one name
(the part as its traits type, and the address), the object runs on the
bus's platform, and its speed is the default (standard mode, 100 kHz, on
every family). The write lends `cfg` to the object; the answer says how
the run ended and how many bytes it moved. The object is one entry in the
kernel's list like any active object.

What decides correctness even there:

- **The buffer is the object's until the answer arrives.** `from` and
  `into` are loans under `Lease::reply` (kernel/borrowed.hpp): the
  requester must not write a buffer being written, nor read a buffer
  being read, from the post until its `EepromDone`, whatever the status.
  Nothing checks it.
- **Every run the object's queue takes gets exactly one answer, and it
  always comes later.** Even a refusal - a run past the part's end, a
  full pending FIFO - is an event in the requester's queue, which must
  have room for it. The budget: requesters that keep at most
  2 x `pending_depth` + 1 runs posted and not yet answered (5 at the
  default depth) never see a post refused; past it the queue may refuse
  one, and `post()` then answers false at the requester's own call, with
  no `EepromDone` to follow. The bus's answers to the object are never
  lost to a full queue, whatever the order of the kernel's list: each is
  kept in a word of the object's and taken at its next dispatch.
- **The wire is the program's.** The object never calls the host's
  `unstick()`: after a run that ended `bus` with the code
  `i2c_line_held`, freeing the line is the program's (the host's
  document says how), and the next run starts as any other.

## Documents of record

- onsemi, CAT24C256 data sheet, CAT24C256/D, Rev. 16: Write Operations
  (Byte Write, Page Write, Acknowledge Polling), Hardware Write
  Protection, Read Operations, Table 2 note 4 (the ECC groups), Table 6
  (FSCL, tWR).
- Microchip, 24AA256/24LC256/24FC256 data sheet, DS20001203W: the
  Device Selection Table, Table 1-2 (parameters 1 and 17), 5.0 Device
  Addressing, 6.1 Byte Write, 6.2 Page Write, 6.3 Write Protection, 7.0
  Acknowledge Polling, 8.0 Read Operation.
- NXP UM10204, the I2C-bus specification, 3.1.12: the reserved
  addresses (util/i2c_bus.hpp holds the range).

Neither data sheet is in a vendor README of this repository; each
traits constant cites its section. Headers: `devices/eeprom24.hpp` (the
object, its events and statuses), `devices/eeprom24_parts.hpp` (the
traits), `util/i2c_bus.hpp` and `util/bus_master.hpp` (the bus under
it). Suites: `test/test_eeprom24` (host, no hardware) over
`brio/host/sim_i2c_host.hpp` and `brio/host/sim_eeprom24.hpp`
([../host/README.md](../host/README.md)); `test_avr_i2c_eeprom` on the
AVR128DB64 board's CAT24C256 ([../boards/avr128db64.md](../boards/avr128db64.md)).

## What the part does

The two 256 Kbit families read share most of their behaviour: 32,768
bytes in pages of 64, two bytes of memory address after the device
address, a write cycle of at most 5 ms that the STOP starts, and no
acknowledge of the device address while that cycle runs - which is how
a host learns that it ended (acknowledge polling). A page write that
runs past the page's end wraps to the page's first byte and overwrites
what it wrote there; a sequential read runs on across pages and wraps
from the memory's last byte to its first.

They differ in three things, the CAT24C256 first:

- **Write protect.** With WP high the CAT24C256 refuses the first data
  byte, and the host sees a data byte not acknowledged; the Microchip
  parts acknowledge every byte, start no cycle and write nothing, which
  no host can tell from a write.
- **What a cycle rewrites.** The CAT24C256's ECC covers groups of 4
  bytes, and a cycle re-programs the groups the write touched; a
  Microchip part rewrites the whole page whatever it was given, and its
  endurance is per page. A program that counts wear counts in that unit
  (`cycle_rewrites` in the traits).
- **The clock ceiling.** The CAT24C256 takes 1 MHz from 2.5 V (400 kHz
  from 1.8 V); the 24LC256 400 kHz over its range, 2.5 V up; the 24AA256
  400 kHz from 2.5 V and 100 kHz below; the 24FC256 1 MHz from 2.5 V and
  400 kHz below.

Neither sheet says what a cycle cut by a power loss leaves. The driver
takes the whole page as undefined, bytes the write did not name
included, and so does the host model. A reset of the microcontroller
cuts no cycle: the part finishes on its own supply.

What the part offers that bears on cost, and what the driver does with
each:

- **The page buffer** - up to a page per write cycle. Used: a run is
  written in pieces that end at page ends, one cycle per page touched,
  never a piece per byte.
- **The sequential read across pages.** Used: a read is cut only where
  the bus Request's length (255 bytes on every family) or the arbiter's
  timeout demands, never at a page end.
- **Acknowledge polling.** Used, at a period of max(1 tick, tWR / 8),
  which on a 1 kHz tick is one tick: the end of a cycle is seen up to
  one period late, and the bus is free for other requesters between
  polls. Polling back to back would see the end sooner and hold the bus
  and the core for the whole cycle. A poll is the host's probe: the
  address alone on most families, a one-byte read on the DesignWare host
  of the RP2040 and the RP2350, which has no address-only tenure - the
  acknowledge of the address is the answer either way, and the byte read
  moves only the part's address counter, which every tenure of the
  driver sets again.
- **The current-address read** - a read with no memory address sent,
  three wire bytes fewer. Declined: it trusts the part's address
  counter, which a reset of ours inside a tenure, another master or a
  write's wrap leaves in a state the driver cannot know.
- **Fast-mode Plus.** Offered by the CAT24C256 and the 24FC256: the
  speed is a template argument, checked at compile time against the
  part's ceiling.
- **The ECC groups.** The driver writes what it is given; a program that
  wants the CAT24C256's endurance writes in aligned multiples of 4.
- **Several parts on one bus** (the address pins). One object per part;
  a contiguous memory across parts is not offered.

## What the design says

**An object, not a helper.** A helper inside the requester would make
every program route the bus's answer and the poll's time event to it,
and would order nothing between two requesters of the same part. The
object hides both; a run arriving while another is in progress waits
held in the object's own queue slot, its slot number in a pending FIFO,
and starts when its turn comes, in arrival order.

**A write is cut at every page end** - n = min(left, page - at % page) -
and each piece is one bus tenure (one START to its STOP): the memory
address and the piece, copied behind it into the object's staging
buffer, because the I2C Request carries a single transmit span. The STOP
starts the cycle; the object polls (the host's probe, above) until the
part answers, then sends the next piece. `moved` counts the bytes whose
cycle was seen to end, so after a failure the bytes before
`at + moved` are written and the page at `at + moved` is in doubt. After
`unconfirmed` - a poll the bus failed after the part acknowledged the
piece - that page was sent whole and its cycle was not seen to end.

**The poll's bound.** At most `max_polls` = ticks(2 x tWR) / period + 1
polls go out, then the run ends `write_timeout`. The k-th poll leaves no
earlier than k x period - 1 tick intervals after the timer was armed,
which is after the STOP, so the last one leaves at least 2 x tWR after
it at the nominal tick rate, and still tWR on a tick source running
twice too fast. A part inside its data sheet has answered by then; the
factor two costs a healthy part nothing, since the poll that finds it
ready ends the wait. The arithmetic is the header's, with its proof.

**A busy part at the start.** An address not acknowledged at the start
of any tenure is a part still in a write cycle - a reset of ours fell
inside one - polled to the same bound and the tenure sent again. A part
that never answers, or refuses the tenure sent again, is `no_device`.

**A read** sends the memory address and reads, behind the repeated
START, straight into the requester's buffer, with no copy. On a timed
bus (an `I2cBus` given a timeout) a read tenure is also held to half
the timeout at the configured speed, nine bit times a byte, at compile
time, so a long read never reads as a dead bus; a write piece likewise.
A timeout too short for one byte's tenure does not compile.

**The bus's answer** comes through a capsule of the object's
(`ReplyTo::through`, kernel/post.hpp): the code is kept in a word under
the platform's critical section, a few stores masked, and a doorbell
event posted; every dispatch of the object takes a kept code first. One
request is on the bus at a time, so one word holds every answer owed,
and a doorbell the full queue refuses is replaced by the dispatch of
whatever filled it.

**Votes.** Where the program lists the object among its power manager's
voters, it refuses a sleep while a run is in progress (the cycle is
waited on a time event a deep mode may stop) and says yes when idle; on
a managed platform it then holds every new run until the manager's
Resume, telling the manager once that work arrived, as the bus arbiter
does. A clock round's question is answered yes at once in every state:
the object drives no peripheral, and its tenures wait at the bus
arbiter, which keeps its own commitment.

## Types and verbs

The object, `Eeprom24<Device, Bus, config>`:

| Argument | Values | Default | Effect |
|----------|--------|---------|--------|
| `Device` | a struct with `using Part` (a traits type of `devices/eeprom24_parts.hpp`, or a struct of the same seven constants) and `static constexpr uint8_t address`: the board file's `I2cEeprom` | - | every size, time and ceiling, and the address, refused at compile time outside 0x08..0x77 or with the bits the upper memory address rides on set |
| `Bus` | the program's `I2cBus<Host, P, ...>` | - | the Request filled, the timeout read, the platform taken |
| `config` | an `Eeprom24Config`, its fields named | `{}` | the options below |

The options, each named in `config` alone when it changes
(`{.verify = true}` keeps the default speed and depth):

| Field | Values | Default | Effect |
|-------|--------|---------|--------|
| `speed` | a value of the bus Request's speed enum | `standard_100k` | the SCL rate of every tenure, refused at compile time above the part's `max_hz` |
| `pending_depth` | 1 to 124 | 2 | runs that may wait while one is in progress; the next is answered `rejected` |
| `verify` | `false`, `true` | `false` | read each page back after its cycle and compare: twice the wire, no RAM |

The events: `EepromRead` (`at`, `into`, `len`, `reply`) and
`EepromWrite` (`at`, `from`, `len`, `reply`), each answered by one
`EepromDone` (`status`, `bus`, `moved`). A read of length zero is a
probe: ok when the part acknowledges its address. The statuses
(`EepromStatus`): `ok`; `out_of_range` (past the part's end, answered at
receipt with the wire untouched); `rejected` (the pending FIFO full);
`no_device`; `nack` (a data byte refused: the CAT24C256's write protect);
`write_timeout`; `unconfirmed` (a piece acknowledged by the part, then a
poll the bus failed: that page sent, its cycle not seen to end); `bus` (the bus failed the tenure: a held line, a busy
bus, arbitration, a bus error, the arbiter's timeout - the I2C code is
in `bus`); `verify` (the read-back differed).

The constants a program may read: `bytes`, `page`, `read_chunk` and
`write_chunk` (the most data bytes one tenure carries), `poll_period_ticks`
and `max_polls`, and `fits(at, len)`, constant-evaluated. The
diagnostics, read from main context: `last_polls()` and
`last_cycle_ticks()` (the last write cycle, to one poll period),
`busy_waits()` (tenures that met a busy part) and `rejected_count()`.

The traits: `Cat24c256`, `Mchp24aa256`, `Mchp24lc256` and `Mchp24fc256`,
each stating `bytes`, `page`, `address_bytes`, `write_cycle_ms`,
`max_hz`, `cycle_rewrites` and `wp_nacks_data`. A part whose memory is
larger than its address bytes reach (a 24C16, a 1 Mbit part) carries the
upper bits in the device address's low bits; the driver derives them
and keeps every read tenure inside one such block.

## How to use it

**A read**, into a buffer of the requester's, then the answer (an
excerpt; the setup is the smallest use's):

```cpp
uint8_t back[64];
brio::post<Eeprom>(brio::EepromRead{.at = 0x0100,
    .into = brio::lend<brio::Lease::reply>(back), .len = sizeof back,
    .reply = brio::reply_to<App, brio::EepromDone>()});
// EepromDone: status ok, moved 64; back[] holds the bytes
```

**A probe** - is the part there and ready - is a read of no bytes:
`brio::EepromRead{.at = 0, .into = {}, .len = 0, .reply = ...}`, ok or
`no_device` after the poll bound.

**A run checked before it is posted**, where the address is computed:
`static_assert(Eeprom::fits(table_at, sizeof table))` at compile time,
or `Eeprom::fits(at, len)` at run time - the object answers
`out_of_range` either way.

**Faster, and checked.** The options are named in the third argument;
the speed's enumerator is the family's own (an excerpt for a board whose
`I2cEeprom` names a part that takes 400 kHz, on a bus timed at 50 ms):

```cpp
using Bus = brio::I2cBus<Host, P, 4, brio::BusPassThrough, brio::ticks_from_ms<P>(50)>;
using Eeprom = brio::Eeprom24<board::I2cEeprom, Bus,
                              {.speed = brio::I2cSpeed::fast_400k, .verify = true}>;
```

**Two requesters** post to the same object as they would to the bus:
their runs are served in arrival order, one at a time, and a read posted
after a write of the same bytes sees the new bytes.

**Another density** is one struct of the seven constants written from
its data sheet, named as `Part` in the board file's `I2cEeprom` in place
of `Cat24c256`; no line of the driver changes.

**On the host**, the same object over a simulated bus and part (an
excerpt from `test/test_eeprom24`, `App` a requester of the test's):

```cpp
struct Device {
    using Part = brio::Cat24c256;
    static constexpr uint8_t address = 0x50;
};
using Host = brio::SimI2cHost<0>;
using Bus = brio::I2cBus<Host, brio::HostPlatform>;
using Eeprom = brio::Eeprom24<Device, Bus>;
static brio::SimEeprom24<brio::Cat24c256> part;   // or a struct written from the sheet
Host::attach(0x50, part);
```

## Cost

**The wire.** A page tenure is the device address, two address bytes and
64 data bytes: 67 bytes, 1.05 wire bytes per byte stored, 603 bit times
and a START and a STOP. With the sheets' worst tWR of 5 ms after each
page:

| SCL | a page on the wire | with tWR | write rate | the cycle's share |
|-----|--------------------|----------|------------|-------------------|
| 100 kHz | 6.05 ms | 11.1 ms | 5.8 kB/s | 45 % |
| 400 kHz | 1.51 ms | 6.5 ms | 9.8 kB/s | 77 % |
| 1 MHz | 0.61 ms | 5.6 ms | 11.4 kB/s | 89 % |

The cycle is seen over up to one poll period after it ends (about 1 ms on
a 1 kHz tick), which the figures leave out. A 400 kHz wire carries
44 kB/s: a read reaches 98 % of it (259 wire bytes for 255), a write
22 %, the gap being the part's own limit of a page per cycle. Bytes
written one per run cost four wire bytes and a cycle each: 64 of them
take 0.33 s against one page's 6.5 ms.

**The core**, counted from the release listing of `test_avr_i2c_eeprom`
on the AVR128DB64 (avr-gcc 16.2, -Os, the AVRxt cycle table), the
kernel's posts and the arbiter's dispatch left out: a write
piece is about 150 cycles of the object's own (the piece cut, the request
filled, the post) plus the copy, 7 cycles a byte in the C library's
memcpy (456 for a page); a poll is about 145 (the poll sent, the bus's
answer kept and taken back, the not-acknowledged branch), the kept
answer costing two masked sections of a few stores each. At 24 MHz a
page costs the core about 25 us and six polls about 36 us, against
11.1 ms of wire and cycle at 100 kHz. A read copies nothing. The
object's code is about 2 KB an instance on the AVR, each `Eeprom24`
instantiation its own. Measured (Bench findings), each of the object's
turns costs several times its count.

## Bench findings

`test/test_eeprom24` establishes, off any hardware, against a part
modelled from the data sheets' numbers typed in the suite (not from the
driver's traits): every alignment of a run against the pages written and
read back with its neighbours untouched and one write cycle per page
touched; a read of 600 bytes in three tenures, and in one over a Request
with sixteen-bit lengths; the part's last byte, and one byte past it
refused with no tenure; every poll index - a cycle of c ticks seen over
at poll c, for c from 1 to the bound - and the bound's run-out ending
`write_timeout` after exactly `max_polls` polls; a poll still on the bus
across five timer firings sending no second one; a write whose third
cycle never ends answering 128 bytes moved; a busy part at the first
tenure waited out once; a tenure refused again after the poll answered
ending `no_device`; a probe of an empty address ending `no_device` after
the tenure and the bound; a held line ending `bus` with `i2c_line_held`
and the next run going as any; the bus's queue refusing the object's
post, the run ending `bus` with `bus_rejected` at once; a write cut at
each of its three tenures with two codes, each answering 64 bytes per
page before it and leaving the cut page old; a poll cut after a piece
ending `unconfirmed`, before one `bus`; a read cut in its second tenure
answering 255 bytes moved; the CAT24C256's write protect ending `nack`
with nothing written, the 24LC256's silent one caught by the verify
option; the pending FIFO's order and its refusal; the held slots given
back by a re-init; on a timed bus whose simulated tenures spend their
wire time, a raw read past the timeout recovered and every tenure of the
driver inside it; with the bus listed above the object and the object's
queue full, the bus's answer kept and every run the queue took
answered; a traits type claiming a page twice the sheet's seen to write
the wrong bytes; the votes plain and as a commitment; and a part with
its upper memory address in the device address written across a block's
end and read back in two tenures.

On the AVR128DB64 board the bring-up check (the raw page write of the
board's page, [../boards/avr128db64.md](../boards/avr128db64.md)) saw
the part's cycle over after 14 address polls sent back to back at
100 kHz. `test_avr_i2c_eeprom` - every byte checked, a run across three
page ends, the last byte and past it, the polls of eight cycles against
the bound the sheet's tWR and the tick's tolerance give, a part busy at
a run's start staged every run by a raw write and judged waited out
once, two requesters at 400 kHz and 1 MHz - passed whole (35 verdicts),
and each of its letters a to f passed ten runs of ten. Letter g times
the object's turns on the cycle counter (five runs of five, a page of 64
bytes at 100 kHz, 24 MHz, the ruler's 66 cycles taken off): the page's
arrival and its piece 1429 cycles against the count's about 606 (150
and the copy's 456), the tenure's answer 638, and a poll 1078 to 1109
cycles a turn against the count's about 145 - three or four polls a
page, the page read back whole.

## Not covered yet

Driver gaps:

- **Other densities.** Only the 256 Kbit sheets were read. A 24C02 to
  24C16, a 24C512, a 1 or 2 Mbit part each needs its traits struct from
  its own sheet, and a part whose block-select bit is not the lowest
  device address bit (Microchip's 24xx1025 puts it in the A2 position)
  needs one more traits member, born with that part.
- **The supply-dependent ceiling.** `max_hz` is the ceiling over the
  supply range named beside it; a board below that range (a CAT24C256 or
  a 24FC256 at 1.8 V takes 400 kHz, a 24AA256 100 kHz) is the program's
  to keep under, until a board file states its supply voltage.
- **The DMA engine for long reads.** The Request's `engine` stays at its
  default, the host's interrupt. Born with a first program that measures
  the core cycles a long read costs on its family, the length from which
  `dma` costs less being each family's document's figure.
- **A command phase in the I2C Request**, which would save the staging
  copy and its RAM (the address bytes and a page): it changes every host
  and its DMA paths, against a copy of 7 cycles a byte on the AVR; weighed
  with the I2C contract's next revision.
- **A record layer above** - a CRC per record and two copies under a
  sequence number, so a torn page reads as a bad record and the older
  copy stands - and an SPI 25xx part under the same events: each born
  with its first user.

Implemented but not bench-verified:

- **Where the measured turns' cycles go**: each turn costs several
  times the object's own count (Bench findings); the count leaves out
  the kernel's post and the arbiter's dispatch around each turn, and
  how much of the difference they are is not taken apart - the same
  turns timed with the object's body alone would.
- **A power cut inside a write cycle.** Host-modelled; staging it needs
  the part's supply on a pad a GPIO switches, which the board does not
  have (the part shares the microcontroller's supply).
- **Write protect, both ways, and the verify option.** Host-tested; the
  board's WP pin is open, and staging needs it on a GPIO.
- **A reset of the microcontroller inside a write cycle.** What it
  exercises - a part busy at a run's start - letter e stages every run
  without one; a reset itself would need its moment keyed on the STOP on
  the wire, which the host reports only as a command written.
- **1 MHz.** Letter f prints it and does not judge it; judging it needs
  the board's rise times measured against Fast-mode Plus.
- **Every other family's host.** `brio check` compiles the object over
  each family's `I2cHost` (and the STM32F4's FMPI2C host) for every part
  that bonds the host's pads; none has run it.
- **The commitment** (votes on a managed platform): host-tested only.
- **The Microchip parts**: no board carries one; their traits are the
  sheet's, and the host suite runs a 24LC256 modelled from its sheet.
