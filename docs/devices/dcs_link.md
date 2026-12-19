# The link a command panel is spoken to over

This document is for a programmer who connects a display controller
that keeps its own pixels (a DCS panel, [dcs.md](dcs.md)) to a family's
SPI host, or who writes a link for another bus. A link carries one
command and the bytes that belong with it, as one transaction on the
bus, and knows nothing else. `devices/dcs_link.hpp` holds two things:
`DcsLink`, the concept a panel driver is written over (a concept is a
compile-time list of requirements on a type: here three functions,
`command`, `write` and `read`, each answering `bool`); and
`DcsSerialLink<Host>`, the realization over the four-wire serial
interface (clock, data, select and a data/command line), built over any
family's `SpiHost` unchanged.

The smallest use, a link over a family's own host (an excerpt of "How
to use it" below):

```cpp
using PanelHost = brio::SpiHost<1, panel_pins>;
using PanelLink = brio::DcsSerialLink<PanelHost>;

PanelHost::Request write{};
write.cs = Cs::ref();
write.dc = Dc::ref();
write.cs_setup_us = 1;
write.clock = brio::SpiClock::div8;       // under the write ceiling
write.mode = brio::SpiMode::mode3;        // one the panel's traits take; no frame gap on a PL022
write.bits = brio::SpiDataSize::bits8;    // where the stratum has one
PanelHost::Request read = write;
read.clock = brio::SpiClock::div32;       // under the READ ceiling, which is lower

PanelLink link{PanelLink::Config{write, read}};
```

Line by line: `PanelHost` names the family's SPI host on its instance
and pads (the family's document says how); `PanelLink` is the link over
it. `write` is a prototype request: a request of that bus filled as the
application would fill any other - the chip select and the D/C pin as
run-time pin references, the select's setup time in microseconds, the
rate, the SPI mode, and the frame size where the family's request has
one - but never sent as it stands. `read` is the same with a slower
clock, because a controller's read ceiling is lower than its write
ceiling. The constructor copies both once; the link then runs every
transaction from those copies.

What decides correctness even there:

- **The link must not be copied or moved, and is held by reference.**
  Its copies of the prototypes lend the command byte from inside the
  link object, so copying and moving are deleted ("The link does not
  move" below).
- **Both prototypes carry an 8-bit frame.** A wider frame is refused at
  construction: `valid()` reads false and every verb answers false
  without touching the bus.
- **The host is the program's while it uses the link.** Every verb
  hands a polled request (one that runs to completion inside the call)
  straight to `Host::start()` and returns when the transaction is over,
  so a verb waits for its whole transfer on the wire, and a large memory
  write called from an active object's handler (an active object is a
  component with its own event queue, served one event at a time by the
  kernel) holds every other active object for that long. No `SpiBus`
  arbiter queue is involved: this is the synchronous, direct shape.
- **The select's setup time needs a running timer.** `cs_setup_us = 1`
  is a wait on the family's microsecond counter (SysTick on the STM32
  families, the STK on the QingKe ones), so the program starts its ticker before the first verb. On
  the STM32F4, the STM32G0, the STM32H5 and the QingKe families the host refuses the request
  otherwise: the verb answers false, `status()` is `spi_rejected` and
  nothing reached the panel. The other 32-bit hosts skip the setup in
  silence; the AVR's is a counted loop and needs no timer
  ([../design/spi-bus.md](../design/spi-bus.md), "Chip-select setup time
  is a device parameter").
- **A buffer handed to a verb is the caller's again when the verb
  returns.** The link lends the caller's span to the engine for that
  one transaction (a loan under `Lease::reply`, kernel/borrowed.hpp)
  and keeps nothing.

The page goes on with the documents of record, what the design says,
the types and verbs, how to use it (the three verbs, and the same link
over the host made of RAM), what the host suite establishes, and what
is not covered.

## Documents of record

None outside this repository. The link is a
contract of brio's own, stated in
[../design/gfx.md](../design/gfx.md)'s "The command tier" and shaped, on
its serial realization, by the transaction descriptor of
[../design/spi-bus.md](../design/spi-bus.md). Header:
`devices/dcs_link.hpp`; the vocabulary carried over it is
`devices/dcs.hpp` ([dcs.md](dcs.md)) and a controller's traits are
[ili9481.md](ili9481.md)'s. Suite: `test/test_dcs_link` (host, no
hardware), which drives the link over a SPI host made of RAM
(`brio/host/sim_spi_host.hpp`, [../host/README.md](../host/README.md))
against the simulated ILI9481.

## What the design says

**A link carries a command and the bytes that belong with it, in one
tenure of whatever bus it owns** (a tenure is the time one transaction
holds the bus). That is the whole of its job. It knows
no command code, no pixel format, no window and no dummy byte, which is
what lets one panel driver sit over a four-wire serial bus, an 8080
parallel bus and a DSI host without a branch: the four layers of the
command tier are the vocabulary, a controller's traits, the link, and
the driver that is the three of them together.

**A read comes back raw.** The bytes as the link clocked them - a dummy
clock, a dummy byte, a line nobody drove, all of it still in the buffer.
What a controller makes of them is that controller's `read_framing`
([dcs.md](dcs.md)'s `DcsReadFraming`) and the driver applies it. A link
that realigned a stream would have to know which controller is on the
other end, and the next link would realign a stream that was never out
of step.

**A memory write is not a command, even where it is the same bytes.**
The two verbs exist because on some links they are two things: a
parallel bus stores a pixel as one word and a parameter as a byte, and
DSI sends a long packet for the one and a short packet for the other.
The serial link implements both with one function and says so; a driver
that spelled them the same would be rewritten at the second link.

**The synchronous face is the whole of what exists.** Every verb
completes on return - `true` = done and accepted, `false` = refused or
failed. That is the direct surface shape of the command tier (every
drawing call a synchronous transaction on the link: a bring-up, a
suite, a program that owns its bus; "The command tier" of
[../design/gfx.md](../design/gfx.md#the-command-tier) names the three
shapes, direct, tiled and memory-mapped), and the memory-mapped shape
needs no link for its pixels at all. The asynchronous face waits for
the tiled pipeline, for the reason in the gap list below.

**The configuration of the serial link is two prototype requests.** The
strata do not spell a bus transaction the same way - the rate is an enum
on most, a `uint8_t baud` divisor on the SAM, a prescaler pair on the
PL022, and only some Requests carry a frame size - so the link reads
none of those fields. The application fills a request of its own bus
exactly as it would fill any other, and the link copies it once, at
construction. There are two because a controller's read ceiling is not
its write ceiling: a third of it on the ILI9481.

**A verb copies nothing: it fills the member in place and lends it.**
What every tenure of a prototype shares is written into the link's copy
once, by the constructor - the command byte lent from a member of the
link's own, `cmd_len` of one, a null reply, `SpiEngine::polled` - and a verb stores
only what its transaction brings, the two spans and the length, then
hands the member to `Host::start()`. The arbiter's contract
([../design/spi-bus.md](../design/spi-bus.md)) is what makes the lend
enough: a request is lent for the call, and a polled one completes inside
it, so nothing of the member is read after the return. Counted in the
compile fixtures' listing (`test/family_stm32f4/devices_link.cpp`,
`test/family_avrxt/devices_link.cpp`): a verb is the command byte, the two
spans and the length - four stores on a Cortex-M4, seven on the AVR -
where it was a 48-byte copy of the prototype plus seven field stores on
the M4 and a 21-byte copy loop plus twelve on the AVR. Both spans are
stored on every verb, one of them null: a stale loan left in the member
would be written by the engine on the next tenure of the other verb,
and the suite stages exactly that.

**The link does not move.** Its two prototypes carry the loan of the
command byte from construction on, which is a pointer into the link
itself; a copy would lend the original's byte, so copying and moving
are deleted. A panel driver holds its link by reference, which is how it
was always meant to be held.

**The mode is the panel's to judge, and the link shows it.** Which SPI
modes a controller's serial interface takes is a fact of the controller
(its traits, [ili9481.md](ili9481.md)); the link knows no controller, but
it exposes the mode each prototype carries, as the stratum spells it,
and `dcs_spi_mode_number()` turns any stratum's enum into the number
every data sheet uses (CPOL in bit 1, CPHA in bit 0) by reading its
spelling - `mode0`..`mode3` are the vocabulary's names on every family
and on the simulated host - and never its value. The panel driver
([dcs_panel.md](dcs_panel.md)) is the layer that holds the two against
each other, and neither it nor this file names a family's enum.

## Types and verbs

| Type | What it is |
|------|------------|
| `DcsLink` | The concept a panel driver is written over: three verbs, all complete on return |
| `DcsSerialLink<Host>` | The four-wire serial realization over ANY stratum's `SpiHost`; neither copyable nor movable |
| `DcsSerialLink<Host>::Config` | The two prototype requests: `write` and `read` |
| `DcsSerialLink<Host>::Mode` | The mode as that stratum spells it - the type of the Request's `mode` field |
| `dcs_spi_mode_number(m)` | The number of a mode (CPOL in bit 1, CPHA in bit 0) read off the spelling of any stratum's mode enum |

The concept's three verbs, each answering `bool`:

| Verb | What it does |
|------|--------------|
| `command(c, parameters)` | A command with its parameter bytes, of which there may be none |
| `write(c, bytes)` | A memory write: the command, then the pixel bytes |
| `read(c, in)` | The command, then `in.size()` bytes clocked in, RAW |

What the serial realization adds:

| Verb | What it says |
|------|--------------|
| `valid()` | Both prototypes carry a byte-wide frame. A verb refuses while this is false |
| `write_prototype_valid()`, `read_prototype_valid()` | Which of the two the constructor refused |
| `write_mode()`, `read_mode()` | The mode each tenure runs in, as the application set it - for the panel driver to hold against its controller's traits |
| `status()` | The engine's own code for the last request it was handed - what to read after a `false` |

Four rules the realization keeps, each of which a suite checks:

- **A verb is `Host::start(r) && Host::status() == spi_ok`.** A polled
  request completes inside `start()` by the arbiter's contract
  ([../design/spi-bus.md](../design/spi-bus.md)), so `start()` answers
  `true` for it and the status carries the engine's code: on a host whose
  polled loop has a spin budget, every host but the AVR's, a polled transfer
  whose peripheral does not clock comes back `spi_stalled` from inside
  `start()`.
  A `false` from `start()` is the asynchronous answer, which no host in
  the tree gives for a polled request. Only the link's own refusals
  (`valid()` false, a span over 65535 bytes) run no transaction and
  leave `status()` as the previous transaction left it.
- **The command byte is a member of the link.** A Request lends its
  `cmd` buffer under `Lease::reply`; on a polled request the reply is
  inside `start()`, so the byte must outlive the call and belong to the
  link - not to a function that returns before the loan is over, and not
  to a static two links would share.
- **The frame must be a byte.** Every engine that has a frame size
  counts `cmd_len` and `len` in FRAMES and this link counts BYTES, so a
  prototype whose frame is wider is refused at construction. Where a
  Request has no frame size at all there is nothing to check, and the
  link detects which case it is with a `requires`.
- **The prototype is copied once and the member is lent.** The
  application's own copy changed after construction changes nothing;
  a read's buffer is not written by a write that follows it, and a
  read clocks 0xFF whatever the last write sent, because both spans
  are stored on every verb; and the tenures complete inside `start()`
  under the host's deferred completion style too, because they are
  polled.

## How to use it

A link over a family's own host - the select and the D/C pin, the setup
time, the rate, the mode and the frame size are that stratum's, and the
link reads none of them but the mode, which it only shows:

```cpp
using PanelHost = brio::SpiHost<1, panel_pins>;
using PanelLink = brio::DcsSerialLink<PanelHost>;

PanelHost::Request write{};
write.cs = Cs::ref();
write.dc = Dc::ref();
write.cs_setup_us = 1;
write.clock = brio::SpiClock::div8;       // under the write ceiling
write.mode = brio::SpiMode::mode3;        // one the panel's traits take; no frame gap on a PL022
write.bits = brio::SpiDataSize::bits8;    // where the stratum has one
PanelHost::Request read = write;
read.clock = brio::SpiClock::div32;       // under the READ ceiling, which is lower

PanelLink link{PanelLink::Config{write, read}};
```

The three verbs, with the vocabulary's own packers:

```cpp
link.command(brio::Dcs::slpout, {});                        // no parameters
link.command(brio::Dcs::caset, brio::dcs_window(x0, x1));   // a window's edge
link.write(brio::Dcs::ramwr, std::span<const uint8_t>(pixels, n * 3));

uint8_t raw[1 + 3 * n];
link.read(brio::Dcs::ramrd, raw);   // raw[0] is the dummy byte the traits name
```

The same link over the host made of RAM, which is what a suite does -
one line differs, and it is the Host type:

```cpp
using SimLink = brio::DcsSerialLink<brio::SimSpiHost<0>>;

brio::SimSpiHost<0>::attach(panel_cs, panel_front);   // the device on the line
SimLink link{SimLink::Config{write, read}};           // requests of the sim's bus
```

## Bench findings

None are this document's: the link moves no byte of its own, and what it
adds to a transaction - one command byte, a length, a completion style -
is judged where every byte of it can be seen. `test/test_dcs_link`
establishes, off any hardware, that the link's three verbs reach a
simulated ILI9481 with the bytes the bench measured: the device code
back raw and one dummy clock late (`01 02 4A 40 FF`), the
single-parameter reads aligned, RDDID and RDDST all ones, a block
written and read back pixel for pixel behind its `0x80`, a read memory
continue picking up where the clocks stopped, the BGR bit acting on the
write alone, and a prototype with a wider frame refused with no
transaction reaching the panel; and about the link's own request, that
the application's copy changed after construction changes nothing on the
wire, that a read's buffer survives a later write and a read sends 0xFF
after a write, that the tenures complete inside `start()` in the host's
deferred style too, and that the mode accessors answer what each
prototype was given.

What the same suite establishes about the host under it - the select
falling before the first byte and rising after the last, the D/C low for
exactly `cmd_len` frames and high for `len`, a null `tx` clocking 0xFF,
a select line with no device reading 0xFF, and the arbiter of
`util/bus_master.hpp` driving it in both completion styles - is
[../host/README.md](../host/README.md)'s.

## Not covered yet

Driver gaps:

- **The asynchronous face** - a memory write answered later instead of
  on return. Born with the TILED surface shape, because its shape is
  decided by what a tile transfer needs and not by what a link could
  offer; on this realization it is the same Request with `SpiEngine::dma`
  and a real `ReplyTo<SpiDone>`, posted to a `SpiBus` arbiter instead of
  handed to the engine, the tile on loan until the reply lands. The
  prototype pair above is already the configuration it would take.
- **The DSI realization and the parallel one.** Each is born with the
  panel that needs it. The DSI host's `dcs_write(command, parameters,
  count)` / `dcs_read(command, buf, len)` pair
  (`brio/stm32f4/dsi.hpp`) satisfies the three verbs through a thin
  adapter that reshapes nothing, which is the check the concept was
  written against; the 8080 bus, where a store IS the transfer, waits
  for a panel wired to one.
- **Where a read's FRAMING belongs.** Today it is a fact of the
  CONTROLLER - `read_framing` is a traits member - and the link is
  silent about it. That is right for the four-wire serial interface,
  where the dummy clock is the controller's own; it may be wrong in
  general, since the same controller behind a DSI host answers a read
  with no dummy at all. Deciding it from one controller on one link
  would be deciding it from the only case there is, so it waits for the
  second traits type over another link, and the driver is where the
  choice would be felt.
- **A frame wider than a byte.** Declined until a panel takes sixteen
  bits a pixel over sixteen-bit frames: a link that counted frames would
  have to know the pixel format to turn a byte span into a length, which
  is the one thing this file may not know. The refusal is a run-time
  answer (`valid()`), not a compile-time one, because the prototype is a
  value the application fills.
- **The backlight and the tearing effect pin.** Not on the link and not
  missing from it: they are the panel's wires and not the bus's. The
  reset line, which is the third of them, belongs to the driver that
  owns the wake sequence and is there ([dcs_panel.md](dcs_panel.md));
  the other two wait for a program that needs one.

Implemented, not bench-verified: the serial link against the glass. Its
every byte is the bench's already - the suite's expectations were
measured on an ILI9481 module over a four-wire serial interface - but
the code that produces them has only ever run against RAM. What would
measure it is the panel driver ([dcs_panel.md](dcs_panel.md)) on that
module, where this link replaces the transaction function a bring-up
writes by hand.
