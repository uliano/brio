# SPI - the serial peripheral interface (AVR DA, DB and EA)

This document is for a programmer who needs an SPI bus: a display, an
ADC, a touch controller or a memory driven by this chip as the host, or
this chip answering another host as a client. `Spi<n>` is the resource,
one function per register fact of instance `n`; the class is a
monostate (its state is static and it has no instances). Over it sit
two tasks (a task, in brio, is a driver layer with state of its own
over a resource, served from its peripheral's interrupt or called by an
active object). `SpiHost<n, route>` is the transfer engine: it moves one
transaction - an optional command phase, then a data phase, inside one
chip-select window - polled, inside the call that starts it: these parts
have no DMA controller, and a host's other way to run a request,
asynchronous, is DMA ([design/spi-bus.md](../design/spi-bus.md), "Two
ways to run a request"), so this host refuses it.
`SpiClient<n, route>` serves a host's transaction as one polled run (a
run is the unit a transport moves: a buffer and a length, a single byte
its degenerate case). A program reaches the engine through the arbiter
`SpiBus` ([design/spi-bus.md](../design/spi-bus.md)), an active object
(a component of a brio program with its own event queue, served one
event at a time by the kernel,
[learn/introduction.md](../learn/introduction.md)) that runs the
transactions the other active objects post to it, one at a time, and
answers each with an `SpiDone`.

The smallest use, a command byte and its data sent to a device on
SPI0's DEFAULT route through the arbiter, as "How to use it" below
writes it:

```cpp
using SpiHw = brio::SpiHost<0>;                 // DEFAULT route
using Bus = brio::SpiBus<SpiHw, P>;
SpiHw::init(clock);                             // optionally: init(clock, max_sck_hz)
brio::post<Bus>(SpiHw::Request{
    Cs::ref(), Dc::ref(),
    brio::lend<brio::Lease::reply>(cmd), 1,
    brio::lend<brio::Lease::reply>(data), {}, len,
    brio::reply_to<Me, brio::SpiDone>(),
    brio::SpiClock::div4, brio::SpiMode::mode0, brio::SpiEngine::polled});
```

Line by line: `SpiHw` names the engine over SPI0 on its DEFAULT route
(PA4 MOSI, PA5 MISO, PA6 SCK; the SS position, PA7, stays a GPIO,
because the engine sets SSD and the chip selects are its own); `Bus`
names the arbiter over that engine, `P` being the platform type
(`brio::AvrPlatform`); `init()` makes
the instance a host in buffer mode with SSD set, and takes the clock
task's tag (`constexpr SysClock clock;`, [clkctrl.md](clkctrl.md)) and,
optionally, a ceiling for SCK in hertz; the `Request` names the select
and the D/C pin as `PinRef`s, lends the one-byte command and the `len`
data bytes until the reply (`lend<Lease::reply>`), leaves the receive
buffer null (`{}`: the received bytes are discarded), names the active
object `Me` and the event `SpiDone` the reply goes to, the division of
CLK_PER (here CLK_PER/4), the transfer mode, and the way to run it:
polled, so the whole transaction runs inside the arbiter's dispatch and
the reply follows at once. No vector is bound: the host arms no
interrupt.

What decides correctness even there:

- **`init()` comes after the clock task's `init()` and before `sei()`.**
  The SCK rate is a division of the CLK_PER in force, but the
  microseconds of a request's `cs_setup_us` and the division a ceiling
  resolves to are computed from the rate the clock type claims, not read
  from the hardware. The code checks only that a `DynamicClock` lists
  the engine among its users (a compile error otherwise). `init()`
  returns false when the package does not bond the route's SCK, or when
  even CLK_PER/128 is faster than the ceiling.
- **Every request runs `SpiEngine::polled`, the field's default.** A
  request naming `SpiEngine::dma` asks for the asynchronous way, which is
  DMA: this host refuses it at once - `start()` answers with `spi_rejected`, the
  `SpiDone` carries it, and nothing reaches the wire. `SpiHw::has_dma`
  is false, so a program that relies on the asynchronous way states it
  with `static_assert(SpiHw::has_dma)` and fails to compile here;
  nothing else checks the field before the request runs.
- **The select and the D/C pin are the program's to configure**: driven
  high and made outputs before the first request. `init()` does not
  touch them; the engine only clears and sets them around each
  transaction, and at its end a request leaves both high. Nothing fails
  here once the select has fallen - no bound and no stall, every burst
  ending inside `start()` - and a refusal moves neither (`test_avr_spi`
  letter j).
- **The buffers are lent**: the requester does not read or write `cmd`,
  `data` or a receive buffer from the post until its `SpiDone` arrives.
  Nothing checks it ([util/bus_master.hpp](../../brio/util/bus_master.hpp)).
- The arbiter and every active object that posts to it are listed in
  the kernel's run list (`brio::Tenuto<P, ..., Bus>::run()`, after
  `sei()`), and a request holds the arbiter's dispatch for the whole
  transfer, global interrupts enabled: every active object below the
  arbiter waits it out, and one above it preempts it only under the
  preemptive kernel.

The rest of this page, in order: the documents of record; what the
silicon does; the types and verbs; how to use it, one example per use;
the bench findings, most of the page - the bit rates, the buffer mode,
the read the silicon does not take, the engine's cost (counted in the
listing and measured by the benchmark skeleton, the app that measures
the drivers' costs, [design/benchmark.md](../design/benchmark.md)), the
client's runs, the AVR64EA48's own figures and the two-board facts; and
what is not covered.

## Documents of record

AVR128DB28/32/48/64 data sheet DS40002247B (SPI
chapter 28, PORTMUX chapter 17, electricals 39.15), errata DS80000915F
(2.11.1 and clarifications 3.5.1, 3.5.2, 3.7.3) and, for the DA parts,
DS80000882C (2.10.1); for the AVR64EA28/32/48 DS40002443A (SPI chapter
26 - the DB's chapter word for word - PORTMUX 17.3.5) and DS80001048D
(clarifications 3.1, 3.2, 3.7 = the DB's 3.5.1, 3.5.2, 3.7.3). Three
items shape the code, and a fourth is a warning:

- **DB 2.11.1, SPI1 ALT2 on 48-pin devices**: the position is
  non-functional there (rev. A4/A5; fixed in B0). The 48-pin device
  headers still list it, with MOSI on PB4 and MISO on PB5 and no SCK or
  SS position at all - so the driver refuses it on every 48-pin part of
  both families, at compile time and at run time. Here an erratum beats
  the device header.
- **DA 2.10.1, SSD with the pinless route**: with PORTMUX.SPIROUTE at
  NONE the Client Select line must be disabled (CTRLB.SSD = 1) or Host
  mode does not survive. It is listed for every DA revision and not at
  all for the DB, but the configuration it forbids - a pinless host
  still watching an SS input no pin can hold high - has no use, so it is
  refused on both families.
- **clarification 3.7.3, the timing tables**: the host's SCK ceiling is
  f_CLK_PER/2 and a client's is f_CLK_PER/6 (the chapter's own "two
  peripheral clock periods per SCK phase" would say /4; the tighter
  table wins). `spi_max_host_sck_hz` / `spi_max_client_sck_hz`.
- **clarification 3.5.2** also warns that a client in buffer mode near
  its maximum SCK may not set up data in time for the first sample edge
  of a back-to-back transfer.

**The AVR EA's route table** (DS40002443A 17.3.5, table 3-1): SPI0
alone, its field three bits wide - DEFAULT PA4-PA7, ALT1 PE0-PE3 (48
pins), code 2 reserved, ALT3 MOSI PA0 / MISO PA1 / SCK PC0 / SS PC1,
ALT4 PD4-PD7, ALT5 PC0-PC3, ALT6 MOSI PC1 / MISO PC2 / SCK PC3 / SS
PF7, NONE = 7. brio names routes, never codes: `SpiRoute::alt3..alt6`
exist only where the layout has them and `alt2` only where it does not
(the DA/DB), every code is the device tables' `spi_route_codes`
([avrxt/device_tables.hpp](../../brio/avrxt/device_tables.hpp), the
reserve: the table of what each part has, read off the device header), and
`routed()` maps the code back. Two routes are refused at compile time on
the EA, each by name: **ALT6**, whose SS is PF7 - the UPDI pin, a GPIO
only with FUSE.SYSCFG0.UPDIPINCFG = 0, which leaves the part unreachable
without a high-voltage programmer; and **ALT3**, whose signals cross two
ports, which the pin hand-over (one port per route) does not drive (a
driver gap below). The engines over the table are the DB's, the IP being
the same register for register, and measured so on the EA board (Bench
findings, "On the AVR64EA48"). On NONE the internal select reads high:
a pinless host whose SSD is cleared by hand keeps Host mode and transfers
(measured; the header's "SS set to 1" for NONE, no data-sheet text) -
`init()` still refuses the configuration, for want of a use.

Driver: [avrxt/spi.hpp](../../brio/avrxt/spi.hpp). The arbiter above it:
[spi-bus.md](../design/spi-bus.md) (`util/bus_master.hpp`,
`util/spi_bus.hpp`). Reference test: `test_avr_spi` - a letter is one
command key of the suite's console and the group of verdicts it runs;
`z` runs the single-board set (letters a to j, t and x) and `y` the set
that needs a partner board running `spi_peer` (k to s, u, v and w).

## What the silicon does

One 8-bit shift register shifting out and in at the same time, a clock
generator used only in host mode, and two roles:

- **host** - a write to DATA starts a transfer; the host drives SCK,
  MOSI and (if it wants to) SS, and reads MISO;
- **client** - SS, SCK and MOSI are inputs and the host sets the pace;
  MISO is driven only while SS is low, the pad tri-stating itself when
  the client is deselected, and the SS pin's rising edge resets the
  client's state machine (a partial byte is lost).

Both roles run in one of two buffering regimes, chosen by CTRLB.BUFEN,
and the regime decides which of the two INTFLAGS layouts the same
register address carries:

| | normal mode | buffer mode |
|---|---|---|
| transmit | single-buffered: a write during a transfer is ignored and sets WRCOL | double: DATA + a transmit buffer, DREIF says there is room |
| receive | double-buffered: read before the next transfer ends or lose it | a two-deep FIFO plus the shifter; BUFOVF marks the loss |
| flags | IF, WRCOL | RXCIF, TXCIF, DREIF, SSIF, BUFOVF |
| clearing | IF: write one to it, or read INTFLAGS then access DATA. WRCOL: only that read-then-DATA sequence | TXCIF/SSIF/BUFOVF: write one. RXCIF and BUFOVF also clear by reading DATA; DREIF clears by writing DATA and by nothing else |

A host with CTRLB.SSD = 0 watches its SS pin: an SS input driven low by
somebody else clears CTRLA.MASTER, the instance becomes a client, and IF
(normal) or SSIF (buffer) is raised. Nothing but the application puts it
back. An SS pin configured as an output is not watched at all (table
28-2), and with SSD = 1 the pin is free for any other use - which is
what a bus with software chip selects wants.

Seven bit rates: PRESC divides CLK_PER by 4, 16, 64 or 128 and CLK2X
halves that. CLK_PER/64 is reachable twice (PRESC DIV64 alone, PRESC
DIV128 doubled); `SpiClock` names the seven distinct divisions and
`spi_presc_bits` picks the canonical encoding.

On the AVR DA and DB the routes are PORTMUX.SPIROUTEA, two bits per
instance. Both instances exist on every package of the two families;
what varies is how many positions a package bonds (the AVR EA's table,
SPI0 alone, is under "Documents of record" above):

| | 28/32 pins | 48 pins | 64 pins |
|---|---|---|---|
| SPI0 DEFAULT | PA4-PA7 | PA4-PA7 | PA4-PA7 |
| SPI0 ALT1 | - | PE0-PE3 | PE0-PE3 |
| SPI0 ALT2 | - | - | PG4-PG7 |
| SPI1 DEFAULT | PC0-PC3 | PC0-PC3 | PC0-PC3 |
| SPI1 ALT1 | - | PC4-PC7 | PC4-PC7 |
| SPI1 ALT2 | - | refused (errata 2.11.1) | PB4-PB7 |
| NONE | pinless | pinless | pinless |

The signals are always in the order MOSI, MISO, SCK, SS. The pinless
route leaves an instance running with no pins: the shift register, the
flags and the host's SCK event generator all work.

The SPI has one interrupt vector for both layouts, one event generator
(the host's SCK level, `EvSpiSck`), no event users, and no DBGRUN or
RUNSTDBY control of its own.

## Types and verbs

| Entity | What it is |
|--------|------------|
| `SpiRoute`, `SpiSignal`, `SpiPin` | the route vocabulary; `spi_route_exists`, `spi_pin` and the device tables' `package_pins` are the per-package table |
| `SpiRole`, `SpiMode`, `SpiClock` | host/client, the four transfer modes (with `spi_cpol`/`spi_cpha`), the seven divisions |
| `spi_division`, `spi_sck_hz`, `spi_presc_bits`, `spi_clock_of` | the rate arithmetic, both directions |
| `spi_clock_for(clk_per, max_sck)` | the chooser: the fastest division that does not exceed a device's limit |
| `spi_max_host_sck_hz`, `spi_max_client_sck_hz` | the two ceilings of the timing tables |
| `SpiConfig`, `spi_config_valid<n>` | the whole configuration, and what this package and the errata allow |
| `Spi<n>` | the RESOURCE: `init<cfg>()`/`init(cfg)`/`release()`, enable, role and demotion, rate, mode, SSD, buffer mode, DATA, both flag sets with their clear verbs, `flush_receive()` (the receive FIFO emptied whatever RXCIF says), the interrupt enables, `take_normal()`/`take_buffer()` ISR bodies, `routed()` |
| `SpiHost<n, route>` | the transfer ENGINE, the instance in BUFFER MODE: `Request` descriptors (21 bytes, no padding: two `PinRef`s, three pointers, the lengths, the reply, four settings - the field names every stratum shares), `has_dma` (false: no DMA on these parts), `start()` (a request completes inside it, reading the lent request and copying nothing; one naming `SpiEngine::dma` is refused before the registers or the select are touched), `status()` (`spi_rejected` after a refusal, `spi_ok` otherwise - a polled transfer has no fault of its own to report here), an optional SCK ceiling with `clock_for(max_sck_hz)` as the chooser at the engine's own clock, `prime(mode, clock)` for a caller framing the select by hand (a CPOL change moves the SCK pad to its new idle level, one edge a selected client counts), `serves()`/`prepare()`/`commit()`/`fail_over()` (below), and `recover()` - the verb a timed `SpiBus` calls on a transaction that never answered (util/bus_master.hpp), which no transaction of this host can be: a demoted host re-armed and the FIFO read out whatever RXCIF says, nothing waited for |
| `SpiClient<n, route>` | the client side: `init(clock, options)` (the clock tag kept for the CLK_PER/6 readback; in buffer mode the receive FIFO emptied, the resource's `flush_receive()`), `selected()`, THE RUNS `answer()`, `exchange()` and `receive()` - a transaction's bytes in one polled call, eight-bit characters (a run of `uint16_t` does not compile, nor one on a client the package cannot bond), in buffer mode READ BY COUNT and the read before the write (The client's runs, below), each returning `Run{count, end}` with `RunEnd` `complete`, `closed`, `stalled` and this family's fourth, `late` (a turn that missed its transfer: TXCIF or BUFOVF in buffer mode, WRCOL in normal mode, whose run leaves that turn's byte out of the count) -, the per-byte verbs `preload()`, `poll()`, `wait()` and `exchange(byte)` (paced by RXCIF: one byte at a time for a host that leaves a gap), the buffer-mode readbacks and `flags()`, the ISR bodies, `max_sck_hz()` and `can_follow(sck_hz)` (the CLK_PER/6 ceiling of clarification 3.7.3 at the rate in force), `serves()`/`prepare()`/`commit()` (below), and `frames_ahead` (ONE: how many answers a pump must keep queued ahead of the host's clock - the one integer that differs between this family's client pump and the other strata's) |

Both tasks are `ClockUser`s (a type a `DynamicClock` asks before a
rate change and tells after it). The engine's divisions travel per
request and scale with CLK_PER by themselves; what follows the clock is
the `cs_setup_us` timing base and, when a ceiling was asked for, the
fastest division that honours it:

- `serves(hz)` is true for every rate: the ceiling is a run-time figure.
- `prepare(hz)` answers `cannot` where `init()` would refuse the
  ceiling at `hz` - even CLK_PER/128 faster than it - so the round is
  refused before anything moves; `ready` otherwise (every request
  completes inside `start()`, so nothing is in flight between two), and
  for an engine not running: the instance's CTRLA and CTRLB not the pair
  this engine last wrote - never started, released, or taken since by
  the bare resource in its default configuration (no buffer mode: its
  CTRLB differs) - so a released engine's ceiling vetoes nothing whoever
  runs the instance next. Two owners write the same pair and cannot be
  told from it: a second engine type on the same instance whose last
  pair is this one's, and the bare resource put in buffer mode with SSD
  at the engine's last division and mode.
- `commit(hz)` recomputes the timing base and re-picks the ceiling's
  division. Reached with no `prepare()` before it at a rate where no
  division honours the ceiling, it holds the clamp at the slowest
  division, CLK_PER/128 - the closest the engine comes to the ceiling,
  never the division the old rate resolved to (too fast once the clock
  has risen) and never no clamp at all; `sck_hz()` then reports the SCK
  above the ceiling.
- `fail_over(hz)`, the forced commit after a crystal's failure, does
  `commit()`'s work and answers false where `prepare()` answers
  `cannot`, so the clock's `follow_failure()` says `failed`.
- A commit writes no register (the division travels per request), and
  the figures that describe the hardware - the peripheral clock behind
  `sck_hz()` and the `cs_setup_us` base - always take the new rate,
  also where the ceiling cannot be honoured.
- An `init()` refused for its rate (even CLK_PER/128 too fast) under a
  dynamic clock keeps the ceiling it had: a running engine keeps its
  clamp.

The client records the peripheral clock alone, because the fastest SCK
it can follow is CLK_PER/6: `max_sck_hz()` and `can_follow()` read it.
Its `init()` takes the clock tag and keeps the rate it names, under a
static clock as under a dynamic one, and a dynamic clock's commit moves
it to the rate reached; while neither has given it a rate the two
answer 0 and false. A dynamic clock that feeds the client lists it
among its users, or its `init()` does not compile. The client never
refuses a round. Neither task may be committed with a transfer in
flight.

## How to use it

**A bus, through the arbiter** - the normal way, and the only way an
application should touch a shared bus (see
[spi-bus.md](../design/spi-bus.md)):

```cpp
using SpiHw = brio::SpiHost<0>;                 // DEFAULT route
using Bus = brio::SpiBus<SpiHw, P>;
SpiHw::init(clock);                             // optionally: init(clock, max_sck_hz)
brio::post<Bus>(SpiHw::Request{
    Cs::ref(), Dc::ref(),
    brio::lend<brio::Lease::reply>(cmd), 1,
    brio::lend<brio::Lease::reply>(data), {}, len,
    brio::reply_to<Me, brio::SpiDone>(),
    brio::SpiClock::div4, brio::SpiMode::mode0, brio::SpiEngine::polled});
```

**One instance by hand** - a bare host on a route of its own:

```cpp
using S = brio::Spi<0>;
S::init<brio::SpiConfig{.route = brio::SpiRoute::alt1,
                        .mode = brio::SpiMode::mode3,
                        .clock = brio::SpiClock::div16}>();
const auto in = S::transfer(0x9F);              // one polled byte
```

**A client** - a transaction served as one run, called with the select
still high so that the first answers are in place before the host clocks.
An excerpt of a function of the program's: `clock` is the clock task's
tag, `answers`, `received` and `spins` the program's own:

```cpp
using C = brio::SpiClient<1>;
if (!C::init(clock, {.mode = brio::SpiMode::mode0, .buffer_mode = true, .buffer_wait = true})) {
    return;   // the resource refused the configuration: no client
}
const auto r = C::exchange(std::span<const uint8_t>(answers),
                           std::span<uint8_t>(received), spins);
if (r.end == C::RunEnd::complete) { /* received[0 .. r.count) is the host's */ }
```

**A host's rate against the client's ceiling** - CLK_PER/6 at the rate
in force (clarification 3.7.3), after `init()`:

```cpp
if (!C::can_follow(host_sck_hz)) { /* the host must clock at or below C::max_sck_hz() */ }
```

**One byte of a gapped host** - the degenerate case:

```cpp
if (C::selected()) { const auto cmd = C::exchange(status_byte); }
```

**A device's datasheet limit in hertz** - the chooser instead of a
guessed division:

```cpp
const auto c = brio::spi_clock_for(brio::clock_hz(clock), 2'500'000u);  // XPT2046
```

## Bench findings

Measured on rev. A5 at 5 V, CLK_PER 24 MHz, SPI0 on ALT1 (PE0-PE3).
`test_avr_spi`: `z` = the single board; `y` = the same four pins
against a second AVR128DB48 running `spi_peer` as a real client. The
desk wires PORTE straight through (each PEn to the peer's PEn), so MOSI,
MISO, SCK and SS are one four-wire bus between the two boards.

The peer may also be a SAM C21 running its own `spi_peer` (PE0 to PA16,
PE1 to PA18, PE2 to PA19, PE3 to PA17), and `y` asks which: the ident's
version, its high byte (`spi_link.hpp`). Against it the verdicts that
are facts about an AVR CLIENT are printed, not judged - `l` MEASURES
which alignment each regime delivers (that peer maps the regimes, the
table in `spi_link.hpp`), `m` judges the rates up to CLK_PER/8
(3 MHz, exact in every run against that peer) and prints the rest, `p` judges that every report came and every burst
arrived - and `r` is SKIPPED (Host SPI frames no select; only the avrxt
peer's client selects itself). Those AVR-client facts are judged by
`test_samc_spi` letter h, where the AVR is the peer and the SAM the
host, and the client's runs back to back by its letter i. For its
write-collision leg the peer writes inside a transfer, which it finds by
waiting for the transfer's first SCK edge: read in bursts of 16 pin
samples (8 cycles each, a burst four SCK periods at 750 kHz on 24 MHz)
it sees that edge within the first two periods; read once between the
wait's tick checks, on the AVR128DB64, it missed characters at 750 kHz
([../samc21/spi.md](../samc21/spi.md), letter h). Letter `u` takes the client's answers BACK TO BACK - each exchange
one polled request of this engine, beside a gapped control - from 1.5
to 12 MHz, the rungs between the crystal's divisions run with this
board on its internal oscillator at 16 and 20 MHz; it judges a SAM C21
peer to 8 MHz and prints every other peer's ladder; letter `v` makes this
board the CLIENT of the peer's burst (The client's runs, below), and
letter `w` uses that burst's select and clock as pin edges out of
STANDBY ([port.md](port.md)). Measured on the AVR128DA48 (rev A7, its
external 24 MHz clock, 5 V): `z` green with that peer attached (letters
`j` and `t` in their present form excepted: "Not covered yet") and `y`
114 of 114, three runs each - `l` read a dummy leading every normal
and buffer combination of that peer and none of its buffer+BUFWR, `m`
exact through CLK_PER/4 and its answers broken at CLK_PER/2, `u` exact
back to back to 10 MHz and broken at 12 gapped and back to back alike ([../samc21/spi.md](../samc21/spi.md)
holds that client's facts). On the AVR128DB64 board (its 24 MHz
crystal), `z` 194 of 194 and, against the same peer, `y` 114 of 114,
one run each. An AVR host that watches its SS (SSD = 0) pulls
the line up itself, which is what holds it against that peer: its SS
pad can carry no pull-up.

**When a request ends the wire has ended** (letter x, on the AVR64EA48 at
its 20 MHz: the four modes, read and write, with the select and with a
null one, at CLK_PER/128 and CLK_PER/16, ten runs). A burst ends on
TXCIF, shifter and buffer empty (28.3.2.1.2), and right after `start()`
returns the SCK pad reads at its idle level in every request at /128; in
modes 2 and 3, whose last edge rises, the SPI's own SCK event counted on
a TCB shows no edge after the end at either rate. The bound: at /128 half
a bit is 64 cycles and the pad is read some tens of cycles after TXCIF
(the tail's reads, the select's store, the return), so in modes 0 and 1
the pad's witness is marginal and the edge count, with no latency, is
the one that rules out an early end in the modes whose count it can
make. So the AVR's end is not early, and nothing waits for it. On the
AVR128DB64 (24 MHz, ten runs of ten) the letter counts the falling edges
too: no SCK edge after the end - rising in modes 2 and 3, falling in 0
and 1 - in any of 32 requests a run, at either rate.

**Both ALT2 routes clock a byte on a 64-pin part** (letter a on the
AVR128DB64, ten runs of ten): SPI1 ALT2 (PB4..PB7) and SPI0 ALT2
(PG4..PG7) accepted, and on each a byte clocked - 8 SCK edges on PB6 and
on PG6, MISO (PB5, PG5) read as 0xFF from its pull-up -, the pads
claimed and handed back.

**A request of 65536 frames is one** (letter x): a command of one and
65535 data frames at CLK_PER/4 runs 2,228,674 cycles against the wire's
2,097,152 and ends `spi_ok`. The two lengths are tested apart for the
empty request: a sum of a byte and a sixteen-bit length taken in sixteen
bits wraps there, and such a request returned `spi_ok` in 249 cycles with
nothing on the wire (the control, the letter on that code).

**The bit rates are exact.** All seven divisions measured through the
SPI's own SCK event into a TCB frequency meter (period between rising
edges, CLK_PER ticks):

| division | SCK at 24 MHz | measured period |
|---|---|---|
| CLK_PER/2 | 12 MHz | 2 ticks |
| CLK_PER/4 | 6 MHz | 4 ticks |
| CLK_PER/8 | 3 MHz | 8 ticks |
| CLK_PER/16 | 1.5 MHz | 16 ticks |
| CLK_PER/32 | 750 kHz | 32 ticks |
| CLK_PER/64 | 375 kHz | 64 ticks |
| CLK_PER/128 | 187.5 kHz | 128 ticks |

Exact at every rate, the 12 MHz one included - a two-tick period still
reaches a TCB through the event system, though the capture ISR then
catches only about one period per byte (the minimum of a burst is the
measurement).

**And a frame inside a block takes eight periods at the division ASKED,
plus two cycles.** The period above is one SCK against the driver's own
division table; a board answering itself cannot tell a wrong division by
its data either. So the suite times A FRAME INSIDE A BLOCK on the ruler
(TCB3 and TCB2 cascaded at CLK_PER): a block of 2048 frames less one of
256, the best of three each, so the request's fixed cost cancels -
through the data sheet's own buffer-mode sequence (28.3.2.1.2) as a bare
loop, and through the engine's polled clocks-only shape - against eight
SCK periods at CLK_PER over the division named in the test, in
thousandths of a cycle:

| division | bare sequence | engine | eight SCK + 2 | reading |
|---|---|---|---|---|
| CLK_PER/2 | 18.002 | 18.000 | 18 | 1000 |
| CLK_PER/4 | 34.000 | 34.001 | 34 | 1000 |
| CLK_PER/8 | 66.002 | 66.000 | 66 | 1000 |
| CLK_PER/16 | 130.000 | 130.001 | 130 | 1000 |
| CLK_PER/32 | 258.002 | 258.000 | 258 | 1000 |
| CLK_PER/64 | 514.000 | 514.001 | 514 | 1000 |
| CLK_PER/128 | 1026.002 | 1026.000 | 1026 | 1000 |

The two cycles are buffer mode's, between two frames that leave back to
back: the same at every division, in all four modes (514.001 at
CLK_PER/64 in each), and through the bare sequence as through the
engine - the chapter does not state them. Under a ceiling the frame is
the ceiling's division: 130.001 for CLK_PER/2 asked under 1.5 MHz at
24 MHz, 66.000 of the 12 MHz CLK_PER after a commit (the ruler counting
the clock in force), 514.000 for CLK_PER/4 asked under 400 kHz. At
CLK_PER/2 a frame leaves the loop three cycles of slack: an interrupt
inside the block costs frames there - the console's transmit vector
while a printed line drained took the engine's frame to 19.2 to 20.6
cycles and the bare sequence's to 18.9 - so the suite times every block
with the console drained and no vector armed.

**A host's MISO direction is overridden, and the override is latched at
ENABLE.** With the SPI running, a PORT.DIRSET on the MISO position does
nothing to the pad; the same DIRSET performed while the instance is
disabled drives the pin, and it keeps driving across the next enable.
The driver's ordering (pins first, CTRLA.ENABLE last) is what makes a
client's MISO an output at all.

**MOSI parks HIGH between transfers** - not at the last bit sent and not
at the byte received. A stream of zero bytes therefore costs exactly one
rising edge per byte on the wire.

**The write collision.** A write to DATA during a transfer is ignored,
sets WRCOL, and does not disturb the byte in flight. The two clear
disciplines of the normal layout are NOT interchangeable: a plain store
of one to IF clears IF and leaves WRCOL standing; only the documented
read-INTFLAGS-then-access-DATA sequence clears both.

**Buffer mode.** DREIF is up on an idle transmitter, survives the first
write (straight into the shifter) and falls on the second (into the
buffer): two levels, as the chapter says. A store of one to DREIF does
NOT clear it - it follows DATA alone. TXCIF is left clear by `init` and
rises when shifter and buffer are both empty; it is write-one-to-clear,
and it is a CONDITION, so it means "this burst finished" only when it was
cleared behind the burst's last write - cleared before the burst, any
idle moment inside it raises it again (The engine's cost). BUFOVF is not raised by the third undrained
byte, which waits in the shifter: it appears when the NEXT transfer
starts, exactly as the register description says. A read that frees a
place lets the waiting byte in before a write made right behind it
starts the next transfer: three bytes received unread, one read and a
write at once, all three kept and BUFOVF clear, at CLK_PER/2, /4 and /16
(24 of 24). A store of one to RXCIF over a byte in the FIFO drops the
flag and leaves the byte: the flag stays down through the next arrival,
and the first read brings it back for the second byte (16 of 16) -
which is what the resource's `init()` does to whatever the FIFO holds. A
read of the EMPTY FIFO returns the last byte read and changes nothing
after it (16 of 16). BUFWR changes nothing in host mode.

**Host demotion.** An SS pin driven low as an OUTPUT does not demote
anything (table 28-2). An SS INPUT seen low does: MASTER clears, IF
(normal) or SSIF (buffer) is raised, and the instance stays a client
until the application re-arms it - mid-byte as well as between bytes.
With SSD = 1 the pin is ignored. The desk has no second driver on the SS
position, so the "seen low" half of the test is produced by the pin's own
INVEN: the pad stays an input held high by its pull-up while the
peripheral reads a low. After a demotion the instance has been a client,
and a client owns the MISO pad - a recovery therefore has to re-establish
the pin roles (an ENABLE cycle), not just write MASTER back.

**A watched SS must stay held.** The pull-up `init()` puts on a watched
SS pad is the only thing holding the line high, and `Pin::input()`
without a pull CLEARS it. An application that borrows the pad - drives
it, then hands it back - gives it back as `input(PinPull::up)`, and
from a driven low it drives the pad high first, or the release itself
is a low the host sees. Handed back bare after a driven low, the line
floated: with the far board inert it still read low when the test
cleared INVEN in 25 of 150 runs, and for 3.8 to 9.3 ms more, and a
`restore_host()` in that window left MASTER clear, as the level rule
says it must. Test `g`.

**The interrupt.** One vector, one interrupt per byte in normal mode,
with the body's INTFLAGS-then-DATA read clearing IF. In buffer mode the
body must write one to TXCIF/SSIF/BUFOVF and read DATA for RXCIF, or the
vector re-enters immediately; with both halves in place and both RXCIE
and TXCIE armed, eight bytes written one at a time produce ten
interrupts - one RXC each, plus a TXC wherever the transmitter fell idle
between them - and then silence.

**The engine.** A polled request fills its receive buffer and the chip
select comes back high after it, a command phase reaches the wire, a
zero-length request completes without touching it, and a request faster
than the engine's ceiling is slowed to the ceiling. Under a 24 -> 12 ->
24 MHz commit a 1.5 MHz ceiling re-picks CLK_PER/16 -> CLK_PER/8 ->
CLK_PER/16 and the measured SCK stays at 1.5 MHz. These verdicts are
the engine in buffer mode (below); test `t` adds the engine through the
read below. THE REFUSAL (test `j`): a request naming `SpiEngine::dma`, asking
for mode 3 at CLK_PER/64 after a mode-0 request at CLK_PER/16, answers
`start()` true with `spi_rejected` - no SCK edge counted on the SCK
event, the select's fall never sensed on its pin (interrupts masked so
that the pin's flag stays readable), CTRLA and CTRLB unchanged and the
SCK pad still low (no CPOL flip reached it), the receive buffer
untouched; the same request polled, the control of each witness, counts
its 64 edges and the select's fall and answers `spi_ok`. Ten runs on the
AVR64EA48, every one so.

**A read that empties the FIFO as a byte enters it is not taken.** With
one byte in the receive FIFO, a DATA read made in the CLK_PER cycle the
next received byte enters it RETURNS the first byte and LEAVES it there;
the arrival queues behind it, and RXCIF falls. The next DATA read returns
the first byte AGAIN and brings the flag back for the second. Until then
the FIFO is full with the flag down: the next arrival raises no RXCIF and
waits in the shifter, and the transfer after it raises BUFOVF. Measured
with the byte in the FIFO received from a MISO held low and the
arriving one from a MISO held high, a read placed at every cycle of the
arrival: one phase of 117 at CLK_PER/4 and one of 357 at CLK_PER/16
returns 0x00, then 0x00 again, then 0xFF (test `t`). 28.5.5 says only
that the flag clears when the buffer is empty, and the errata items
this chapter cites (above) are not about it. Two neighbours of the
cycle are safe, and the engine is built on them: a read that LEAVES a
byte in the FIFO is taken at every phase of an arrival (two bytes held,
the read swept across the third's: 474 of 474), and a read made with
nothing in flight has no arrival to meet. And the transmitter's flags
come no later than the byte: of 650 samples that read INTFLAGS showing
DREIF (two bytes written) or TXCIF and read DATA one load later, none
found the byte not yet there (test `t`, both rates, every phase).

RXCIF is therefore no count, and the engine reads by count (below): the
polled loop never makes the read that empties the FIFO while a byte
shifts. Test `t` holds the core with a TCB2 handler of a fixed length
fired at a swept time after each 16-byte request starts, so that the
loop resumes at every phase of the arrivals, and alternates the MISO
level between requests, so that a byte read twice or left behind shows
as a wrong level in the next one: 3600 polled requests at CLK_PER/16,
every one completed with every byte the level MISO held and the
receiver empty after (ten runs on the AVR64EA48).

**A CLIENT meets that read too, and its init empties the FIFO.** A
client that paces its reads by RXCIF (`poll()`, the per-byte verbs) and
is no faster than the host's clock makes the read that is not taken: in
the window that meets it the FIFO stays full under a lowered RXCIF and
the loop hears nothing more - the window stops short, every byte it did
read exact. Measured with this board as the client of a SAM C21 host
clocking eight characters back to back (`test_samc_spi` letter d, 200
kHz to 24 MHz), through such a loop: 35 of 2960 windows from 1 to 24 MHz
in 370 ladders stopped short, none of the 740 at 200 and 500 kHz, where
the loop is faster than the wire. The state survives everything but a
read: the resource's `init()` stores one to RXCIF and leaves the bytes, a
switch to normal mode and back leaves them - every buffer-mode window
after the one that met it read nothing, until the board was reset.
`SpiClient::init()` therefore empties the FIFO in buffer mode
(`flush_receive()`, the sequence the engine's `init()` uses).

**And the engine's two verbs empty it.** With the FIFO left full under a
lowered RXCIF by the untaken read (at its phase of CLK_PER/16, reached in
24 of 24 tries), a probe - one byte clocked from a MISO held high, read
once - reads the stale 0x00 when nothing has emptied it (8 of 8), and the
fresh 0xFF alone, the FIFO empty behind it, after `SpiHost::init()` (8 of
8) and after `recover()` (8 of 8), and the engine runs the next request
after them (test `t`).

**The repair read is no cure.** The obvious cure by RXCIF - after a read,
a flag found down means one more read, its byte dropped - meets an
arrival of its own: one that enters between the flag test and the second
read is taken by that read and dropped with it. With one byte held and
the next arriving, the read, the test and the repair read placed at
every phase of the arrival: 6 phases of 117 at CLK_PER/4 and 6 of 357 at
CLK_PER/16 lost the arriving byte, every loss a repair read that returned
it (test `t`). And as a client: the repair read of every second byte of
256 back to back at 1 MHz placed 0 to 191 cycles behind its read, one
placement a window - 15 of 192 windows lost bytes, every one with the
repair read 130 to 150 cycles behind, where it meets the next arrival,
and none at another placement.

**The client's transmitter flags count the host's transfers.** In
buffer mode DREIF rises after each transfer that moves the transmit
buffer into the shifter, RXCIF one cycle after it, and TXCIF one cycle
after RXCIF once shifter and buffer are both empty (28.3.2.2.2); DREIF
falls only on a write. So a client that refills the buffer on every DREIF
counts the host's transfers on it, and the runs read by that count: on
each one the byte BEFORE the newest, so the FIFO is never emptied while
a byte may enter it. Measured as the client of a SAM C21 host, 256
characters back to back, the turn's read placed 0 to 191 cycles behind
the flag (one placement a window, four ladders): every window whose turns
met their transfer received every character exact - 580 at 1 MHz, 184 at
2 MHz and 64 at 3 MHz - at every placement.

**A turn has one transfer to land in, and the read goes first.** An
answer written on transfer t's DREIF is sent in transfer t + 2, so it
must be in the buffer before transfer t + 1 ends, or the transmitter
runs dry and TXCIF rises. The receiver's
deadline is the same transfer: the FIFO holds the newest byte and the one
before it, and the byte that arrives next waits in the shifter until a
read frees a place - when the transfer after it starts, it is gone, and
BUFOVF is not always raised for it. Measured with the turn's write on
time and its read delayed past that end: of the 188 windows at 1 MHz
whose turns came late, 166 lost a byte silently, the stream short by one
from there on with neither TXCIF nor BUFOVF up at the loss. With the
read FIRST, a turn that misses the receiver's deadline has missed the
transmitter's too, and the next DREIF shows TXCIF or BUFOVF: every one of
the 580 late windows at 1, 2 and 3 MHz (the turn's write delayed past its
transfer) ended `late` with every character it delivered exact.

**Back to back, an AVR client's answers stop at 2 MHz: clarification
3.5.2, measured.** At 3 MHz the FIRST bit of every answer of a run is the
MSB of the character the client has just received - the shifter's
content before the buffer's copy reaches it - so a character arrives
wrong wherever the two bits differ, and only there: in the exchange run
and in the answer run, which reads nothing, and wherever the turn places
its write (0 to 33 cycles after DREIF, every window). At 2 MHz and below
both runs are exact both ways in every window. The receiver holds to
3 MHz: every character of every window exact. The ladder's "4 MHz" from a
SAM C21 is 0.6 % fast (its OSC48M, that suite's letter f), above
CLK_PER/6, and there the client mis-samples MOSI - 17 and 18 characters
of 256 wrong. Measured with `test_samc_spi` letters d and i.

**And no window stops short.** `test_samc_spi` z, 210 runs against the
runs: every verdict of every run passed; all 1260 of letter d's windows
from 200 kHz to 4 MHz were full, where the RXCIF-paced loop above
stopped 35 of 2960 short from 1 MHz up; and none of letter i's 6720
windows of 256 characters inside the client's ceiling stopped short or
ended `late`.

### The engine's cost

Every number in this section is COUNTED in the release listing of
`bench_avr` (`-Os`, the AVR128DB48, CLK_PER 24 MHz) and, where a
measured figure stands beside it, MEASURED by that app's letter `e` on
rev. A5 at the same rate (benchmark.md's `spi.poll`, `spi.poll.tx` and
`spi.req` lines), the letter's lines in its own order - polled loops,
then requests - on one receiver. The engine is written from
28.3.2.1.2 and 28.5.5 and from the read the silicon does not take (Bench
findings); what the silicon offers the host and how each item is used:

| the silicon's offer (section) | used? | how, and what it buys |
|---|---|---|
| buffer mode's two-level transmitter: a write is legal while DREIF is set, the first into the idle shifter, the next into the buffer (28.3.2.1.2, 1) | YES | two bytes in flight: the wire runs while the software prepares the next byte, so a loop shorter than a byte time is wire-bound. Normal mode (28.3.2.1.1) had one in flight and the bus idle between bytes |
| the two-entry receive FIFO, read at least every second transfer (28.3.2.1.2, 2 and 3); the third byte waits in the shifter and is lost when the NEXT transfer starts (28.5.5, BUFOVF) | YES | read BY COUNT, from what the transmitter's flags prove has arrived, never by RXCIF. The polled loop reads, after each DREIF, the older of the two newest bytes and leaves the newest in the FIFO, so it never makes the read that empties it while a byte shifts: three bytes outstanding, and a loop held late finds the FIFO full and the third held in the shifter, which its next read lets in before the next write starts a transfer (Bench findings). No byte waits for a transfer to start, so BUFOVF cannot rise, and a late loop idles the wire and loses nothing, at every division |
| TXCIF, set when shifter and buffer are both empty (28.3.2.1.2) | YES | "every byte written has arrived", read only where it was cleared BEHIND the last write while that byte shifted: a burst's last write and the clear are masked together (an interrupt between them could let the byte finish and the clear wipe the edge the tail waits for) |
| RXCIE, TXCIE, DREIE: the interrupt as an engine (28.5.3) | no | asynchronous is DMA ([design/spi-bus.md](../design/spi-bus.md), "Two ways to run a request") and these parts have none, so the host runs every request polled and refuses one that is not. An interrupt's entry and exit alone are some 55 cycles (the hardware's, 15 pushes, their pops, RETI; counted), against a byte's 32 at CLK_PER/4: an interrupt a byte frees no CPU at the rates a bus runs at. The resource keeps the enables and the ISR bodies for a program's own use |
| BUFWR | no | a client bit (28.3.2.1.2: "does not affect Host mode") |
| the SS pin as a multi-host demotion (28.3.2.1.3) | no | SSD is set: the select pad is the engine's GPIO, and the polled spin needs no bound because nothing can take the clock generator from this host |
| IF/WRCOL, the normal layout | no | the host never returns to normal mode; the resource keeps both layouts for its own verbs and for a client |

**The polled loops** (`burst<out, in>`, four shapes, inlined into
`start()` so no test of the spans runs per byte; `start()` is 403
instructions in all, of which one request walks one shape; the first
two bytes and the last are peeled off the loop, the last with its masked
TXCIF clear, so the loop itself tests nothing but its count):

| shape | cycles per byte, steady state (counted) | measured, a byte beyond the sixteenth (256 bytes against 16) | against the wire |
|---|---|---|---|
| write-only (`tx` set, `rx` null - the display's) | 19: INTFLAGS read and DREIF tested, the older byte read and dropped, the count (SBIW, BREQ), LD, the DATA store, two MOVWs gcc keeps the source pointer through; 17 for a command phase, whose pointer stays in Z | 34.0 at CLK_PER/4, 130.45 at CLK_PER/16; 256 bytes x 1.09 and x 1.02 | wire-bound from CLK_PER/4 (32 a byte and the block's 2); at CLK_PER/2 (16 and 2) within a cycle of the wire (counted) |
| full duplex (both set) | 23: the read stored through a second pointer, its increment a 16-bit add beside the store, a third MOVW | 34.0 at CLK_PER/4, 130.55 at CLK_PER/16; 256 bytes x 1.09 and x 1.02 | wire-bound from CLK_PER/4; at CLK_PER/2 about 1.3 times the wire (counted) |
| read-only (`tx` null) | 19: a constant 0xFF written | no line | wire-bound from CLK_PER/4 |
| clocks only (both null) | 15 | 18.000 at CLK_PER/2, 34.001 at CLK_PER/4 (`test_avr_spi` letter b, a frame inside a block) | wire-bound from CLK_PER/2: the wire's 16 and the block's 2 |

The loop keeps its count only through an empty asm the count passes
through: without it gcc rewrites the exit as a compare against a
pointer's end or against the count it came in with and shuffles the
pointers through other registers to do it (25 cycles for full duplex).
The tail reads the last three bytes after TXCIF, with nothing left to
arrive.

The two cycles a byte beyond the wire's 32 and 128 are the block's and
not the loop's: they are the same at both rates, the loop has some
hundred cycles of slack a byte at CLK_PER/16, and the data sheet's own
buffer-mode sequence (28.3.2.1.2) as a bare loop measures the same - 256
bytes full duplex at x 1.09 at CLK_PER/4 (35.2 a byte; 31 counted) and x
1.01 at CLK_PER/16, the engine's loop within a cycle a byte of it, the
data sheet being this family's vendor. Its normal-mode sequence
(28.3.2.1.1: write DATA, spin IF, read DATA, one byte in flight)
measures 58.2 cycles a byte at CLK_PER/4 (x 1.81; 53 counted) and 156
at CLK_PER/16 (x 1.21): what buffer mode buys.

**A polled request's fixed cost** - the price of a DCS command, one
command byte and two of data at CLK_PER/16, the select and the D/C on
real pads (`spi.req`, n = 3): about 215 cycles above the wire's 384,
counted along the executed path: 110 before the first byte (the call,
the entry, the refusal's test and the status store, the length test,
`apply()`'s fold and compare at 35 with no register access, the two
edges at 10 and 14, the setup test, the command burst's prologue with
its last byte taken first and its masked write), 59 between the phases
(the TXCIF wait's last turn, the command's reply read, the D/C edge,
the data burst's prologue), 40 after the last byte (the TXCIF wait's
last turn, the two reads, the select's edge, the return) and the
block's two cycles a byte. Measured on the AVR64EA48, the same core
running the same instructions (below): 212, 161 for the command byte
alone (n = 1) and 245 with fifteen bytes of data (n = 16).

**At CLK_PER/2 and CLK_PER/32** (letter `e` on the AVR128DB64 at 24 MHz,
one run): a byte beyond the sixteenth costs 19.0 cycles write-only and
23.0 full duplex at CLK_PER/2 (256 bytes in 5104 and 6138 cycles against
544 and 618 for sixteen) - the loops' counted 19 and 23 against the
wire's 16 and the block's 2, so write-only runs within a cycle of the
wire and full duplex at 1.28 times it - and 258.0 at CLK_PER/32 both
ways, the wire's 256 and the block's 2.

**The refusal** (`SpiEngine::dma`) is the first thing `start()` does: the
field's LDD and a CPSE against zero, `SpiEngine::dma`'s value, then on
the refused path - the CPSE skipping the jump - the `spi_rejected`
store and the return. On a polled request the test is seven cycles on
the AVRxt core - the LDD 2, the CPSE 1 (no skip), the RJMP 2 and the
`spi_ok` STS 2 (counted in the AVR64EA48's release listing; inside the
fixed cost above). Nothing else of the host outlives a request: its
state is the register pair `apply()` compares, the clock's figures and
the status byte.

**On the AVR64EA48 at 20 MHz** (rev B1, the same image, letter `e` on
SPI0's ALT1 pads, the select and the D/C of `spi.req` on PD2/PD3), in
CLK_PER cycles beside the wire's:

| line | measured | the wire | x |
|---|---|---|---|
| `spi.poll`, 256 bytes at CLK_PER/4 (5 MHz) | 8959 | 8192 | 1.09 |
| `spi.poll`, 256 bytes at CLK_PER/16 (1.25 MHz) | 33640 (a tick inside) | 32768 | 1.03 |
| `spi.poll.tx`, 256 bytes at CLK_PER/4 | 8939 | 8192 | 1.09 |
| `spi.poll.tx`, 256 bytes at CLK_PER/16 | 33614 (a tick inside) | 32768 | 1.03 |
| `spi.req`, one command byte and two of data at CLK_PER/16 | 656 | 384 | 1.71 |

The best of four runs, each the best of 8 (every line but the two
with a tick inside the same in all four). Every count is the DB's: a byte beyond the
sixteenth 34.0 cycles at CLK_PER/4 and 130.4 at CLK_PER/16 ((8959 -
799) / 240 and (33640 - 2335) / 240), the request's fixed cost 212
cycles (656 less the wire's 384 and this ruler's stopwatch floor of
60), 161 for the command byte alone and 245 with fifteen bytes of data.
The same core runs the same instructions, so the engine's cost in
cycles does not move with the part, and its cost in time scales with
CLK_PER. The letter's verdict is the refusal: a request naming `SpiEngine::dma` answers `spi_rejected` with no SCK edge counted, and the same
request polled counts its 128.

**`apply()`**: the request's `mode` and `clock` folded into the two
register bytes the block takes (CTRLA = MASTER, the PRESC/CLK2X bits
of `spi_presc_bits()` - arithmetic on the enum, no table -, ENABLE;
CTRLB = BUFEN, SSD, MODE), compared with the pair the engine last
wrote: 34 cycles and no register access on the unchanged path, the
case of a bus with one device. On a change the two bytes are stored,
and when CPOL moves the SCK pad is preset and the instance disabled
around the store (the quirk under "Two silicon facts" in
[spi-bus.md](../design/spi-bus.md)).

**The pins**: a `PinRef` edge inline is the pointer's two loads, the
null test, the mask's load and one OUTSET/OUTCLR store, 10 cycles from
a request on the stack and 13 from the engine's copy, where the
out-of-line verb cost 22 plus the CALL; its null test is the one branch
an absent D/C pin costs. `cs_setup_us` is tested before the delay is
called; a nonzero setup goes through the stored-byte delay's short
path (a `us` under 256: one MUL, the quarter rounded up,
`_delay_loop_2`'s turns), 39 cycles for 1 us counted in the listing,
38 measured: the request of `spi.req` (n = 3) with a 1 us setup takes
38 cycles more than without one, and 24 more for each further
microsecond (docs/avrxt/platform.md).

**No short-request threshold** on this family: there are no engines,
so every request is polled and there is no fixed cost of theirs to
weigh a transfer against.

**A caveat of the self-driven-MISO technique** (this desk, not the
silicon): with MISO held HIGH by PORT and a TOGGLING pattern on MOSI,
what comes back is the pattern rather than 0xFF - the two wires run side
by side for 20 cm. It is COUPLING, not the peripheral: with a real
client driving MISO the same reads are exact at every rate inside the
client's ceiling (test `l`, `m`). A MISO held LOW is immune and a
constant MOSI is immune, so every byte-level check in the single-board
half either holds MISO low or sends a constant byte.

### The client's runs

`SpiClient`'s `answer()`, `exchange()` and `receive()` are written from
28.3.2.2 and from the findings above, COUNTED in the release listing of
`spi_peer` (`-Os`, the AVR128DB48, CLK_PER 24 MHz) and measured with this
board as the client of a SAM C21 host clocking 256 characters back to
back (`test_samc_spi` letter i). What the silicon offers a client and how
each item is used:

| the silicon's offer (section) | used? | how, and what it buys |
|---|---|---|
| buffer mode's transmit buffer: an answer written on a transfer's DREIF goes out in the transfer after the next (28.3.2.2.2) | YES | a turn has the whole of the next transfer to land its answer in; normal mode's write lands in the host's gap or not at all |
| BUFWR: the first write goes straight into the shifter while the select is high | as configured | the run preloads two answers under it and the window opens with the first; without it one, behind the shifter's leftover (spi_link.hpp's alignment table, kept) |
| DREIF, rising after each transfer that moves the buffer into the shifter, falling only on a write | YES | THE COUNT of the host's transfers, while the run refills the buffer on every one; `receive()` writes its fill for that reason |
| TXCIF, both shifter and buffer empty | YES | cleared behind the preload: the last transfer under BUFWR, and before it the transmitter run dry - a `late` turn |
| BUFOVF | YES | the receiver's late signal beside TXCIF - not alone: it was not raised for every byte lost behind a full FIFO (above) |
| RXCIF | no, as a count | the read that empties the FIFO as a byte enters is not taken, and the repair read takes an arrival (above); RXCIF opens the window only (a byte in, or the select pad low) |
| the two-entry receive FIFO, read at least every second transfer | YES | the older of the two newest read on every count: the FIFO never emptied while a byte may enter; the receiver keeps one transfer of slack, the transmitter's |
| IF and WRCOL, the normal layout (28.5.4) | YES | the normal-mode runs: IF a transfer, the answer written first in the host's gap, WRCOL behind it ends the run `late` - and that turn's byte, read for the clear, left out of the count: IF is a flag and not a count (below) |
| the select pad | YES | the window: a VPORT read (SBIC), once per four polls |
| RXCIE, TXCIE, DREIE | no | the runs are polled: a turn is 28 cycles, an interrupt's entry and exit alone some 55 (The engine's cost); the ISR bodies stay for a program's own use |
| SSIF | no | host mode only (28.3.2.1.3) |

**The turn.** Buffer mode, the exchange's steady state (`steady_turns()`,
out of line so that its frame holds the loop's state alone): from the
load of INTFLAGS that sees DREIF to the next poll's, 28 cycles - the
late flags tested (ANDI and a branch), the byte before the newest read
11 cycles after the flag's load and stored, the answer, loaded before
the poll, stored at 17, the count's decrement and the branch back -,
nothing in it a call. The receive run's turn is the same with its fill in
a register; the answer run's is 23, its store 13 cycles after the flag.
An idle poll is a load and a skip, five cycles, and every fourth an SBIC
of the select pad and an eight-bit decrement of the budget, which charges
the 32-bit `spins` once in 256. Normal mode's turn is about 30 cycles,
its answer stored 10 cycles after IF.

**Against the wire**: a character is 48 cycles at CLK_PER/6, the client's
ceiling (clarification 3.7.3), 64 at 3 MHz and 96 at 2 MHz, so the turn
keeps up at every rate the client can follow. What binds back to back is
the silicon's copy (clarification 3.5.2, above): both directions exact to
2 MHz, the receiver to 3 MHz. The loop the runs replaced (a byte at a
time on RXCIF, the deadline and the streams stepped in the loop) was
exact back to back to 500 kHz and never at 1 MHz.

**Every end, staged.** Test `v` makes this board the client of the
peer's `host_burst` (spi_link.hpp): a burst of eight or twelve characters,
one at a time with the protocol's 20 us gap, the select low throughout -
a SAM C21 peer clocking from its 48 MHz, at 750 kHz. Buffer mode with
BUFWR: the exchange run complete and exact both ways. A burst of eight
against a run of sixteen ends it `closed` with the eight, read out of the
FIFO by the count, and the host read the eight answers exact. Without
BUFWR: complete and exact, the host reading the leading dummy and every
answer one place late. Normal mode: the exchange complete and exact both
ways, the answer run loading all twelve and ending at the host's close,
the receive run complete and exact with the host reading the echo one
character late - the shifter's last received byte (28.3.2.2.1). `stalled`
both ways, with nothing: a run nobody selects, and one whose select the
peer holds low with no clock (its `ss_pulse`) - a count of the budget
costs 29.7 CLK_PER in `await_select()`, which waits for the window, and 26
in `await()`. A handler timed into the run - TCA1, started by the select's
fall through PE3's own pin interrupt, which works under the client's
input override - of 300 us landing 100 us in ends a buffer-mode run
`late`, the byte it counted exact and every answer loaded before it
intact on the wire.

**Normal mode has no count.** IF is one flag: a turn delayed past a
transfer finds it up for two, and if the handler returns inside the next
transfer the turn's write meets it - WRCOL, `late` - while DATA already
holds the LATER byte. Measured, the late turn read P_A(3) where P_A(2)
was due. The run therefore reads DATA for the clear and leaves that byte
out of the count, and the bytes it counts are in order and exact (test
`v`, the handler returning inside a transfer after a whole one passed
under it). A handler that returns in a GAP has the turn write in
time for the next transfer: nothing rises, and the byte it missed is gone
- measured, the run ended `closed` at nine of twelve, seven of them
wrong. A run that must know is a buffer-mode run, or the caller masks
around it.

### On the AVR64EA48

Rev B1 at 5 V, CLK_PER 20 MHz from the board's quartz, SPI0 on ALT1
(PE0..PE3, the wires to the partner SAM C21; the board's PC4..PC7 are
jumpered onto them and stay inputs). `test_avr_spi` builds three images
there (the group axis): `test_avr_spi-1` (`z`, a..j) 182 of 182,
`test_avr_spi-2` (t in `z`, 16 of 16; k..p in `y`, 51 of 51) and
`test_avr_spi-3` (`y`, q..w, 54 of 54), green in every run - letters `j`
and `t` ten times, every key at least three -, the two-board keys
against the SAM C21's `spi_peer`.

- **The route table, read back** (letter a): released, SPIROUTEA reads
  NONE as code 7; ALT4 (PD4..PD7) and ALT5 (PC0..PC3) taken as a CLIENT -
  which drives MISO alone, PD5 / PC1: as a host ALT4's SCK would drive
  PD6 (the board's analog net) and ALT5's PC2 (the I2C bus) - read back as
  codes 4 and 5, then NONE after the release.
- **The cycles are the DB's.** A frame inside a block (letter b): 18, 34,
  66, 130, 258, 514 and 1026 CLK_PER at the seven divisions, the wire's
  eight periods and the block's two cycles at each, 1000 thousandths of
  the wire; the commit (letter i) re-picks CLK_PER/16 at 20 MHz and
  CLK_PER/8 at 10 MHz under the 1.5 MHz ceiling, the same divisions as
  24 and 12 MHz.
- **Back to back against the SAM C21's client** (letter u): the crystal's
  four divisions - the EA's OSCHF runs at the fuse's 20 MHz alone, so no
  rung lies between them - exact gapped and back to back at 1.25, 2.5 and
  5 MHz (a request of 16: 2357, 1359 and 838 CLK_PER against the wire's
  2048, 1024 and 512); at 10 MHz, above the SAM C21's 8 MHz, printed:
  exact in 10 of 11 runs, the full-duplex run broken once (7 bytes).
- **This board as the client** (letter v, the peer's host_burst at its
  750 kHz) reads as on the DB, every end the same; and **from the SAM
  C21's host** (`test_samc_spi` h and i, this board running `spi_peer`,
  ten runs): exact at 3 MHz inside the client's CLK_PER/6 = 3.33 MHz,
  positively corrupted at 6 and 12 MHz; 256 characters back to back
  exact both ways at 500 kHz, 1 and 2 MHz; at 3 MHz every character
  received and the answers broken on their first bit alone (the DB's
  clarification 3.5.2, the EA's 3.2) - the DB's boundary; at 4 MHz,
  above this clock's ceiling, about 147 of 256 received wrong.
- **PE3 wakes STANDBY on one edge** (letter w): every EA pin is fully
  asynchronous (DS40002443A 18.3.3.1), so the DA/DB's control - PE3's
  falling edge not waking - becomes a wake here, as PE2's does.
- Letter r (`MspiHost`) is SKIPPED against this peer as on the DA/DB; on
  the EA its USART is USART1 on ALT1 (PC4..PC6), which the board's jumpers
  put on the same three nets.

### Two boards, one four-wire bus

**Every combination of the client's configuration is exact, both
directions.** Four transfer modes x two bit orders x all three
buffering regimes, at CLK_PER/32, with each end checking a deterministic
stream against what the other end generated (test `l`, 24 combinations).
CPHA is therefore verified on the wire, not only as an idle level.

**The bit order is an EXACT two-way reversal.** An MSb-first host
against an LSb-first client reads the bit-reverse of every byte the
client sent, and the client reads the bit-reverse of every byte the host
sent - zero mismatches in twelve bytes each way (test `n`). This is the
check single-board instrumentation cannot make at all, since a reversed
byte carries exactly as many edges.

**In buffer mode WITHOUT BUFWR the answer stream is led by a DUMMY**,
and the dummy is the shift register's leftover: over the eight
combinations of test `l` that used the regime it measured 0x00 every
time, because `init` leaves the shifter clear. With BUFWR the client's
first write goes straight to the shifter and byte 0 of the window is
already the answer.

**The client's rate ceiling is real, and it is the errata's.** Exact at
CLK_PER/8, /16, /32, /64 and /128 (3 MHz down to 187.5 kHz) against a
client whose own CLK_PER is 24 MHz. At CLK_PER/4 (6 MHz, above the
CLK_PER/6 = 4 MHz ceiling of clarification 3.7.3 though inside the
chapter's own /4) the client miscounted all twelve bytes and the host
three of twelve; at CLK_PER/2 both directions were wrong in all twelve
(test `m`). The failure is asymmetric: the client mis-samples MOSI long
before the host mis-samples MISO.

**A mismatch in CPOL or in CPHA corrupts everything**, twelve bytes of
twelve in both directions for each (test `n`) - neither degrades
gracefully.

**The SS rising edge resets the client mid-byte, and the pad stops
driving with it.** With three clean bytes clocked at CLK_PER/128 and the
select wire raised half way through the fourth, the client kept exactly
the three and never saw the fourth (28.3.2.2.3), while the host's own
byte completed - it is the clock, and SS is only a GPIO to it. What the
host read for that byte was the top bits of the client's loaded answer
and then the released line (0xBF where the answer was 0xB6): MISO is
driven only while SS is low. Test `o`.

**What a client that never drains keeps** (gapless bursts of eight,
DATA untouched, test `p`):

| regime | retained | which |
|---|---|---|
| normal | 1 | the LAST byte - a new one overwrites the unread one |
| buffer | 3 | the FIRST two (the FIFO) plus the LAST (the shifter) |

**BUFOVF needs the client to have transmit data.** The same eight-byte
flood with the client's transmitter idle raised no BUFOVF at all - five
bytes lost in silence - and with the transmitter kept fed it raised it
(test `p`). That is 28.5.5's own clause, "if there is no transmit data,
the Buffer Overflow will not be set before the start of a new serial
transfer", and it means a receive-only client in buffer mode cannot use
the flag to detect its own losses.

**WRCOL is about the BOUNDARY, not about writing twice.** The same
client writing the same marker over the answer it had already loaded
gets opposite results on the two sides of one byte: in the gap the host
leaves between bytes the write is an ordinary write and is OBEYED - the
marker goes out in place of the answer - while a write made after SCK
has left its idle level is IGNORED, the loaded answer goes out intact,
and WRCOL comes up. With constant streams (host 0x5A, client 0xA5) and
marker 0x3C the host reads `A5 A5 3C A5 A5 A5 A5 A5`, the marker sitting
only where the gap write landed (test `p`, byte-identical over five
runs). A client is therefore never protected by WRCOL from its own
mistimed writes; it is only protected from writing *into* a transfer.

That also makes the flag hard to CATCH rather than hard to raise:
reading INTFLAGS and then accessing DATA is the documented clear
sequence, so any poll loop erases its own evidence - WRCOL has to be
sampled between the write that caused it and the next DATA access. A
spin that mixes flag reads with DATA writes can even clear IF the same
way and lose a whole byte's completion.

**A client that MISSES its load sends back the byte it just received.**
The shift register is shared between the two directions, so a client
that writes nothing after a byte has the incoming byte still in it when
the next transfer starts. With constant streams (host 0x5A, client 0xA5)
the host read `A5 A5 A5 A5 5A A5 A5 A5` for a load skipped after byte 3
(test `p`). This is the failure mode of a client too slow for the host's
inter-byte gap, and it is silent unless the host checks the data.

**A REAL host demotion, and what re-arming needs.** With SSD = 0 and the
SS pin an input on its pull-up, the other board driving the shared wire
low cleared MASTER and raised IF (INTFLAGS 0x80), and MASTER stayed
clear. The demotion follows the LEVEL, not an edge: `restore_host()`
called while the other board was still holding the wire down left MASTER
at 0, and only stuck once the wire was released (measured 19 ms later,
against the peer's 20 ms hold). A post-recovery exchange was exact.
Test `q`.

**The command channel is a DIVISION of CLK_PER and follows a commit by
itself.** Across 24 -> 12 -> 24 MHz on the host with the client left at
24 MHz, the SCK period measured 32 CLK_PER ticks at every step (750 kHz,
375 kHz, 750 kHz) and every exchange stayed exact (test `s`).

**The USART's own Host SPI mode talks to this peripheral exactly**, in
all four phase/polarity combinations and in both bit orders, twelve
bytes each way at 750 kHz (test `r`). `MspiHost`'s `sample_trailing`
(UCPHA) and `invert_sck` (the XCK pin's INVEN) map onto `SpiMode`'s CPHA
and CPOL bit for bit: mode 0..3 = `{invert_sck, sample_trailing}`, and
`lsb_first` (UDORD) onto DORD. Host SPI has no client select, so the
client selects itself with INVEN on its own pulled-up SS pin.

## Not covered yet

**Driver gaps** (what the code does not do):

- the per-byte client verbs (`poll()`, `wait()`, `exchange(byte)`) are
  paced by RXCIF: a caller that reads a back-to-back stream through them
  byte by byte can make the read that is not taken (Bench findings).
  Declined: a verb of one byte has no count to read by - the runs are the
  verbs for a stream, these the degenerate case for a host that leaves a
  gap;
- no client-side ISR-driven service: `SpiClient` is a polled surface plus
  the resource's ISR bodies, and the AO that would sit on it (the mirror
  of `BusMaster` for a client) is not written - it will be born with its
  first user;
- the engine's SCK ceiling clamps a request DOWN silently; it does not
  report that it did - a stated caveat, since a slower transfer is
  still a correct one;
- the AVR EA's SPI0 ALT3 (PA0, PA1, PC0, PC1): refused - the pin
  hand-over drives one port per route; born with a user that wants it
  (on the bench board its PA0/PA1 are the HF crystal's anyway);
- the AVR EA's SPI0 ALT6 (SS on PF7, the UPDI pin): declined (above);
- an asynchronous request: refused (`spi_rejected`, `has_dma` false) -
  asynchronous is DMA ([design/spi-bus.md](../design/spi-bus.md)) and
  the AVR DA, DB and EA have no DMA controller, so the host runs every
  request polled;

**Implemented but not bench-verified:**

- the client's readback, `max_sck_hz()` and `can_follow()`, from the rate
  `init()` is given and across a clock round: compile-verified only;
  `test_avr_spi` D on the AVR128DB64 would measure it - CLK_PER/6 after
  `init()` under the board's static clock (a record of another rate
  replaced), `can_follow()` true at it and false one hertz above, then
  `init()` under the dynamic clock at half the board rate (a board-rate
  record replaced) and the figure moved by the round back, the main
  prescaler read back after each round;
- the ceiling across a clock round: `test_avr_spi` C on the AVR128DB64
  would measure it - a 100 kHz ceiling refusing the round from half the
  board rate to the board rate, SCK measured at CLK_PER/128 before and
  after; a released engine, its ceiling kept, not vetoing a round while
  the bare resource is the host; then, with CLK_PER moved under the
  engine and no `prepare()`, `commit()` and `fail_over()` at the board
  rate holding the clamp at CLK_PER/128, SCK measured there; the main
  prescaler read back after every round;
- an `init()` refused for its rate over a running engine keeping its
  clamp: compile-verified only; `test_avr_spi` C's fourth step on the
  AVR128DB64 would measure it - the engine running at half the board rate
  with a 1.5 MHz ceiling (CLK_PER/8), a second `init()` asking 50 kHz
  refused, the ceiling and CLK_PER/8 kept, SCK measured, then the round
  back to the board rate re-picking the kept ceiling, CLK_PER/16, SCK
  measured;

- `test_avr_spi` letters `j` (the refusal, the request's end), `t` (the
  held-core sweep on the polled loop alone) and `x` on the AVR128DA48,
  and `bench_avr` letter `e`'s verdict (the refusal) there: measured on
  the AVR64EA48 and the AVR128DB64 - the same core, chapter and
  instructions -, the AVR128DA48 being off the desk;

- the AVR EA's DEFAULT route (PA4..PA7) and ALT4/ALT5 as a HOST: the
  board's PD6 and PC2 forbid the latter two (above), and DEFAULT carries
  no wire; ALT4 and ALT5 are measured as a client's readback;

- `test_avr_spi` letter `u` against the avrxt peer: run only against a
  SAM C21 peer, where it is judged; against a second AVR128DB48 it
  prints that peer's ladder and judges its closing exchange, and a run
  there would give the avrxt peer's back-to-back boundary from an AVR
  host, beside the one a SAM C21 host measures
  ([../samc21/spi.md](../samc21/spi.md));
- the refusal through the arbiter on this silicon: `start()`'s refusal
  is measured (test `j`) and the arbiter's answer to a synchronous
  `spi_rejected` is host-tested (`test_sim_spi_host`); `test_avr_spi` K
  on the AVR128DB64 would measure the pair here - polled, asynchronous,
  polled posted from one dispatch in a kernel turned by hand, the
  replies `spi_ok`, `spi_rejected`, `spi_ok` in order, the refused
  request's buffer untouched and SCK carrying the two polled requests'
  128 edges alone;
- MULTI-HOST arbitration as a protocol: the demotion mechanism is
  measured on the wire (above), but two hosts actually contending for
  one bus - and the driver's part in resolving it - is not written and
  not tested;
- SPI1 electrically beyond letter a's one byte on ALT2: its other routes
  are exercised on route NONE only - the register work, not a wire;
- SPI0 DEFAULT electrically: the suite runs on ALT1 and leaves DEFAULT
  (PA4-PA7) unwired; both instances' ALT2 carry a byte on a 64-pin part
  (Bench findings);
- the errata refusals are proven by what the driver REFUSES, not by what
  the silicon does: nobody has watched SPI1 ALT2 fail on a 48-pin part,
  or a pinless DA host lose Host mode with SSD = 0;
- the electricals of 39.15 / clarification 3.7.3 as timing (setup and
  hold windows, the client's tSOS) - only the frequency ceilings are in
  the code, and clarification 3.5.2's buffer-mode setup warning near the
  maximum SCK has not been provoked: the two-board half runs the client
  well inside its ceiling.
