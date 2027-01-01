# USB OTG, version 1 of ST's core, in device mode

This page is for a programmer who wants an STM32 to be a USB device on its
own connector: most often a virtual serial port (CDC ACM) that a host sees
as a COM port and a brio program prints to as it prints to a UART. The block
is the USB OTG core of the STM32F4, which comes in two sizes, OTG_FS and
OTG_HS, and in two revisions; the program's model is one, and one driver,
`brio/st/otg_v1.hpp`, serves them all ([README.md](README.md) says what a
version is and how its description is proven). Section numbers 22.n on this
page are RM0383's, the STM32F411's manual, unless another manual is named.

What a chip decides around a core - which parts have it, the source of its
48 MHz, its pads, its interrupt line, what was measured - is on the family's
page: [the STM32F4's](../stm32f4/usb.md).

A program includes its family's `usb.hpp` and writes the names that header
gives: `UsbFs`, the OTG_FS, and `UsbHs`, the OTG_HS driven through its own
full-speed transceiver. They are aliases of this driver's `OtgV1` over the
family's table of facts, and a program names neither the class nor the
table.

The controller is the lowest of three layers ([design/usb.md](../design/usb.md)
is the model). It moves packets in and out of the core's FIFOs and reports
the bus's events. The device, `UsbControlPlane` (`util/usb/usb_device.hpp`),
is an active object of the program's kernel - a component with its own event
queue whose handler the kernel runs one event at a time; it answers the
host's requests and owns the attach and the detach. A class above it gives
the endpoints a meaning: the CDC port, `UsbCdcPort`
(`util/usb/cdc_port.hpp`), turns two of them into a byte transport that never
waits on the host.

The smallest use, a CDC ACM port:

```cpp
using Port = brio::UsbCdcPort<brio::UsbFs, P>;   // interface 0, notification IN 1, bulk pair 2
using Device = brio::UsbControlPlane<brio::UsbFs, P, SysClock, Descriptors, Port>;
extern "C" void OTG_FS_IRQHandler() { Device::isr_without_edges(); }   // no edge posted

// in Echo's initial transition: ask for the bus, the answer comes as an event
(void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Echo, brio::UsbAttachReply>()});
// later, in any of Echo's handlers:
(void)brio::print(Port{}, "hello", brio::crlf);   // never waits: nothing written while the port is closed

// in main(), after the clock and the ticker:
brio::Tenuto<P, Device, Echo>::run();               // the device first
```

An excerpt of the program under "How to use it", which gives it `P`,
`SysClock`, `Descriptors` and the active object `Echo`. `Port` is the CDC port
over the OTG_FS with the platform `P`: interface 0 (the class takes two, 0 and
1), the notification endpoint 1 and the bulk pair on endpoint 2, receive and
transmit rings of 256 bytes. `Descriptors` is what the device tells the host
about itself. The device brings the core up in its own dispatch when it is
asked to attach, raises the pull-up (the resistor that tells the host a device
is there), and the host enumerates it at its own pace; the reply says
`attached`, or `refused` when the core did not answer.

What decides correctness even there:

- **The device is an active object, listed first, and no dispatch runs
  anywhere near 50 ms.** The host's requests are answered in the device's
  dispatch, and the core answers the host "not now" (NAK) meanwhile; USB
  2.0 gives a device 50 ms for most requests (9.2.6.3, 9.2.6.4). A device
  left out of the kernel's list never enumerates, and nothing checks the
  list ([design/usb.md](../design/usb.md), "The device as an active
  object").
- **An attach spins at least 25 ms** in the device's dispatch, the wait
  22.16.2 asks after device mode is forced, before the pull-up rises: no
  request of the session waits on it, but every other object of the kernel
  does, at every attach.
- **The clock gives the core exactly 48 MHz.** `init<P>()` refuses at compile
  time a clock that does not, by the chip's own rule (the family's page), an
  AHB under 14.2 MHz (22.3.3's caution), a core the part has not got, and a
  `DynamicClock`: the turnaround time is chosen for one AHB rate and the
  48 MHz must not stop.
- **The configuration is checked at compile time.** The controller's
  `fits()` - which the device asserts where it is named - refuses a
  configuration naming an endpoint number past the core's, a packet past 64
  bytes, an isochronous or control endpoint, a direction declared twice, and
  IN endpoints whose transmit FIFOs overrun the core's RAM (`otg_fit()`).
- **The vector must be bound.** `init<P>()` enables the core's interrupt
  at the NVIC; unbound, the start-up file's weak handler spins for
  ever, and the program stops at the first USB interrupt.
- **The port carries nothing while it is closed, and print never waits.**
  The port is closed until the host configures it, while the host has the
  bus suspended, and while the device is detached; a write then takes
  nothing and answers `closed`. On an open port with a full ring a write
  takes what fits and answers `full`. `print` over the port writes what
  fits, counts the rest as dropped in its `PrintOutcome`, and returns. The
  VBUS pad is given away, so a cable pulled from a board with its own
  supply ends no session the device can see: the bus goes idle, the core
  reports a suspend and the port closes. DTR (`Port::line_state().dtr`),
  which a host raises when a program opens the port, says that somebody
  reads.
- **A restart is a disconnect the host sees.** The device raises the
  pull-up no sooner than 100 ms (`min_detach_ms`) and one tick after it
  last dropped, whether the drop was its own detach or the reset before
  this boot - but for a boot the reset record proves cold, when it raises
  at once ("The drop instant and the boot cause"). A re-initialization is
  `UsbDetach` then `UsbAttach`, and the device makes the wait.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0383 Rev 4, chapter 22 (STM32F411) | the OTG_FS of the first revision; the section numbers of this page: 22.3 the core and its PHY, 22.5 the peripheral's states and endpoints, 22.8 the low-power modes, 22.10 to 22.14 the FIFOs and their RAM, 22.15 the interrupts, 22.16 the registers, 22.17 the programming model |
| RM0090, chapters 34 and 35 (STM32F405 to F439) | the same OTG_FS, and the OTG_HS of the first revision with its own full-speed PHY |
| RM0390 chapter 31 (STM32F446), RM0386 chapter 35 (STM32F469) | both sizes of the newer revision |
| ES0287 2.12 (STM32F411), ES0298 2.16 (STM32F446), ES0206 2.14 and 2.15 (STM32F42x) | the core's errata, two of them live in device mode |
| USB 2.0, chapters 7, 8 and 9 | the bus's times, the packets, the requests |

Driver: `brio/st/otg_v1.hpp`, over the register descriptions
`brio/st/regs/otg_v1.hpp` and, for what the newer revision changes,
`brio/st/regs/otg_v1_f446.hpp`; the STM32F4's names in `stm32f4/usb.hpp`. The
device, the port and the contract between them:
[design/usb.md](../design/usb.md).

Test suite: `test/st/otg_v1_suite.hpp`, one for every chip that carries the
core ("The suite" below).

## One core, two sizes, two revisions

| | OTG_FS | OTG_HS |
|---|---|---|
| FIFO RAM (22.2.1, RM0090 35.2.1) | 320 words | 1024 words |
| endpoint numbers, zero counted, first revision (22.2.3, RM0090 35.2.3) | 4 | 6 |
| the same, newer revision (RM0390 table 221, RM0386 table 255) | 6 | 9 |
| least turnaround (GUSBCFG.TRDT) at an AHB of 32 MHz or more (RM0383 table 132, RM0090 table 213) | 0x6 | 0x9 |
| transceiver | full speed, on chip | full speed on chip, chosen by GUSBCFG.PHYSEL, or a high-speed one over ULPI |
| DMA of its own | none | yes |

**The driver takes the OTG_HS at full speed only**, on the transceiver of
its own: the ULPI port and the core's DMA stay out ("Not covered yet").
Seen so, the two sizes are one model at two addresses.

**The newer revision** differs, for a device, in how the VBUS pad is given
away - the first has NOVBUSSENS in GCCFG, the newer leaves VBDEN clear and
says the session valid by hand in GOTGCTL (BVALOEN, BVALOVAL) - in the number
of endpoints, and in the soft disconnect, which its reset leaves set. The
driver reads the revision off the description its table names.

## What the silicon does

A Synopsys DWC2 core with ST's glue.

**The interface is FIFOs and nothing else.** The core offers a block of
dedicated RAM reached only through push and pop registers, one 32-bit
window per FIFO, and the packet's length travels beside the data in a
transfer-size register:

- One shared receive FIFO for every OUT endpoint. Each packet is stacked
  behind the last with a status entry on top of it, and the application
  pops the status (GRXSTSP says which endpoint, how many bytes and what
  kind of entry) and then the bytes. A SETUP packet arrives as two
  entries - the eight bytes, then a "setup stage done" - and the
  endpoint's own SETUP interrupt follows the second (22.17.6).
- One transmit FIFO per IN endpoint, each a slice of the same RAM the
  application maps by hand, as a start address and a depth in 32-bit
  words. Nothing checks the map: two FIFOs at one address is a
  configuration the silicon accepts in silence.
- A transfer, not a packet, is what an endpoint register describes: a
  packet count and a byte count the core walks down, with one interrupt
  at the end of the whole thing.

Endpoint zero's transfer-size register is the narrow
one: one packet-count bit and a seven-bit byte count, so a control
transfer is one packet at a time whatever the others do. Endpoint zero
takes a SETUP whatever its NAK, STALL and enable bits say, and whatever its
count of them has fallen to, sets its own IN
and OUT NAK as it takes one, clears its STALL at the SETUP token, and
counts the setup packets down in DOEPTSIZ0.STUPCNT, which the core never
restores (22.17.6; DIEPCTL0 and DOEPCTL0 in 22.16.4).

The core needs 48 MHz +/- 0.25 % on its own domain (22.3.2) and an AHB above
14.2 MHz, whose rate chooses the turnaround GUSBCFG.TRDT adds. The manuals
give its least values in two tables: ten rows by the AHB's rate for the
OTG_FS (RM0383 table 132, RM0090 table 203, RM0390 table 231, RM0386 table
265), and for the OTG_HS one row, 0x9 from 30 MHz (RM0090 table 213, RM0390
table 232, RM0386 table 266). They do not say whether the second is meant
for the OTG_HS on its full-speed transceiver too; a higher value only
stretches the answer to an IN token, so the driver gives the OTG_HS the
greater of the two. Device mode is forced in GUSBCFG, which frees the ID pad, and the VBUS
pad is given away as above. As a peripheral the PHY connects the DP pull-up as
soon as VBUS reads valid, the transceiver powered (GCCFG.PWRDWN) and the soft
disconnect (DCTL.SDIS) clear (22.3.3, 22.5.2).

Two errata are live in device mode: a transmit-FIFO write sequence interrupted
by an access to an endpoint register corrupts the next data written (ES0287
2.12.1), and DCFG's address field does not read back correctly just after it
is written, and PFIVL beside it (2.12.6). The other four of that section are
host mode's. Every access to the core is the vector's, over which nothing
nests, or made with its line disabled, so no FIFO write is interrupted by one;
`address()` answers from the value the driver wrote.

## The silicon's offer, and what this driver takes

| offer | taken? | why |
|---|---|---|
| an OUT transfer of several packets (the transfer-size register's packet count) | taken | `submit_out` counts credits, one per call as the contract says; on an idle endpoint it programs nothing and pends the vector, whose next entry programs one transfer of every credit the arming handed over (a port arms its credits one call at a time), and a credit given while a transfer runs waits for that transfer's completion, which programs the next from every credit then held; the core takes the packets back to back into the shared FIFO with no NAK in between. The cost: one more entry of the vector for each arming of an idle endpoint - a configuration, a read that freed room after the ring filled - so that the first packets after it cross back to back like every other. `out_slots` and `out_slots_shared` are eight (an IN of the same number has registers of its own); the receive FIFO holds eight packets beside the ten words 22.13.1 reserves for setup packets, one for the global OUT NAK pattern and one per OUT endpoint for its completion entry |
| the shared receive FIFO's level (RXFLVL) | taken | one report of `take_events()` carries one data packet (the contract's `out_data()` is one packet an endpoint), and a FIFO that still holds an entry ends the report with `more`: the device takes the next one in the same entry of the vector, up to eight reports a pass |
| an IN transfer of several packets | declined | the device hands one IN packet at a time (`in_slots`); with one packet in hand a longer transfer has nothing to hold |
| one transmit FIFO per IN endpoint | taken, one packet deep | each IN endpoint's slice is one packet (16 words, the register's minimum); one packet in flight means the room is there when the next is handed over. A packet that finds none would be held and pushed by the FIFO-empty interrupt, counted in `fifo_waits()`: no correct program reaches that path (below the table) |
| the internal DMA | declined | the OTG_HS's alone; the OTG_FS has none. The CPU copies, 16 word accesses per 64-byte packet each way |
| the start-of-frame interrupt | declined | a thousand interrupts a second for a frame number DSTS holds anyway |
| VBUS sensing, SRP and HNP | declined | brio has no host side, and no program here wants the pad: device mode is forced and the session taken as valid |

**The FIFO-empty path is a guard no correct program reaches.**
`configure_endpoint()` sizes each IN endpoint's slice to at least a whole
packet of its maximum size (`otg_tx_words_for()`, never under the register's
16 words), and the device stack hands an endpoint its next packet only at the
last one's completion, which the core reports once that packet has left the
FIFO for the host. So a packet the stack hands over always finds its slice
empty. The controller's verbs are public (the stack and the suite call them),
and nothing refuses a second `submit_in()` on an endpoint whose packet is
still in its FIFO: a program that calls them itself, outside the stack, is
outside this argument and owns that rule. The path stays as the guard it is,
and a `fifo_waits()` that moves under the stack is a finding.

## Types and verbs

`OtgV1<Chip>` is a monostate, a type of static members standing for the one
core. A program names it as `UsbFs` or `UsbHs` and calls almost nothing of
it: the device does.

- `otg_fit(configuration, endpoints, fifo_words)` and its verdict `OtgFit`;
  `otg_rx_words`, `otg_tx_words_for`, `otg_ep0_tx_words`, `otg_out_slots`: the
  budget as constants; `otg_turnaround_for(hz, high_speed_core)`, the
  turnaround of either size.
- The controller is the `UsbEndpointController` of
  [design/usb.md](../design/usb.md). The
  device's dispatch calls `init<P>(clock)`, `release<P>()`,
  `connect<P>(on)` (inside `LineGuard`) and, from the device's `init()`,
  `line_down<P>(clock)`; `pend()` from any main context; `dropped_at()`,
  `raised_at()`, `cold_line()` and `boot_cause()` are readbacks. Every
  other verb is the vector's: `withdraw_control()`,
  `withdraw_if_overtaken()` (false, always), `stall_control()`,
  `set_address`, `configure_endpoint`, `deconfigure_endpoints`, `stall` /
  `stalled`, `submit_in`, `submit_out`, `out_data`, `copy_out_data`,
  `setup()`, `take_events()`, `quiet()`. The constants: `out_slots`,
  `out_slots_shared` (eight each), `in_slots`, `address_before_status`
  (true), `min_detach_ms` (100), `attached_ceiling` and
  `suspended_ceiling` (both `light`), `fits()`.
- The readbacks, main context: `address` (the value the driver wrote,
  never the field), `pulled_up`, `clocked`, `suspended`, `erratic_error`,
  `enumerated_speed`, `frame`, `session_valid`, `in_device_mode`,
  `core_id`, `phy_suspended`, `setup_count` (STUPCNT), `fifo_words_used`,
  `out_armed(number)` (the packets the driver's OUT transfer is programmed
  for), `out_credits(number)` (the port's credits the driver holds), and
  the counters `rx_entries`, `fifo_waits`, `stalls`, `timeouts`,
  `setup_overruns`, `early_suspends`, `mode_mismatches`, `sessions`,
  `otg_events`, `enumerations`, `disable_runouts` with `last_runout` and
  `release_runouts` (`OtgRunOut`: which wait, the endpoint and the core's
  registers at each run-out of the last release), `released_packets`,
  `stale_answers` (control answers withdrawn from FIFO 0 at the next setup
  packet) and `in_empty_tokens` (IN tokens that found a data endpoint's
  FIFO empty).
- The bench verbs, main context, each inside the `LineGuard` it takes:
  `gate_clocks(on)` (22.8) and `remote_wakeup(on)`.

## Endpoint zero at a setup packet

The device answers a setup packet in its dispatch, so between a setup packet
and its answer endpoint zero must not keep offering what an abandoned request
left ([design/usb.md](../design/usb.md), "Endpoint zero between a setup packet
and its answer"). On this core the NAK comes by itself: the core sets both of
endpoint zero's NAK bits as it takes a SETUP, so a packet standing in FIFO 0
cannot be taken by the new request's IN token, and the device's last look of a
pass, `withdraw_if_overtaken()`, has nothing to do. (The chapter has the core
set that NAK and count STUPCNT down as it receives the setup packet, 22.17.6's
"Internal data flow", steps 1 and 2, and does not say which comes first, or
whether the NAK lands at the SETUP token as the STALL's clear does; not
measured - the offer's window below says what follows if it does.) What the
NAK leaves is the packet itself, enabled in FIFO 0: the next CNAK - the new
answer's - would send it first (measured: the device descriptor returned for a
string descriptor). So `withdraw_control()`, which the vector calls at the
setup packet's report and at a bus reset, disables IN endpoint zero when it
stands enabled - by the chapter's "Transfer Stop Programming for IN endpoints"
(EPDIS with SNAK, EPDISD waited for, bounded), the sequence 22.17.6 gives for
"an interrupt from the host, typically a reset", which needs no IN token,
where the other form first waits for a NAK (INEPNE) that no chip has been seen
to confirm without one - flushes FIFO 0, drops a packet held for FIFO room, puts OUT
endpoint zero under NAK, and counts the withdrawal in `stale_answers()`. The
bytes of a reception already made stay in the driver's buffer, where the
device takes them as the new request's data.

A hand-over on endpoint zero - `submit_in(0)`, `submit_out(0)`,
`stall_control()` - lies between two reads of STUPCNT: the vector re-arms
it to three at every setup packet it serves (and `init()` arms it), and
the core counts it down as it takes one, so a value under three says a
setup packet stands that the vector has not served. Read under three
before the stores, the hand-over makes none and answers `overtaken`; read
under three after them, an offer is put back under NAK (SNAK) and answered
`overtaken`, the packet left for `withdraw_control()` at the report.
`submit_out(0)`'s own store writes DOEPTSIZ0 whole, STUPCNT re-stated at
three with it, so its second read is blind to a setup packet that lands
between the first read and that store; the reception it armed can then
take only the newer request's data, which the device keeps as that
request's, or an empty packet it drops, and the core's STUP flag reports
the setup packet at the next entry. Two windows remain:

- **An offer's.** A setup packet that lands between the first read and
  the CNAK store has its NAK cleared by that store until the corrective
  SNAK. The host's next token comes no sooner than 29 bit times after the
  setup packet's handshake, 2.41 us (`usb_host_gap_ns`,
  util/usb/device.hpp), so the window is closed when the path from the
  first read to the SNAK is shorter than that: five accesses to the core
  - the first read, the transfer-size store, the control register's read
  and store, the second read - then the corrective read and store, with
  a few instructions between each. How long that is depends on the core's
  clock and on what else runs on the chip's buses, so the figures are on the
  family's page; the suite's letter `h` prints it. Nothing refuses a program
  slow enough to exceed it. A setup
  packet that lands after the CNAK store sets the NAK itself and the
  offer cannot be taken.
- **A stall's.** Endpoint zero's STALL can be set and never cleared by the
  application (DIEPCTL0 and DOEPCTL0 mark it rs); the core clears it at
  the SETUP token, while STUPCNT moves only when the setup packet's data
  are in the FIFO, some 140 bit times later (the token, the gap, the
  eight-byte DATA0 and its end of packet: 11.7 us at full speed). A stall
  carried out inside that span stands over the newer request, whose next
  transaction the host then sees stalled. Were the core's NAK set at the
  token too, an offer made inside the same span would clear it with
  STUPCNT at three at both reads, and the abandoned answer would reach the
  newer request's IN token: the offer's window would be this one.

Only a host that abandons a request and sends the next setup packet just
as the device's late answer goes in can meet either: a host whose own
time-out passed while the device's dispatch was held.

**The address goes in before the status stage** (`address_before_status`
true): RM0383 22.17.5, "Endpoint initialization on SetAddress command", writes
DCFG with the address and THEN sends the status IN, the other way round from
chapter 9's order; with the address written after the status stage the host is
answered by nobody at the new address (measured). The device writes it in the
vector as it carries out SET_ADDRESS's answer, before it offers the status
packet, and puts the old address back when that status hand-over answers
`overtaken`: the setup packet that overtook it came at the address the host
still uses. What remains is the store's own window: a setup packet the host
sends at the old address after DCFG took the new one is not the device's, so a
host that abandons SET_ADDRESS between that store and the status packet it
then never takes finds the device deaf until its next bus reset. The span is
the offer's few register accesses, and a host abandons a request only past its
own time-out.

## Releasing an endpoint

`deconfigure_endpoints()` - the vector's at a bus reset and at every
SET_CONFIGURATION, and `connect(false)`'s inside its `LineGuard` before the
pull-up goes down - disables an enabled IN endpoint by 22.17.6's transfer-stop
form (EPDIS, then the EPDISD flag) and every enabled OUT endpoint under the
global OUT NAK: SGONAK, then the receive FIFO popped by the driver itself
until the NAK pattern comes out and GONAKEFF rises (a SETUP kept for the
vector, endpoint zero's data held for the vector's next report, the released
endpoints' data dropped and counted in `released_packets()`), then EPDIS with
SNAK and the EPDISD flag, then CGONAK. Each wait is bounded by `flag_spins`
polls and drains the receive FIFO meanwhile; one that runs out is counted in
`disable_runouts()` and recorded in order in `release_runouts()`. An IN
endpoint is disabled by the transfer-stop form because the chapter's other
form first waits for its NAK to take effect, which the chapter does not tie to
an IN token and no chip has been seen to do without one, and a host not reading
sends none. A disconnect releases the endpoints on the
live bus and only then sets SDIS, because the global OUT NAK takes effect when
the core writes its pattern at the end of the packet under way, and with the
pull-up down mid-packet it never did; without the global OUT NAK the OUT
endpoint never disables at all (both measured, on the STM32F411CE). At a bus
reset the receive FIFO is flushed first, the transfer-stop sequence's first
step, and what it held goes uncounted; on a live bus - a configuration
replaced, a detach - the released endpoints' packets are popped and counted in
`released_packets()`. The release ungates the core's clocks first when
`gate_clocks(true)` left them stopped (only the register interface runs then,
22.8, and every wait would run out) - read from the chapter, not measured. At
the host's resume the core starts them by itself (22.8), and the vector takes
the two bits of PCGCCTL back, which the register leaves to the application
(22.16.5): left standing they would stop the clocks again at the next suspend.

An endpoint whose disable did run out still stands enabled, which no
store clears: `configure_endpoint()` refuses to claim it, the port's
`configure()` fails, the device stalls the SET_CONFIGURATION and counts
the refusal (`tallies().refusals`), and the port stays closed; the way
back is the core's reset, `UsbDetach` then `UsbAttach`. A run-out is not
reported as a fault: endpoint zero still answers.

A halt keeps the packet in its FIFO. 22.17.6's stalling sequences disable
the endpoint beside the STALL bit and its disable ends with the FIFO
flushed; the contract wants the packet to outlast the halt, so `stall()`
leaves the transfer programmed: a running IN endpoint is put in NAK (SNAK,
then the INEPNE flag waited for, bounded), under which the core stops
transmitting even with data in the FIFO, and STALL, which takes priority
over NAK, answers the tokens. A wait that runs out is counted in
`disable_runouts()`, and `last_runout()` names it `in_nak`; the halt holds all
the same. The release clears STALL, puts the toggle at
DATA0 and lifts the NAK. An OUT endpoint needs STALL alone: what came lies
in the receive FIFO, and the credits are the driver's. A packet submitted
while the halt stands is programmed as ever and answered `held`.

## The drop instant and the boot cause

The device raises the pull-up no sooner than 100 ms after the controller
last dropped it ([design/usb.md](../design/usb.md), "The device owns its
lifecycle"), and the controller keeps that instant. A system reset of any
source resets every peripheral, GCCFG among them, so the
transceiver powers down and the line drops at the reset itself; after a
warm boot the device's `init()` calls `line_down()`, which resets the core
from the RCC and stamps that instant - later than the true drop, so the
first attach waits at least the minimum. `connect(false)` and `release()`
stamp where they set SDIS, and `init()` stamps when it resets a core whose
line nothing vouched for (at boot, or after `connect(true)`). `init()`
sets SDIS before it powers the transceiver, so the bring-up never raises
the pull-up itself.

The first raise after a cold boot needs no minimum: USB 2.0 7.1.7.3 gives a
bus-powered device under 100 ms from the supply to its attach. `cold_line()`
answers it: a cold boot by the chip's record of its resets (`boot_cause()`,
the family's page) AND the core's bus clock found gated - an image a debugger
loads and starts without a reset finds the previous program's core running,
and reads warm whatever the record says. What a misreading costs is the
minimum detach, never a disconnect: the reset itself takes the pull-up off the
wire for far longer than the 2.5 us of SE0 after which a hub calls a
disconnect.

## The cost

The CPU carries every byte. An IN packet is copied once, out of the port's
ring into the FIFO by `push()`, a word a store; an OUT packet twice, out of
the FIFO into the driver's word-aligned buffer by `pop()` and from there into
the port's ring by `copy_out_data()` (memcpy). The device takes up to eight
packets in one entry of the vector while the receive FIFO says `more`.
Against that, full speed carries at most 19 bulk packets of 64 bytes a frame,
1216 KB/s, one every 52.6 us.

What bears on the wire is how long the host is told "not now":

| endpoint | the window |
|---|---|
| a bulk OUT, credits in hand | none inside a transfer; between two, the interrupt's entry and the next transfer's programming |
| a bulk OUT with no credit | until the class's next `submit_out()` and the entry it raises |
| a bulk IN | from a completion to the class's next `submit_in()` and its copy |

The program's side of the port takes no guard: a write publishes its bytes
and pends the vector when no packet is in flight, a read pends it once per
credit it frees, and neither masks interrupts. An attach costs every other
active object the core's bring-up, a spin of at least 25 ms for the greater
part. The cycles are each chip's: [the STM32F4's
page](../stm32f4/usb.md), "The cost".

## How to use it

A complete program: a CDC port that greets the host once it opens the
port, then echoes every byte, the serial-number string the chip's unique
ID so two boards on one host are told apart. It is written for the
BlackPill STM32F411CE ([its page](../boards/blackpill-f411ce.md)), 96 MHz
from its 25 MHz crystal; a board with an 8 MHz crystal and a part that runs
at 168 MHz writes `Clock<ClockSource::pll_hse, 168'000'000, 8'000'000>`.

```cpp
#include <span>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/panic.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time_event.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/usb.hpp"
#include "util/print.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using P = brio::Stm32f4Platform<>;
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 96'000'000, 25'000'000>;
static_assert(SysClock::usb_hz == brio::otg_clock_hz);   // the driver asserts it too
constexpr SysClock clock;

// interface 0, notification IN 1, bulk pair 2, rings of 256 bytes
using Port = brio::UsbCdcPort<brio::UsbFs, P>;
constexpr Port port;                                // the tag print() writes to

uint8_t serial_string[2 + 2 * 24];                  // the unique ID in hex, built in main()

struct Descriptors {
    // usb_device_descriptor names strings 1, 2 and 3 as the manufacturer,
    // the product and the serial number unless told otherwise
    static constexpr auto device = brio::usb_device_descriptor(
        {.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        // 9: the configuration descriptor's own head, before the port's bytes
        brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count),
        Port::descriptors);
    static constexpr auto language = brio::usb_language_descriptor();
    static constexpr auto manufacturer = brio::usb_string_descriptor("brio");
    static constexpr auto product = brio::usb_string_descriptor("echo");
    static std::span<const uint8_t> string(uint8_t index) {
        switch (index) {
        case 0: return language;
        case 1: return manufacturer;
        case 2: return product;
        case 3: return serial_string;
        default: return {};
        }
    }
};
using Device = brio::UsbControlPlane<brio::UsbFs, P, SysClock, Descriptors, Port>;

struct Look {};   // the echo's own tick
struct Rx {};     // bytes came in, or the transmit ring drained (posted from the vector)
struct Echo : brio::Fsm<Echo, brio::UsbAttachReply, Rx, Look> {
    static inline brio::EventQueue<Event, 4, P> queue;
    static void init() { start(&running); }
    static Status running(const Event& e) {
        return brio::match(e,
            [](brio::Entry) {
                // the device's queue is empty when the kernel starts: not refused
                (void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Echo, brio::UsbAttachReply>()});
                look_.arm_every(brio::ticks_from_ms<P>(100));
                return handled();
            },
            [](brio::UsbAttachReply r) {
                if (r.result == brio::UsbAttachResult::refused) {
                    brio::panic<P>(brio::PanicCode::assert_failed);   // the core did not answer
                }
                return handled();
            },
            [](Look) {
                const bool dtr = Port::line_state().dtr;   // a program on the host has opened the port
                if (dtr && !dtr_) {
                    (void)brio::print(port, "echo: type here", brio::crlf);   // never waits
                }
                dtr_ = dtr;
                return handled();
            },
            [](Rx) {
                const brio::RxRun run = Port::read_span();
                const brio::Taken t = Port::write_bulk(run.bytes);   // what fits; the rest stays received
                (void)Port::consume(t.n);                             // and goes at the transmit edge
                return handled();
            },
            [](auto) { return unhandled(); });
    }
    static inline brio::TimeEvent<P, Echo, Look> look_{Look{}};
    static inline bool dtr_ = false;
};

extern "C" void OTG_FS_IRQHandler() {
    const brio::PortEdges e = Device::isr().of<Port>();   // the device posts its own news itself
    if (e.rx || e.tx_drained) {
        (void)brio::post<Echo>(Rx{});   // a refusal loses nothing: an Rx already queued reads it all
    }
}
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    if (!SysClock::init()) {
        for (;;) {}
    }
    constexpr char hex[] = "0123456789ABCDEF";
    serial_string[0] = sizeof serial_string;
    serial_string[1] = brio::UsbDescriptorType::string;
    for (uint8_t i = 0; i < 24u; ++i) {
        const uint32_t word = reinterpret_cast<const volatile uint32_t*>(UID_BASE)[i / 8u];
        serial_string[2u + 2u * i] = static_cast<uint8_t>(hex[(word >> (28u - 4u * (i % 8u))) & 0xFu]);
        serial_string[3u + 2u * i] = 0;
    }
    (void)brio::Ticker::init(clock);
    brio::enable_interrupts();
    brio::Tenuto<P, Device, Echo>::run();   // the device first: the pack's order is the priority
}
```

The echo writes what fits and consumes only that: what it could not
write stays received, and the port's transmit edge (`tx_drained`, an IN
completion that found nothing left to send) brings it back for the rest.
A program that wants a line discipline over the port runs a `LineReader`
over it exactly as over a UART, the receive edge posted from the vector.
The identity 1209:0001 is pid.codes' test pair, meant for a device that is
not a product; the unique ID is read at its RM0383 24.1 address
(`UID_BASE`, ST's header's name) because the stratum has no verb for it.

## The suite

One suite judges the driver for every chip that carries the core, in either
size and either revision: `test/st/otg_v1_suite.hpp`. It is written against
the core's description, the manual's and the registers', and it asks nothing
of the processor that runs it: a device may answer "not now" for as long as
it likes, so bytes, order and flags hold at any speed, and the times judged
are the bus's and the core's own. What the processor pays is printed and
fails nothing. **No board has run it, and no version of this driver has run on
silicon in its new form: the suite has run on the core's model only.** The
figures on the family's page were measured with the driver this one was made
from.

The device under test is the real one, `UsbControlPlane` in a `Tenuto`
kernel, over a vendor's class with a pipe of every kind
(`test/st/usb_far.hpp`). A letter is one group of verdicts, and on a board
one command key of the console:

| Letter | What it judges |
|---|---|
| `a` | the core at rest, `init()` register by register, twice, the turnaround of the core's size among them, and `release()` |
| `b` | the FIFOs' map in the RAM; packets of 0 to 64 bytes in words, and a release that leaves none |
| `c` | what a store does: the event flags, the data toggle, the STALL, the global OUT NAK and its pattern |
| `d` | the claims on both directions of a number, what is refused, the registers at rest after a deconfiguration |
| `e` | offers, credits and halts with no host: each direction, eight receptions in one transfer, endpoint zero withdrawn and stalled, the address |
| `f` | the bus in the time a host lets go by before it speaks: the suspend after 6 ms, the clocks stopped, a detach with them stopped; the sessions the core reports, printed |
| `g` | attach and detach: every reply, a repeated one, the hundred milliseconds down |
| `h` | what the driver's verbs cost, printed: an entry of the vector, endpoint zero's hand-over beside the host's gap, a halt, a release |
| `i` | the enumeration: the reset, the address, the configuration, the frames against the tick, no late answer |
| `j` | control transfers both ways, a request refused and the next one answered |
| `k`, `l` | bulk OUT and bulk IN, runs of 1 to 16384 bytes, and the empty packet that closes a run |
| `m` | bulk both ways at once |
| `n` | a device that stops taking packets: eight taken, then none, then one for one; a read that waits |
| `o` | endpoints halted and cleared by the host, one the device halts itself in the middle of a run, a clear with no halt |
| `p` | the interrupt endpoints |
| `q` | the same configuration set again, a bus reset and a new enumeration |
| `r` | the host's suspend with the core's clocks stopped, and the device's wake-up |
| `s` | bulk both ways while other masters hold the buses |
| `t` | a detach in the middle of a long bulk OUT, at four points of a packet: under 1 ms, no wait of the release at its bound, the host's transfer ended in an error |
| `u` | bulk both ways with the processor asleep whenever it has nothing to do, and woken by the core |

Every letter with a host ends with a detach, and judges that no wait of its
releases ran to its bound.

Letters `a` to `h` need no host. Letters `i` to `u` need one that takes
orders: the suite writes a line on its console ("host> out 1 4096 17 0"),
the host does it on the USB and answers with a status and a number. Without
one they skip, and say so.

**On a PC** the host is simulated with the core. The model
(`brio/host/sim_otg_v1.hpp`) is written from the manual and, where the manual
is silent, from what was measured on the STM32F411CE; its opening comment
lists those places. Its host (`brio/host/sim_usb_host.hpp`), the one [the
version 4 block](usb_v4.md) is tested with, is written from the USB 2.0
specification, packet by packet. The model reports each rule of the manual the
driver breaks on the way - a receive FIFO popped when it is empty, a transmit
FIFO written past its room, two FIFOs over one another, an OUT endpoint
disabled outside the global OUT NAK - and one is a failure. The suite runs on
it at five speeds of the processor on the OTG_FS of the first revision, then
on the other size, on the newer revision and at slower AHB rates, each letter
from power on; and then as a board runs it, every letter after the other on
one machine, in three orders. Beside the letters the program stages what no
board can: a setup packet at every instant of a hand-over, a halt, a bus
reset, a new configuration or a detach at every instant of a packet, a wire
that spoils packets, a core that never leaves its reset, a release whose
waits run out.

The suite's own strength was measured by breaking the driver on purpose: of 127
changes, each in a place a person gets wrong, the suite and those cases tell
111 (seven of them the compiler does, at a `static_assert`), and the other
sixteen make no difference to a program that keeps the contract.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_otg_v1)
build-cmake/host/test_st_otg_v1
```

**On a board** the suite is the application `test_st_otg_v1` of the family's
project, and it wants two cables to one computer: the board's USB connector
and its console. No jumper. The computer runs the other half, which drives
the console itself:

```bash
python3 test/st/usb_host.py /dev/cu.usbmodem1234        # every letter
python3 test/st/usb_host.py /dev/cu.usbmodem1234 abk    # three of them
```

What that program needs, how it knows its board and why letter `r` runs on
Linux only are on [the version 4 block's page](usb_v4.md), "The suite": it is
one program for both.

**What it leaves out**: the CDC port over the core, which
`test/test_usb_device/` judges on simulated controllers and the application
`console_usb` runs on a board; host mode.

## Not covered yet

Driver gaps, each with its reason:

- Host mode and the OTG role switch (22.4, 22.6, 22.17.8): brio has no
  host side, by decision ([design/usb.md](../design/usb.md)).
- High speed: the ULPI transceiver of the OTG_HS and its 512-byte packets.
  No board here carries one, and the contract's packet is full speed's.
- The internal DMA (GAHBCFG.DMAEN, the OTG_HS's): the OTG_FS has none, and
  no measure here points at the CPU's copies.
- Isochronous endpoints: refused by `fits()` and `configure_endpoint()`. The
  even or odd frame this core wants programmed per transfer has no place in
  a contract drawn at the packet, and no class here streams.
- VBUS sensing from the pad, the SOF pulse on a pad, and the session request
  protocol: born with a board that wires VBUS or ID, when the report would
  carry the cable's supply.
- A low-power suspend with the PHY clock stopped, and remote wake-up acted
  on by the device: `gate_clocks()` and `remote_wakeup()` are bench verbs;
  the device's sleep ceiling stays `light` while it is attached.

Judged on the model alone, each with what would judge it on a chip:

- **The suite, on any board**, and with it the driver in this form; the
  OTG_HS and the newer revision, which no form of the driver has run on.
- **The global OUT NAK asked for with the pull-up down**, which letters `c`
  and `e` do on a line that was never raised. What was measured is that it
  never takes effect once the pull-up's fall has cut a packet short: those
  letters on a board.
- **The NAK of an IN endpoint confirmed with no IN token** (INEPNE after
  SNAK), which a halt waits for: the model has both readings, and in the one
  that wants a token the wait of a halt runs to its bound with no host
  reading, in the vector, and is counted in `disable_runouts()`. Letter `e` on a board, by the time its halts take.
- **WKUPINT after the device's own wake-up signalling**: the manual gives the
  flag to a resume from the host and does not say whether one follows;
  letter `r` with a computer that runs Linux.
- **When the core sets endpoint zero's NAK**, at a SETUP's token or with its
  data: a protocol analyser's generator, sending a setup packet within
  microseconds of a dropped request.
- **The disabling waits with the clocks stopped**: letter `f` detaches with
  them stopped, where no endpoint but zero is enabled.
- **The turnaround values of the slower AHB rates**: a clock of 48 MHz or
  more only chooses 0x6, or 0x9 on the OTG_HS.
- **A session's event** (SRQINT): 22.16.2 ties the flag to VBUS in range and
  does not say what it does where VBUS is not sensed. The model raises it as
  the pad is given away; the suite prints how many a chip reports (letter
  `f`) and judges none.
- **A control answer the host stopped waiting for**, withdrawn at the next
  setup packet: the host's script gives a request four seconds, which no
  letter waits out. A host's request with a time-out of milliseconds while
  the core's line is held off, and the answer to the next one compared.
- **A setup packet too many** (B2BSTUP, the OTG_HS's), counted in
  `setup_overruns()`: four in a row with nobody serving, which no host sends.
