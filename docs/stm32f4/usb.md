# USB OTG, device mode (STM32F4)

This page is for a programmer who wants an STM32F4 to be a USB device on
its own connector: most often a virtual serial port (CDC ACM) that a host
sees as a COM port and a brio program prints to as it prints to a UART.
The driver, `UsbOtg<core>` in `brio/stm32f4/usb.hpp` (spelled `UsbFs` and
`UsbHs` for the two cores a part may carry), is the endpoint controller
the active-object device of [design/usb.md](../design/usb.md) runs on: it
moves packets in and out of the core's FIFOs and reports the bus's
events, while the device (`UsbControlPlane`, `util/usb/usb_device.hpp`,
an active object of the program's kernel - a component with its own event
queue whose handler the kernel runs one event at a time) answers the
host's requests and owns the attach and the detach, and the CDC port
(`UsbCdcPort`, `util/usb/cdc_port.hpp`, the USB class a host's serial-port
driver binds to) turns two endpoints into a byte transport that never
waits on the host. The core's 48 MHz is the main PLL's Q output, so the
system clock is chosen for it. The bench boards are the WeAct STM32F411CE
black pill (its USB-C connector) and the 32F469IDISCOVERY (its micro-AB
CN13).

The smallest use, a CDC ACM port (an excerpt of the complete program
under "How to use it"; the excerpt assumes that program's `P`,
`SysClock`, `Descriptors` and an active object `Echo` that owns the
port):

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

`Port` is the CDC port over the full-speed core with the platform `P`
([platform.md](platform.md)): interface 0 (the class takes two, 0 and 1),
the notification endpoint 1 and the bulk pair on endpoint 2, receive and
transmit rings of 256 bytes. `Descriptors` is what the device tells the
host about itself (the complete program has it). The device brings the
core up in its own dispatch when it is asked to attach, raises the
pull-up (the resistor that tells the host a device is there), and the
host enumerates it at its own pace; the reply says `attached`, or
`refused` when the core did not answer.

What decides correctness even there:

- **The device is an active object, listed first, and no dispatch runs
  anywhere near 50 ms.** The host's requests are answered in the device's
  dispatch, and the core answers the host "not now" (NAK) meanwhile; USB
  2.0 gives a device 50 ms for most requests (9.2.6.3, 9.2.6.4). A device
  left out of the kernel's list never enumerates, and nothing checks the
  list ([design/usb.md](../design/usb.md), "The device as an active
  object"). The attach itself spins at least 25 ms in the device's
  dispatch - the wait RM0383 22.16.2 asks after device mode is forced;
  the whole bring-up measured 34.4 ms on the STM32F411CE at 96 MHz ("The
  cost") - before the pull-up rises, so no request of the session waits
  on it, but every other object of the kernel waits with it, at every
  attach.
- **The clock gives the core exactly 48 MHz.** The core needs 48 MHz on
  its own domain, the main PLL's Q output on this family, and
  `init<P>()` refuses at compile time a clock type that does not give it
  (`Clock::usb_hz`: from a 25 MHz root 96 MHz does and 100 gives 40; from
  an 8 MHz root 96 and 168 do and 180 gives 45,
  `neg/usb_clock_with_no_48_mhz_domain.cpp`), an AHB under 14.2 MHz
  (RM0383 22.3.3's caution), a core the part has not got
  (`neg/usb_high_speed_core_absent.cpp`,
  `neg/usb_no_controller_on_this_part.cpp`), and a `DynamicClock`: every
  clock round stops the main PLL (the switch parks the core on the HSI,
  [clock.md](clock.md)), and the turnaround time is chosen for one AHB
  rate (`neg/usb_on_a_dynamic_clock.cpp`).
- **The configuration is checked at compile time.** The controller's
  `fits()` - which the device asserts where it is named - refuses a
  configuration naming an endpoint number past the core's (endpoints 1 to
  3 on the full-speed core, 1 to 5 on the high-speed one), a packet past
  64 bytes, an isochronous or control endpoint, a direction declared
  twice, and IN endpoints whose transmit FIFOs overrun the core's RAM
  (`otg_fit()`, `neg/usb_config_*.cpp`).
- **The vector must be bound.** `init<P>()` enables the core's interrupt
  at the NVIC; unbound, the start-up file's weak `OTG_FS_IRQHandler` is
  its `Default_Handler`, which spins for ever.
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

The rest of this page, in order: the documents of record; what the
silicon does; the silicon's offer and what the driver takes; the types
and verbs; endpoint zero at a setup packet; releasing an endpoint; the
drop instant and the boot cause; the cost; how to use it; the bench
findings; what is not covered.

## Documents of record

**RM0383** ch. 22 (the STM32F411's OTG_FS: 22.3 the core and its PHY,
22.5 the peripheral's states and endpoints, 22.8 the low-power modes,
22.10..22.14 the FIFOs and their RAM, 22.15 the interrupt hierarchy, 22.16
the registers, 22.17 the programming model), 6.1.2 and 6.3.18 (the power
reset and RCC_CSR, read by the boot cause), 5.4.2 (PWR_CSR.SBF) and 24.1
(the unique device ID); **RM0390** ch. 31, **RM0090** ch. 34 and 35 and
**RM0386** ch. 35 for the siblings and for the high-speed core's own
full-speed PHY; **ES0287** 2.12, **ES0298** 2.16 and **ES0206** 2.14 and
2.15 (the six OTG errata, two of them live in device mode); the
datasheets' alternate-function tables for the pads (DS10314 table 9,
DS10693 table 11, the F429's table 12); [../design/usb.md](../design/usb.md)
for the device and the contracts. The driver:
[`brio/stm32f4/usb.hpp`](../../brio/stm32f4/usb.hpp) over `clock.hpp`,
`pin.hpp`, `reset.hpp` and the reserve; the device
`util/usb/usb_device.hpp` and the port `util/usb/cdc_port.hpp` above it.
The reference suite: `test_stm32f4_usb`, the host as the other end.

## What the silicon does

A Synopsys DWC2 core with ST's glue, up to two of them: OTG_FS, whose
full-speed PHY is on chip and bonded to PA11 and PA12 at AF10, and
OTG_HS, which drives a ULPI transceiver at high speed and also has a
full-speed PHY of its own on PB14 and PB15 at AF12. Seen from device mode
at full speed the two are one programmer's model at two base addresses,
which is why the driver is one template over the core; the F410 has
neither, the F401/F411/F412/F413 have the full-speed core alone, the rest
have both.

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

The RAM is 1.25 Kbyte - 320 words - on the full-speed core and 4 Kbyte on
the high-speed one. Endpoint zero's transfer-size register is the narrow
one: one packet-count bit and a seven-bit byte count, so a control
transfer is one packet at a time whatever the others do. Endpoint zero
takes a SETUP whatever its NAK, STALL and enable bits say, sets its own IN
and OUT NAK as it takes one, clears its STALL at the SETUP token, and
counts the setup packets down in DOEPTSIZ0.STUPCNT, which the core never
restores (22.17.6; DIEPCTL0 and DOEPCTL0 in 22.16.4).

The core needs 48 MHz on its own domain and an AHB above 14.2 MHz, whose
rate chooses the turnaround GUSBCFG.TRDT adds (RM0383 table 132). Device
mode is forced in GUSBCFG, which frees the ID pad; the VBUS pad is freed
by GCCFG, whose bits were respun twice inside the family - NOVBUSSENS on
the older parts, VBDEN with a session-valid override in GOTGCTL on the
newer ones. As a peripheral the PHY connects the DP pull-up as soon as
VBUS reads valid, the transceiver powered (GCCFG.PWRDWN) and the soft
disconnect (DCTL.SDIS) clear (22.3.3, 22.5.2).

Two errata are live in device mode: a transmit-FIFO write sequence
interrupted by an access to an endpoint register corrupts the next data
written (ES0287 2.12.1), and DCFG's address field does not read back
correctly just after it is written (2.12.6). The other four are host
mode's. Every access to the core is the vector's, over which nothing
nests, or made with its line disabled, so no FIFO write is interrupted by
one; `address()` answers from the value the driver wrote. Separately,
ES0206 2.2.14 asks for PA12 to be left unconnected on the impacted
F42x/F43x parts and names the high-speed core in full-speed mode as the
way out - the reason `UsbHs` exists here.

## The silicon's offer, and what this driver takes

| offer | taken? | why |
|---|---|---|
| an OUT transfer of several packets (the transfer-size register's packet count) | taken | `submit_out` counts credits, one per call as the contract says; on an idle endpoint it programs nothing and pends the vector, whose next entry programs one transfer of every credit the arming handed over (a port arms its credits one call at a time), and a credit given while a transfer runs waits for that transfer's completion, which programs the next from every credit then held; the core takes the packets back to back into the shared FIFO with no NAK in between. The cost: one more entry of the vector for each arming of an idle endpoint - a configuration, a read that freed room after the ring filled - so that the first packets after it cross back to back like every other. `out_slots` and `out_slots_shared` are eight (an IN of the same number has registers of its own); the receive FIFO holds eight packets beside the ten words 22.13.1 reserves for setup packets, one for the global OUT NAK pattern and one per OUT endpoint for its completion entry |
| the shared receive FIFO's level (RXFLVL) | taken | one report of `take_events()` carries one data packet (the contract's `out_data()` is one packet an endpoint), and a FIFO that still holds an entry ends the report with `more`: the device takes the next one in the same entry of the vector, up to eight reports a pass |
| an IN transfer of several packets | declined | the device hands one IN packet at a time (`in_slots`); with one packet in hand a longer transfer has nothing to hold |
| one transmit FIFO per IN endpoint | taken, one packet deep | each IN endpoint's slice is one packet (16 words, the register's minimum); one packet in flight means the room is there when the next is handed over. A packet that finds none would be held and pushed by the FIFO-empty interrupt, counted in `fifo_waits()`: no correct program reaches that path (below the table) |
| the internal DMA | declined | the high-speed core's alone, and this driver drives its embedded full-speed PHY only; the full-speed core has none. The CPU copies, 16 word accesses per 64-byte packet each way |
| the start-of-frame interrupt | declined | a thousand interrupts a second for a frame number DSTS holds anyway |
| VBUS sensing, SRP and HNP | declined | brio has no host side, and no bench board wires VBUS to the pad: device mode is forced and the session taken as valid |

**The FIFO-empty path is a guard no correct program reaches.** `claim()`
sizes each IN endpoint's slice to at least a whole packet of its maximum
size (`otg_tx_words_for()`, never under the register's 16 words), and the
device stack hands an endpoint its next packet only at the last one's
completion, which the core reports once that packet has left the FIFO for
the host. So a packet the stack hands over always finds its slice empty. The
controller's verbs are public (the stack and the bench suite call them), and
nothing refuses a second `submit_in()` on an endpoint whose packet is still
in its FIFO: a program that calls them itself, outside the stack, is outside
this argument and owns that rule. The path stays as the guard it is, and a
`fifo_waits()` that moves under the stack is a finding.

## Types and verbs

- `OtgCore` (`fs`, `hs`) and the reserve's `otg_facts(core)`: presence,
  base, the bus its gate sits on, the FIFO words, the endpoint numbers,
  the pads and their AF, and whether GUSBCFG's PHY select is writable.
  Beside it `otg_present`, `otg_irq`, `otg_wakeup_irq`,
  `otg_wakeup_exti_line`, `otg_vbus_style` / `otg_gccfg_device`,
  `otg_has_session_override` / `otg_session_override_bits` /
  `otg_session_valid_bit`, and `otg_turnaround_for` (table 132).
- `otg_fit(configuration, endpoints, fifo_words)` and its verdict
  `OtgFit`; `otg_rx_words`, `otg_tx_words_for`, `otg_ep0_tx_words`,
  `otg_out_slots`: the budget as constants.
- `UsbOtg<core>`, with `UsbFs` and `UsbHs` where the part has them, the
  `UsbEndpointController` of [design/usb.md](../design/usb.md). The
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

The device answers a setup packet in its dispatch, so between a setup
packet and its answer endpoint zero must not keep offering what an
abandoned request left ([design/usb.md](../design/usb.md), "Endpoint zero
between a setup packet and its answer"). On this core the NAK comes by
itself: the core sets both of endpoint zero's NAK bits as it takes a
SETUP, so a packet standing in FIFO 0 cannot be taken by the new
request's IN token, and the device's last look of a pass,
`withdraw_if_overtaken()`, has nothing to do. (The chapter has the core
set that NAK and count STUPCNT down as it receives the setup packet,
22.17.6's "Internal data flow", steps 1 and 2, and does not say which
comes first, or whether the NAK lands at the SETUP token as the STALL's
clear does; not measured - the offer's window below says what follows if
it does.) What the NAK leaves is the
packet itself, enabled in FIFO 0: the next CNAK - the new answer's -
would send it first ("Bench findings": the device descriptor returned for
a string descriptor). So `withdraw_control()`, which the vector calls at
the setup packet's report and at a bus reset, disables IN endpoint zero
when it stands enabled - by the chapter's "Transfer Stop Programming for
IN endpoints" (EPDIS with SNAK, EPDISD waited for, bounded), the sequence
22.17.6 gives for "an interrupt from the host, typically a reset", which
needs no IN token, where the other form's first wait (INEPNE) would run
out at a reset with no token to come - flushes FIFO 0, drops a packet held for FIFO room, puts OUT
endpoint zero under NAK, and counts the withdrawal in `stale_answers()`.
The bytes of a reception already made stay in the driver's buffer, where
the device takes them as the new request's data.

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
  a few instructions between each. Letter `o` measures it on the
  STM32F411CE at 96 MHz: 1531 ns alone and 2260 ns under four copies on
  DMA2 ("Bench findings"); at a slower core clock the window is
  proportionally longer and is that letter's to judge. A setup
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
true): RM0383 22.17.5, "Endpoint initialization on SetAddress command",
writes DCFG with the address and THEN sends the status IN, the other way
round from chapter 9's order; with the address written after the status
stage the host is answered by nobody at the new address ("Bench
findings"). The device writes it in the vector as it carries out
SET_ADDRESS's answer, before it offers the status packet, and puts the old
address back when that status hand-over answers `overtaken`: the setup
packet that overtook it came at the address the host still uses. What
remains is the store's own window: a setup packet the host sends at the
old address after DCFG took the new one is not the device's, so a host
that abandons SET_ADDRESS between that store and the status packet it then
never takes finds the device deaf until its next bus reset. The span is
the offer's few register accesses, and a host abandons a request only past
its own time-out.

## Releasing an endpoint

`deconfigure_endpoints()` - the vector's at a bus reset and at every
SET_CONFIGURATION, and `connect(false)`'s inside its `LineGuard` before
the pull-up goes down - disables an enabled IN endpoint by 22.17.6's
transfer-stop form (EPDIS, then the EPDISD flag) and every enabled OUT
endpoint under the global OUT NAK: SGONAK, then the receive FIFO popped
by the driver itself until the NAK pattern comes out and GONAKEFF rises (a
SETUP kept for the vector, endpoint zero's data held for the vector's next
report, the released endpoints' data dropped and counted in
`released_packets()`), then EPDIS with SNAK and the EPDISD flag, then
CGONAK. Each wait is bounded by `flag_spins` polls and drains the receive
FIFO meanwhile; one that runs out is counted in `disable_runouts()` and
recorded in order in `release_runouts()`. An IN endpoint is disabled by
the transfer-stop form because the chapter's other form waits for a NAK
the core makes effective only on an IN token, which a host not reading
sends none of. A disconnect releases the endpoints on the live bus and
only then sets SDIS, because the global OUT NAK takes effect when the core
writes its pattern at the end of the packet under way, and with the
pull-up down mid-packet it never did; without the global OUT NAK the OUT
endpoint never disables at all (both "Bench findings"). At a bus reset
the receive FIFO is flushed first, the transfer-stop sequence's first
step, and what it held goes uncounted; on a live bus - a configuration
replaced, a detach - the released endpoints' packets are popped and
counted in `released_packets()`. The release ungates the core's clocks first when `gate_clocks(true)`
left them stopped (only the register interface runs then, 22.8, and every
wait would run out) - read from the chapter, not measured.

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
over NAK, answers the tokens; the release clears STALL, puts the toggle at
DATA0 and lifts the NAK. An OUT endpoint needs STALL alone: what came lies
in the receive FIFO, and the credits are the driver's. A packet submitted
while the halt stands is programmed as ever and answered `held`.

## The drop instant and the boot cause

The device raises the pull-up no sooner than 100 ms after the controller
last dropped it ([design/usb.md](../design/usb.md), "The device owns its
lifecycle"), and the controller keeps that instant. A system reset of any
source resets every peripheral (RM0383 6.1.2), GCCFG among them, so the
transceiver powers down and the line drops at the reset itself; after a
warm boot the device's `init()` calls `line_down()`, which resets the core
from the RCC and stamps that instant - later than the true drop, so the
first attach waits at least the minimum. `connect(false)` and `release()`
stamp where they set SDIS, and `init()` stamps when it resets a core whose
line nothing vouched for (at boot, or after `connect(true)`). `init()`
sets SDIS before it powers the transceiver, so the bring-up never raises
the pull-up itself.

The first raise after a cold boot needs no minimum: USB 2.0 7.1.7.3 gives
a bus-powered device under 100 ms from the supply to its attach.
`cold_line()` answers it: a cold boot by `Reset::boot_cause()` AND the
core's bus clock found gated - an image a debugger loads and starts
without a reset finds the previous program's core running, and reads warm
whatever the record says. `Reset::boot_cause()` ([reset.md](reset.md)) is
read at the image's start, before any program code can clear a flag: a
power reset puts RCC_CSR back to PORRSTF, PINRSTF and BORRSTF and nothing
of before (6.3.18), so a warm flag beside them names a reset after the
supply event; a Standby's exit reads the same and leaves PWR_CSR.SBF
standing (5.4.2), warm; and a two-word mark in `.noinit` tells a power-on
from a pin reset after one, which adds no flag of its own. What a
misreading costs is the minimum detach, never a disconnect: the reset
itself takes the pull-up off the wire for far longer than the 2.5 us of
SE0 after which a hub calls a disconnect.

## The cost

What a packet costs, as the code stands: an IN packet is
copied once, out of the port's ring into the FIFO by `push()`, four
instructions a 32-bit word (a load, a store, a compare and one taken
branch), with no guard - the port's program side never masks interrupts
and the driver's hand-over needs none, every access to the core being the
vector's or made with its line disabled; an OUT packet is copied twice,
out of the FIFO into the driver's word-aligned buffer by `pop()` and from
there into the port's ring by `copy_out_data()` (memcpy), and the device
takes up to eight packets in one entry of the vector while the receive
FIFO says `more`. An attach costs every other active object the core's
bring-up, run inside the device's dispatch: the 25 ms RM0383 22.16.2
asks after device mode is forced, spun as `Clock::hz / 40 / 8 + 1` turns
of eight NOPs (at least `Clock::hz / 40` cycles, a NOP being a cycle on
the Cortex-M4, and more by the loop's own decrement and branch), then the
core's flushes and the FIFO map, each wait bounded by `flag_spins` polls.

Measured by letter v on the STM32F411CE at 96 MHz, ten runs, every run
green on the device and at the host's end, each stream judged whole by
its reader:

- device to host: 960 KB/s in every run, 699 cycles an entry of the
  vector and one entry a packet (45 010 entries for 45 008 or 45 009
  packets), FIFO waits 0, and of some 45 000 IN completions one a run
  found an IN token met by an empty FIFO (ITTXFE): the host does not ask
  between a completion and the next packet's push, so the rate - fifteen
  packets of 64 bytes a millisecond, the same as on the RP pair's
  controllers - is the host's pace, not this endpoint's one packet in
  flight;
- host to device: 958 or 959 KB/s, 786 cycles an entry and 884 a packet
  (33 702 to 33 735 entries for 29 958 to 29 987 packets: the completion
  words and XFRCs that land after the pass that took their packets);
- thirty-two writes from idle a run, no guard taken: the write alone 270
  cycles (319 at the most of the first run), the pass its pend raised 567
  to 599, every window holding its pass;
- the attach's bring-up, the minimum detach over: 34 429 or 34 430 us
  from the post to the reply, all of it inside the device's dispatch. The
  spin is 300 001 turns of eleven cycles here (eight NOPs, the decrement
  and a taken branch of two), 3 300 011 cycles, 34 375 us at 96 MHz: some
  55 us is the rest of the bring-up. Every other active object waits that
  long at each attach;
- the device's worst answer 0 or 1 tick of 1 ms.

## How to use it

A complete program: a CDC port that greets the host once it opens the
port, then echoes every byte, the serial-number string the chip's unique
ID so two boards on one host are told apart. It is the black pill's (96
MHz from its 25 MHz crystal); on the 32F469IDISCOVERY the clock is
`Clock<ClockSource::pll_hse, 168'000'000, 8'000'000>`.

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

## Bench findings

These are the core's findings, made on the STM32F411CE black pill against
a Linux host (cdc-acm bound to the port, pyserial as the host end); they
are facts of the silicon, which the driver's code answers. The reference
suite under the active-object device, `test_stm32f4_usb`, is built for
both boards; on the STM32F411CE every letter has run: the all-key and
the host letters y, j, w, x, t, r, k and v three times each through the
host's end, letter v ten times ("The cost"), letters h and o ten times
each. On the 32F469IDISCOVERY none has ("Not covered yet").

- THE ADDRESS MUST BE IN DCFG BEFORE THE STATUS STAGE. With the address
  written after the status stage of SET_ADDRESS - chapter 9's order - the
  host takes the status, asks its next question at the new address and is
  answered by nobody: seven bus resets and "device descriptor read/8,
  error -32" from the kernel, every attempt. With DCFG written before the
  status packet, RM0383 22.17.5's order, the same host enumerates the
  device.
- STUPCNT IS NOT RESTORED BY THE CORE. It counts down one per SETUP
  packet, and a control transfer whose whole answer is a status IN
  (SET_ADDRESS, SET_CONFIGURATION) never touches DOEPTSIZ0 - so after
  three of those the endpoint would stop taking SETUP packets. The vector
  tops it up at every setup packet, which is also what the hand-over reads
  it against.
- THE SUSPEND CONDITION IS AN IDLE BUS THE DEVICE IS ATTACHED TO: with the
  soft disconnect set, 200 ms of a silent bus raise no early suspend and
  no SUSPSTS. Attached and not yet noticed by the host, SUSPSTS comes up
  6007 us after the pull-up rises - the chapter's three milliseconds to
  the early suspend and three more to the suspend - and goes down 130 to
  180 ms later when the host resets the bus.
- A BUS RESET ENDS A SUSPEND WITH NO RESUME INTERRUPT: in the attach
  window the device suspended 6005 us after the raise, and the host's bus
  reset ended it with no WKUINT (the resume signalling's flag, 22.16.2) -
  resumes 0, resets 2. The device ends a suspend at a bus reset itself, so
  it reads not suspended from that reset on.
- THE CLOCK GATING of 22.8: with the bus suspended, STPPCLK and GATEHCLK
  set, PCGCCTL.PHYSUSP comes up within 1 us; ungated, the host enumerates
  the device as usual. Gated while merely detached, PHYSUSP never comes
  up - the PHY suspends for a suspended bus, not for an absent one.
- A RELEASE UNGATES: the clocks gated in the attach window
  (suspended, PCGCCTL 0x13) and left so, the detach reads PCGCCTL 0 -
  both gate bits clear - and the next attach enumerates; ten runs of
  ten. In that window no endpoint but zero is enabled, so the release's
  disabling waits are not reached under the gate.
- ENDPOINT ZERO'S HAND-OVER FITS THE HOST'S GAP at 96 MHz (letter `o`,
  ten runs of ten, 64 masked runs of each path in each): the empty
  packet's offer through the hand-over takes 123 to 140 cycles and the
  corrective SNAK store 7, 192 to 210 and 7 under four copies on DMA2 -
  a window of 1531 ns alone and 2260 ns under the copies, against the
  2410 ns before the host's next token.
- THE START-OF-FRAME counter: 100 frames in 100001 us.
- WITHOUT THE GLOBAL OUT NAK THE OUT ENDPOINT NEVER DISABLES (EPDIS and
  SNAK written alone): the 200 000 polls of the disable ran out with EPENA
  standing, and after the host configured the port again the endpoint's
  transfer stayed unprogrammed - `rearm_out()` refuses while EPENA stands
  - so the port took no byte; a bus reset's release held the vector
  18.8 ms the same way.
- THE GLOBAL OUT NAK NEVER TOOK EFFECT WITH THE PULL-UP DOWN (a release
  after the soft disconnect under a running echo, five runs of ten): two
  or three waits at their bound, the last always the bulk OUT's EPDISD with
  DOEPCTL reading EPENA, EPDIS and NAKSTS set, DOEPINT 0, the receive FIFO
  empty and GONAKEFF clear - the NAK pattern never written. Hence the
  release before the soft disconnect.
- A CONTROL ANSWER LEFT IN FIFO 0 ANSWERS THE NEXT REQUEST (the core's
  line masked 10 ms in every 20, nothing withdrawing it): a GET_DESCRIPTOR
  with a 2 ms time-out timed out, and the host's next request, for string
  descriptor 2, came back as the device descriptor's eighteen bytes.
- THE HOST MISSES A SHORT DETACH right after it has configured the device:
  on a front-panel port of an AMD 500-series controller, a pull-up down
  for 200 ms some 40 ms after the configuration brought no bus reset in
  eight of nine runs; a second later each of ten was seen.
- THE PORT ON THE HOST'S SIDE: on that same front-panel port the rates
  each way were a quarter of those through a USB hub, no byte lost; the
  cause - the schedule of that port's controller for a full-speed device,
  or something only that port shows - is not established.
- A HOST-SIDE TRAP, not the device's: on a Linux desktop ModemManager
  probes a new CDC ACM port that declares the AT-commands protocol, so the
  first line a terminal sends may land behind a probe's leftovers - send
  an empty line first.

## Not covered yet

Driver gaps, each with its reason:

- Host mode and the OTG role switch (22.4, 22.6, 22.17.8): brio has no
  host side, by decision ([../design/usb.md](../design/usb.md)).
- Isochronous endpoints: refused by `fits()` and `configure_endpoint`. The
  even/odd frame this core wants programmed per transfer has no place in
  a contract drawn at the packet, and no class here streams.
- The internal DMA (GAHBCFG.DMAEN, the high-speed core's): the full-speed
  core has none, and no measure here points at the CPU's copies.
- VBUS sensing from the pad, the SOF pulse on OTG_FS_SOF, and the session
  request protocol: no bench board wires VBUS or ID (PA9 is both boards'
  console), so the pad is given away; born with a board that wires it,
  when the report would carry the cable's supply.
- Babble on an OUT endpoint: RM0383's DOEPINTx table names BERR at bit 12
  and the CMSIS device headers declare no such bit, so there is no header
  symbol to name it by and this stratum does not invent register facts.
- A low-power suspend with the PHY clock stopped, and remote wake-up acted
  on by the device: `gate_clocks()` and `remote_wakeup()` are bench verbs;
  the device's sleep ceiling stays `light` while it is attached.
- A second USB clock source (the F412/F413's and F446's CK48MSEL, which
  can take the 48 MHz from PLLSAI or PLLI2S instead of the main PLL's Q):
  the parts on the bench have no such selector, and the two whose manuals
  are on the desk do not need one.

Implemented but not bench-verified, each with what would measure it:

- The whole controller under the active-object device: built for every
  preset and every app, its contract the one the device's host tests play
  through their simulated shapes (`test/test_usb_device`); the reference
  suite's letters - the enumeration and the attach's wait, the claims,
  the state registers, the re-attach judged on the pull-up's bit with the
  release timed under 1 ms, suspend in the attach window, the gating, the
  stall bits, print onto a closed and an unread port, the configuration
  against its status stage, the hand-over's window and the host letters
  y, j, w, x, t, r, k and v - not yet run on the 32F469IDISCOVERY; each
  letter on that board would measure it.
- The boot cause's cold reading and the first raise at once after a power
  cycle: the host's log of the time from the cable to the first bus reset
  would show it.
- `UsbHs`, the high-speed core through its own full-speed PHY: it compiles
  for every part whose header declares the second base address, written
  from the same chapters, but no board here cables PB14 and PB15 to a
  host. The STM32F429I-DISC1's own OTG HS receptacle would measure it.
- The release's disabling waits under the gate: letter `h` measures the
  ungating in the attach window, where no endpoint but zero is enabled; a
  configured device the host has suspended (letter `r`'s script), with the
  clocks gated there, would measure the waits.
- The turnaround values below 0x6 (table 132's slower AHB bands): every
  rate that gives the core its 48 MHz here is above 32 MHz, so only the
  fastest band is ever chosen.
