# USB device, version 4 of ST's full-speed block

This page is for a programmer who wants an STM32 to be a USB device on
its own connector: most often a virtual serial port (CDC ACM) that a
host sees as a COM port and a brio program prints to as it prints to a
UART. The block is the full-speed USB controller with 32-bit packet
memory, `USB_DRD` in ST's device headers, version 4 of the design. The
STM32H5 and the STM32G0B1/G0C1 carry it, and one driver,
`brio/st/usb_v4.hpp`, serves both ([README.md](README.md) says what a
version is and how its description is proven). Section numbers 61.n on
this page are RM0481's, the STM32H5's manual; section 37.n of RM0444, the
STM32G0's, is the same section, bar one event of host mode's, a device's
disconnection, that the STM32H5 alone has (CNTR.DDISCM, ISTR.DDISC).

What a chip decides around the block - the source of its 48 MHz, the
supply of its transceivers, its pads, its interrupt line, its errata - is
on the family's page: [the STM32H5's](../stm32h5/usb.md) and
[the STM32G0's](../stm32g0/usb.md).

A program includes its family's `usb.hpp` and writes the names that
header gives: `Usb`, the controller on the chip's default clock, and
`UsbOn<UsbKernel::...>`, the same on another one. They are aliases of this
driver's `UsbV4` over the family's table of facts, and a program names
neither the class nor the table.

The controller is the lowest of three layers ([design/usb.md](../design/usb.md)
is the model). It moves packets between the block's packet memory and the
device and reports the bus's events. The device, `UsbControlPlane`
(`util/usb/usb_device.hpp`), is an active object of the program's kernel -
a component with its own event queue whose handler the kernel runs one
event at a time; it answers the host's requests and owns the attach and
the detach. A class above it gives the endpoints a meaning: the CDC port,
`UsbCdcPort` (`util/usb/cdc_port.hpp`), turns two of them into a byte
transport that never waits on the host.

The smallest use, a CDC ACM port:

```cpp
using Port = brio::UsbCdcPort<brio::Usb, P, 0, 1, 2, 256, 256, 3>;   // bulk OUT 2, bulk IN 3
using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;
extern "C" void USB_DRD_FS_IRQHandler() { Device::isr_without_edges(); }   // the STM32H5's vector

// in Echo's initial transition: ask for the bus, the answer comes as an event
(void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Echo, brio::UsbAttachReply>()});
// later, in any of Echo's handlers:
(void)brio::print(Port{}, "hello", brio::crlf);   // never waits: nothing written while the port is closed

// in main(), after the clock and the ticker:
brio::Tenuto<P, Device, Echo>::run();               // the device first
```

An excerpt of the program under "How to use it", which gives it `P`,
`SysClock`, `Descriptors` and the active object `Echo`. `Port` is the CDC
port over the controller with the platform `P`: interface 0, the
notification endpoint 1, the bulk OUT endpoint 2, receive and transmit
rings of 256 bytes, and - the last parameter - the bulk IN endpoint 3.
The device brings the block, its supply and its clock up in its own
dispatch when it is asked to attach, raises the pull-up (the resistor that
tells the host a device is there), and the host enumerates it at its own
pace; the reply says `attached`, or `refused` when the block could not
come up.

What decides correctness even there:

- **The device is an active object, listed first, and no dispatch runs
  anywhere near 50 ms.** The host's requests are answered in the device's
  dispatch, and the block answers the host "not now" (NAK) meanwhile; USB
  2.0 gives a device 50 ms for most requests (9.2.6.3, 9.2.6.4). A device
  left out of the kernel's list never enumerates, and nothing checks the
  list ([design/usb.md](../design/usb.md), "The device as an active
  object").
- **The 48 MHz has a source fit for USB.** Full speed allows the data rate
  0.25 % (USB 2.0 7.1.11). Each family's page says which sources it
  offers, and what a program that names another one is refused with.
- **The bulk OUT and IN on two numbers.** The block double-buffers a bulk
  OUT only when its endpoint number has no IN twin (an IN endpoint of the
  same number; a double-buffered register is one-way, and two registers
  must not carry one number, 61.5.3 and 61.6.7). With the CDC port's
  default, one number for both, the port works single-buffered.
- **The configuration is checked at compile time.** The controller's
  `fits()` - which the device asserts where it is named - refuses a
  configuration with more endpoint numbers than the block's seven
  registers past endpoint zero, a packet past 64 bytes, an isochronous
  endpoint, or the two directions of one number with two types.
  `init<P>()` refuses a bus clock under 12 MHz, the least 61.5.2 allows,
  and a `DynamicClock`: the packet memory's settling, the transceiver's
  start-up and the drain of a transaction are counted in core cycles of
  one rate.
- **The vector must be bound.** `init<P>()` enables the block's interrupt
  line; unbound, the start-up file's weak handler spins for ever, and the
  program stops at the first USB interrupt.
- **The port carries nothing while it is closed, and print never waits.**
  The port is closed until the host configures it, while the host has
  the bus suspended, and while the device is detached; a write then takes
  nothing and answers `closed`. On an open port with a full ring a write
  takes what fits and answers `full`. The block has no VBUS input (table
  685), so a cable pulled from a board with its own supply ends no session
  the device can see: the bus goes idle, the block reports a suspend 3 ms
  later, and the port closes.
- **A restart is a disconnect the host sees.** The device raises the
  pull-up no sooner than 100 ms (`min_detach_ms`) and one tick after it
  last dropped, whether the drop was its own detach or the reset before
  this boot - but for a boot the chip proves cold, when it raises at once
  ("The drop instant and the boot cause"). A re-initialization is
  `UsbDetach` then `UsbAttach`, and the device makes the wait.

## Documents of record

| Document | What it gives here |
|---|---|
| RM0481 Rev 5, chapter 61 (STM32H5) | the block; the section numbers of this page. 61.4 the functional description and table 685, the pins; 61.5.2 the bring-up, the bus reset, the packet buffers, the transfers; 61.5.3 the double-buffered endpoints with tables 686 and 687; 61.5.7 suspend and resume; 61.6 the registers; 61.7 the buffer descriptors |
| RM0444 Rev 6, chapter 37 (STM32G0) | the same chapter |
| ES0565 2.20.1 (STM32H562), ES0621 2.19.1 (STM32H523) | the packet memory still moving after a reception's interrupt |
| USB 2.0, chapters 7, 8 and 9 | the bus's times, the packets, the requests |

Driver: `brio/st/usb_v4.hpp`, over the register description
`brio/st/regs/usb_v4.hpp`; the families' names in `stm32h5/usb.hpp` and
`stm32g0/usb.hpp`. The device, the port and the contract between them:
[design/usb.md](../design/usb.md).

Test suite: `test/st/usb_v4_suite.hpp`, one for every chip that carries
the block ("The suite" below).

## What the silicon does

**Endpoint registers, not endpoints.** Eight registers CHEP0R..CHEP7R,
each answering the endpoint number its EA field names, with a type, a
status and a data toggle per direction. The status fields (STATRX,
STATTX) and the toggles (DTOGRX, DTOGTX) invert on a written one and stay
on a zero; the completion flags (VTRX, VTTX) clear on a zero and stay on
a one; and above them a host-mode half with flags that also clear on a
zero. So no field can be written plainly: every store computes the
change it wants over the invariant value (61.6.7's "load instruction
where all the bits which can be modified only by the hardware are
written with their invariant value"). Register 0 is endpoint zero, the
control endpoint.

**A packet memory of 2048 bytes in 32-bit words.** The buffer descriptor
table sits at offset 0 - two words per register, an address and a count
per direction - and the buffers anywhere above it; the CPU reaches it
only with word accesses. A receive descriptor gives the buffer's size as
blocks (BLSIZE, NUM_BLOCK) and the hardware writes the received count
beside them, leaving the size alone.

**The flow is a handshake per packet.** A completed reception sets
VTRX, toggles DTOGRX and turns STATRX to NAK (the device's "not now",
after which the host retries); the host is NAKed until software sets
VALID again. A completed transmission does the same on the transmit
side. A SETUP is accepted on a control endpoint with STATRX at STALL or
at NAK (61.5.2; 61.6.7's description of UTYPE says a control endpoint at
NAK does not answer one, and the silicon sides with 61.5.2: between
control transfers this driver leaves endpoint zero's reception at NAK,
and every SETUP of every enumeration was taken), but not while a
completion on it stands unserved, when the host must send it again. A
SETUP sets both statuses to NAK and the register's DTOGTX to 1 and
DTOGRX to 0, so the data stage's first IN packet goes as DATA1.

**Double-buffered bulk.** With EPKIND set on a bulk register, the
register is one-way and its two descriptor words are two buffers of one
direction. One buffer is the hardware's, the one DTOG names; the other
is the software's, named by the other toggle, which this mode calls
SW_BUF (DTOGTX on a receiving register). The hardware takes a packet only
while the two differ; when they are equal - a buffer conflict - it
answers the host's token with NAK. A completion toggles DTOG and so
always makes them equal: the hardware has filled its buffer and has no
other to fill. Toggling SW_BUF (a written one) is the software saying "I
am done with my buffer, take it, and give me the one you filled"; until
it does, the endpoint NAKs. The first transaction after EPKIND is set
follows the single-buffered flow.

**The clock, the bus, the pull-up.** The block runs on a 48 MHz clock of
its own and on a bus clock of at least 12 MHz (61.5.2's note). The
transceivers have a supply of their own, 3.0 to 3.6 V. The pull-up on D+
is the block's (BCDR.DPPU_DPD), so a soft disconnect needs no external
part. The block has no VBUS input (table 685).

**The packet memory settles after the interrupt.** During an OUT transfer
the interrupt of a completion (ISTR.CTR) "is triggered a little before the
last USB SRAM accesses have completed" (ES0565 2.20.1, ES0621 2.19.1); the
workaround is 800 ns at full speed before the packet memory is read. The
driver waits them once a received packet, counted from the service's entry
where the core has a cycle counter, so the store that clears the flag
falls inside the wait. ES0548, the STM32G0B1's errata sheet, does not list
it; the wait is kept there ([the STM32G0's page](../stm32g0/usb.md)).

**Where the manual and the silicon disagree**, the driver and the model of
the block follow the silicon, in two places:

- *Which buffer a double-buffered reception fills.* The driver reads the
  descriptor's FIRST word when DTOGRX reads 1 after a reception, that is,
  the block fills the first buffer while DTOGRX is 0. Table 687's receive
  rows, read by their descriptor names, put that packet in the second word;
  the labels in the rows' parentheses name ADDR_RX and COUNT_RX in both
  columns. What decides is a measurement on the STM32H562 and on the
  STM32H523: an echo through a double-buffered endpoint, in chunks of 1 to
  300 bytes, compared byte for byte. Read from the other word, each packet
  would come back as its predecessor with its predecessor's count. ST's own
  library reads as the driver does (`HAL_PCD_EP_DB_Receive`). No STM32G0
  has been asked.
- *A setup packet on an endpoint at NAK.* 61.6.7's description of UTYPE says
  a control endpoint at NAK does not answer one; 61.5.2 says it does.
  Between control transfers this driver leaves endpoint zero's reception at
  NAK, and every SETUP of every enumeration was taken.

## The silicon's offer, and what this driver takes

| The offer | Taken? | Why |
|---|---|---|
| Double-buffered bulk OUT (61.5.3) | yes, for a bulk OUT with its number to itself | the re-grant (the SW_BUF toggle) is the first store of the completion's service when the port holds a credit beyond the packet received, before the erratum's wait and the copy: the NAK window shrinks to the interrupt entry and two register accesses |
| Two credits on a single-buffered OUT | yes: `out_slots` is 2 on every bulk OUT | the second credit is recorded and the service grants it (STATRX to VALID) once the packet is in the driver's copy - 61.5.2's order, the flag cleared, the count read, the packet processed, then VALID - so a single buffer's NAK window is the service's wait and copy, not the port's work; a credit that finds a packet armed or a completion standing unserved (VTRX) is recorded and never granted, since VALID then would give buffer B over a packet nobody read |
| Double-buffered bulk IN | no | the device hands a controller one IN packet at a time (`in_slots` one, [../design/usb.md](../design/usb.md)); a second buffer has nothing to hold |
| Endpoint numbers free of register indices (EA) | yes | registers handed out in claim order, any number 1..15; both directions of a number share a register, and a double-buffered OUT whose IN twin is claimed later is folded into one shared single-buffered register at that claim |
| The packet memory's free layout | taken as a fixed one | two 64-byte buffers per register, 1088 of 2048 bytes; no claim can exhaust it, so the budget is the eight registers, and nothing is allocated per configuration |
| Endpoint zero's statuses set to NAK by the block at a setup packet, every endpoint disabled at a bus reset (61.5.2) | yes | the controller's withdraw verbs do nothing; its hand-overs on endpoint zero re-read CHEP0R from SRAM against the one race that remains ("Endpoint zero at a setup packet") |
| The pull-up on the block (BCDR.DPPU_DPD), no isolation latch | yes | the drop is stamped where the bit is cleared, and a system reset drops it with the block ("The drop instant and the boot cause") |
| SOF and ESOF interrupts | no | a thousand interrupts a second for what FNR holds; a clock recovery system takes the SOF in hardware |
| ERR and PMAOVR interrupts | yes, counted | `tallies()`; the host retries both - PMAOVR withholds the handshake (61.6.2), so no packet acknowledged is lost |
| SUSP, WKUP | yes | 61.5.7's procedure: SUSPEN set at SUSP, cleared at WKUP; the device's port closes while suspended |
| Remote wake-up (L2RES) | offered as a bench verb, its duties the caller's | `remote_wakeup(on)`, which takes the line guard itself; the 1..15 ms, the attribute in the configuration and knowing the host enabled it are the caller's ("Types and verbs") |
| LPM (L1) | no | the descriptors declare USB 2.00 with no BOS descriptor (the descriptor that would advertise LPM), so a host is not told of it and has no reason to send the token |
| Battery charging detection (BCD) | no | born with a program that draws more than a standard port gives |
| The SOF pulse on a pad (USB_SOF) | no | born with its first user; the pad is one that other functions want |
| STATUS_OUT and STALL-ahead on endpoint zero (61.5.2: an error on a status OUT with data, and the unused direction stalled during a data stage) | no | the contract does not tell the controller which stage a control transfer is in |
| Isochronous endpoints, THR512 (the 512-byte isochronous threshold) | no | no class streams |
| VBUS sensing | none in the block | table 685 lists no VBUS pin; the report never carries the cable's supply |
| DMA | none in the block | the CPU copies, 16 word accesses a packet |

## Types and verbs

`UsbV4<Chip, kernel>` is a monostate, a type of static members standing for
the one block. A program names it as `Usb` or `UsbOn<...>` and calls almost
nothing of it: the device does.

- **What the device's dispatch calls**: `init<P>(clock)` (the block up, the
  pull-up down, the interrupt line taken last; false when the supply or the
  48 MHz did not come up, and then what it had turned on for it is off
  again), `release<P>()` (the line given back first, the pull-up down, the
  block in power-down with its clock closed), `connect<P>(on)`
  (BCDR.DPPU_DPD, inside the `LineGuard`), and, from the device's `init()`
  after a warm boot, `line_down<P>(clock)`. `LineGuard` is the block's line
  disabled at the interrupt controller for a scope: off from the scope's
  first instruction, and a vector it left pending run before the first
  instruction after it. `pend()` raises the line at the interrupt
  controller. `boot_cause()`, `cold_line()`, `dropped_at()`, `raised_at()`.
- **The interrupt line may be shared.** The driver holds it from `init()` to
  `release()` through `StLine` (`brio/st/chip.hpp`), which counts the
  holders: the line stays on while another block of the same vector needs
  it.
- **The vector's verbs**, called from inside `Device::isr()`:
  `withdraw_control()` and `withdraw_if_overtaken()` (nothing to do on this
  block, false), `stall_control()`, `set_address()`,
  `configure_endpoint(address, type, max)` (a register; refused past the
  seventh, for endpoint zero, a control or isochronous type, a packet of 0
  or past 64, a direction claimed twice, a twin of another type),
  `deconfigure_endpoints()` ("A transfer in flight", below), `stall()` and
  `stalled()` (the halt keeps what was armed, and what is submitted while it
  stands, and only the host's clear ends it; the release arms it all with
  the data toggle at DATA0, USB 2.0 9.4.5, and on a direction not halted
  writes the toggle alone), `submit_in(number, data)` and
  `submit_out(number, max)` answering `offered`, `held` (halted), `refused`
  or, on endpoint zero, `overtaken`, `out_data(number)`, `copy_out_data()`,
  `setup()`, `take_events()`, `quiet()`. The constants: `out_slots` 2,
  `in_slots` 1, `address_before_status` false, `min_detach_ms` 100,
  `attached_ceiling` and `suspended_ceiling` both `light` (Sleep: a Stop
  turns the block's clock off), and `fits()`.
- **Credits.** A credit is one `submit_out()` the driver has not yet
  answered with a completion; the port keeps two. On a double-buffered
  OUT the service's first store grants the hardware the next packet when
  the port holds a credit beyond the one completing; on a single-buffered
  one the service grants it after its copy. A `submit_out()` that finds
  the hardware idle grants at once; one that finds a packet armed or a
  completion unserved records the credit.
- **`out_data(number)`** is the driver's copy of the last packet, in SRAM,
  valid until the next `take_events()` that reports a packet on that
  endpoint, so a `submit_out()` made while the port still holds the packet
  does not disturb it. One report carries at most one packet per
  register: a second completion found in the same call ends it with
  `more`, and the device takes it in the same pass.
- **`remote_wakeup(on)`**, the resume signalling, for 1 to 15 ms while the
  host has the bus suspended: a bench verb, main context, which takes the
  `LineGuard` itself since CNTR is the vector's register. The device
  neither records the host's permission nor acts on it: the program
  declares remote wake-up in its configuration
  (`usb_configuration_head`'s fourth argument, as the suite does) and
  keeps the duty of knowing that the host enabled it.
- **The readbacks**: `frame()`, `locked()` (FNR.LCK), `line_state()` ([RXDP,
  RXDM]), `address()`, `pulled_up()`, `clocked()` (the bus clock open: the
  registers read as the block's only then), `suspended()`,
  `suspend_effective()` (SUSPRDY), `register_of(address)`,
  `double_buffered(address)`, `registers_used()`, `out_armed(number)` (the
  credits), `chep(r)`, `tallies()` (`UsbBlockTallies`: ERR and PMAOVR,
  16-bit counts that wrap and are never cleared), `settle_cycles()` and
  `drain_cycles()`.
- **`usb_fit(configuration)`** and `UsbFit`, the compile-time judgement
  `fits()` applies; `UsbV4Chep`, what a store does to an endpoint register,
  as pure functions; `pma_write()` and `pma_read()`, the two copies, public
  for the suite that times them.

## Endpoint zero at a setup packet

The device answers a setup packet in its dispatch, so endpoint zero must
not keep offering what an abandoned request left. On this block the
silicon sees to it: when it takes a SETUP on a control endpoint it sets
DTOGTX to 1 and DTOGRX to 0 and both STATTX and STATRX to NAK, whatever
they stood at; it takes the SETUP at VALID, NAK or STALL alike, and
refuses it with no handshake only while a VTRX of that register stands
unserved, when the host sends it again (61.5.2, "Control transfers in
Device mode"). A bus reset disables every endpoint register, and the
driver lays endpoint zero out again within the 10 ms the chapter allows
(61.5.2, "USB bus reset"). So the controller's `withdraw_control()` does
nothing, and `withdraw_if_overtaken()`, the device's last look of a pass,
answers false: an offer standing when a setup packet lands falls with its
arrival.

What remains is the toggle field's race. STATTX and STATRX invert on a
written one (61.6.7), so a hand-over is a store computed from a read of
CHEP0R. A setup packet that lands between that read and the store has
already set the status to NAK, and the store, computed for the status
before it, inverts NAK into VALID or STALL: the abandoned request's
packet offered over the new request, or its stall standing over the new
request's data stage. So `submit_in(0)`, `submit_out(0)` and
`stall_control()` read CHEP0R and answer `overtaken` if a setup packet
stands unserved (VTRX and SETUP both set, SETUP being frozen while VTRX
stands); make the store; read CHEP0R again; and, when a setup packet
stands now, bring both statuses back to NAK with a store computed from
that second read. The packet's copy into buffer A and its count come
before the first read and are outside it: a setup packet lands in buffer
B.

No second setup packet can land after the second read - the block
refuses one while the first one's VTRX stands - but the stale status
stands from the first store to the corrective one, and the host's next
token on endpoint zero would meet it. The host sends that token no sooner
than an inter-packet gap - measured from the handshake's end-of-packet,
its SE0-to-J edge (USB 2.0 7.1.18.1) - and a token's SYNC, PID, address
and endpoint after the setup packet's handshake - the earliest the block
can know the token is endpoint zero's: 29 bit times, 2410 ns at the
fastest data rate full speed allows (7.1.11, 8.4.1; `usb_host_gap_ns`,
the most conservative reading: to the token's CRC it is 34, to its last
SE0 36). So the second read closes the race exactly when the WINDOW, from the first
read to the corrective store, is shorter than 2410 ns.

The window is two reads and two stores of the block and the few
instructions between them, which run from SRAM (the table's `from_ram()`,
one function that calls nothing in flash): a fetch from a flash bank under
erase would stall for the erase. How long that is depends on the core's
clock and on what else runs on the chip's buses, so the figures are on the
families' pages: at the STM32H5's 250 MHz it is a fifth of the limit, and
below 45 MHz, or under a heavy DMA load, it is longer than the limit.
Nothing refuses such a program: refusing it would forbid every program that
runs a DMA and a low-power program the block's own floor allows. What
it leaves is the residual window of [design/usb.md](../design/usb.md)
("Endpoint zero between a setup packet and its answer"): a host that
abandons a control transfer and sends the next setup packet and its token
within the window can meet the stale status - a root port's host; behind a
hub the transaction translator spaces them by 125 us microframes. On a PC
the suite's program plays the race itself, a setup packet landing at every
instant of the hand-over.

## A transfer in flight

Every store into an endpoint register is computed from a read of it, and
the hardware changes that register between the two only by ending a
transaction: a single buffer's VALID turned to NAK, its data toggle
flipped, its completion flag set (61.5.2); STALL, NAK and DISABLED it
never moves on a data endpoint. The controller's rule: a store writes a
status only from a status no transaction moves, or through a read-back.
The halt is made by two stores, the second computed from STALL or
DISABLED; the halt's release writes the status from STALL alone, and on
a direction that is not halted - every CLEAR_FEATURE(ENDPOINT_HALT)
resets the data toggle, halted or not (USB 2.0 9.4.5) - writes the
toggle alone with the status's bits zero, so an IN or OUT that ends in
between keeps its NAK. The suite's program on a PC applies each
release store, by the register's own rule (`UsbV4Chep::stored()`), to the
register as read and to what such a transaction makes of it, over every
status, toggle and flag. What remains is the toggle's own race on a
direction not halted: a transaction ending between the read and the
store flips the toggle the store resets as it read it. Only a host that
clears the halt of an endpoint while a transfer on it is under way
reaches it; Linux's `usb_clear_halt()` asks that none be.

A transaction the block took BEFORE a store and ends after it is the
other case. The manual does not decide what the device-mode block does with
one whose register has been disabled or stalled meanwhile: 61.5.2 asks
that an enabled register be left alone until the CTR of its transfer,
and 61.6.7 says, of host mode alone, that a transaction aborted by a
disable "is regularly terminated on the USB but the relative VTRX
interrupt is not generated". The controller is built so that a
completion there cannot lose:

- the halt is kept by the driver as well as in the register; a
  completion that writes NAK over the halt's STALL is reported - its
  packet went - and its service writes STALL again, from the NAK no
  transaction moves; submits made meanwhile are held;
- `deconfigure_endpoints()` disables each register and reads it back,
  but a register it found enabled keeps its fields - its endpoint number
  among them, since a register at NAK with a cleared number would be a
  second register on endpoint zero, which 61.6.7 forbids - until the
  longest transaction full speed carries has passed since the disable:
  733 bit times from the token, 61.2 us at the slowest rate allowed,
  `usb_v4_transaction_ns` 62 us. The next `configure_endpoint()` waits
  out the rest of that time and then clears them; a
  late completion that comes first is dropped by its own service, which
  clears that register. A bus reset ends every transaction and clears the
  register file (61.5.2), so nothing drains past one.

The cost is the wait: when a configuration is replaced while its
endpoints are enabled - a repeated SET_CONFIGURATION, or one following
SET_CONFIGURATION(0) within 62 us - the vector spins up to 62 us at the
first claim, every other interrupt held off
with it; the first configuration after a bus reset, the one a host makes
at every enumeration, finds nothing draining and waits nothing. A host
that changes the configuration with transfers still queued would be the
one to reach a late completion at all; Linux disables the endpoints and
kills their transfers before it sends the request.

## The drop instant and the boot cause

The pull-up is BCDR.DPPU_DPD, the block's own 1.5 kOhm on D+ (61.6.6), and
the pad follows the bit at once: this block has no isolation latch that
holds the pad through a reset. A system reset of any source puts BCDR at
its reset value with every other register, so the line drops at the reset
itself. The controller stamps the instant the line last dropped, in the
device's kernel ticks, where it happens: `connect(false)` and `release()`
where they clear the bit, `init()` where its reset pulse drops a pull-up
nothing vouched for, and `line_down()`, which the device's `init()` calls
after a warm boot - a reset pulse from the RCC, which needs no clock of the
block's own, and the pads given back - and which stamps an instant later
than the true drop at the reset, so the first attach waits at least the
minimum.

Whether a boot is cold is the chip's answer (`boot_cause()`), and the
controller's `cold_line()` adds the block to it: a cold boot and the bus
clock found gated, its reset value. A debugger that loads and starts an
image without a reset finds the previous program's block running, and reads
warm whatever the record says. A wrong warm reading costs a first attach the
minimum detach; a wrong cold one would skip a disconnect the host must see,
which is why every uncertainty reads warm.

## The cost

The CPU carries every byte, 16 word accesses for a packet of 64, over
32-bit accesses, which are all the packet memory takes (61.7). A received
packet also pays the settling's 800 ns, whatever the clock. Against that,
full speed carries at most 19 bulk packets of 64 bytes a frame, 1216 KB/s,
one every 52.6 us.

What bears on the wire is the NAK window, how long after a packet the
endpoint refuses the next one:

| endpoint | the window |
|---|---|
| a double-buffered bulk OUT, a credit in hand | the interrupt's entry, a register read and a store |
| a single-buffered bulk OUT, a credit in hand | the interrupt's entry, the settling, the copy |
| an OUT with no credit | until the class's next `submit_out()` |
| a bulk IN | from a completion to the class's next `submit_in()` and its copy |

The program's side of the port takes no guard: a write publishes its
bytes and pends the vector when no packet is in flight, a read pends it
once per credit it frees, and neither masks interrupts. The per-entry pass
clears no report in memory and calls no memset; a bus reset's lay-out and a
configuration's `deconfigure_endpoints()` fill the driver's tables. The
cycles are each chip's: [the STM32H5's page](../stm32h5/usb.md), "The cost".

## How to use it

A complete program, on an STM32H5: a CDC port that greets the host once it opens the
port, then echoes every byte, the serial-number string the chip's unique
ID so two boards on one host are told apart.

```cpp
#include <span>

#include "board.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time_event.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/ticker.hpp"
#include "stm32h5/usb.hpp"
#include "util/print.hpp"
#include "util/usb/cdc_port.hpp"
#include "util/usb/usb_device.hpp"

using P = brio::Stm32h5Platform<>;
using SysClock = board::Clock;                      // 250 MHz from the crystal
constexpr SysClock clock;

// interface 0, notification IN 1, bulk OUT 2, rings of 256 bytes, bulk IN 3
using Port = brio::UsbCdcPort<brio::Usb, P, 0, 1, 2, 256, 256, 3>;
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
using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;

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
                    brio::panic<P>(brio::PanicCode::assert_failed);   // VDDUSB, the HSI48 or the CRS did not come up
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

extern "C" void USB_DRD_FS_IRQHandler() {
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

With two ports in one device, or another class beside the CDC port,
`fits()` counts the endpoint numbers against the seven registers at
compile time. The identity 1209:0001 is pid.codes' test pair, meant for a
device that is not a product. The program reads the unique ID at the
address ST's header calls `UID_BASE` because the stratum has no verb for it.

On an STM32G0B1 the includes name `stm32g0/`, the platform is
`Stm32g0Platform<>`, `Usb` is the same name, and the vector is
`USB_UCPD1_2_IRQHandler`. The device's queue, the port and the echo do not
change.

## The suite

One suite judges the driver for every chip that carries the block:
`test/st/usb_v4_suite.hpp`. It is written against the block's description,
the manual's and the registers', and it asks nothing of the core that runs
it: a device may answer "not now" for as long as it likes, so bytes, order
and flags hold at any speed, and the times judged are the bus's own. What
the core pays is printed and fails nothing. **It has passed on an
STM32H562RGT6**, beside a computer running macOS, with the 48 MHz from the
HSI48, from PLL1's Q and from PLL3's Q: every letter but `r`, the host's
suspend, which has run on the block's model only. Bulk both ways at once ran
at 500 kB/s each way there, transfers of 512 bytes, one after another. The
figures on the families' pages were measured with the driver this one was
made from.

The device under test is the real one, `UsbControlPlane` in a `Tenuto`
kernel, over a vendor's class with a pipe of every kind
(`test/st/usb_far.hpp`). A letter is one group of verdicts, and on a
board one command key of the console:

| Letter | What it judges |
|---|---|
| `a` | the block at rest, `init()` register by register, endpoint zero's lay-out, `release()` |
| `b` | the packet memory, every word of it, and the two copies at every length and alignment |
| `c` | what a store does to an endpoint register: the plain fields, the bits a one inverts, those a zero clears, the store that changes nothing |
| `d` | the claims, the two buffers and the fold, the seven registers, what is refused, the deconfiguration and the drain |
| `e` | offers, credits and halts with no host: each direction, each kind of endpoint, endpoint zero's stall, the address |
| `f` | the bus in the time a host lets go by before it speaks: the lines, the suspend after 3 ms, no frame |
| `g` | attach and detach: every reply, a repeated one, the hundred milliseconds down |
| `h` | what the core pays, printed |
| `i` | the enumeration: the reset, the address, the configuration, the frames against the tick, no late answer |
| `j` | control transfers both ways: writes of 0, 1, 7, 8, 63 and 64 bytes, nine reads of 1 to 200 bytes asked for in more and in less, a request refused and the next one answered |
| `k`, `l` | bulk OUT into two buffers; bulk IN; the empty packet that closes a run |
| `m` | bulk both ways at once, two buffers and one |
| `n` | a device that stops taking packets, one that arms its second buffer before it has read the first, and one with nothing to send |
| `o` | endpoints halted and cleared by the host, one the device halts itself in the middle of a run, and a clear with no halt |
| `p` | the interrupt endpoints |
| `q` | the same configuration set again, a bus reset and a new enumeration |
| `r` | the host's suspend, and the device's wake-up |
| `s` | bulk both ways while other masters hold the buses |

Letters `a` to `h` need no host. Letters `i` to `s` need one that takes
orders: the suite writes a line on its console ("host> out 1 4096 17 0"),
the host does it on the USB and answers with a status and a number.
Without one they skip, and say so.

**On a PC** the host is simulated with the block. The model
(`brio/host/sim_usb_v4.hpp`) is written from the manual, and from the two
measurements above where the manual and the silicon disagree; its host
(`brio/host/sim_usb_host.hpp`) is written from the USB 2.0 specification, packet by packet: the bus reset, the
frames, the enumeration, control, bulk, interrupt and isochronous transfers,
the handshakes and the data toggle, suspend and resume, and a bad wire. The
model lists each rule of the manual the driver breaks on the way - the
packet memory read before it is settled, a buffer touched while the block
may use it, two registers on one number - and one is a failure. The suite
runs on it at five core speeds, each letter from power on, and then as a
board runs it: every letter after the other on one machine, twice, in three
orders. Beside the letters the program stages what no board can: a setup
packet, a halt, a new configuration at every instant of an operation, a
request abandoned at every stage, a supply that never comes.

The suite's own strength was measured by breaking the driver on purpose: of 115
changes, each in a place a person gets wrong, the suite and those cases tell
107 (three of them the compiler does, at a `static_assert`), and the other
eight make no difference to a program that keeps the contract.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_usb_v4)
build-cmake/host/test_st_usb_v4
```

**On a board** the suite is the application `test_st_usb_v4` of the family's
project, and it wants two cables to one computer: the board's USB connector
and its console. No jumper. The computer runs the other half, which drives
the console itself:

```bash
python3 test/st/usb_host.py /dev/cu.usbmodem1234        # every letter
python3 test/st/usb_host.py /dev/cu.usbmodem1234 abk    # three of them
```

It needs Python 3 and the libusb-1.0 library, and nothing else; it says at
its start what is missing, and stops. It knows the suite's device by the
product string the device answers with, so another board with the same
identity may stay plugged in; with two boards running the suite it takes
neither and says so. It exits 0 when every verdict passed, and 1 also when a
letter found no host, when the console lost lines or when nothing was judged.

It runs on macOS and on Linux, but for one letter: `r` runs on Linux only,
and has never run beside a board. macOS gives a program no way to suspend a
device's bus, so there it skips, which fails nothing. On Linux the suspend
is the kernel's own, and takes the right to write the device's `power/`
files under `/sys`. Letter `q` differs too: macOS answers a program that sets
the configuration already set without sending the device anything, so there
the computer's half sets none and then the configuration, two requests where
Linux sends one.

**What it leaves out**: the CDC port over the block, which
`test/test_usb_device/` judges on simulated controllers and the application
`console_usb` runs on a board; the clock recovery system
([crs_v1.md](crs_v1.md)); a Stop with the device attached; host mode.

## Not covered yet

Driver gaps, each with its reason:

- Host mode: brio has no host side, by decision
  ([design/usb.md](../design/usb.md)).
- Isochronous endpoints and the 512-byte threshold: no class streams;
  refused by `fits()` and `configure_endpoint()`.
- A double-buffered bulk IN: the device's one IN packet per endpoint
  ([design/usb.md](../design/usb.md)); a streaming class would be the
  reason to widen the contract.
- LPM (L1 suspend): the descriptors declare USB 2.00 with no BOS, so a
  host is not told of it; LPMEN stays clear.
- Battery charging detection: no program here draws more than a standard
  port gives a configured device (500 mA; the CDC configuration asks for
  100 mA).
- The SOF output on a pad: born with its first user.
- STATUS_OUT and the STALL-ahead of 61.5.2 on endpoint zero: the
  contract does not carry the control transfer's stage.
- Remote wake-up acted on by the device: acknowledged and not recorded,
  `remote_wakeup()` a bench verb ([design/usb.md](../design/usb.md));
  born with the first program that sleeps through a host's suspend.
- A low-power suspend, the system in Stop while SUSPRDY stands: the
  block's 48 MHz stops there, and its wake line was not armed, so both sleep
  ceilings are `light`.
- VBUS sensing: the block has none (table 685); what it reports when a
  self-powered board is unplugged was not measured.

Judged on the model alone, each with what would judge it on a chip:

- **The suite, on any board**, and with it the driver in this form.
- **The hand-over's race**, `overtaken` and the corrective store: a host that
  abandons a control transfer within microseconds, which no computer does at
  will - a protocol analyser's generator would.
- **A completion that ends after its register was disabled, halted or
  drained**: a host that sends SET_CONFIGURATION or SET_FEATURE(ENDPOINT_HALT)
  inside a transfer's last packet - the same generator.
- **A setup packet of a length other than eight**, answered with a stall: a
  host never sends one.
- **The packet-memory overrun counted above zero**: never seen on a bench.
- **One service per register per report**, the second ending the call with
  `more`: a call longer than a packet's 50 us, on a slow clock.
- **A refused `init()`**, everything it turned on turned off again: a board
  whose USB supply is absent.
