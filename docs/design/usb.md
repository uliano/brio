# USB: the device stack over an endpoint controller

This page decides the device side of USB: the contract a family's
endpoint controller meets, drawn at the packet and nowhere else; the
control endpoint and chapter 9's standard requests, written once above
it; what a class is; and CDC ACM, the serial port class that is also a
byte transport, so a console runs over the chip's own connector
unchanged. It is written for an embedded programmer who has used a
vendor's USB library as a black box and wants to know what is written
once and what each chip adds. The stack is `util/usb/device.hpp` (the
setup packet and chapter 9's vocabulary, the descriptors as `constexpr`
bytes, the `UsbController` and `UsbClass` contracts, `UsbDevice`, the
control-endpoint machine) and `util/usb/cdc.hpp` (CDC ACM). The host
side of USB is not brio's and will not be.

The smallest use: a family's controller type, a `UsbDevice` over it
listing the CDC class, the descriptor bytes the application glues
after `usb_configuration_head`, and the controller's vector bound to
`UsbDevice::isr()`; then `print` to the CDC class, or a `LineReader`
over it. The prerequisite that decides correctness: **the whole stack
runs in the interrupt handler body**, so the program's side of a class
(a console reading its ring) runs in the loop and the handler's side in
the vector, the two contexts and one boundary of every brio service.

## Why the cut is at the packet

Every USB device controller brio meets hands packets over
differently (a dual-port RAM with a control word per endpoint, a FIFO,
a table of buffers in main memory), and every one agrees on what the
host can see: endpoint zero takes eight-byte setup packets and answers
them in stages; the other endpoints move packets of at most their
maximum size; a bus reset puts the device at address zero. So the
controller contract is drawn at the packet and nowhere else:

- `submit_in(number, bytes)`: one packet to send, copied into the
  controller's own storage before the call returns, reported in
  `in_done` when the host took it;
- `submit_out(number, max)`: one packet's reception armed, reported in
  `out_done` with its bytes in `out_data(number)` until the next
  `submit_out` on that endpoint or the controller's next report of a
  packet on it, whichever comes first (a class reads them in `out_done`,
  before it re-arms; a controller may keep them longer, as the
  STM32H5's does); a controller that takes more
  than one reception at once says how many in `out_slots`, and a class
  may then hold that many armed (a credit each: a `submit_out()` not
  yet answered), the controller refusing a call past them;
- `setup()`, `set_address`, `configure_endpoint` /
  `deconfigure_endpoints`, `stall` / `stalled`, `connect` (the
  pull-up), and `take_events()`: the reset, the setup packet, suspend
  and resume, the completions, acknowledged.

Everything above the packet is written once: the control transfer's
stages, the descriptors, the address that takes effect only after its
own status stage (the status travels at the old address), the
configuration that claims the classes' endpoints, the routing of a
class request to the interface it names, of a packet to the endpoint
that owns it. The stack is proven on the host first against a scripted
controller (`host/sim_usb.hpp`: the test plays the host one packet at
a time) and meets silicon afterwards; a new controller is a family
chapter that realizes the contract and nothing more.

Data PIDs and buffer ownership are the controller's, invisible above the
contract. Double-buffering reaches a class in two ways and no further:
the credits of `out_slots`, which a class that wants the second buffer
used keeps armed, and the endpoint numbering, since a controller may
double-buffer only an endpoint whose number has no other direction (the
STM32H5's, below), which is why the CDC class can put its bulk IN on a
number of its own. The stack never sends more than one packet per
endpoint at a time, which is what keeps the contract small and every
controller honest.

## Where it runs

The whole stack is an interrupt handler body: `UsbDevice::isr()` is
what the application's controller vector calls. Enumeration is a
dialogue the host paces in milliseconds, and every answer is a copy of
`constexpr` bytes or a one-line state change, so nothing is deferred
to an active object. A class with more to do than moving bytes (the
serial port's rings) does it in the same body and hands the rest to
the program through its own surface. The program's side of a class
runs in the main loop under the platform's guard, the handler's side
in this body: brio's two contexts and one boundary, as everywhere.

## The control transfer

A setup packet opens a transfer and closes any pending one. A request
answered with SEND goes out in packets of the control endpoint's size
and, when the data is shorter than the host asked and ends on a packet
boundary, a zero-length packet after it; the host's empty OUT is the
status stage. A request answered with RECEIVE arms the control
endpoint for the host's data (one packet at most: the class requests
brio carries fit in one), hands it to the class, and answers an empty
IN as the status. ACK answers the empty IN at once; STALL stalls both
directions of endpoint zero until the next setup packet. The standard
requests are chapter 9's: the three descriptors, the address, the
configuration (one, by decision: a second configuration is a program
nobody has written), the status and the endpoint halt, the interface
(alternate zero only), the device qualifier stalled because every
controller brio runs is full speed.

## A class

A type with static functions: the interfaces it owns, the descriptor
bytes the application glues after `usb_configuration_head`,
`configure()` when the host chooses the configuration (claim the
endpoints, arm them), `reset()` (the stack's side of the class dropped,
its endpoints gone: at a bus reset and a deconfiguration inside the
controller's handler, and from main context when the device starts and
stops - so it writes nothing a program's verb may be writing at the
same moment), `control(setup)` for the class
requests aimed at its interfaces (an answer of SEND, RECEIVE, ACK or
STALL), `control_data` for the bytes a RECEIVE brought, `in_done` /
`out_done` for its endpoints' packets. A device lists its classes as
template arguments; the stack asks each whether an interface or an
endpoint is its.

CDC ACM is the first class and the reason for the stack: a serial port
the host needs no driver for, with `write_byte` and `write_bulk`,
`read_byte` and `read_span`/`consume`, and `tx_idle`, the surface of a
UART, so a console or a `LineReader` runs over the chip's own
connector unchanged. Its flow control is USB's own: the OUT endpoint
is re-armed only while a whole packet fits in the receive ring, and
the host NAKs meanwhile, losing no byte. The two rings are the
program's: a bus reset or a deconfiguration loses the one packet the
controller held (at most 64 bytes) and no byte of either ring - what
was queued leaves when the host configures the port again, what was
received stays readable - because each ring's indices are written by
one party each, and a clear from the handler would break that rule
under a write or a read in progress; a program that wants them emptied
calls `discard()` itself, with the device stopped. The line coding and the
control line state are received and reported, not obeyed: a virtual
port has no baud rate.

It has the transmit pair a UART has ([serial.md](serial.md), "The
transmit edge, and the room a writer asks"). `tx_room()` is the bytes
`write_bulk()` would take now: the transmit ring's free count while
the host has the port configured, none while it has not, since every
write is refused then. The ring's consumer is the packet the
controller takes, up to 64 bytes at once, so the room grows a packet at
a time. `tx_drained()` is the transmit edge, raised in the
controller's handler by an IN completion that finds nothing left to
send (the zero-length packet that may follow it then raises a spare
one) and by a configuration that finds the ring empty, the moment the
room goes from none to the whole ring; the glue reads it in the
controller's vector after `Device::isr()`, beside `take_rx_edge()`.

### Runs, and what the program's side masks

The class moves runs. A received packet is copied into the receive
ring's free run and published once, in two copies where that run stops
at the end of the ring's storage. A packet to send is handed to
`submit_in()` where it lies in the transmit ring, because the contract
has the controller copy it before the call returns, and consumed once
the controller has taken it - so a packet refused by an endpoint a bus
reset has just released stays queued. The exception is the packet that
wraps around the end of the storage, one in a lap of the ring at most:
`submit_in()` takes one span, and two short packets in its place would
end the host's transfer in the middle of the stream, so that packet is
gathered first, in two copies.

The program's side - a `write_byte()` or `write_bulk()` that finds
nothing in flight, with the port configured - hands over the first
packet itself, and the rule is that interrupts are masked for the
decision and not for the work. Two pieces of work follow the decision,
and they end differently:

- **The gather of a packet that wraps is done with interrupts open.**
  The decision is then a claim, taken under the guard: nothing is in
  flight, so no completion can come, and the one other place of the
  handler's side that consumes the transmit ring, `configure()`, leaves
  the ring alone while the claim stands. The gather reads the ring and
  consumes nothing; a second guard covers the hand-over, and whatever the
  handler did in between is judged there. A bus reset or a
  deconfiguration leaves the port unconfigured: the packet stays queued,
  and the next configuration sends it. A reset followed by a
  configuration, or a SET_CONFIGURATION repeated, leaves a fresh
  endpoint with nothing in flight: the packet goes now. The host test
  plays each of these between the two guards (`test/test_usb`).
- **`submit_in()` runs inside the guard, its copy included**, because the
  contract has a controller's packet verbs called from the handler or
  under the platform's critical section: the copy and the arming are one
  step against a bus reset, whose handler gives the endpoint's buffer
  and its registers back, and against the read-modify-writes of a
  register two endpoints share. A masked section of one controller's copy
  is what remains, and it is most of what is left: each family's page
  has the figure under "The cost" (on the STM32H5, measured, 384 to
  501 cycles of a 250 MHz clock). Shrinking it further would split the verb
  in two, a copy and an arming, on every controller.

`read_byte()` and `consume()` mask the re-arm of the OUT endpoint: a
comparison, and a `submit_out()` when a packet's room has opened, which
moves no byte. The measurements are the suites' letter v, over the
instrument `util/usb/cdc_meter.hpp`, which times the class's own guard.

## Realizations

| stratum | controller | beyond the contract |
|---|---|---|
| ch32vx03 | `Usbd<pma_bytes>` (`ch32vx03/usb.hpp`), ST's F1/F0 device peripheral under WCH's names, over a packet memory the program lays out itself; and `Usbfs<pool_bytes>` (`ch32vx03/usbfs.hpp`), WCH's own host/device block of ch. 23 in device mode, over buffers in the program's own RAM | 512 bytes of shared memory seen through a 32-bit window (one halfword every four bytes) whose top 128 the CAN's filter table takes, so the budget is a template parameter and an endpoint past it is refused; every endpoint register written by XOR, its status and toggle fields inverting on a one while the two completion flags in the same word clear on a zero; COUNTn_RX both the buffer size the program writes and the count the hardware writes back, so arming a reception rewrites it, the control endpoint is laid out again inside the bus reset and guarded against a reception already standing, and a packet-memory overflow is repaired and not merely counted (it leaves that size field zero and raises no completion, so the endpoint would lose every packet after it); the host's suspend answered with FSUSP, which is the condition for the wake-up event to arrive at all; the 48 MHz the tree's own USBPRE makes, asserted at compile time; and, this family's alone, a measured floor on HCLK (24 MHz) and a bus-master count held from the pull-up to the detach, because in a sleep of any depth here the controller cannot reach its packet memory at all. There is no `Usbd` on the CH32V303, whose class has no device controller of ch. 21 (its clock gate is absent, measured): its one full-speed controller is ch. 23's host/device block, which `Usbfs` realizes (as it would on the five CH32V203 parts that carry it too): a register file of bytes whose one status byte and one receive-length register serve every endpoint and are kept standing by the automatic pause the driver sets; a SETUP taken as endpoint zero's whatever that status byte's endpoint field says (it held 6 at an enumeration's first SETUP, measured); the endpoint buffers in the program's own RAM, reached by DMA, out of a pool the driver owns and hands out in claim order (64 bytes a direction), so the budget is again a template parameter; a response the silicon never changes, so every completion is answered NAK before its flag is cleared; the data toggle kept in the endpoint's register and flipped by the driver, a repeated OUT acknowledged by the silicon and dropped by the driver; the pull-up and the device function one field, and every event of a detached block dropped, the SE0 a detach leaves reading as a bus reset; the same 48 MHz, a measured floor of its own (12 MHz of HCLK), and the same bus-master count from the pull-up to the detach, because with the core asleep this block sends IN packets full of zeros and never gets an enumeration past its descriptors |
| stm32f4 | `UsbOtg<core>` (`stm32f4/usb.hpp`), the Synopsys DWC2 core through push and pop registers: `UsbFs`, and `UsbHs` through its own full-speed PHY | no buffer to address: one shared receive FIFO for every OUT endpoint with a status entry per packet, and a slice of RAM per IN endpoint the program maps by hand; the address written before the status stage of SET_ADDRESS, which is what RM0383 22.17.5 and not chapter 9 asks; an OUT transfer of several packets in place of a double buffer, `out_slots` deep; the 48 MHz taken from the main PLL's Q output and asserted at compile time |
| stm32h5 | `Usb` (`stm32h5/usb.hpp`), RM0481 ch. 61's full-speed block in device mode - the F1-line device peripheral's descendant, not its twin (a 2048-byte packet memory of 32-bit words, the descriptor table at offset zero, 32-bit CHEPnR registers with a host half, the pull-up its own) - refused by name outside the parts whose manual was read (RM0481's); on the HSI48 usable on the STM32H562/H563 alone, because the CRS that trims it needs a tolerance limit, a data-sheet figure read for those two; on a PLL output compiled on every RM0481 part and run on the STM32H562 | endpoint registers handed out in claim order, any number 1..15, both directions of a number sharing one register; a bulk OUT with its number to itself double-buffered (`out_slots` 2) and re-granted by the first store of its completion's service while the class holds a credit beyond the packet received, which is why the CDC class can put its bulk IN on another number (`ep_data_in`); a single-buffered OUT's re-arm refused while a completion stands unserved; the packet memory laid out once, two 64-byte buffers a register, so the budget is the eight registers and `init<Descriptors>()` refuses a configuration that does not fit at compile time (`usb_fit`); every status and toggle written by inversion over an invariant store; an erratum's 800 ns waited on the cycle counter before a received packet is read (ES0565 2.20.1); the 48 MHz the HSI48 trimmed to the host's frames by the CRS, so SYSCLK owes the USB nothing, or PLL1's or PLL3's Q output at exactly 48 MHz from the crystal, which the program's `Clock` type runs; the transceivers' supply lifted from isolation (PWR_USBSCR) before the block is used |
| rp2040 | `Usb` (`rp2040/usb.hpp`), the chip's own controller over its dual-port RAM | 64-byte buffers handed out in the order the classes claim endpoints; the two-step buffer control write the clock ratio demands; endpoint zero's stall armed in a second register; the data PIDs kept per endpoint and direction, endpoint zero's restarted at DATA1 by a setup packet; clk_usb at 48 MHz from the USB PLL the converter shares |
| rp2350 | `Usb` (`rp2350/usb.hpp`), the RP2040's controller over the same dual-port RAM | the row above, word for word, and one new duty: the PHY comes up isolated from the switched core power domain and does nothing at all until that latch is lifted, which `init()` does last of all (after the muxing, the enable, the serial engine and the interrupt mask) and `release()` puts back, that being the resting state a power-down wants; three reset values moved under it, which is why the registers are written whole instead of having bits set into them; the two pads are bank 1's and could be GPIO, kept from it by two facts and never by a function; and an erratum makes the system clock's rate part of the contract: it must stand at least a tenth above the USB clock, asserted at compile time |
| host | `SimUsb` (`host/sim_usb.hpp`) | the scripted controller the stack's tests play the host against: one packet per endpoint and direction, NAKs and stalls counted, a controller that refuses to configure |

Every other family with a controller (the STM32G0B1 and G4, and the
CH32X035, whose full-speed controller is the CH32V303's host/device
block, so `Usbfs` becomes an IP stratum at its second family, beside a
USB PD controller) is a chapter of its own; the ones without (the AVR
DA, DB and EA, the SAM C21, the CH32V006) keep their console on a
probe's bridge.

## Not covered yet

Driver gaps:

- Isochronous endpoints and a double-buffered IN: no class here streams
  audio; the contract admits one IN packet in flight per endpoint by
  decision (an OUT's double buffer is a controller's `out_slots`), and a
  streaming class would be the reason to widen it.
- A second configuration, alternate interface settings other than
  zero, remote wakeup acted on: stalled or ignored by the rules (the
  host's SET_FEATURE(DEVICE_REMOTE_WAKEUP) acknowledged and not
  recorded, so a controller's resume verb leaves the program to know it
  was enabled); the first program that needs one brings it.
- Control transfers with an OUT data stage of more than one packet:
  every class request brio carries fits in one; a vendor class with a
  longer one would extend the machine by a stage.
- HID and a vendor bulk class: the next two classes over the same
  stack, the second the bench's fastest link; born with their first
  user.
