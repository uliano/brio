# USB host/device controller, device mode (CH32V303, CH32V203)

This document is for a programmer who wants a CH32V303 - or a CH32V203
on its second USB block - to appear to a host computer as a USB device:
in practice a serial port, a console or a byte transport, which a Linux
host binds to its own cdc-acm driver with nothing installed. It covers
the full-speed host/device controller of RM ch. 23 (USBFS, which WCH's
datasheets also call OTG_FS) in device mode: the CH32V303's one
full-speed controller, and the CH32V203's second one beside the device
controller of [usb.md](usb.md). The driver, `Usbfs<numbers>`, is a
monostate (a type with only static members, used without an object)
whose endpoint buffers are a pool in the program's RAM; it moves packets
and nothing above them, realizing the endpoint controller contract of
[design/usb.md](../design/usb.md) for the active-object device of
[util/usb/usb_device.hpp](../../brio/util/usb/usb_device.hpp)
(`UsbControlPlane`, an active object - a component of the program with
its own event queue, served by the kernel), under which the CDC port of
[util/usb/cdc_port.hpp](../../brio/util/usb/cdc_port.hpp) (`UsbCdcPort`)
is the serial port, a byte transport whose writes never wait on the
host.

The smallest use, an excerpt; it assumes the includes, `P` (the
platform), `SysClock`, the descriptors' bytes and a `Console` active
object that takes the attach's answer:

```cpp
using Usb = brio::Usbfs<3>;                                  // endpoints 1..3: a 448-byte pool
using Serial = brio::UsbCdcPort<Usb, P, 0, 1, 2, 256, 256, 3>; // bulk OUT 2 alone on its number, bulk IN 3
using Device = brio::UsbControlPlane<Usb, P, SysClock, Descriptors, Serial>;
BRIO_CH32_VECTOR(usbfs_handler) {                            // 83 on the CH32V303, 59 on the CH32V203
    if (Device::isr().of<Serial>().rx) { brio::post<SerialLines>(brio::RxActivity{}); }
}
// in Console's initial transition: ask for the bus; the answer comes as an event
(void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
// main(): brio::Tenuto<P, Device, Console, SerialLines>::run();   // the device first
```

**The prerequisite that decides correctness: the device is an active
object listed first in the kernel's pack, and no dispatch of the program
runs anywhere near 50 ms** - the host's requests are answered in the
device's dispatch while the controller answers the host NAK, and USB 2.0
gives a device 50 ms for SET_ADDRESS and a request with no data stage
(9.2.6.3, 9.2.6.4). The controller's vector is bound to the device's
`isr()` (or `isr_without_edges()`), and nothing else of the controller is
the program's. The 48 MHz comes from a PLL at 48, 96 or 144 MHz on the
board's crystal, HCLK stays at 29 MHz or more (the bus's 12, raised by
endpoint zero's look), and the bulk OUT on a
number of its own (`ep_data_in` naming another for the bulk IN) is what
gives the port its second reception with no copy ("What the silicon
offers that bears on cost").

The terms of the contract (an endpoint *armed*, a *credit*, the *drop
instant*, the *cold line*, the *hand-over* of endpoint zero) are
[design/usb.md](../design/usb.md)'s; this page says what this block makes
of each.

## Documents of record

The CH32FV2x_V3xRM reference manual V2.3, chapter 23 - 23.1, the global
registers of 23.2.1 and the device registers of 23.2.2; the host
registers of 23.2.3 are read only far enough to confirm they are the
host's - with its class notes (23.2.1.2 gives the 1-wire mode to some
lots of the CH32V30x_D8 among others, 23.2.1.8 and 23.2.1.9 give the OTG
registers to the CH32V305 and CH32V307 alone), 9.4.4's table 9-3 for
the wake-up lines, 3.4.2 for USBPRE and 3.4.6 for the HB gate; the
CH32V303/305/307/317 datasheet V3.5, table 2-1-1 (one "USB (FS) HD" on
each of the four CH32V303) and the pin and alternate-function tables of
chapter 3 for the pads; the CH32V203 datasheet V2.8, table 2-1 (a USBHD
on the F8, the G8, the C6, the C8 and the RB) and its pin tables; and
[../design/usb.md](../design/usb.md) for the contract this driver
realizes; 3.2, 3.4.10 and 2.4.2 for the boot cause ([reset.hpp](../../brio/ch32vx03/reset.hpp))
and the QingKe V4 manual V1.1, 3.1 and 3.2, for the PFIC. Driver:
[brio/ch32vx03/usbfs.hpp](../../brio/ch32vx03/usbfs.hpp) (`Usbfs`), with
the device [util/usb/usb_device.hpp](../../brio/util/usb/usb_device.hpp)
and the port [util/usb/cdc_port.hpp](../../brio/util/usb/cdc_port.hpp)
above it, the clock tree
of [clock.md](clock.md) feeding it and [sleep.md](sleep.md)'s count of
bus masters keeping the core awake for it. Reference suite:
`test_vx03_usbfs` (a suite's letter is one command key of its console
and the group of verdicts it runs; `z` runs `a`, `u`, `o`, `c` and `f`,
which want a host at the connector and no action of it, and the other
letters, which want the bench's host script at the other end, are run by
name), the console on the probe's UART and
the board's own connector under test. The vendor's voice on this block
is the EVT's USBFS device examples (SimulateCDC among them), read
against the manual and never copied.
## What the silicon does

### WCH's own design, and a different peripheral from the device controller

From the manual (23.2.1, 23.2.2): a register file of bytes at
0x50000000 on the HB bus - a control register, an interrupt enable, a
device address, a state register, a flag register with a status
register beside it, one receive-length register - then eight endpoint
numbers with a mode nibble each, packed two to a byte in the order the
chapter gives register by register (1 above 4, 3 above 2, 6 above 5, 7
alone), a buffer address, a transmit length, and two response bytes per
number, one answering IN and one answering OUT. The numbers 8 to 15 have
no registers of their own: 23.2.2 maps them onto those of 1 to 7 - 9 onto
1, 8 and 12 onto 4, 10 onto 2, 11 onto 3, 13 onto 5, 14 onto 6, 15 onto 7,
which is what the "(9)" and "(8/12)" in the registers' names say. The
endpoint buffers are not in the block: they are the program's own SRAM,
which the block reaches by DMA. Nothing here is the device controller of
ch. 21 - its registers, its packet memory, its vectors and its pads are
all different - and a part can carry both: the CH32V203C8 has the device
controller on PA11/PA12 and this block on PB6/PB7.

Which parts carry it is the part table's (`device::has_usbfs`), from the
two datasheets: every CH32V303, and the CH32V203F8, G8, C6, C8 and RB;
the F6, the G6, the K6 and the K8 have none, and the driver's verbs are
refused there at compile time. Its pads are the part table's too
(`device::usbfs_dm_port` and its three siblings): PB6/PB7 on the
CH32V203 - I2C1's default pair as well, and on the TSSOP20 the pins of
the debug port - and PA11/PA12 on the CH32V303, the OTG_FS_DM/DP of the
datasheet's table 3-1, which also names USBFS_DM/DP on PB6/PB7 in a row
shared with the CH32V305 and CH32V307. Measured on the CH32V303VCT6:
the block drives PA11/PA12 - the device enumerates on WCH's evaluation
board's connector P14, wired there, and the block's own D+ bit follows
the pull-up on PA12 while PB7 sits at its board's pull-up.

### The buffers are the program's memory

From the manual (23.2.2, table 23-4, 23.2.2.6): endpoint zero sends and
receives through one 64-byte buffer; endpoints 1..7 take a buffer per
direction, and a number with both directions enabled uses one region
with the OUT half first and the IN half 64 bytes above it (the vendor's
sequence loads an IN packet at +64 exactly when the number receives
too). Every buffer address is four-byte aligned, and a receive buffer is
at least min(the largest packet + 2, 64) bytes long, which a 64-byte
half always is.

So the driver owns a pool, a static array aligned to four, laid out once
and never allocated: endpoint zero's 64 bytes, then a 128-byte slot for
each number 1 to `numbers`, the template parameter - the highest
endpoint number the program's configuration uses - so the pool is
64 + 128 x numbers bytes (960 for all seven, 448 for a CDC port on 1 to
3). An OUT alone takes both halves of its slot, an IN alone the first, a
number with both directions its OUT at the first half and its IN at the
second (table 23-4's single-buffered row). `fits()` refuses at compile
time a configuration that names a number above `numbers`, so no claim
runs the pool out.

### The buffer register holds an offset

The manual gives R32_UEPn_DMA thirty-two bits. Measured, it reads back
the address's low bits alone: 0x5E0 for a buffer at 0x2000_05E0 and 0x660
for one at 0x2000_0660, while the registers nothing wrote read reset
values of up to seventeen bits. The vendor's copy path reads it the same
way, back and plus 0x20000000. So a buffer must lie in the low part of
SRAM: every part's linked SRAM lies in its first 64 KB, the driver
refuses at compile time a part that would link more, and it never reads
the register back - it keeps its own record of where every buffer is.

### One receive length and one status for every endpoint, and the pause that makes that safe

From the manual (23.2.1.5 to 23.2.1.7): the token and the endpoint of
the transfer that completed are one status byte, and the length of the
last reception is one register, for every endpoint - both overwritten by
the next transfer. RB_UC_INT_BUSY (23.2.1.1) is what keeps them
standing: with it set the block answers NAK to every transaction while
the transfer flag is up, so the status and the length describe exactly
one transfer until the handler clears the flag. Measured under a host's
pour with the vector held off for 20 ms: with the bit set the status
byte changed once, for the first packet, and then stood; with it clear
it changed 248 to 297 times, each change a packet taken into the buffer
nobody had read, and the stream the host sent came out with jumps. The
driver sets the bit at init(), and its event loop reads the status and
the length first, answers the endpoint, and clears the flag last. The
length is filed per endpoint on the spot, which is what `out_data(n)`
returns.

And a SETUP is not judged by that byte's endpoint field. At a SETUP the
field holds what the last IN or OUT left, or its reset garbage: measured
on the CH32V303VCT6, it read 6 at the first SETUP after a bus reset, and
a driver that took it for the setup's endpoint dropped every SETUP of an
enumeration (the host's descriptor reads timing out one after another).
WCH's own sequence never looks at it for a SETUP. Every SETUP is
endpoint zero's in this driver - and the length register beside it is
not the setup's either: it read 1022 at the last SETUP of an
enumeration, so the eight bytes are copied whatever it says.

### The response is not changed by the silicon

The manual describes no change the block makes to a response field
(23.2.2.8, 23.2.2.9) - only the automatic toggle - and measured: after a
completed OUT the endpoint's register still answers ACK, the pause above
being the only thing that holds the next packet off. WCH's sequence sets
NAK itself after every IN it completes on a data endpoint, while after a
bulk OUT it leaves the response at ACK and points the buffer register at
the next slot of a ring of its own. So the driver answers every
completion itself, while the flag stands: an IN to NAK; an OUT to NAK -
or, where the OUT has its number to itself and the class holds a credit
beyond the packet, the buffer register moved to the other half of the
slot and the response left at ACK, the vendor's own way of taking a
stream, so the class reads one half while the next packet lands in the
other and no byte is copied (`out_slots` 2). On a number with both
directions the register also places the IN buffer (at its address plus
64), so it cannot move while an IN may stand offered there, and such a
number takes one reception: `out_slots_shared` is 1 and a class arms no
more. A second credit recorded on it would count a reception armed while
the host is held at NAK, and a reader waiting for more than the ring
then holds would wait for ever; a host test plays the two-way number
against the simulated controller of that shape.

### The data toggle is the driver's, and its only copy is the register

From the manual: T_TOG and R_TOG are the PID an endpoint sends and the
PID it expects, and an automatic toggle would flip them in hardware on
endpoints 1..7 - endpoint zero has none. The driver flips them itself,
on every endpoint the same way and in the register, with no second copy
to fall out of step: DATA0 at a claim and after a cleared halt, DATA1
both ways on endpoint zero at every SETUP (chapter 9's rule), and flipped
at every IN the host took and every OUT whose PID matched. An OUT whose
PID did not match (RB_UIS_TOG_OK clear, 23.2.1.6) is a packet the host
is sending again because it never saw the device's acknowledgement.
Measured with the mismatch staged under a pour: the block acknowledges
such a packet - the host moved on and did not send it again - the
driver dropped it, the stream showed one jump of one packet, and the
two ends ran on in step. The stack never sees a PID.

A cleared halt on a data endpoint gives back more than the toggle:
`stall(address, false)` writes the response the halt replaced, at DATA0 -
a packet armed for an IN offered again, never having been taken; an OUT
granted again when the class holds a credit (released to NAK a reception
was lost for good while the class went on counting it armed, measured
with the earlier stack). The silicon never moves a response, so each of
these stores is exact. A transfer that completed as the halt or its
release came and stands unserved is accounted for: under a halt an IN
that went leaves NAK to come back; under a release its service writes
DATA0 instead of flipping the toggle the release just reset, since the
host reset its own with the same request. `deconfigure_endpoints()`
waits, at most a full-speed transaction's 62 us, for the engine to fall
idle (MIS_ST's SIE_FREE, 23.2.1.4) and then acknowledges a data transfer
still standing, which after the next configuration would be taken for the
fresh endpoint's; a SETUP standing is left alone.

### A SETUP is taken whatever endpoint zero's response says

Chapter 9 demands it, the vendor's sequence depends on it, and 23.2.2.9
is silent about it. Measured: this driver leaves endpoint zero at NAK in
both directions between control transfers (the two response bytes read
0x02 at rest), and every SETUP of every enumeration landed. At a SETUP
the driver sets both directions of endpoint zero to NAK with DATA1 while
the pause holds the block - which withdraws whatever the previous
request had offered and clears its halt - and copies the eight bytes out
of the shared buffer at once; endpoint zero's OUT data is copied into the
driver's own buffer the same way, under the pause.

### Endpoint zero's shared buffer, and a setup packet inside a hand-over

The silicon does not withdraw endpoint zero's offers at a SETUP; the
driver does, in the setup packet's service, before the flag falls. No IN
token can take an abandoned offer meanwhile: from the SETUP's completion
to the flag's clear the pause answers every transaction NAK. And a
hand-over whose store lands after a SETUP is undone by the same service
before the flag falls. So the contract's withdraw verbs do nothing on
this block, and no stale answer can go out at all - the toggle-field
race of the device controller ([usb.md](usb.md)) has no twin here, the
responses being plain bytes no transaction moves.

What remains is the buffer the two directions share. A SETUP's eight
bytes are written by the block's DMA into the first eight of the 64
bytes an IN offer is copied into, as they arrive, before UIF_TRANSFER
rises at the transaction's end, and nothing after them: no CRC lands at
bytes 8 and 9 (measured, below; 23.2.2.6's note 1 asks a receive buffer
to be the packet and two bytes long and says no more). The eight bytes
the service parses must be the setup packet's, and nothing after the
hand-over's stores can tell one torn by them, so the construction rests
on the pause and on SIE_FREE alone:

- An empty packet - every status stage, SET_CONFIGURATION's and
  SET_ADDRESS's among them - writes no byte: its length and its response,
  no look. So a request that changes the device's state is never held.
- A packet with bytes has those past the eighth copied and its first
  eight held aside, then one read of R8_USB_INT_FG (23.2.1.5). A transfer
  of another endpoint standing: the automatic pause answers every
  transaction NAK until its flag is cleared, and the eight bytes are
  stored under it, safe by construction. The engine idle (SIE_FREE):
  stored at once. The engine busy: the packet is held and the
  start-of-frame interrupt enabled (INT_EN bit 7, reserved in 23.2.1.2 and
  named in the vendor's header), so the vector's next entry - the next
  frame, a millisecond at most, or any event of the block before it -
  finds a flag standing and stores under the pause. Nothing waits with
  interrupts held, the main context runs between, and no request is
  refused for a busy engine.
- THE FLOOR keeps the idle look's stores ahead of a setup packet's bytes
  under the weakest reading of SIE_FREE - busy once a data packet's SYNC
  has been taken, 16 bit times (1330 ns) before its first byte is in:
  the path from the read to the second word's store on the idle way,
  11 instructions in the listing and four more for what a recompile can
  add (byte loads zero-extended by pairs of shifts), 38 cycles, so 29 MHz
  (`usbfs_look_floor_hz()`). That reading is the
  guard, and a probe's trace of the bit against a setup packet's token is
  what would measure it.

Letter `e` of the suite is the evidence on silicon: at 96 MHz, ten runs
on the CH32V303CBT6, some 215 000 setup packets and 3 500 requests
abandoned in their data stage under a pour, with no stale answer and
every answer whole at the host; it counts the holds and the longest one.

### The pull-up is this block's, and it is also the device enable

From the manual (23.2.1.1, table 23-2): the system-control field of
R8_USB_CTRL is one field for both - 00 the device function off and no
pull-up, 1x the device function on with the internal 1.5 kOhm on D+. The
transceiver (RB_UD_PORT_EN) and the release of the host's pull-downs
(RB_UD_PD_DIS) are a second register's. The driver brings the
transceiver up at init() and leaves the field at 00, so the host sees no
device until the device's `connect()` raises it; measured, the host
enumerated the device every time the field went up, after an init() that
left it down. A system reset puts R8_USB_CTRL at its reset value, the
field at 00 (3.2.2), so every reset drops the line.

And a detached block reports nothing, which the silicon would otherwise
contradict: with the pull-up down the bus is SE0 - the host's two
pull-downs and nobody's pull-up - and the transceiver, still on, calls
that a bus reset (measured: one within 100 ms of every detach, which put
the stack back in its default state as if a host had attached it). The
driver acknowledges and drops every flag while the field is down.
Letter `o` of the suite judges it through the stack's detach: after a
200 ms detached window with the kernel turned, no reset counted, the
pull-up down and the block's clock gated, ten runs on the CH32V303CBT6.

### The pads need no port clock

From the manual, nothing: the chapter never mentions GPIO, and the
vendor's sequence for this block touches none. Measured: with the gate
of the pads' port shut the host enumerated the device - where the
device controller of ch. 21 attaches and then fails every packet so
([usb.md](usb.md)) - and a GPIO input still reads the level on D+ while
the transceiver owns the pad. `init()` opens the port anyway and leaves
the two pads floating inputs, their reset state, so that no GPIO
configuration a program left behind stands between the transceiver and
the wire.

### One clock rate, and a floor under the bus

The controller wants 48 MHz, and the tree's USBPRE divides the PLL by
1, 2 or 3 to make it (3.4.2): only a PLL at 48, 96 or 144 MHz feeds it,
and `init()` refuses at compile time a static tree that cannot. It
refuses a dynamic clock at compile time too: the waits it computes at
`init()` are for the rate it is given, the driver follows no clock round,
and a round under a configured device would stop the bus's 48 MHz under
live transfers - a design of its own. The
datasheet's note under its clock tree, and the manual's under figure
3-3, ask the CPU clock to be 48, 96 or 144 MHz whenever USB is used.
Measured with HCLK divided under a 96 MHz PLL whose 48 MHz USBPRE takes
whole: the host enumerated the device, and a pour arrived with no jump
and no overflow, at 96, 48, 24 and 12 MHz; at 6 MHz the device still
enumerated every time, but some 2.3 to 3.4 % of the packets of a pour
arrived written wrong - a right prefix, then bytes repeated and the
previous packet's in place of the rest - with no overflow flagged, and
now and then a packet missing whole as well (a pour whose every packet
carries its own number, below); at 1.5 MHz it enumerated never, with the FIFO overflow counting,
and the pour arrived broken. The PLL at 48 MHz with USBPRE at /1 feeds
it as the 96 MHz tree does (an enumeration, below). The
bus's floor, `usbfs_min_hclk_hz`, is therefore 12 MHz. Endpoint zero's
look raises the driver's: its path from the look to the packet's third
word must end inside a data packet's first byte under the weakest reading
of SIE_FREE, 1330 ns ("Endpoint zero's shared buffer"), which the
release listing's count with its margin (15 instructions, 2 taken
branches, 1 access on the idle way: 38 cycles) makes 29 MHz
(`usbfs_look_floor_hz()`); `usbfs_hclk_floor_hz`,
the higher, is refused below at compile time - above the device
controller's 30 on
the CH32V203. The 48 MHz source select of RCC_CFGR2 - bit 31,
USBFSSRC in 3.3.5.6's text, USBHSSRC in 3.4.12's table and OTGFSSRC in
figure 3-2, the clock tree of the CH32V305 and CH32V307, while the
CH32V303's own tree (figure 3-3) draws no select at all - chooses
between the PLL and the high-speed PHY's own PLL, which belongs to the
D8C classes: its reset value is the PLL, which is what every measurement
here ran on, and nothing here writes it.

### The core must not sleep while the controller works

In a sleep of any depth on this family no bus master but the core gets
a cycle ([sleep.md](sleep.md)), and this block's DMA reaches its buffers
over the same matrix. Measured on the CH32V303VCT6 with a bare `wfi` -
the instruction the platform's idle path would not execute over this
controller - between packets: the host's OUT packets arrived whole (25
to 32 kB in 50 ms, the awake rate, no jump, no overflow), but the IN
packets the block read out of RAM carried zeros where the program's bytes
should have been - 360 000 to 500 000 breaks in 1.3 to 1.5 MB of a
counting stream, the first of them always a byte followed by 0x00, with
no error at either end - and an enumeration with the core in wfi
between its interrupts got through SET_ADDRESS and stopped at the
descriptors the block had to read. So this controller counts itself a
bus master from the pull-up to the detach
([bus_activity.hpp](../../brio/ch32vx03/bus_activity.hpp)): the
platform's `idle()` does not sleep while it is attached and a sleep site
refuses to arm over it. `connect()` (with `release()`) is where the count is taken
and given back.

### Suspend and resume, and the wake-up line

From the manual (23.2.1.5, 23.2.1.4): one flag for both events - the bus
went idle, or it woke - with the state register saying which; the
driver reads it after the ten microseconds the vendor's sequence waits,
and measured with the earlier stack, that reading told a host's suspend from
its resume, the state register agreeing. The block has no handshake of its own around a
suspend, where the device controller of ch. 21 wants FSUSP set.

Table 9-3 gives this controller's wake-up event to EXTI line 20 on every
class of this stratum, and on the CH32V30x_D8 it names line 18 for
"USBD/USBFSOTG" as well. Measured on the CH32V303VCT6, both lines armed:
a host's resume raised line 18 once and line 20 never, and neither fired
at the suspend. So the driver's wake-up line is 18 (vector 58) on that
class and table 9-3's 20 (vector 60) on the CH32V203's. The device uses
neither: `arm_wakeup()` and `wakeup_isr()` are a suite's verbs.

### One vector, and the host's side left alone

Every event of this block in device mode arrives on one line
(`Irq::usbfs`: 59 on the CH32V203, 83 on the CH32V303). Host mode
(23.2.3) is the same block with other meanings at some of the same
addresses; the driver never selects it. The handler's body is the
device's `isr()`, which calls its pass out of line. On the CH32V303's images, built with
the F extension, the binding with the hardware prologue on (the
project's default) is a naked trampoline, which saves no f-register
and holds the body to no floating-point work; with the prologue off it
is the attributed handler, which saves in software the twenty
f-registers a call may clobber ([platform.md](platform.md) prices
them).

## What the silicon offers that bears on cost

| offer | taken? | why |
|---|---|---|
| The buffers in the program's RAM, reached by the block's DMA | taken, laid out once | 64 bytes for endpoint zero, a 128-byte slot a number; no packet memory to copy through on the data endpoints |
| The buffer address register (R32_UEPn_DMA) | taken for the second reception | on an OUT with its number to itself the service points it at the other half and leaves ACK: two credits, no copy - the vendor's own way of taking a stream |
| The double buffer (RB_UEPn_BUF_MOD, table 23-4) | declined | the address register gives the OUT side the same on the vendor's proven path; V2.3's BUF_MOD notes contradicted the table (removed in V2.5) and no measurement of it exists here |
| The automatic toggle (RB_UEP_T/R_AUTO_TOG) | declined | endpoint zero has none; the driver flips the toggle in the same store that answers a completion, at no added instruction |
| The automatic pause (RB_UC_INT_BUSY) | taken, everything rests on it | the status and the length are single registers; the pause keeps them one transfer's, and it is what makes the driver's withdraw of endpoint zero exact |
| The NAK interrupt | declined | it fires at every NAK the device answers - every poll of an idle IN |
| The device's frame interrupt (INT_EN bit 7) | off but for a suite | a thousand interrupts a second, each pausing the bus until served |
| A double-buffered IN | declined | the contract hands a controller one IN packet at a time |

## Types and verbs

`Usbfs<numbers>` (the header's comments are the reference): the
contract's constants - `out_slots` 2, `in_slots` 1, `address_before_status`
false, `min_detach_ms` 100, both sleep ceilings `SleepDepth::none` -
`fits()` (`usbfs_fit()`: numbers 1 to `numbers`, bulk or interrupt,
packets of 64 bytes at most); the device's lifecycle verbs `init<P>()`,
`release<P>()`, `connect<P>()`, `line_down<P>()` and `LineGuard`; the
vector's verbs; a suite's verbs (`arm_wakeup()` and `wakeup_isr()`,
`count_frames()`, `auto_pause()`, `set_out_toggle()`); readbacks
(`pulled_up()`, `out_armed()`, `two_halves()`, `received()`, the toggles,
`tallies()`). `UsbfsTallies` holds the block's four counters (Tally: 16
bits, one writer, wrapping, never cleared): completions on an unclaimed
number, FIFO overflows, OUT packets dropped as repeats, and setup packets
refused inside a hand-over.

**The line guard** is the device controller's ([usb.md](usb.md), "Types
and verbs"): every interrupt masked for the scope, its end exact, because
a line's own disable on this core lets an interrupt through up to three
instructions later. `pend()` is the PFIC's posted pending-set store.

## The drop instant, the cold line and the boot cause

The pull-up is the block's own SYS_CTRL field, reset with R8_USB_CTRL by
every system reset (3.2.2), so every reset drops the line. The controller
stamps the drop instant where it clears the field (`connect(false)`,
`release()`), where `init()` writes it over a line nothing vouched for,
and in `line_down()`, which the device's `init()` calls after a warm
boot: R8_USB_CTRL and R8_UDEV_CTRL written their reset values at once.
The cold line is a cold boot by `Reset::boot_cause()` AND the block's HB
gate found closed; the boot cause is read by the image's start, before
any program code can clear a flag ([usb.md](usb.md) has the map,
[reset.hpp](../../brio/ch32vx03/reset.hpp) the reading). No VBUS input: R32_USB_OTG_SR's
VBUS_VLD is the CH32V305's and CH32V307's alone (23.2.1.9), so the report
never carries the cable's supply.

## The cost

Counted as on the device controller ([usb.md](usb.md), "The cost": the
device and the port are the same code), by stepping the release image of
`test_vx03_usbfs` (ch32v303vc-release, rv32imafc with the hardware
prologue) through each path with an instruction-set interpreter, the
block's flag byte write-one-to-clear and its engine idle, a 64-byte
packet at each of the ring's three alignments. Instructions, not cycles:
letter `v` measures the cycles. No handler nests over another on this
core, so a pass holds every other interrupt off for its whole length.
Each row gives the pass less its own frame (28 instructions), the
replaced stack's boundary, and, after the slash, the whole pass:

| path | word | halfword | odd byte | the stack this page replaced |
|---|---|---|---|---|
| one bulk IN completion, the next packet handed over from the ring | 332 / 360 | 383 / 411 | 383 / 411 | 578 |
| one bulk OUT completion, its 64 bytes into the ring at that alignment, the reception armed again | 485 / 513 | 580 / 608 | 580 / 608 | 458 |
| one setup packet served and reported (no copy into the ring: the same at every alignment) | 197 / 225 | 197 / 225 | 197 / 225 | not counted |
| the 64-byte write from idle, what holds interrupts off: the pass its pend raises (the replaced stack: the masked section) | 238 / 266 | 289 / 317 | 289 / 317 | 217 |

The IN completion is below the replaced stack's at every alignment: the
packet goes into the pool one aligned source word a load (two words a
turn, each joined by two shifts off a word boundary). The other two rows
are above it. The write's pass carries what the masked section never
had around the same copy - the report's look, the epoch that says the
program asked, the port's hand-over through the controller - 21
instructions more from a word, 72 off one. The OUT completion carries the
report's walk and a service that files the length, the toggle and the
second credit's buffer register (some 90 instructions) before the port's
copy into its ring, the runtime's `memcpy()`, 95 instructions more for a
ring position off a word. None of the excess is the IN copy.

## How to use it

As on the device controller ([usb.md](usb.md), "How to use it"), with the
pool sized by the highest endpoint number and the vector the block's own:

```cpp
using Usb = brio::Usbfs<3>;                                  // endpoints 1..3
using Serial = brio::UsbCdcPort<Usb, P, 0, 1, 2, 256, 256, 3>;
using Device = brio::UsbControlPlane<Usb, P, SysClock, Descriptors, Serial>;   // fits() checked here
BRIO_CH32_VECTOR(usbfs_handler) {
    if (Device::isr().of<Serial>().rx) { brio::post<SerialLines>(brio::RxActivity{}); }
}
```

On the CH32V303's images, built with the F extension and the hardware
prologue, that binding is a naked trampoline whose body must do no
floating-point work; `brio check ch32vx03`'s vector guard holds it to
that.

## Bench findings

The silicon's own findings, measured on a CH32V303VCT6 on WCH's
evaluation board, its connector P14 in a Linux host, the core on the
board's 8 MHz crystal through the PLL at 96 MHz; facts of the block that
stay whatever stack runs on it (the sections above give each with its
reading of the manual):

- **THE PADS**: the block drives PA11/PA12 on this part; with the pads'
  port clock shut the host still enumerated the device.
- **THE BUFFER REGISTER** reads back the address's low bits alone (0x5E0
  for a buffer at 0x2000_05E0).
- **A SETUP'S STATUS BYTE** named endpoint 6 at the first SETUP after a
  bus reset: the driver reads the status byte's token alone for a setup
  packet.
- **THE PAUSE**: with the vector held off for 20 ms under a host's pour
  the status byte changed once with RB_UC_INT_BUSY set and 248 to 297
  times with it clear.
- **THE RESPONSE** still answered ACK after a completed OUT: the silicon
  changes none.
- **A STAGED TOGGLE MISMATCH** cost the stream exactly one packet, which
  the host did not send again.
- **THE CORE ASLEEP**: the host's OUT packets arrived whole; the IN
  packets the block read out of RAM carried zeros (360 000 to 500 000
  breaks in 1.3 to 1.5 MB of a counting stream); an enumeration stopped at
  the descriptors.
- **THE BUS FLOOR**: enumeration and a whole pour at 96, 48, 24 and
  12 MHz of HCLK; at 6 MHz 2.3 to 3.4 % of a pour's packets written wrong
  with no overflow flagged; at 1.5 MHz no enumeration.
- **THE WAKE-UP LINE**: a host's resume raised EXTI line 18 once and line
  20 never.
- **THE FRAME INTERRUPT**: INT_EN's bit 7 (reserved in 23.2.1.2) raised 99
  and 100 transfers with token 01 in 100 ms - one a frame.

Measured with this driver on a CH32V303CBT6 (a WeAct BluePill Plus
board), its USB-C in a Linux host, HCLK at 96 MHz from the board's 8 MHz
crystal:

- **THE SUITE, TEN RUNS**: every letter of `test_vx03_usbfs` green ten
  times - `z` (27 verdicts; letter `c`: the empty packet offered in 54 to
  67 cycles, the stall in 55 to 64, 64 bytes offered in 241 to 276; the
  host's frames over 100 ms: 100) and the host letters `d`, `n`, `y`,
  `w`, `v`, `l`, `t`, `b`, `s`, `g`, `j` and `e`. The echo ran 416 to 418
  KB/s round trip in chunks of 1 to 300 bytes; letter `v` poured 698 to
  700 KB/s into the host and took 271 to 273 KB/s from it, the vector's
  whole entry 508 to 559 cycles a bulk IN packet and 674 to 779 a bulk
  OUT packet.
- **ENDPOINT ZERO UNDER A STORM** (letter `e`, ten runs): 21 852 to
  22 276 setup packets in 8 s, 262 to 352 requests abandoned in their
  data stage, 24 620 to 25 258 answers held for the next frame (the
  longest two vector entries), no stale answer, every answer whole on the
  host's side, the longest wait one tick of 1 ms.
- **RX_LEN AT A SETUP PACKET** read 0 or 1022, never the packet's length:
  the driver does not read it there.
- **NO CRC AFTER A SETUP PACKET**: at every setup packet's service the
  buffer's bytes 8 to 11 held the driver's own last store there (the
  device descriptor's bytes 8 to 11 after a GET_DESCRIPTOR), never the
  packet's CRC: the block's DMA writes a setup packet's eight bytes alone.

- **The second reception by the buffer register**, on an OUT with its
  number to itself: letter `v`'s drain and letter `y`'s echo carry it in
  the suite's turn with the host, ten runs a letter, no step failed.
- **A number that carries both directions** (`test_vx03_usbfs_shared`:
  the port's bulk IN on its OUT's number, the port's default): the bulk
  OUT shares its number with the IN, one half of its slot with the
  buffer register held for the IN, one credit armed; letter `a` ten runs,
  and a turn with the host of three runs a letter - `z` 27 verdicts, the
  echo byte-exact at 426 to 429 KB/s round trip, the counting stream in
  at 769 to 780 KB/s with no break.
- **The USB divider at one** (`test_vx03_usbfs48`: the PLL at 48 MHz,
  USBPRE /1): letter `a` ten runs, the host configuring the device in
  some 0.6 s, and a turn with the host of three runs a letter - the echo
  byte-exact at 327 to 330 KB/s round trip, the stream in at 698 to 723
  KB/s with no break.

## Not covered yet

Driver gaps, each with its reason:

- **The host half of the chapter (23.2.3), OTG's SRP and HNP**: brio has
  no host side, and the OTG registers are the CH32V305's and CH32V307's.
- **The double buffer, the automatic toggle, a double-buffered IN,
  isochronous endpoints**: declined above; a class that streams would
  bring the last two.
- **Endpoints 8 to 15**, which 23.2.2 maps onto the registers of 1 to 7:
  a number above 7 would share the resources of the one it maps onto.
- **Low speed and the 1-wire mode**: a full-speed device on two wires.
- **The suspend's low-power half**: the bus-master count is the
  attachment's; a meter would say what a suspended controller lets the
  core sleep through.

Implemented but not bench-verified, each with what would measure it:

- **The CH32V203's USBFS** (PB6/PB7): the suite builds for the two
  CH32V303 boards alone, and no board of the bench wires a CH32V203's
  PB6/PB7 to a USB connector; such a board, and the suite's `boards` line
  naming it, would judge it.
- **Endpoint zero's hand-over on silicon**, two readings no probe has
  measured: that SIE_FREE reads busy once a data packet's SYNC is taken
  (the floor's reading and the guard of the idle way; a probe's trace of
  the bit against a setup packet's token would settle it - letter `e`'s
  storm, every answer whole, is evidence and not that measurement), and
  that the start-of-frame interrupt of INT_EN bit 7 - a transfer with
  token 01, the flag the automatic pause is written on (23.2.1.1), one a
  frame in the bench findings below - wakes every hold (letter `f`
  counts the frames, letter `e` judges every hold ended). Letter `e`
  cannot make a setup packet land inside the look's own path: some 40
  cycles, run tens of microseconds after the setup packet it answers,
  while a Linux host's next setup packet follows a cancelled request by a
  millisecond at least.
- **The drain of `deconfigure_endpoints()` on SIE_FREE**: no host here
  sends SET_CONFIGURATION with a bulk packet in flight.
- **The bus's 12 MHz floor** (`usbfs_min_hclk_hz`) and the rungs below it
  were measured with the driver this one replaced; this driver refuses
  anything under the look's 29 MHz, so no image of it can re-measure them
  - they stand as the block's facts, under the floor `init()` holds.
- **The automatic pause with this driver's vector**: letter `b` judges the
  block's side (the status byte standing, the stream unbroken over a
  vector held 20 ms); the pass's own handling of the flag it holds is
  judged only through the letters that carry data, and a letter that
  holds the pass across a pause while data flows, the bytes and the
  status judged together, would measure it.
