# USB device controller (CH32V203)

This document is for a programmer who wants a CH32V203 to appear to a
host computer as a USB device on the chip's own connector: in practice a
serial port, a console or a byte transport, which a Linux host binds to
its own cdc-acm driver with nothing installed. It covers the part's USB
device controller (RM ch. 21, USBD), which the CH32V303 has not got (that
part's one full-speed controller is [usbfs.md](usbfs.md)'s). The driver,
`Usbd<pma_bytes>`, is a monostate (a type with only static members, used
without an object: one block, one set of state) that moves packets and
nothing above them: it realizes the endpoint controller contract of
[design/usb.md](../design/usb.md) for the active-object device of
[util/usb/usb_device.hpp](../../brio/util/usb/usb_device.hpp)
(`UsbControlPlane`, an active object - a component of the program with its
own event queue, served by the kernel), and the CDC port of
[util/usb/cdc_port.hpp](../../brio/util/usb/cdc_port.hpp) (`UsbCdcPort`)
is the serial port over it, a byte transport whose writes never wait on
the host, so `print` and a `LineReader` run over it.

The smallest use, an excerpt of the program under "How to use it" with
the descriptors' bytes left out; it assumes the includes, `P` (the
platform) and `SysClock`, and a `Console` active object that takes the
attach's answer:

```cpp
using Usb = brio::Usbd<>;                                    // 384 bytes of packet memory, CAN-safe
using Serial = brio::UsbCdcPort<Usb, P, 0, 1, 2, 256, 256, 3>; // bulk OUT 2, bulk IN 3
using Device = brio::UsbControlPlane<Usb, P, SysClock, Descriptors, Serial>;
BRIO_CH32_VECTOR(usb_lp_can1_rx0_handler) {
    if (Device::isr().of<Serial>().rx) { brio::post<SerialLines>(brio::RxActivity{}); }
}
// in Console's initial transition: ask for the bus; the answer comes as an event
(void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
// main(): brio::Tenuto<P, Device, Console, SerialLines>::run();   // the device first
```

**The prerequisite that decides correctness: the device is an active
object listed first in the kernel's pack, and no dispatch of the program
runs anywhere near 50 ms** - the host's requests are answered in the
device's dispatch, while the controller answers the host NAK, and USB 2.0
gives a device 50 ms for SET_ADDRESS and a request with no data stage
(9.2.6.3, 9.2.6.4). The controller's vector is bound to the device's
`isr()` (or `isr_without_edges()`), and nothing else of the controller is
the program's: the device brings the block up, raises and drops the
pull-up and puts the block back in reset, in its dispatch. Two more facts
of this part a program must know: the 48 MHz the block needs comes from
a PLL at 48, 96 or 144 MHz on the board's crystal (an HSI-rooted tree
runs too far off for full speed), and HCLK must stay at 30 MHz or more
- 24 for the bus, raised to 30 by endpoint zero's hand-over - while the
device is attached ("What the silicon does").

The terms of the contract (an endpoint *armed*, a *credit*, the *drop
instant*, the *cold line*, the *hand-over* of endpoint zero) are
[design/usb.md](../design/usb.md)'s; this page says what this block makes
of each.

## Documents of record

The CH32FV2x_V3xRM reference manual V2.3, chapter 21 whole - one manual
covers four families and what this page states is the CH32V20x_D6
class's (a device class is the manual's grouping of parts; this stratum
spans three, the CH32V20x_D6, the CH32V20x_D8 and the CH32V30x_D8), every
part up to the CH32V203C8 - with 21.2.1 for the packet memory it shares
with the CAN, 21.2.2 for the wake from power-down, the transactions and
the control transfer, 21.2.3 for the double buffer, 21.2.4 for the
suspend and wake process, 21.3 for the registers; 33.1 and 33.2.1 for the
pull-up, which lives outside the chapter; 3.2 and 3.4.10 for the resets
and their flags, and 2.4.2 for the Standby flag (the boot cause,
[reset.hpp](../../brio/ch32vx03/reset.hpp)); the datasheet CH32V203DS0 V2.8 table 2-1 for
which parts carry the block and its pin tables for the pads; the QingKe
V4 manual V1.1, 3.1 and 3.2, for the PFIC the line guard and the pend
use; USB 2.0 7.1.7.3, 7.1.18, 8.4.1, 9.2.6 and 9.4.5 for the figures the
contract uses; and [../design/usb.md](../design/usb.md) for the contract
this driver realizes. Driver:
[brio/ch32vx03/usb.hpp](../../brio/ch32vx03/usb.hpp) (`Usbd`), with the
device [util/usb/usb_device.hpp](../../brio/util/usb/usb_device.hpp) and
the port [util/usb/cdc_port.hpp](../../brio/util/usb/cdc_port.hpp) above
it, the clock tree of [clock.md](clock.md) feeding it and
[sleep.md](sleep.md)'s count of bus masters keeping the core awake for
it. Reference suite: `test_vx03_usb` (a suite's letter is one command key
of its console and the group of verdicts it runs; `z` runs `a`, `u`, `o`
and `c`, which want a host at the connector and no action of it; the
other letters, which want the bench's host script at the host's end, are
run by name), the console on the probe's UART and the board's own
connector under test.

## What the silicon does

### ST's controller under other names

Eight endpoint registers whose status fields are toggles, a control
register and a status register, a device address, a frame counter, the
table offset, and a packet memory the CPU and the engine share and the
program lays out itself. Nothing here is the Synopsys core of the
STM32F4 and nothing is the RP2040's. The STM32H5's block descends from
the same design and is not its twin - a 2048-byte packet memory of 32-bit
words, 32-bit endpoint registers with a host half, the pull-up its own
([../stm32h5/usb.md](../stm32h5/usb.md)) - so no IP stratum holds the two:
an IP stratum is born at the second family whose register description is
identical, and this engine is written from WCH's chapter.

The part table says which packages have it
([parts/](../../brio/ch32vx03/parts/), `device::has_usbd`): every one
of the nine but the CH32V203F8, whose TSSOP20 bonds neither PA11 nor
PA12. A part without it refuses the driver's verbs at compile time. The
host/device controller of chapter 23 - the CH32V303's one full-speed
controller - is another peripheral with a page of its own,
[usbfs.md](usbfs.md).

### The packet memory is 512 bytes seen through a 32-bit window

Each 16-bit word of the shared memory occupies four bytes of the CPU's
address space, so the PMA byte offset `o` is at 0x40006000 + 2*o and
nothing wider than a halfword may be stored there. The first 64 bytes
hold the buffer description table - eight entries of four halfwords,
the transmit address and count and the receive address and count of
each endpoint - and this driver puts it at offset zero and hands
buffers out above it, in the order the classes claim their endpoints.

COUNTn_RX is two fields in one halfword, which is the sharpest of the
small edges here: the program writes the buffer's size into it as a
block count (blocks of two up to 62 bytes, of thirty-two from 64 up)
and the hardware writes the received count into the same halfword. An
endpoint left as the hardware leaves it can have no size any more -
measured: an endpoint armed without the field rewritten acknowledged the
next packet and stored none of it, the count arriving in an otherwise
untouched memory - so the driver writes the size back at every
reception's service, after it has read the count and copied the bytes
and BEFORE it clears the completion flag: while CTR_RX stands nothing can
land in that buffer (a data endpoint's completion leaves STAT_RX at NAK,
21.2.2 (3); endpoint zero discards a SETUP while it stands, 21.2.2 (4)),
so the size is never written over the count of a packet that arrived
since, and arming a reception is then the status's store alone.

### And the memory is shared with the CAN controller

Per 21.2.1, when the CAN controller is used its filter table takes the
top 128 bytes of the 512 and the USB keeps the low 384. Whether CAN is
in use is not a fact this file can see, so it is a parameter and not a
guess: `Usbd<>` budgets 384 bytes and refuses the endpoint that would
not fit, and a program with no CAN says `Usbd<512>` and gets the rest.
A CDC ACM port spends 328 of them - the table's 64, endpoint zero's two
buffers of 64, the notification's 8 and the bulk pair's two of 64 - and
`fits()` counts the same sum at compile time, so a configuration the
budget cannot lay out does not build (`usbd_fit()`).

### The status fields are written by XOR

STAT_RX, STAT_TX, DTOG_RX and DTOG_TX of an endpoint register are
"write 1 to INVERT, write 0 to leave" (21.3.6), while CTR_RX and CTR_TX
in the same register are "write 0 to clear, write 1 to leave". No field
of that register can therefore be stored directly: every write computes
the XOR that lands on the value it wants and puts ones in the two
completion flags it must not disturb. The status register ISTR is the
third convention again - read-and-write-zero, so a flag is cleared by
storing a word with a zero in that one bit and ones everywhere else -
and its CTR bit is not clearable there at all: it stands until the
endpoint's own flag falls.

The endpoint type codes are the chapter's and not the descriptor's
(bulk is 00 here and 10 on the wire), which is a translation the driver
owns so that nothing above it has to know.

### The toggles outlive a bus reset, and a halt's release is the driver's

The two DTOG bits survive a bus reset and a new configuration on this
silicon - measured: a reconnect after an odd count of packets left
DTOG_RX at DATA1, and the host's first packet of the new configuration,
sent as DATA0, was acknowledged and dropped as a repeat. USB 2.0 9.4.5
gives every configured endpoint DATA0, so `configure_endpoint()` writes
the direction's toggle back to zero (the bit written as it reads, which
inverts a one).

A host's CLEAR_FEATURE(ENDPOINT_HALT) asks the same of every endpoint it
names, halted or not, and the block moves a status between the read a
store is computed from and the store itself only by ending a transaction
(VALID to NAK, the toggle flipped, 21.2.2). So `stall(address, false)`
touches the status only from STALL, which no transaction moves: there it
writes back what the halt replaced - a packet armed for an IN is offered
again, never having been taken; a reception is granted again when the
class holds a credit - with the toggle at DATA0, in one store
(`usbd_release_tx()`, `usbd_release_rx()`, checked against the register's
own rule in the family fixture). From any other status it writes the
toggle alone, the status's bits zero, so a transaction that ends between
the read and the store keeps the NAK it left. A transaction the block
took before the halt's own store ends after it and writes NAK over
STALL; the driver keeps the halt beside the register and the completion's
service writes STALL again. Endpoint zero's halt is taken and not acted
on (the device's rule, [../design/usb.md](../design/usb.md)).

`deconfigure_endpoints()`, the device's answer to a bus reset and to a
configuration taken away or repeated, disables every data endpoint and
reads its status back until it is: a register found enabled may have a
transaction under way, which would end on a register already laid out
for the next configuration, so it keeps its fields until the longest
full-speed transaction (62 us) has passed, waited out at the next claim
or ended by the late completion's own service. A bus reset ends every
transaction, so nothing drains past one.

### The pads are GPIO pads, and that is nowhere in the chapter

D- and D+ are PA11 and PA12, and the block reaches them through port A.
With that port's clock closed - which is how it comes out of reset -
the pull-up still works, because the pull-up is not in this block
either: it is EXTEN_CTR's bit 1 (33.2.1). So a program that opened only
the USB's own gate presents a device to the host and then fails every
packet. Measured that way: the SETUP counted but its first halfword
never stored, sixteen packet-memory overflows in one attempt, the host
giving up with a protocol error. WCH's own `USB_Port_Set()` opens port
A's clock and leaves the two pads floating inputs before it touches the
pull-up, and `init()` does the same.

### One clock rate, and it is the tree's business

The controller wants 48 MHz exactly, and RCC's USBPRE divides the PLL
by 1, 2 or 3 to make it - so only a PLL at 48, 96 or 144 MHz can feed
it, the divider is programmed before the USB gate is ever opened
(3.4.2's order), and `init()` refuses at compile time a tree that
cannot ([clock.md](clock.md)). It refuses a dynamic clock at compile
time too: the driver follows no clock round, and a round under a configured
device would stop the 48 MHz it runs on under live transfers. Its one
wait, a transaction's length before a register is reused, therefore
counts at a rate that cannot move; with the STK stopped it is a loop of
register reads instead, at least as long, never skipped. Full speed wants that 48 MHz within 2500
ppm, and every HSI-rooted tree measured on the CH32V203C8T6 runs four
tenths of a per cent fast (the clock chapter) - nearly twice the allowance - so a
program with a USB takes its PLL from a crystal.

### The core must not sleep while the controller works

Measured, and the manual says the opposite: 2.4's table gives Sleep as
"core clock off, no effect on other clocks" and its prose as "the core
stops running and all peripherals are still running". With the core in
WFI or in the platform's WFE idle this controller cannot reach its
packet memory. An armed bulk endpoint receives nothing - the host's
bytes are lost and the overflow counter climbs one per attempt - and an
enumeration never gets past its first control transfer: the SETUP is
taken and answered, the host acknowledges the data, and the status
stage dies with an overflow. The same image with a loop that only
steps enumerates, configures and carries bytes with not one overflow.

It is not the USB's alone and it is not this driver's doing. In a sleep
of any depth here no bus master but the core gets a cycle: a
memory-to-memory DMA started just before a sleep moves the handful of
items already in its pipeline and then nothing until the core wakes,
while the clocks keep running (the timers and the core's own counter
count the whole sleep). The controller's reach into its packet memory
is such an access, which is why a transfer with a payload fails and one
without - SET_ADDRESS - passes.

No mitigation short of staying awake works, and they were measured one
by one: unmasking the overflow interrupt wakes the core but the packet
is already gone and the host does not retry a failed bulk burst;
staying awake for ten or a hundred milliseconds after an overflow
recovers nothing of the burst in flight; holding the endpoint at NAK
across the sleep still overflows; re-validating the endpoint finds it
valid. What does work is not sleeping and dividing HCLK instead: the
device enumerates and carries its four kilobytes with HCLK at 96, at 48
and at 24 MHz with the USB clock at 48, and fails at 12 MHz with the
sleeping case's own signature. So 24 MHz is the bus's floor
(`usbd_min_hclk_hz`), endpoint zero's hand-over raises it to 30
(`usbd_hclk_floor_hz`, "Endpoint zero at a setup packet"), `init()`
refuses a slower tree at compile time, and what the program gives up on
this family is not throughput but sleep.

The vendor's own example fails the same way, which is what settles
whose finding this is: the EVT's SimulateCDC, built with WCH's compiler
and flags and unchanged but for one `wfi` at the end of its loop, never
reaches CONFIGURED - SET_ADDRESS gets through, the descriptor reads do
not, the overflow counted 18 to 26 times - and its own `__WFE()` fails
the same while a busy-wait of the same length works. A variant that
sleeps only once configured loses every one of the 4096 bytes the host
writes, and the loss happens with the core woken at least once per USB
frame, so it is neither the depth nor the length of the sleep. There is
no errata sheet for this family, and the absence of an erratum is
evidence of nothing.

And so it is a mechanism and not an instruction to the programmer. An
attached controller counts itself one bus master
([bus_activity.hpp](../../brio/ch32vx03/bus_activity.hpp)), the
platform's `idle()` does not sleep while that count stands and a sleep
site refuses to arm over it ([sleep.md](sleep.md)). `connect()` (with `release()`) is
where the count is taken and given back - from the pull-up to the
detach, deliberately, and not from the first packet to the suspend -
so a program with a USB may drive the kernel any way it likes, its
idle path included, and what decides is the silicon's own state.

### An overflow costs the endpoint its buffer, and the driver gives it back

COUNTn_RX once more, and this is its sharpest face. A reception that
completes writes its length into the low ten bits and leaves the size
above them standing - measured 0x8440 where a 64-byte buffer's encoding
is 0x8400 and the packet was 64 bytes. A reception that overflows does
not: the size field comes back zero and the halfword reads as the bare
count, 0x0040 (measured over the debug port on an endpoint that had
just lost a packet). And because the packet never completed, no CTR_RX
is raised and no layer above ever arms that endpoint again: it stays
VALID over a buffer that now says zero blocks, so every packet after it
overflows too. Measured, before the driver answered it: an endpoint
left alone after one overflow took 64 bytes in 200 ms where a healthy
one takes ninety thousand, and the overflow counter climbed for as long
as the host kept sending.

So the packet-memory overflow is not a flag this driver only counts.
`take_events()` writes the size encoding back on every claimed receiver
whose size field reads zero and that has no reception standing, whatever
its status: endpoint zero takes a SETUP in every state (RM 21.2.2 (4)),
STALL included, which the stack leaves it in after every request it
refuses, and a data endpoint halted over a zero size would overflow at
its release. The field is read before it is written, so a receiver whose
size stands is never written, and a packet completing between the look
and the store keeps the count it wrote there. The service drops a
reception that completed over a zero size field - the buffer then holds
what the block did not write, the previous packet's bytes - and reports
it to the class as a packet lost after the host was told it arrived
(the contract's `out_lost`: the port marks a gap in its received stream).
Both repairs are counted (`tallies()`: `rx_repairs`, `rx_dropped`), and
the port is a port again the moment the cause stops.

What the host's packets meet while the core sleeps is measured with
letter `d`'s numbered pour (32-bit little-endian words in whole 64-byte
packets; the bus carries 19 full-speed bulk packets a frame at most,
24.3 MB in the pour's 20 s, 6.1 million words, so the count never wraps
in a run). Across the sleep the words jump forward by whole packets with
no gap the device can see: 7,374 to 7,438 packets in ten runs, about
474 KB, the host's whole output during the 0.5 s sleep at the 958 KB/s
the drain runs at - and the block's overflow count under the sleep is
the same number to within 0 to 3, one overflow a lost packet. The loss
comes in one to thirteen pieces a run, all inside the bytes the ring held at
the wake or at their end: the core wakes at every tick of the sleep's
loop and turns the kernel, and a few packets are stored between the lost
stretches. That count is the
evidence for what the block answered, an inference and not a
measurement on the wire: RM 21.3.2 says the host retransmits a packet
the block did not acknowledge, and a host controller retries a bulk OUT
that met no handshake (USB 2.0 8.5.2; an xHCI gives a transaction three
tries), which would show about three overflows for each packet given up;
one overflow a packet, at a pace that never broke, says the block
acknowledged each packet it could not store, and the host went on to
the next. That the host does not retry a failed bulk burst under the
vendor's example (above) fits it. Letter `d` counts those jumps and
prints the first and the last, and fails a word that repeats or goes
back - a packet handed on twice, or stale -, a jump that is not whole
packets, and any jump with no gap past the first byte after those held
at the wake (a silent drop while awake).

### A starved block can write over its own buffer table

The size field is not all a starvation takes. A dump of the buffer table
(BTABLE 0, packet-memory offsets 0 to 63) and of the endpoint registers
after each of thirty runs of letter `d` - the core in a bare WFI under
the host's pour, some 7,500 overflows a run - read clean for eleven runs.
From the twelfth on, every address field the driver had written
(endpoint zero's ADDR0_TX and ADDR0_RX, the bulk IN's and the
notification IN's ADDRn_TX, the bulk OUT's ADDRn_RX) and both transmit
counts held the host's bytes, an ascending counter; the two receive
counts read right only because the service writes the size back at every
reception it serves. The bytes say how. Offsets 20 to 63 read 0xC0 plus the offset: one
packet whose first byte is 0xC0, written at offset 0, over the table.
Offsets 0 to 19 read 0xEC plus the offset: the host's retry of the same
packet, written at 0x1D4 - the bulk OUT's damaged ADDRn_RX, 0xD5D4, taken
to the memory's nine address bits - 44 bytes up to the memory's end and
the last 20 wrapped over its start. The dumps after it show further
packets laid over the table the same way.

So a block kept from its packet memory can write a received packet into
the buffer table, and a later, ordinary, acknowledged reception then
lands wherever a damaged ADDRn_RX points, wrapping at 512 bytes; the
service, reading the packet from its own copy of the address, handed on
what the buffer held before as the packet. An IN would go out from
whatever ADDRn_TX and COUNTn_TX then read - the manual's consequence (the
block sends from the address and count of the entry, RM 21.2.2), not a
measurement. Nothing laid the table out again until a bus reset. What inside the block chooses offset 0 is not
known. The damage came once in twelve runs and once in twenty: about one
overflow in 90,000 to 150,000.

What the driver does about it:

- **It restores the whole table whenever PMAOVR stands.** The driver
  keeps an image of every field it writes - ADDRn_TX and COUNTn_TX of
  endpoint zero and of every claimed transmitter, ADDRn_RX and the size
  code of every claimed receiver - and `take_events()` checks the table
  against it before it serves any completion: a completion is served
  only in a turn that finds no overflow standing. ADDRn_TX, COUNTn_TX and
  ADDRn_RX are the program's fields, which the block only reads (RM
  21.3.7 to 21.3.9), so any that differs is damage and is written back -
  the whole halfword, since the damaged dumps held the pour's bytes even
  in COUNTn_TX's bits 10 to 15, which 21.3.8 calls reserved and read as
  zero. A receive size read zero with no reception standing is the
  ordinary overflow of the section above, written back; a size read
  nonzero and unlike the image's is damage, written back too. Under a
  reception standing the receive count stays the service's.
- **It checks each entry where it is used**, for damage no walk has seen
  (one that lands after the walk, the block still writing): the service
  of a reception reads its ADDRn_RX, and with the size field it reads
  anyway compares both with the image - one that differs landed
  elsewhere, and is dropped; `submit_in()` reads ADDRn_TX and the
  previous packet's COUNTn_TX before it writes anything, and a difference
  goes to the repair (a cold tail call) before the packet is laid down, so
  it goes from its own buffer. Each that finds damage runs the whole
  check. One damage counts once (`table_repairs`): a reception on a
  receiver a walk has marked, whose ADDRn_RX reads right, is dropped
  without a second walk (its size field alone is what that walk counted);
  an ADDRn_RX that reads wrong was damaged after the walk, and is walked
  again.
- **It drops what it cannot vouch for.** When damage is found, every
  claimed receiver has its next completion dropped, whatever its status:
  one VALID or with a completion standing may hold, or be in the middle
  of, a packet the block wrote elsewhere, endpoint zero takes a SETUP in
  every state, and a halted or NAK receiver may have a transaction in
  flight the walk cannot see. The simple rule costs one good packet a
  receiver after a damage, which only a starvation reaches. On a data
  endpoint the drop is the `out_lost` of the section above. On endpoint
  zero the SETUP or the data stage is not parsed and both directions are
  stalled, as for a SETUP whose count is not 8, so the host's request
  fails at once instead of being answered from stale bytes; and since the
  stack never heard of that SETUP and may still answer the request it
  abandoned, every hand-over of endpoint zero (an offer, a reception, a
  stall) answers `overtaken` until the next SETUP is served or a bus
  reset comes - no late answer can turn the stall into an offer.
- **A bus reset over a standing reception on endpoint zero** reads
  ADDR0_RX before it lays the endpoint out again: one that differs means
  the reception landed elsewhere, and it is dropped and the damage
  counted. It is compared, not dropped outright, because a bus reset and
  the first SETUP after it both standing is an ordinary enumeration's
  race ("Endpoint zero at a setup packet"), and that request would
  otherwise stall each time the race is met.

What the repair cannot vouch for: an IN whose entry the check wrote back
(its last packet went from what the entry read then, and when the damage
came is unknown), or armed or completed across the damage - VALID at the
check, its completion standing, or held by a halt for its release - may
have carried bytes from the wrong place, or bytes the block laid over its
buffer. The
driver keeps no copy of a packet it has handed to the packet memory (one
would put a second 64-byte copy into every IN's path), so such a packet
goes as it is; `in_unvouched` counts the transmitters each finding of
damage names - one each, whether or not a packet went - not packets.
Nor can the driver see a buffer's bytes change: a reception standing
unserved whose buffer a misdirected packet of another endpoint
overwrites is handed on as it then reads. It takes the vector held off
for a packet's time with that reception standing, and a damaged address
pointing into its buffer. `table_intact()` compares
the table with the image without writing: letter `d` judges it after the
wake, and judges every word it drains against the host's numbering; letter `k`
damages the table by hand one address at a time, each met by the one
detector that finds it - a SETUP's own entry (and endpoint zero's hold,
tried and ended), a bulk chunk's own entry, `submit_in()`'s check - so
each runs on every run. It does not stage the walk an overflow runs over
a damaged table (an overflow needs a block starved of its packet memory,
letter `d`'s bare WFI, whose timing no letter controls) or the bus
reset's compare (a reset landing while a SETUP stands in a damaged buffer
is a race of microseconds no host program can aim at). A re-enumeration - the
pull-up dropped and raised - is not the recovery: the verbs that move the
pull-up are the device's dispatch's, and the host would lose the port.

No program on the platform's idle reaches the starvation: the idle does
not sleep while the bus-master count is held, a sleep site refuses to arm
over it, and `init()` refuses an HCLK under the floor. The repair is
defence in depth.

### The suspend is a handshake, and the wake-up is its answer

21.2.4 asks the program to answer the bus going idle by putting the
module in suspend itself: FSUSP shields the detector, which would
otherwise raise the flag again for as long as the bus stays idle, and
LPMODE is the low-power half beside it. The wake-up is what makes that
mandatory and not a courtesy: the condition for WKUP is a wake-up
signal reaching a suspended module, so a program that reports the
suspend and leaves the block running never hears the resume. Measured
that way before the driver kept the handshake: the suspend counted, the
host's resume never, over twenty seconds of a bus carrying frames
again. With FSUSP set on the event and cleared on the wake-up, both are
counted and the port is configured and carrying frames on the other
side. A bus reset ends any suspend too, so the reset path clears FSUSP
before it lays the endpoints out again.

### Two vectors, and this driver uses one

The low-priority line (interrupt 36, shared with the CAN's receive
FIFO 0) carries every event of a single-buffered device: the bus
reset, the completions, suspend and resume, the errors and the
overflow. The high-priority one (35, shared with the CAN's transmit)
belongs to double-buffered and isochronous endpoints, which this driver
does not offer, so it is never enabled. A third line, the wake-up
(58), is EXTI line 18's - the path that would bring the core out of a
low-power mode on bus activity, which this driver does not use either.

A bus reset is taken literally by this block: the endpoint registers,
the address and the table offset are all back at their reset values,
so the control endpoint must be laid out again before the host's first
SETUP, which follows within microseconds. The driver does it in the
vector (`take_events()`), before any completion, and guards the one case
that would ruin it - a reception
already standing in the buffer, whose length would be destroyed by
rewriting the size field over it (measured with the handler held at a
breakpoint: the reset and the first SETUP can both be pending when it
finally runs, and a SETUP of length zero is a request the device can
only stall).

### Endpoint zero at a setup packet

When the block receives a SETUP it acknowledges and takes it whatever
STAT_RX and DTOG_RX say, sets both toggles to DATA1 and BOTH statuses to
NAK (21.2.2 (4)); while that SETUP's CTR_RX stands unserved it discards a
second SETUP with no handshake, and the host sends it again. So the block
withdraws whatever endpoint zero had offered, and its stall, in the
instant it takes the setup packet - an offer of a request the host has
abandoned never outlives the next setup packet - and a bus reset
disables every endpoint (21.2.2 (3)). The contract's withdraw verbs
therefore do nothing here (`withdraw_control()`, and
`withdraw_if_overtaken()` answering false). (21.3.6's EPTYPE note says a
SETUP that finds STAT_RX at NAK is not answered. Every request after an
enumeration's first lands on the NAK the previous request's completion
left, so the suite's first letter decides it on every run; the function
description, the ST lineage the block comes from and the driver follow
21.2.2.)

What remains is the toggle fields' own race. A hand-over - an offer or a
stall on endpoint zero - is a store computed from a read of USBD_EPR0, and
a SETUP that lands between the two has set the statuses to NAK, which the
store, computed for the statuses before it, inverts into VALID or STALL:
the abandoned request's answer standing over the new one. So
`submit_in(0)`, `submit_out(0)` and `stall_control()` read EPR0, answer
`overtaken` if a setup packet stands unserved (CTR_RX with SETUP), make
the store, read EPR0 again and, when a setup packet stands now, bring both
statuses back to NAK from that second read and answer `overtaken`. No
other SETUP can land after the second read (the block discards one while
that CTR_RX stands), and the block can act on the host's next token no
sooner than 29 bit times after the setup packet's handshake ends - the
inter-packet gap measured from its end-of-packet's SE0-to-J edge (USB 2.0
7.1.18.1) and the token's SYNC, PID, address and endpoint (8.4.1) -
2410 ns at the fastest rate full speed allows (7.1.11; `usb_host_gap_ns`,
the most conservative reading: to the token's CRC it is 34 bit times, to
its last SE0 36). The hand-over closes the race
when its window, from the first read to the corrective store, is shorter
than that. The release listing counts the longest path at 24
instructions, no taken branch and four EPR0 accesses
(`usbd_handover_longest`), every constant the stores need in a register
before the first read; the cost model of `usbd_path_cycles()` - two
HCLK cycles an instruction, two more a taken branch, and an access over
the PB1 bridge at four HCLK cycles and two of PCLK1 - makes that 80
cycles at the bench's 96 MHz (834 ns, PCLK1 at half HCLK) and 72 below
72 MHz (PCLK1 at HCLK): 2400 ns at 30 MHz, 2483 ns at 29. So the window
closes from 30 MHz up, six above the block's 24 MHz bus floor, and
`init()` refuses at compile time a clock type below `usbd_hclk_floor_hz`,
the higher of the two floors (30 MHz) - a
hand-written tree is the only one that reaches below it, every PLL tree
of the family running HCLK at 48 MHz or more. The packet's copy into the packet memory
and its count come before the first read, outside the window, and
endpoint zero's transmit and receive buffers are apart, so a SETUP never
lands over the copy. Letter `c` times the empty packet's and the stall's
paths and judges the slowest of 64 runs under the model's figure for each.

## What the silicon offers that bears on cost

| offer | taken? | why |
|---|---|---|
| The packet memory, a halfword through a 32-bit window | taken, the one way in | a 64-byte packet is 32 halfword accesses each way; the driver's copies walk a pointer two halfwords of address a halfword |
| Double-buffered bulk (21.2.3.1, table 21-2) | declined | it makes a register one-way, so the CDC port's bulk pair would need two numbers, and its second buffer takes the port's layout from 328 to 392 bytes, past the 384 CAN leaves; the second credit of a single buffer is taken instead |
| Two credits on a single-buffered OUT | taken (`out_slots` 2) | the service grants the class's second credit as soon as the packet is in the driver's copy, so the host's next OUT meets a NAK only for the service's copy, not for the class's work |
| A double-buffered IN | declined | the contract hands a controller one IN packet at a time (`in_slots` 1) |
| The high-priority line (35) | declined | it carries only double-buffered and isochronous completions, neither taken |
| The wake-up line (EXTI 18, vector 42 by 21.2.4) | declined | WKUP on the low-priority line reports the resume; the core never sleeps while attached |
| SOF and ESOF interrupts | declined | a thousand interrupts a second for a frame number FNR holds anyway |
| STATUS_OUT (EP_KIND on endpoint zero) | declined | the contract does not tell the controller which stage the device is in |
| LPMODE, the suspend's low-power half | declined | the bus-master count is the attachment's; what a suspended module lets the program sleep through is a question for a meter |
| DMA | none | the block has none |

## Types and verbs

`Usbd<pma_bytes>` (the header's comments are the reference): the
constants of the contract - `out_slots` 2, `in_slots` 1,
`address_before_status` false (the address written after its status
stage, which travels at the old one), `min_detach_ms` 100, both sleep
ceilings `SleepDepth::none` - and `fits()`, the compile-time verdict on
the configuration descriptor (`usbd_fit()`: numbers 1 to 7, bulk or
interrupt, packets of 64 bytes at most, one type per number, the buffers
inside the budget); the device's lifecycle verbs `init<P>()`,
`release<P>()`, `connect<P>()`, `line_down<P>()` and `LineGuard`; the
vector's verbs; the readbacks a suite reads (`pulled_up()`,
`buffer_used()`, `out_armed()`, `count_rx()`, `table_intact()`,
`inject_table_fault()` (a suite's fault, never a program's),
`tallies()`, the hand-over's window `handover_window_ns<Clock>()`).
`UsbdTallies` holds the block's six counters (Tally: 16 bits, one writer,
wrapping, never cleared): bus errors, overflows, size repairs, receptions
dropped (over a wiped size, landed outside their buffer, or the first
after a damaged table), damages of the buffer table found, and the
transmitters a damage left unverified (one each a finding: an entry
written back, or a packet armed, completing or held across it).

The register numbers the driver gives the endpoints are their endpoint
numbers, 1 to 7, both directions of a number sharing its register; the
packet memory is handed out in claim order above the table and endpoint
zero's two buffers, and laid out again at every configuration.

**The line guard.** `connect()` runs inside the controller's
`LineGuard`, the scope inside which the vector cannot run and at whose
end a vector left pending runs before the next instruction. On this core
it masks every interrupt, not the block's line alone: a store into the
line's PFIC_IRER lets an interrupt already on its way through up to
three instructions later, and a `fence.i` does not stop it (measured,
[platform.md](platform.md), letter n), while the `csrrci` on mstatus.MIE
keeps a pending interrupt out from the next instruction on. Its end is
the `csrsi` and a `fence.i`, inferred to take a pending vector at once
from two measurements of [platform.md](platform.md) (two instructions
retire behind a bare `csrsi`, none behind a `fence.i` after a pend's
store) - the pair itself is first judged by letter `v`, whose 32 writes
from idle must each find the pass they asked for served inside the
guard (`unpassed` 0; [qingke/pfic.hpp](../../brio/qingke/pfic.hpp)'s
`ExactInterruptGuard`).
The scopes are a few register accesses long. `pend()` is the PFIC's
pending-set store, posted: the vector runs up to three instructions
after it, which nothing of the contract waits for.

## The drop instant, the cold line and the boot cause

The pull-up is EXTEN_CTR.USBDPU (33.2.1), and EXTEN is reset by a system
reset and by nothing else (33.1): every reset, the pin's, a watchdog's,
the software's, and every power reset drop it, and the pad follows the
bit. The controller stamps the drop instant, in the device's kernel
ticks, where it clears the bit (`connect(false)`, `release()`), where
`init()` clears a bit nothing vouched for, and in `line_down()`, which the
device's `init()` calls after a warm boot: the bit cleared and the block
given a reset pulse at once, so the first attach waits the minimum detach
from that instant - later than the true drop, never earlier.

The cold line - the first raise after a cold boot made at once - is read
at the first call: a cold boot by `Reset::boot_cause()` AND the block's
bus clock found gated AND USBDPU found clear; an image a debugger loaded
and started without a reset finds the previous program's block and reads
warm. `Reset::boot_cause()` ([reset.hpp](../../brio/ch32vx03/reset.hpp)) is read by the
image's start, before any program code can clear a flag: RCC_RSTSCKR
keeps its flags through every system reset and a power reset puts it at
PORRSTF with PINRSTF (3.2, 3.4.10), so a watchdog's, the software's or a
low-power reset's flag names a warm reset after the last power reset;
PWR_CSR.SBF, unchanged across a Standby's exit (2.4.2), names that exit;
and a two-word mark in `.noinit` tells a power-on from a pin reset after
it that no run cleared. Only PORRSTF with the mark lost and no Standby
reads cold. An image without `reset.hpp` writes no mark and clears no
flag, so the next image reads a pin reset that ended it as cold; the
line was down for that image's whole run (only a program with a USB
driver raises it, and both drivers include `reset.hpp`), and one image
replaces another only by a reflash, the probe holding the core with the
line down for its erase and write - so the attach made at once follows a
detach the host has seen.

A detached device hears no bus reset. With the pull-up down the bus is
SE0, which a running transceiver takes for a reset; the device's detach
drops the pull-up and releases the block (its line disabled, the block in
reset, its clock gated) in one dispatch, and the device drops every
controller event outside a session
([usb_device.hpp](../../brio/util/usb/usb_device.hpp)), so the state read
after a detach stays `detached`, and nothing the bus does can move it.
Letter `o` judges it: after a 200 ms detached window with the kernel
turned, no reset counted, the pull-up down and the block's clock gated,
ten runs on the CH32V203C8T6.

The block has no VBUS input, so the report never carries the cable's
supply: a cable pulled from a board with its own supply ends no session
the device can see, the bus goes idle and the block reports a suspend 3
ms on (21.2.4), which closes the port.

## The cost

Counted by stepping the release image of `test_vx03_usb` (ch32v203c8-release
preset, WCH's gcc 15, `-Os`, rv32imac) through each path with an
instruction-set interpreter, the block's registers modelled as the
chapter describes them (EPRn's toggle and clear-on-zero store, ISTR's
CTR from the registers) and the rest of memory plain, a 64-byte packet
at each of the ring's three alignments: a word, a halfword, an odd byte
(an echo's packets land anywhere). Instructions, not cycles - letter `v`
measures the cycles on the bench. On this core no handler nests over
another, so a pass holds every other interrupt off for its whole length,
as the replaced stack's masked section did. The replaced stack's figures
were the vector's metered body with the body's own register saves
outside, and its masked section in `write_bulk()`, alignment-blind (its
copies went a byte at a time); so each row gives the device's pass
less its own frame (thirteen registers saved and restored and the stack
adjusted: 28 instructions), and, after the slash, the whole pass:

| path | word | halfword | odd byte | the stack this page replaced |
|---|---|---|---|---|
| one bulk IN completion, the next packet handed over from the ring | 485 / 513 | 536 / 564 | 536 / 564 | 824 |
| one bulk OUT completion, its 64 bytes into the ring at that alignment, the reception armed again | 618 / 646 | 713 / 741 | 713 / 741 | 780 |
| the 64-byte write from idle, what holds interrupts off: the pass its pend raises (the replaced stack: the masked section) | 352 / 380 | 403 / 431 | 403 / 431 | 438 |

The buffer table's guards are counted in the release listing instead of
stepped - each path traced through the listing before and after them -
and are in the rows: a turn's one test for a completion with no overflow
standing (one instruction more a turn, and the overflow's mask held in a
register for the pass, one more); the service of a reception, 11
instructions more (its entry's check, one register more saved and
restored); the service of an IN's completion, 2 more (that register);
`submit_in()`, 16 more (ADDRn_TX and COUNTn_TX read and compared, the
transmit count's image stored, three registers more saved and restored:
six of the sixteen). So 14 instructions on the bulk OUT row, 21 on the
bulk IN row, 18 on the write.

Every figure, the whole pass included, is below the replaced stack's at
every alignment. The copy into the packet memory reads the source one
aligned word a load: from a word boundary two words a turn give four
halfwords for eleven instructions, from any other boundary each word is
joined from two by two shifts, some three instructions a word more - a
halfword and an odd byte cost the same. The copy out of the packet
memory joins two halfwords into each word stored (122 instructions);
the port's copy into its ring is the runtime's `memcpy()`, which joins
words in registers for a ring position off a word, 95 instructions more
there. The program side of a write copies into the ring and pends the
vector, with interrupts open.

The bus's own figure, to hold them against: a full-speed bus carries at
most 19 bulk packets of 64 bytes a millisecond, one every 52.6 us.

The buffer table's guards on the hot path, under `usbd_path_cycles()`'s
model at 96 MHz (two cycles an instruction, two more a taken branch,
eight an access over the PB1 bridge):

| path | instructions more | taken branches | packet-memory reads | model cycles |
|---|---|---|---|---|
| a bulk OUT packet: the reception's check (ADDRn_RX read, the size field and the drop mark compared in one test) and the turn's | 14 | 1 | 1 | 38 |
| a bulk IN packet: `submit_in()`'s check (ADDRn_TX and COUNTn_TX) and the turn's | 21 | 1 | 2 | 60 |
| endpoint zero's empty packet (letter `c`'s offer path): `submit_in()`'s check and the hand-over's look at the hold | 18 | 1 | 2 | 54 |

Measured with the guards (letters `v` and `c`, ten runs): the vector's
whole entry 857 to 876 cycles a bulk IN packet and 1028 to 1134 a bulk
OUT packet, endpoint zero's empty packet offered in 145 cycles and the
stall in 58 - against 834 to 853, 1018 to 1120, 117 and 54 without them,
inside the model's 4 % on a bulk OUT entry and 8 % on a bulk IN entry.
The check of the whole table (`restore_table()`, 110 instructions in the
listing) runs only when damage may stand; one ordinary walk over the
suite's layout - endpoint zero and three claimed directions, nothing
found - executes 151 instructions and 12 accesses to the block.

## How to use it

A console over the port, the device first in the kernel, the Console
asking for the bus at its start - an excerpt, which assumes the includes,
`P`, `clock`, and the program's `Console` and `Lamp` active objects:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll, 48'000'000, 8'000'000>;   // the crystal: 2500 ppm
using Usb = brio::Usbd<>;                                    // 384 bytes: CAN keeps its 128
using Serial = brio::UsbCdcPort<Usb, P, 0, 1, 2, 256, 256, 3>;
struct Descriptors {
    static constexpr auto device =
        brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Serial::descriptor_bytes, Serial::interface_count), Serial::descriptors);
    static std::span<const uint8_t> string(uint8_t index);   // the language and the strings
};
using Device = brio::UsbControlPlane<Usb, P, SysClock, Descriptors, Serial>;   // fits() checked here
using SerialLines = brio::LineReader<Serial, P, Console, 80>;

BRIO_CH32_VECTOR(usb_lp_can1_rx0_handler) {          // interrupt 36, CAN1's receive FIFO 0 beside it
    if (Device::isr().of<Serial>().rx) { brio::post<SerialLines>(brio::RxActivity{}); }
}
// Console's initial transition:
(void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
// main():
(void)SysClock::init();
(void)brio::Ticker::init(clock);
brio::enable_interrupts();
brio::Tenuto<P, Device, Console, SerialLines, Lamp>::run();   // the device first
```

A write that finds the port closed (not configured, suspended, detached)
takes nothing and says so (`Taken`, `PrintOutcome`); a write on an open
port with a full ring takes what fits. A program with CAN keeps
`Usbd<>`; one without may give the USB the whole memory, `Usbd<512>`.

## Bench findings

The silicon's own findings, measured on a CH32V203C8T6 with the board's
USB-C in a Linux host, the core on the board's 8 MHz crystal through the
PLL at 96 MHz with the USB fed 48. They are facts of the block and stay
whatever stack runs on it.

- **THE PADS ARE PORT A'S.** With port A's clock shut the host still
  sees the device attach - the pull-up is EXTEN's - and then every
  packet fails: the SETUP counted, its first halfword never stored,
  sixteen overflows in one attempt, the host abandoning the enumeration
  with a protocol error.
- **THE SLEEP.** With the core in WFI or in the platform's WFE idle the
  controller loses the host's bytes and an enumeration dies in its first
  control transfer; the same image spinning enumerates, configures and
  carries data with not one overflow.
- **THE SAME UNDER THE VENDOR'S OWN CODE.** The EVT's SimulateCDC
  example, built with WCH's compiler and unchanged but for one `wfi` in
  its loop, never reaches CONFIGURED: SET_ADDRESS gets through, the
  descriptor reads do not, the overflow counted 18 to 26 times; its own
  `__WFE()` fails the same; a busy-wait of the same length works.
- **THE MITIGATIONS THAT DO NOT WORK**, each measured on that example:
  the overflow interrupt unmasked, ten and a hundred milliseconds awake
  after the overflow, the endpoint held at NAK across the sleep, the
  endpoint re-validated afterwards.
- **THE ONE THAT DOES: A SLOWER BUS.** The device enumerates and carries
  4096 bytes with HCLK at 96, 48 and 24 MHz and the USB clock at 48, and
  fails at 12 MHz with the sleeping case's own signature: the 24 MHz
  floor `init()` refuses below.
- **THE DEBUG MODULE'S KEEP-THE-CLOCKS-ALIVE BIT COULD NOT BE TRIED**: a
  `csrw` to CSR 0x7C0 from the running program resets the part.
- **THE TOGGLES OUTLIVE A RECONNECT.** A reconnect after an odd count of
  packets left DTOG_RX at DATA1, and the host's first packet of the new
  configuration was acknowledged and dropped as a repeat - which is why
  every claim writes DATA0.
- **THE SUSPEND IS A HANDSHAKE.** A module left running through a host's
  suspend never reported the resume; with FSUSP set at the event and
  cleared at the wake-up both are reported.
- **AN OVERFLOW WEDGES A RECEIVER.** A wedged endpoint's COUNTn_RX read
  the bare count 0x0040 over the debug port, the size field zero, where a
  completed reception leaves 0x8440; left alone it took 64 bytes in 200 ms
  where a healthy one takes ninety thousand.
- **A RECEIVER HELD AT NAK OVER A ZERO SIZE** overflows at every OUT the
  host retries at that NAK (150 overflows between each of fifteen prints,
  the endpoint NAK throughout, until it was armed); how its size got to
  zero is inferred and not established. The repair covers receivers at
  NAK.

Measured with this driver on the same board (the suite `test_vx03_usb`,
ten iterations of every letter):

- **THE SUITE.** Every letter green ten times of ten: `z` (26 verdicts;
  letter `c`: the empty packet offered in 145 cycles and the stall in
  58, the hand-over's window 834 ns by the model against the host's
  2410) and the host letters `y`, `w`, `v`, `s`, `d`, `k`, `h` and `j`.
  The echo ran 405 to 408 KB/s round trip in chunks of 1 to 300 bytes;
  letter `v`'s pour went at 962 KB/s from the device and 949 to 957 KB/s
  into it, the vector's whole entry 857 to 876 cycles a bulk IN packet and
  1028 to 1134 a bulk OUT packet, a write from idle 260 to 471 cycles and
  the pass its pend raised 645 to 918.
- **A STARVED BLOCK WROTE OVER ITS BUFFER TABLE.** In one iteration of
  twenty, right after letter `d` (the core in a bare WFI under the host's
  pour: 7471 overflows, each repaired), the next letters met a device
  answering wrong - a GET_STATUS answered with no data, a SET_LINE_CODING
  whose data stage never arrived, a one-byte echo returning another
  byte, a counting stream broken at its first byte - until the suspend
  letter, after which every letter ran right. A dump of the buffer table
  after each of thirty runs of letter `d` found the cause at the twelfth:
  received packets written over the table, every address the driver had
  laid out holding the host's bytes, the echo failing at its first chunk
  from then on ("A starved block can write over its own buffer table").
  Letter `d`'s count of the bytes drained after the wake passed over the
  damaged table: a count does not judge content, which is why the letter
  judges the table against the driver's image and every word it drains
  against the host's numbering.
- **THE PORT NEVER GETS WHAT THE HOST SENT WHILE THE CORE SLEPT.** Under
  the bare WFI of letter `d`, the pour numbered in 32-bit words, every
  run showed the words jump forward by whole packets, with no gap
  reported, in one to thirteen pieces all inside the bytes the ring held at
  the wake or at their end: 7,374 to 7,438 packets in ten runs, each
  within 0 to 3 of the block's overflow count under the sleep (once the
  jump fell behind a gap the port reported, nothing lost silently) - the
  host's whole output during the 0.5 s sleep, about 474 KB. A byte counter mod 256 saw the same loss as
  a break of 128 bytes when the lost count was 2 mod 4 and as nothing
  when it was 0 mod 4.
- **THE REPAIR'S FIRST RUN ON THE BOARD.** In one run of letter `d` the
  starved block damaged the table itself: the walk found and restored it
  once, three transmitters were counted unverified, and the stream read
  whole across the one gap the port reported. That stream was the byte
  counter mod 256: it would have broken at a stale packet one buffer (64
  bytes) behind, the likeliest stale content, but not at a stale stretch
  a whole number of 256-byte periods behind, nor at a loss of a multiple
  of four packets; the numbered pour judges both since.

- **The boot cause after the independent watchdog and after a Standby**
  (letter r, three runs): with the device off the wire, the watchdog's
  reset boots with the cause `watchdog` and the line not cold, so the
  first attach waits only the minimum detach; a Standby's exit, a power
  reset that kept the supply, boots with the cause `other`, warm, the
  line not cold, and the retained SRAM's token whole.
- **The USB divider at one** (`test_vx03_usb48`: the PLL at 48 MHz,
  USBPRE /1): letter `a` ten runs, the host configuring the device in
  some 0.6 s, and a turn with the host of three runs a letter, `z` 26
  verdicts, the echo
  byte-exact at 293 KB/s round trip and the counting stream in at 651 to
  661 KB/s with no break.
- **The device controller's wake-up line** (letter s, ten runs in the
  suite's turn with the host): lines 18 and 20 armed under the host's suspend, the resume
  reached the core through line 18, at the resume and not at the
  suspend, and never through line 20 ([pin.md](pin.md)).

## Not covered yet

Driver gaps, each with its reason:

- **The double buffer and the isochronous endpoints**, and the
  high-priority line they arrive on: declined above; a class that streams
  would bring them.
- **Endpoint numbers 8 to 15**: the register is the number on this
  driver, and no class asks for one; `fits()` refuses them.
- **Remote wake-up (CNTR.RESUME) and the suspend's low-power half**
  (LPMODE, the wake-up line): no program asks the host to be woken, and
  the bus-master count is held through a suspend by design.
- **The 1-wire mode and low speed**: this stratum is a full-speed device
  on two wires.

Implemented but not bench-verified, each with what would measure it:

- **The repair of a damaged buffer table** (`restore_table()`, the drops
  it marks, the checks at each entry's use, endpoint zero's hold): the
  overflow's walk has met the starved block's damage once on the board
  ("Bench findings"), and letter `k` - a SETUP's own entry with endpoint
  zero's hold tried and ended, a chunk's own entry, the drop mark,
  `submit_in()`'s check - is green in sixteen runs across two images (its
  one red, the letter's own race between its console lines and the
  host's first chunk, is closed). The overflow's walk over a damaged
  table on purpose, and the bus reset's compare, it cannot stage (the
  section above says why). What a damaged table leaves in the endpoint
  registers is not covered: they are registers, not packet memory, and
  the damaged dumps differed from the clean ones only in a data toggle,
  which every reception flips.
- **A configuration replaced under traffic** (the drain of
  `deconfigure_endpoints()`): no host here sends SET_CONFIGURATION with a
  bulk packet in flight; a host program that does would measure it.
- **The boot cause after a power cycle and after the pin**: the suite's
  boot line reads it at every boot; a supply cycled and NRST pulled by
  hand would measure the two (the watchdog's and a Standby's exit are
  measured, Bench findings).
- **The packet memory past 384 bytes with two classes**: the suite's one
  port runs on `Usbd<512>` (the memory above 384 in use, the CAN's share
  taken), and two ports in one configuration are a host test's
  (test/test_usb_device), not an image's; an image with two ports would
  judge both on the bench.
- **The 24 MHz bus floor under this driver**: measured with the driver
  this one replaced and with the vendor's example; this driver refuses
  any HCLK under 30 MHz (`usbd_hclk_floor_hz`), so no image of it can
  re-measure the floor - it stands as the block's fact, under the floor
  `init()` holds.
