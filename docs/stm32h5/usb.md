# USB device (STM32H5)

This page is for a programmer who wants an STM32H5 to be a USB device on
its own connector: most often a virtual serial port (CDC ACM) that a
host sees as a COM port and a brio program prints to as it prints to a
UART. The driver, `Usb` in `brio/stm32h5/usb.hpp`, is the endpoint
controller the device stack of [design/usb.md](../design/usb.md) runs
on: it moves packets between the block's packet memory and the stack and
reports the bus's events, while the stack (`util/usb/device.hpp`)
answers the host's standard requests and the CDC class
(`util/usb/cdc.hpp`, the USB class a host's serial-port driver binds to)
turns two endpoints into a byte transport. Its 48 MHz comes by default
from the internal HSI48 oscillator trimmed to the host's frames (the
start-of-frame packet a host sends every millisecond) by the clock
recovery system, [crs.md](crs.md): no crystal is needed and the system
clock keeps its own rate. A board with a crystal may take it from a PLL
instead - PLL3's Q output, or PLL1's beside a system clock that shares a
VCO with 48 MHz - and leave the HSI48 and the CRS off. Which to take
beside a crystal: the HSI48 needs no PLL output and leaves every PLL
free; a PLL asks nothing of the host's frames and comes back by itself
after a Stop ("After a Stop", below), where the HSI48 waits for the
program. Both were clean on the bench. The HSI48 path compiles on the
STM32H562 and H563 only, for a reason the next list gives, the PLL path
on every part RM0481 covers; both have run on the STM32H562 alone, on
both bench boards' USB-C connectors (an STM32H562RGT6 and an
STM32H562VGT6).

The smallest use, a CDC ACM port (an excerpt of the complete program
under "How to use it", which compiles as written; the excerpt assumes
that program's `P`, `clock` and `Descriptors`):

```cpp
using Port = brio::UsbCdcAcm<brio::Usb, P, 0, 1, 2, 256, 256, 3>;   // bulk OUT 2, bulk IN 3
using Device = brio::UsbDevice<brio::Usb, Descriptors, Port>;
extern "C" void USB_DRD_FS_IRQHandler() { Device::isr(); }

// in main(), after SysClock::init():
if (brio::Usb::init<Descriptors>(clock)) {
    brio::enable_interrupts();   // a kernel's run() does this; a bare program does it here
    Device::start();             // the pull-up: the host enumerates
}
```

`Port` is the CDC class over the controller with the platform `P`
([platform.md](platform.md)): interface 0, the notification endpoint 1,
the bulk OUT endpoint 2, receive and transmit rings of 256 bytes, and -
the last parameter - the bulk IN endpoint 3. `Descriptors` is what the
device tells the host about itself (the complete program has it).
`init<Descriptors>()` brings the block, its supply and its clock up with
the pull-up down, `Device::start()` raises the pull-up, and the program
binds the block's vector to the stack's interrupt handler body.

What decides correctness even there:

- **On the HSI48, an STM32H562 or H563.** The block, with its 2048-byte
  packet memory, is on every part RM0481 covers (61.2), and on the HSI48
  its 48 MHz is trimmed by the CRS, whose tolerance limit is derived
  from the HSI48's trimming step - a data-sheet figure read for those
  two parts alone (DS14258 table 44, [crs.md](crs.md)). `init()` refuses
  the HSI48 on every other part at compile time, naming that reason
  (`neg/usb_crs_unread.cpp`, on the H573 and the H523). The pads (PA11
  and PA12 at AF10) are DS14258's, read for the H562/H563 alone.
- **On a PLL, the crystal.** `init<Descriptors, UsbKernel::pll3_q>(clock)`
  (or `pll1_q`; `usb_pll2_q<>` on the H543/H553, which have no PLL3) takes
  the 48 MHz from a PLL output the program's `Clock` type runs
  (`PllOutputs`, [clock.md](clock.md)), and refuses at compile time a
  rate other than exactly 48 MHz (RM0481 61.4.3) and a PLL whose root is
  not the HSE: full speed allows the data rate 0.25 % (2500 ppm, the
  USB 2.0 specification's 7.1.11, not on the desk; [crs.md](crs.md) quotes
  the same figure), nothing trims a PLL, and the HSI is within 0.47 % at
  30 C with a drift of -2..+1 % over -40..130 C (DS14258 table 45), the CSI
  within 1 % with -11..+7.5 % (table 46; [clock.md](clock.md) has the whole
  of both)
  (`neg/usb_pll_on_hsi.cpp`, `usb_pll_on_csi.cpp`, `usb_pll_not_48mhz.cpp`).
  On that path the CRS is not started and the HSI48 not touched.
- **The bulk OUT and IN on two numbers.** The block double-buffers a bulk
  OUT only when its endpoint number has no IN twin (an IN endpoint of the
  same number; a double-buffered
  register is one-way, and two registers must not carry one number,
  RM0481 61.5.3 and 61.6.7). With the CDC class's default, one number for
  both, the port works single-buffered; the bench findings below say
  when that costs throughput.
- **The configuration is checked at compile time.** `init<Descriptors>()`
  refuses a configuration with more endpoint numbers than the block's
  seven registers past endpoint zero, a packet past 64 bytes, an
  isochronous endpoint, or the two directions of one number with two
  types (`usb_fit()`), and an APB2 clock under 12 MHz.
- **The vector must be bound.** `init()` enables the block's interrupt at
  the NVIC; unbound, the start-up file's weak `USB_DRD_FS_IRQHandler` is
  its `Default_Handler`, which spins for ever: the program stops at the
  first USB interrupt.
- **The port carries nothing until the host configures it, and nothing
  while the host does not listen.** `write_byte()` and `write_bulk()`
  refuse until the host's configuration, so a `print()` before it waits -
  for ever with no host (util/usb/cdc.hpp). Once configured,
  `configured()` stays true through a host's suspend (measured by letter
  s - a test of the reference suite, each run by its letter over the
  console) and through anything the device cannot see, an unplug among
  them (the block has no VBUS input); the transmit ring then fills and a
  `print()` waits until the host reads again. DTR (`Port::dtr()`), which
  a host raises when a program opens the port, says that somebody reads.
  A program that must not wait checks `Port::configured()` and writes
  with `write_bulk()`, which takes what fits (`tx_room()`) and returns,
  rather than `print()`; even the check is a snapshot, since the host can
  leave just after it.
- **A detach the host must see lasts.** To reconnect, `Device::stop()`,
  the pull-up held down, then `Device::start()`. A detach of about 15 us
  (stop(), release(), init() and start() back to back) was not always
  noticed through the bench's hubs: the host kept the old configuration
  and never reset the bus. The suite holds the pull-up down 100 ms, a
  value measured to be enough through the bench's two hub models and not
  derived from any document; no shorter hold was measured. The duty is
  the programmer's, and nothing checks it.

The rest of this page, in order: the documents of record; what the
silicon does; the silicon's offer and what the driver takes; the types
and verbs; the cost; how to use it; the bench findings; what is not
covered.

## Documents of record

**RM0481** Rev 6 ch. 61 (the USB full-speed host/device block: 61.4 the
functional description and table 685, the block's pins, 61.5.2 the
bring-up, the bus reset, the packet buffers, the endpoint initialization,
the transfers and the control transfers in device mode, 61.5.3 the
double-buffered endpoints with tables 686 and 687, 61.5.7 suspend and
resume, 61.6 the registers, 61.7 the buffer descriptor table), ch. 12
(the CRS, [crs.md](crs.md)), 10.4.6 and 10.11.13 (the VDDUSB supply and
PWR_USBSCR), 11.8.24, 11.8.31 and 11.8.43 (the block's reset, its clock
enable and RCC_CCIPR4.USBSEL); **DS14258** Rev 6 table 16 (USB_DM and
USB_DP at AF10 on PA11 and PA12), table 44 (the HSI48), tables 117 to 119
(the transceiver, tSTARTUP 1 us), table 21 (the block's kernel ceiling),
tables 45 and 46 (the HSI and the CSI); **ES0565** Rev 9 2.20.1 (the one USB
erratum) and 2.10.2 (a timer's ITR to the SOF, stm32h5/tim.hpp's). The
stack and the contracts: [../design/usb.md](../design/usb.md). The
vendor's library read as the oracle of shape and cost: ST's STM32H5 HAL
v1.7.0 (`stm32h5xx_hal_pcd.c`, `stm32h5xx_ll_usb.c`). The driver:
[`brio/stm32h5/usb.hpp`](../../brio/stm32h5/usb.hpp) over `crs.hpp`,
`pwr.hpp`, `clock.hpp`, `pin.hpp` and `device_tables.hpp` (the reserve:
the facts read off each part's device header). The reference suite:
`test_stm32h5_usb`, with pyserial as the host end.

## What the silicon does

One block per part, on APB2, present on every part class RM0481 covers
(the groups of parts with one peripheral set, as the
[README](README.md)'s "Family coverage" lists them); the H5Ex/H5Fx have
an OTG core instead and no such block, and the H503's is RM0492's - the
driver is refused by name on both (`neg/usb_manual_unread.cpp`) - and on
the HSI48 the CRS that trims it limits the driver further, to the STM32H562
and H563 (the list above); on a PLL output it compiles on all of them.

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

**The clock, the bus, the supply.** USB_ker_ck must be 48 MHz (USBSEL:
PLL1 Q, PLL3 Q - PLL2 Q on the H543/H553 - or the HSI48; DS14258 table
21's ceiling is 50 MHz), and APB2 at least 12 MHz (61.5.2's note).
The transceivers run on VDDUSB, 3.0 to 3.6 V, and stay isolated from the
block until PWR_USBSCR.USB33SV is set, after the level detector
(USB33DEN) reports USB33RDY (10.4.6). The pull-up on D+ is the block's
own (BCDR.DPPU), so a soft disconnect needs no external part. The block
has no VBUS input (table 685).

**The erratum.** ES0565 2.20.1: during OUT transfers the CTR interrupt
(the completion of a transaction, ISTR.CTR)
"is triggered a little before the last USB SRAM accesses have
completed"; the workaround is 800 ns at full speed before the packet
memory is read. ST's library waits ten turns of a volatile countdown
(`PCD_RX_PMA_CNT`): each turn two loads from the stack, a subtract, a
store, a test and one or two taken branches, 6 to 10 cycles by its
instructions compiled at -Os and -O2 (counted, not measured), 60 to 100
cycles for the ten, 240 to 400 ns at 250 MHz - less than the erratum
asks.

## The silicon's offer, and what this driver takes

| The offer | Taken? | Why |
|---|---|---|
| Double-buffered bulk OUT (61.5.3) | yes, for a bulk OUT with its number to itself | the re-grant (the SW_BUF toggle) is the first store of the completion's service when the class holds a credit beyond the packet received (below), before the erratum's wait and the copy: the NAK window shrinks from the class's whole packet to the interrupt entry - measured to matter when the class is slow (letter u) |
| Double-buffered bulk IN | no | the stack hands a controller one IN packet at a time ([../design/usb.md](../design/usb.md)); a second buffer has nothing to hold, and the single-buffered IN already runs at the rate the host gives a double-buffered OUT here |
| Endpoint numbers free of register indices (EA) | yes | registers handed out in claim order, any number 1..15; both directions of a number share a register, and a double-buffered OUT whose IN twin is claimed later is folded into one shared single-buffered register at that claim |
| The packet memory's free layout | taken as a fixed one | two 64-byte buffers per register, 1088 of 2048 bytes; no claim can exhaust it, so the budget is the eight registers, and nothing is allocated per configuration |
| SOF and ESOF interrupts | no | a thousand interrupts a second for what FNR holds; the CRS takes the SOF in hardware |
| ERR and PMAOVR interrupts | yes, counted | `errors()`, `overruns()`; the host retries both |
| SUSP, WKUP | yes | 61.5.7's procedure: SUSPEN set at SUSP, cleared at WKUP |
| Remote wake-up (L2RES) | offered as a raw verb, its duties the program's | `remote_wakeup(on)`; the 1..15 ms, the attribute in the configuration and knowing the host enabled it are the program's ("Types and verbs") |
| LPM (L1) | no | the stack's descriptors declare USB 2.00 with no BOS descriptor (the descriptor that would advertise LPM), so a host is not told of it and has no reason to send the token |
| Battery charging detection (BCD) | no | born with a program that draws more than a standard port gives |
| The SOF pulse on a pad (USB_SOF, PA8) | no | born with its first user; the pad is one that other functions want |
| STATUS_OUT and STALL-ahead on endpoint zero (61.5.2: an error on a status OUT with data, and the unused direction stalled during a data stage) | no | the contract does not tell the controller which stage a control transfer is in |
| Isochronous endpoints, THR512 (the 512-byte isochronous threshold) | no | no class streams |
| The HSI48 trimmed by the CRS as the 48 MHz | yes | no crystal needed, SYSCLK free; [crs.md](crs.md) |
| PLL1 Q or PLL3 Q as the 48 MHz | yes, `init()`'s second template argument | from the HSE alone, so at the crystal's accuracy rather than the HSI's or the CSI's, before any host frame and from the PLL's ready flag on ([clock.md](clock.md), "The first milliseconds"); the CRS left off; compiled on every RM0481 part and run on the H562, where the HSI48 path is the H562/H563's |
| VBUS sensing | none in the block | table 685 lists no VBUS pin; a board that brings VBUS to a pad can read it as a GPIO |
| DMA | none in the block | the CPU copies, 16 word accesses a packet |

## Types and verbs

- `Usb`, a monostate (a type of static members standing for the one
  block): `UsbOn<known>`, a template only so that its verbs are refused
  where `known` - the block present and its manual read - is false. `init<Descriptors, kernel = UsbKernel::hsi48>(clock)`, `release()`;
  `UsbKernel::hsi48 | pll1_q | pll3_q` (USBSEL's codes; `usb_pll2_q<>` is
  code 10's name on the H543/H553 and exists there alone,
  `neg/usb_pll2_q_absent.cpp`),
  `usb_kernel_pll(kernel)`. `release()` stops the CRS only where `init()`
  started it, on the HSI48, and puts USBSEL back at no clock: a CRS the
  program runs for itself while the USB is on a PLL goes on.
- The `UsbController` contract: `connect(on)` (DPPU), `set_address`,
  `configure_endpoint(address, type, max)` (a register; refused past the
  seventh, for endpoint zero, a control or isochronous type, a packet of
  0 or past 64, a direction claimed twice, a twin of another type),
  `deconfigure_endpoints`, `stall` / `stalled` (the halt keeps what was
  armed, and what is submitted while it stands, and only the host's clear
  ends it; the release arms it all with the data toggle at DATA0, USB 2.0
  9.4.5), `submit_in(number, data)`, `submit_out(number, max)`,
  `out_data(number)`, `setup()`, and `take_events()`, which the stack's
  interrupt handler body calls.
- **Credits on a double-buffered OUT.** A credit is one `submit_out()`
  the driver has not yet answered with a completion; `out_slots` is two,
  so the CDC class keeps two, one packet received and one in the
  hardware. When a packet completes and the class holds a credit beyond
  it, the service's first store grants the hardware the next packet;
  with none, the grant waits for the class's next `submit_out()`, which
  it makes when its receive ring has room for another packet. A
  single-buffered OUT takes one `submit_out()` at a time and refuses one
  while a packet is armed, or has come and stands unserved.
- **`out_data(number)`** is the driver's copy of the last packet. The
  contract promises the bytes until the next `submit_out()` on that
  endpoint or the next report of a packet on it, whichever comes first
  ([../design/usb.md](../design/usb.md)); this driver keeps its copy
  until the next `take_events()` that reports a packet on that endpoint,
  so a `submit_out()` - a credit armed while the class still holds the
  packet - does not disturb it. One handler body reports at most one
  packet per register: a second completion found in the same call is
  left for the next.
- `remote_wakeup(on)`, the resume signalling, for 1 to 15 ms while the
  host has the bus suspended. The stack neither declares the attribute
  nor records the host's permission: the program declares remote wake-up
  in its configuration (`usb_configuration_head`'s fourth argument, as
  the suite does) and keeps the duty of knowing that the host enabled
  it, since the stack acknowledges SET_FEATURE(DEVICE_REMOTE_WAKEUP)
  without recording it ([../design/usb.md](../design/usb.md)).
- The readbacks: `frame`, `locked` (FNR.LCK), `line_state` ([RXDP,
  RXDM]), `address`, `pulled_up`, `suspended`, `suspend_effective`
  (SUSPRDY), `register_of(address)`, `double_buffered(address)`,
  `registers_used`, `out_armed(number)`, `chep(r)`, the counters
  `errors`, `overruns`, `suspends`, `wakeups`, and `erratum_cycles`.
- `usb_fit(configuration)` and `UsbFit`, the compile-time judgement
  `init<>()` applies; `usb_buffer_a(r)`, `usb_buffer_b(r)`, the layout.
- `Pwr::usb_supply(on)`, `usb_supply_ready`, `usb_supply_valid`
  ([pwr.md](pwr.md)); `Crs` ([crs.md](crs.md)).
- The stack and the CDC class: `UsbDevice<Usb, Descriptors, Classes...>`,
  `UsbCdcAcm<Usb, P, interface, ep_notify, ep_data, rx, tx, ep_data_in>`.

## The cost

Counted in the release disassembly and measured by letter h (a letter is
one test of the reference suite, "Bench findings"; fewest cycles of 64
runs at 250 MHz, interrupts masked), the driver's own functions timed:

| | cycles |
|---|---|
| a CHEP register read | 6 |
| a packet-memory word read / write | 6 / 4 |
| `submit_in()` whole, 64 bytes from a word-aligned source / from one a byte past | 172 / 188 |
| `submit_in()` with the empty packet, the verb without its copy | 84 |
| its copy alone, 64 bytes into the packet memory | 82 |
| the reception's copy, 64 bytes out of it | 145 |
| ES0565 2.20.1's wait, per received packet | 200 |
| the CDC class's ring: a 64-byte packet copied into its free run, published, and consumed again | 141 to 146 |
| the same ring, a packet to send: its run looked up and consumed, no byte copied | 34 |
| a packet that wraps around the ring's end, gathered in two pieces of 32 bytes between word-aligned buffers, the best case | 86 |

The two copies are word loops of four instructions, a load, a store, a
compare and one taken branch a word, over 32-bit accesses, which are all
the packet memory takes (61.7).

Letters v and l time the vector's body by the cycle counter, from its
first instruction to its last, one interrupt per packet in both
directions. The figure is a mean over the letter's packets, the range
across the runs (the HSI48; on each board ten in a row and one among the
other letters), and the worst the largest single interrupt of all of
them. It excludes the core's exception entry
and return, 18 and 15 cycles on this core ([spi.md](spi.md), letter k of
its suite). It includes the suite's own glue: the vector's two tests (the
hold letter u uses, the configuration it runs) and the tally, some 20
cycles, and the wrapper the suite puts around the CDC class, some ten
cycles a received packet and three a sent one.

| | cycles an interrupt, mean | worst | interrupts a packet |
|---|---|---|---|
| a bulk IN packet (the class hands over the next one) | 588..605 | 841 | 1 |
| a bulk OUT packet (the wait, the copy, the class's ring) | 909..929 | 1000 | 1 |
| a bulk IN packet under sixteen GPDMA copies (letter l) | 789..817 | 1239 | 1 |
| a bulk OUT packet under the same load | 1249..1299 | 1485 | 1 |

A packet to send goes to `submit_in()` where it lies in the ring, and a
received one is copied twice: out of the packet memory into the driver's
buffer, and from there into the ring's free run. So of an IN interrupt
`submit_in()` is some 172 to 188 cycles and the ring 34; of an OUT one the
erratum's wait is 200 (it also covers the endpoint register's read and
store), the driver's copy 145, and the ring at most some 145, a figure
that includes the consuming, which is the program's. The suite's glue is
some 25 and 30. The rest of each, some 360 and 410 cycles, is the driver's
event loop, the stack's dispatch (which stops at the last endpoint that
reported), the class's bookkeeping and the re-arm, not measured apart, and
it is the greatest part of both. The handler's path calls nothing per
byte.

The figures belong to the image as much as to the driver: the ten runs in
a row repeat the quiet OUT interrupt to the cycle (928 or 929), a later
build of the same stack but for a test gives 909 and 929, and the same
driver in the two images on a PLL ("Bench findings") gives 912, and 888
and 905. A difference of some fifty cycles between two builds says nothing
about the code they share.

**What the program side masks.** Every `write_bulk()` or `write_byte()`
that queued bytes takes the platform's critical section: for 4
instructions (counted) when a packet is in flight, and when none is, for
the hand-over of the first packet, `submit_in()` whole. Measured by
letters v and l on the class's own guard (`util/usb/cdc_meter.hpp`: the
cycle counter read just after the mask and just before its restore, so the
figure leaves out the guard's own three instructions and includes one read
of the counter), over 64-byte writes from idle, the eleven runs a board
behind the interrupt table and one more on a later build:

| masked, cycles at 250 MHz | quiet (letter v) | under sixteen GPDMA copies (letter l) |
|---|---|---|
| a packet in one run of the ring, the least of a run of the letter / the most | 291 to 307 / 291 to 363 | 291 to 307 / 300 to 396 |
| a packet that wraps, the longer of its two sections, least / most | 250 / 250 to 285 | 250 / 250 to 285 |

So at most 396 cycles, 1.6 us, in those runs, and 412, 1.65 us, in a run
of letter l on PLL3's Q of another build. Of the 291 to 307 cycles of the
least, `submit_in()` is the 172 to 188 above; the rest is the class's
decision and the ring's consuming, some seventy instructions, and the
counter's read, with the flash's and the bus's waits in it, not measured
apart. A wrapped packet's shorter section is the decision that reserves
it, and its gather runs between the two with interrupts open. The contract
keeps `submit_in()` inside the guard
([../design/usb.md](../design/usb.md), "Runs, and what the program's side
masks"). The whole call, its own copy into the ring included, takes 497
cycles at the least. A `read_byte()` or `consume()` that finds fewer
packets armed than `out_slots` takes the same guard around the class's
re-arm: counted in the listing, about 20 cycles when there is nothing to
arm and about 100 a packet granted, two at most. The USB's own handler
body masks nothing.

**What a halt costs**: nothing on the path a packet takes but the test in
`submit_in()` and `submit_out()` that finds the endpoint not halted, three
instructions each.

Against the bus: full speed carries at most 19 bulk packets of 64 bytes a
frame, 1216 KB/s. Measured through the bench's hubs (letter v, ten runs on
each board, the host doing nothing else): **965 to 1081 KB/s device to
host and 949 to 969 KB/s host to device**, about four fifths of the bus
out and four fifths to nine tenths in (the ranges are under "Bench
findings"). The OUT rate is the same single- or double-buffered (letter
u), and neither rate follows the cycles an interrupt takes (an interrupt
is 2.4 to 5.2 us here, a packet 59 to 67), so the rest of the bus's figure
is likely the host's schedule rather than the device's NAKs - an
inference: no NAK was counted, there being no bus analyser on the bench.
The other families' pages give lower IN figures, the RP2040's 559 KB/s
([../rp2040/usb.md](../rp2040/usb.md)) and the STM32F4's 658
([../stm32f4/usb.md](../stm32f4/usb.md)), from windows that opened before
the host had opened the port, so they are likely understated by the host's
start - an inference until their letters, which wait for the open, are run
on those boards. The STM32F4's OUT figure, 440 KB/s against 907 on the
RP2040 and the one here, the wait cannot explain, and this page does not.

## How to use it

A complete program: a CDC port that greets the host once it opens the
port, then echoes every byte, the serial-number string the chip's unique
ID so two boards on one host are told apart.

```cpp
#include <span>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/usb.hpp"
#include "util/print.hpp"
#include "util/usb/cdc.hpp"
#include "util/usb/device.hpp"

using P = brio::Stm32h5Platform<>;
using SysClock = board::Clock;                      // 250 MHz from the crystal
constexpr SysClock clock;

// interface 0, notification IN 1, bulk OUT 2, rings of 256 bytes, bulk IN 3
using Port = brio::UsbCdcAcm<brio::Usb, P, 0, 1, 2, 256, 256, 3>;
constexpr Port port;                                // the tag print() writes to

uint8_t serial_string[2 + 2 * 24];                  // the unique ID in hex, built in main()

struct Descriptors {
    // usb_device_descriptor names strings 1, 2 and 3 as the manufacturer,
    // the product and the serial number unless told otherwise
    static constexpr auto device = brio::usb_device_descriptor(
        {.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        // 9: the configuration descriptor's own head, before the class's bytes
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
using Device = brio::UsbDevice<brio::Usb, Descriptors, Port>;

extern "C" void USB_DRD_FS_IRQHandler() { Device::isr(); }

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
    if (!brio::Usb::init<Descriptors>(clock)) {     // VDDUSB, the HSI48 or the CRS did not come up
        for (;;) {}
    }
    brio::enable_interrupts();
    Device::start();
    while (!Port::configured() || !Port::dtr()) {}  // a host has opened the port (DTR raised)
    brio::print(port, "echo: type here", brio::crlf);   // waits until every byte is taken
    for (;;) {
        uint8_t b = 0;
        if (Port::read_byte(b)) {
            while (!Port::write_byte(b) && Port::configured()) {}
        }
    }
}
```

**The same program from a PLL** changes two lines, and drops the CRS with
the HSI48:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, board::hse_hz, brio::HseMode::crystal,
                             brio::PllOutputs{.pll3_q = 48'000'000}>;   // in board::Clock's place
// in main(), in Usb::init<Descriptors>(clock)'s place:
//     if (!brio::Usb::init<Descriptors, brio::UsbKernel::pll3_q>(clock)) {
```

**After a Stop** (a program that stops with the port configured, the host's
bus still running). On a PLL output nothing is owed: once the sleep site's
`resume_clock()` has locked the PLL the block counts the host's frames again
and the device is still configured. On the HSI48 the block is deaf - the
Stop turned the oscillator off and nothing puts it back - until the program
starts it (`Rcc::hsi48_enable(true)`, `Rcc::hsi48_wait_ready()`); the CRS
kept its enable bits and the block its registers, and the frames come again.
Measured with a 5 ms Stop on both boards (letter p) with no traffic on the
port: a packet the host sends meanwhile finds nobody, and what the host
makes of it was not run. What works whatever happened is the device taken
off the bus and set up again: `Device::stop()`, `Usb::release()`,
`Usb::init()`, `Device::start()`.

The identity 1209:0001 is pid.codes' test pair, meant for a device that
is not a product. The program reads the unique ID at its RM0481 address
(`UID_BASE`, ST's header's name) because the stratum has no verb for it.
With two ports in one device, or another USB class beside the CDC,
`usb_fit()` counts the endpoint numbers against the seven registers at
compile time. A program on the kernel prints to the port and reads it
with a `LineReader` exactly as it would a UART, the receive edge posted
from the vector after `Device::isr()` (util/usb/cdc.hpp's opening shows
it).

## Bench findings

The reference suite is `test_stm32h5_usb`, the console on the probe's UART
and the board's USB-C to a Linux host (cdc-acm bound to the port, pyserial
as the host end; pyusb for letter j): the all-key green ten times on each
board (34 verdicts), every host-assisted letter (y, w, v, x, t, s, u, o,
k, l) ten times on each board and letter j twenty, all green (one run of
letter s in another series was not, below), over several builds; on the
build whose cycles "The cost" quotes, `z` five times, each host letter
once, v and l eleven times and j twenty-five a board. The suite's opening
comment lists every letter; `z`, the all-key, runs all the ones that need
no host. Then both boards enumerated at once, told apart by their serial
strings (the figures below).

- THE BRING-UP: `init()` in 11 us with the HSI48 already running (its
  start-up is 2.1 us typical, DS14258 table 44), VDDUSB valid, the CRS
  on, USBSEL on the HSI48, the pull-up down; the erratum's wait 200
  cycles at 250 MHz.
- THE ENUMERATION: the host configures the STM32H562RGT6 0.34 to 0.45 s
  after the pull-up rises - two bus resets, 13 setups, 3 stalls
  (requests the stack's rules answer with a stall, the device qualifier
  among them) - and reads the eighteen device bytes, the 67
  configuration bytes and the three strings back; the CDC class's three
  endpoints take three registers, the bulk OUT double-buffered with its
  two credits armed. That is behind a 34d1:0609 hub chip. Hub names on
  this page are chips as the host enumerates them, not boxes: both of
  these hang from one upstream VIA 2109:2822 chip, and a change of port
  can change the chip. Behind a second VIA 2109:2822, downstream of the
  first, the same board took 0.61 to 0.64 s and the STM32H562VGT6 0.63
  to 0.65 s, fifteen enumerations each, every one with a third bus reset
  and a fourteenth setup, the two boards' cables exchanged with respect
  to the first figure: in these thirty enumerations the longer time went
  with the hub, not with the board or the cable. The STM32H562VGT6 alone
  behind the VIA took 1.8 to 2.7 s in some other enumerations, not
  explained. No packet-memory overrun was counted in any; bus errors are
  the bullet BUS ERRORS below.
- THE REGISTERS: a bulk OUT alone reads back CHEP 0x2105 (EA 5, bulk,
  EPKIND, receive NAK), its IN twin folds it to 0x2025 (both directions
  NAK, EPKIND clear); with endpoint zero and seven numbers holding the
  eight registers, a further claim is refused; `deconfigure_endpoints()`
  leaves registers 1 to 7 at zero.
- THE FRAMES: 100 frame numbers in 100 ms, FNR locked.
- SUSPEND IN THE ATTACH WINDOW: the pull-up up, the host not yet talking
  (its debounce), SUSP comes **3002 to 3008 us** later on both boards - the
  chapter's 3 ms - and the host's reset raises WKUP before the
  enumeration. Detached (pull-up down), 200 ms raised neither a suspend
  nor a bus reset (observed, not judged).
- THE HOST'S SUSPEND AND THE REMOTE WAKE-UP: with the kernel's runtime
  autosuspend armed on the closed port (a delay of 1 s), the host
  suspends the device; SUSPEN set, SUSPRDY confirmed, the frame number
  frozen for 500 ms; L2RES driven 5 ms wakes the host, which resumes the
  bus (frames again, FNR locked 17.0 to 18.0 ms after the signalling
  ended on the STM32H562RGT6, 18.0 to 19.0 ms on the STM32H562VGT6) with
  the configuration kept. One run of some sixty on the STM32H562VGT6
  failed: during the resume the host's kernel reset the hub in front of
  the board, and the device behind it with it ("reset high-speed USB
  device" on the hub in the kernel's log), so the configuration was gone
  when the letter looked. The board was alone on that hub, the VIA,
  which suspends with it; the hub the STM32H562RGT6 was on, the
  34d1:0609, carries the probes as well and stays awake. Every other run
  was green on both.
- STALLS AND TOGGLES: both directions of the bulk pair stall and read
  back; the release puts the IN at NAK with DTOGTX 0 and the
  double-buffered OUT at VALID with DTOGRX 0 and SW_BUF 1 (its grant);
  endpoint zero takes a stall on both directions.
- HALTS AND CLEARS OVER A RUNNING ECHO (letter j, twenty runs on each
  board): for eight seconds the PC, through libusb with cdc-acm
  detached, halts and clears the bulk pair by control requests while the
  device echoes: the IN halted over a packet in flight with a queue
  behind it, cleared with no halt before it over the same, and halted
  before the device writes; the OUT halted with receptions armed,
  cleared bare, and halted with the device's rings full before the
  device reads. 317 to 321 rounds a run, 361 000 to 366 900 bytes, every
  byte of the echo back exact, every read of the halted IN and write to
  the halted OUT a STALL, and GET_STATUS still 1 after the device's own
  write or read into the halt. The device saw 638 to 640 halts of the IN
  and 358 to 360 of the OUT, and the stack stalled none of the run's
  some 5650 control requests, which the letter judges by the stack's
  count. The letter discriminates: built with the driver's tests for a
  halted endpoint taken out, its first round failed - the device's write
  ended the halt, and the echo came back wrong.
- A REQUEST THE DEVICE NEVER SAW: behind the VIA hub a CLEAR_FEATURE of
  letter j now and then comes back to the host as failed while the
  stack's counts show it neither received nor stalled; the host script
  repeats such a request and counts it, and the echo stayed exact. Both
  boards see it there, at about the same rate: four of 338 578 control
  requests on the STM32H562RGT6 and five of 338 596 on the STM32H562VGT6
  (sixty runs each, all green, the boards on two ports of one hub), and
  three of some 345 000 in two other series of the STM32H562VGT6; the
  errno, read in the first of those, was EPIPE, the kernel's name for a
  STALL. Three more runs there stopped on the same error under a script
  that did not repeat. Behind the 34d1:0609, with the other cable, the
  STM32H562RGT6 had none in 175 113 requests counted and some 375 000
  more worked out from the rounds of the runs that did not count them.
  So the failure goes with the VIA hub and not with a board or a cable.
  That the hub answers in the device's place is still an inference:
  there is no bus analyser on the bench.
- ECHO: every byte of 2.9 to 3.0 MB sent by the host in chunks of 1 to
  300 bytes over seven seconds came back byte-exact, 418 to 430 KB/s
  round trip, no overrun; ten runs on each board, twenty byte-exact.
- THE DOUBLE-BUFFERED OUT'S BUFFER ORDER: the driver reads the
  descriptor's first word when DTOGRX reads 1 after a reception, as ST's
  HAL does (`HAL_PCD_EP_DB_Receive`); RM0481 table 687's receive rows,
  read by their descriptor names, put that packet in the second word
  (the rows' parenthesized labels name ADDR_RX/COUNT_RX in both columns).
  The echoes decide for the HAL's reading: they run through the
  double-buffered OUT in chunks of 1 to 300 bytes, and a read of the
  other word would return each packet's predecessor with its count.
- THROUGHPUT (letter v, ten runs in a row): device to host 1076 to 1081
  KB/s in all ten runs on the STM32H562RGT6 and 965 to 980 in all ten on
  the STM32H562VGT6, the two on two ports of one hub; host to device 949
  to 959 KB/s on the first and 960 to 969 on the second; an eleventh
  run, among the other letters, had the two boards the other way round,
  974 KB/s in on the STM32H562RGT6 and 1079 on the STM32H562VGT6, so the
  difference is not one of the boards; the host's counting check
  unbroken in every run; one interrupt a packet both ways.
- WHAT THE DOUBLE BUFFER IS WORTH (letter u): with the bulk pair on one
  number the OUT is single-buffered and still takes **952 to 971 KB/s**,
  as the double-buffered one does unheld (953 to 971). Its re-arm comes
  some 4 us after the packet ends (an estimate from the 929 cycles of an
  OUT interrupt, not measured), inside the gap the host's schedule
  leaves between packets (a packet every 67 us at this rate, some 45 us
  of it on the wire). Held 20 us in the class at every packet, the
  single buffer falls to **511 to 512 KB/s** - eight packets a
  millisecond through the bench's hubs, which suggests the host comes
  back to a NAKed endpoint on a 125 us schedule (the high-speed hubs'
  microframe; an inference, and on a full-speed root port the penalty
  may differ, not measured) - and the double buffer keeps **952 to
  971**: it re-grants at the service's first store, before the class
  runs. Held 20 us in the vector before the service, both fall to 511 to
  512: no grant can precede the service, because a completion leaves
  DTOG equal to SW_BUF and only a store undoes it.
- THE SINGLE-BUFFERED OUT'S BYTES (letter o): the class's default
  numbering, a counting pattern from the host compared byte by byte for
  ten seconds - 7.7 to 8.1 MB a run, 769 to 809 KB/s - with no break in
  ten runs on each board, while every 2 ms a read made inside a 150 us
  masked window found a completion standing unserved at the class's
  re-arm (in 4310 to 4931 of some 4980 windows a run) and the re-arm was
  refused every time. The letter discriminates: built with that refusal
  taken out of `submit_out()`, it failed in both of two runs on the
  STM32H562RGT6 - one packet overwritten in the receive buffer before the
  service read it, and the CDC class's count of armed packets left one
  too high, so that its program-side re-arm never ran again.
- NAK FLOW CONTROL: with nobody reading, the ring takes 1984 bytes of its
  2047 and the endpoint holds no credit; the host is NAKed and all 4.5 to
  4.6 MB it writes arrive with no break in the counting pattern.
- THE ZERO-LENGTH PACKET: 1024 bytes - sixteen whole packets - leave as
  seventeen IN completions in every run, the seventeenth the empty
  packet that closes the run, counted on the device; the host's single
  read of 1024 returns in 0.10 s (the 100 ms the letter waits after the
  open, then the bytes), which it would with or without the empty
  packet.
- THE LINE CODING AND DTR: 19200 7E2 reads back through the control data
  stage, DTR raised.
- UNDER THE GPDMA (letters k and l, under the chip's heaviest DMA load):
  sixteen copy engines - every channel of both controllers at the
  highest priority, some 230 000 blocks of 2 Kbytes a second while the
  port echoes - leave the echo byte-exact (417 to 429 KB/s round trip,
  as without them) and the rates at 965 to 1081 KB/s in and 949 to 969
  out, no packet-memory overrun. The block has no DMA and its packet
  memory is served by its own arbiter on APB2, so the copies slow the
  USB only through the CPU: the IN interrupt grows from about 600 to 810
  cycles and the OUT one from about 930 to 1290 (the class's rings and
  the driver's copy of the packet in SRAM share the bus matrix with the
  copies), which costs neither direction any of its rate.
- BUS ERRORS: ISTR.ERR, an error the host retries, has been counted on the
  STM32H562RGT6's board with the CRS's automatic loop stepping the HSI48,
  most of them within 100 us after a step; why a step makes one is not
  established. Letter y, twenty echoes of seven seconds of the host's inside
  a ten-second window a configuration (forty at 90), the trim's steps counted
  beside the errors by an instrumented copy of the suite:

  | the tolerance limit FELIM, ticks | steps in an echo, mean | echoes with an error | errors |
  |---|---|---|---|
  | 34, ST's own default | 550 | 19 of 20 | 113 |
  | 42, 12.4.6's formula with the typical step | 78 | 12 of 20 | 24 |
  | 60 | 3 | 0 of 20 | 0 |
  | 90, the driver's | 3 in all forty | 0 of 40 | 0 |
  | the trim held still | 0 | 0 of 20 | 0 |

  So a step cost an error once in some sixty-five at 42 and once in a
  hundred at 34: the 24 errors at 42 and 107 of the 113 at 34 fell within
  100 us of a step, and the other six are in the histogram's last bin, where
  the trial's way of dating a step may have put them. The same changes of the
  trim made by hand at each frame, 31 to 32, 32 to 33 and 30 to 31, 30 003 a
  pair on each of the two boards, gave one error in all (on the
  STM32H562RGT6, 31 to 32), and the STM32H562VGT6, whose automatic loop
  stepped 266 times in ten echoes at 42, had none. No other echo found in
  the logs of either board has an error at a limit of 60 or more or on a PLL's
  output, where no CRS runs; the errors at 42 had stayed with the
  STM32H562RGT6 when it took the other board's cable and the other hub. No
  byte was lost (every echo byte-exact). The limit the driver sets and its
  arithmetic are in [crs.md](crs.md). An enumeration has counted one error on
  PLL3's Q of the STM32H562VGT6, where no CRS runs. The suite prints the
  count and does not judge it; PMAOVR, which "must never occur during normal
  operations" (61.6.2), stayed at zero in every run.
- BOTH BOARDS AT ONCE: each on its own by-id name, the all-key green on
  both three times while the other ran it too (both re-enumerating
  several times in each run), the echo byte-exact on both at once in each
  of three rounds (258 to 337 KB/s round trip each), letter j exact on
  both in each of three, and 629 to 958 KB/s in, 706 to 942 out on each
  board while the other poured, the host's counting check unbroken.
- THE CONSOLE over the port: the kernel console (the line reader, the
  console and the lamp, the transport a CDC port on this block) answered
  on both boards at once, on the by-id names
  `usb-brio_brio_console_<UID>-if00`. A HOST-SIDE TRAP: ModemManager
  probes a new CDC port that declares the AT-commands protocol - the CDC
  class declares protocol 1 (util/usb/cdc.hpp) - and may take what a
  program sends when the port opens (seen here: four bytes not ours in
  the port's receive count). A udev rule that sets
  `ENV{ID_MM_DEVICE_IGNORE}="1"` for the device's vendor and product
  keeps it away.
- THE 48 MHZ FROM A PLL, the CRS off: the same suite built over PLL3's Q
  (the system at 250 MHz) and over PLL1's Q (the system at 240 MHz, PLL1
  a 480 MHz VCO, P / 2 and Q / 10), each from the 8 MHz crystal, with
  the HSI48 path beside them. On each board: `z` ten times on PLL3's Q,
  twice on PLL1's Q and three times on the HSI48 (two verdicts fewer on
  a PLL, where letter d judges the CRS and the HSI48 off instead of
  trimming), every host-assisted letter but j once on each of the three,
  and y, o and v ten times more on PLL3's Q and five times more on
  PLL1's Q, all green and no bus error counted but for one in an
  enumeration on PLL3's Q of the STM32H562VGT6 in another series; `z`
  (32 verdicts), y, o, v and j once more a board on each PLL, all green;
  `init()` in 11 to 12 us with USBSEL 10 or 01 and the HSI48 off. The
  echo byte-exact every run, in KB/s round trip on the STM32H562RGT6 and
  the STM32H562VGT6: 418 to 438 and 426 to 433 on PLL3's Q, 419 to 435
  and 427 to 429 on PLL1's Q, one run of each board on the HSI48 at 422
  and 429. The single-buffered OUT's bytes exact every run (letter o).
  Letter v, device side, in KB/s: in 960 to 1083 and out 947 to 968 on
  PLL3's Q, in 960 to 1082 and out 950 to 969 on PLL1's Q, in 966 and
  1012 and out 953 and 959 on the HSI48; an IN interrupt 604 and 605
  cycles on PLL3's Q at 250 MHz, 590 and 602 on PLL1's at 240, an OUT
  one 912 on PLL3's Q and 888 and 905 on PLL1's, one run a board. The
  HSI48 was run once a board here, so no difference between the sources
  can be read from these figures.
- RELEASE AND THE CRS (letter r, twenty times on each board on the HSI48
  and on PLL3's Q, five on PLL1's): after `release()` USBSEL reads 0 and the
  CRS the driver had started is stopped; a CRS the program starts on the LSE
  after that is still running after another `release()`, and on a PLL kernel
  a USB brought up beside it and released leaves it running, its SYNCs
  coming.
- A STOP WITH THE DEVICE CONFIGURED (letter p, twenty times on each board on
  the HSI48 and on PLL3's Q, five on PLL1's; 5 ms at SVOS3, no traffic): after
  `resume_clock()` the block counts no frame in 20 ms on the HSI48 and 20 of
  20 ms once the HSI48 is started, and 20 of 20 at once on a PLL output; the
  device is still configured, with no reset, no request and no bus error.

## Not covered yet

Driver gaps, each with its reason:

- The HSI48 path on every part but the STM32H562 and H563: the CRS's
  tolerance limit is derived from the HSI48's trimming step, in data
  sheets not read ([crs.md](crs.md)); the PLL path compiles there, not
  run.
- Host mode: brio has no host side, by decision
  ([../design/usb.md](../design/usb.md)).
- Isochronous endpoints and the 512-byte threshold: no class streams;
  refused by `usb_fit()` and `configure_endpoint()`.
- A double-buffered bulk IN: the stack's one IN packet per endpoint
  ([../design/usb.md](../design/usb.md)); a streaming class would be the
  reason to widen the contract.
- LPM (L1 suspend): the descriptors declare USB 2.00 with no BOS, so a
  host is not told of it; LPMEN stays clear.
- Battery charging detection: no program here draws more than a standard
  port gives a configured device (500 mA; the CDC configuration asks for
  100 mA).
- The SOF output on a pad: born with its first user.
- STATUS_OUT and the STALL-ahead of 61.5.2 on endpoint zero: the
  contract does not carry the control transfer's stage.
- The host's remote wake-up permission: acknowledged by the stack and
  not recorded, so the program keeps it (above); born with the first
  program that sleeps through a host's suspend.
- VBUS sensing: the block has none (table 685); what the block reports
  when a self-powered board is unplugged was not measured, since nobody
  unplugs a cable on the bench.
- A low-power suspend (the system into Stop while SUSPRDY stands): the
  CRS freezes in Stop and the HSI48 stops (RM0481 table 128, 11.4.9), and
  the block's wake line was not armed; a meter and a program that sleeps
  through a host's suspend would measure it. A Stop with packets in flight
  is not run either ("After a Stop", above).

Implemented but not bench-verified, each with what would measure it:

- The PLL path on every RM0481 part but the H562 (PLL2's Q on the
  H543/H553 among them): compiled for every header, the block and its
  packet memory identical by RM0481 61.2 and table 684, the pads taken
  from DS14258, which covers the H562/H563 alone; one of those parts on a
  board, its port enumerated, would measure it.
- `configure_endpoint`'s fold refused over an OUT already armed: no class
  claims an IN after arming its OUT; a class written that way would.
- A SETUP of a length other than eight answered with a stall: a host
  never sends one; a protocol analyser's generator would.
- `overruns()` above zero: never counted on the bench; a CPU held off
  the packet memory past the arbiter's share would.
- One service per register per handler body: a second completion on one
  register within one call needs a call longer than a packet's 50 us,
  which this clock never makes; a slow system clock and a held vector
  would show it.
