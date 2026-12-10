# USB device (STM32H5)

This page is for a programmer who wants an STM32H5 to be a USB device on
its own connector: most often a virtual serial port (CDC ACM) that a
host sees as a COM port and a brio program prints to as it prints to a
UART. The driver, `Usb` in `brio/stm32h5/usb.hpp`, is the endpoint
controller the active-object device of [design/usb.md](../design/usb.md)
runs on: it moves packets between the block's packet memory and the
device and reports the bus's events, while the device
(`UsbControlPlane`, `util/usb/usb_device.hpp`, an active object of the
program's kernel - a component with its own event queue whose handler
the kernel runs one event at a time) answers the host's requests and owns
the attach and the detach, and the CDC port (`UsbCdcPort`,
`util/usb/cdc_port.hpp`, the USB class a host's serial-port driver binds
to) turns two endpoints into a byte transport that never waits on the
host. Its 48 MHz comes by default from the internal HSI48 oscillator
trimmed to the host's frames (the start-of-frame packet a host sends
every millisecond) by the clock recovery system, [crs.md](crs.md): no
crystal is needed and the system clock keeps its own rate. A board with a
crystal may take it from a PLL instead - PLL3's Q output, or PLL1's
beside a system clock that shares a VCO with 48 MHz - and leave the HSI48
and the CRS off: the controller's type is then `UsbOn<UsbKernel::pll3_q>`
(or `pll1_q`). Which to take beside a crystal: the HSI48 needs no PLL
output and leaves every PLL free; a PLL asks nothing of the host's frames
and comes back by itself after a Stop ("After a Stop", below), where the
HSI48 waits for the program. Both were clean on the bench. The HSI48 path
compiles on the STM32H562 and H563 only, for a reason the next list
gives, the PLL path on every part RM0481 covers; both have run on the
STM32H562 alone, on both bench boards' USB-C connectors (an
STM32H562RGT6 and an STM32H562VGT6).

The smallest use, a CDC ACM port (an excerpt of the complete program
under "How to use it", which compiles as written; the excerpt assumes
that program's `P`, `SysClock`, `Descriptors` and an active object `Echo`
that owns the port):

```cpp
using Port = brio::UsbCdcPort<brio::Usb, P, 0, 1, 2, 256, 256, 3>;   // bulk OUT 2, bulk IN 3
using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;
extern "C" void USB_DRD_FS_IRQHandler() { Device::isr_without_edges(); }   // no edge posted

// in Echo's initial transition: ask for the bus, the answer comes as an event
(void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Echo, brio::UsbAttachReply>()});
// later, in any of Echo's handlers:
(void)brio::print(Port{}, "hello", brio::crlf);   // never waits: nothing written while the port is closed

// in main(), after the clock and the ticker:
brio::Tenuto<P, Device, Echo>::run();               // the device first
```

`Port` is the CDC port over the controller with the platform `P`
([platform.md](platform.md)): interface 0, the notification endpoint 1,
the bulk OUT endpoint 2, receive and transmit rings of 256 bytes, and -
the last parameter - the bulk IN endpoint 3. `Descriptors` is what the
device tells the host about itself (the complete program has it). The
device brings the block, its supply and its clock up in its own dispatch
when it is asked to attach, raises the pull-up (the resistor that tells
the host a device is there), and the host enumerates it at its own pace;
the reply says `attached`, or `refused` when the block could not come up.

What decides correctness even there:

- **The device is an active object, listed first, and no dispatch runs
  anywhere near 50 ms.** The host's requests are answered in the device's
  dispatch, and the block answers the host "not now" (NAK) meanwhile; USB
  2.0 gives a device 50 ms for most requests (9.2.6.3, 9.2.6.4). A device
  left out of the kernel's list never enumerates, and nothing checks the
  list ([design/usb.md](../design/usb.md), "The device as an active
  object").
- **On the HSI48, an STM32H562 or H563.** The block, with its 2048-byte
  packet memory, is on every part RM0481 covers (61.2), and on the HSI48
  its 48 MHz is trimmed by the CRS, whose tolerance limit is derived
  from the HSI48's trimming step - a data-sheet figure read for those
  two parts alone (DS14258 table 44, [crs.md](crs.md)). `init<P>()`
  refuses the HSI48 on every other part at compile time, naming that
  reason (`neg/usb_crs_unread.cpp`, on the H573 and the H523). The pads
  (PA11 and PA12 at AF10) are DS14258's, read for the H562/H563 alone.
- **On a PLL, the crystal.** `UsbOn<UsbKernel::pll3_q>` (or `pll1_q`;
  `usb_pll2_q<>` on the H543/H553, which have no PLL3) takes the 48 MHz
  from a PLL output the program's `Clock` type runs (`PllOutputs`,
  [clock.md](clock.md)), and its `init<P>()` refuses at compile time a
  rate other than exactly 48 MHz (RM0481 61.4.3) and a PLL whose root is
  not the HSE: full speed allows the data rate 0.25 % (2500 ppm, the USB
  2.0 specification's 7.1.11; [crs.md](crs.md) quotes the same figure),
  nothing trims a PLL, and the HSI is within 0.47 % at 30 C with a drift
  of -2..+1 % over -40..130 C (DS14258 table 45), the CSI within 1 % with
  -11..+7.5 % (table 46; [clock.md](clock.md) has the whole of both)
  (`neg/usb_pll_on_hsi.cpp`, `usb_pll_on_csi.cpp`, `usb_pll_not_48mhz.cpp`).
  On that path the CRS is not started and the HSI48 not touched.
- **The bulk OUT and IN on two numbers.** The block double-buffers a bulk
  OUT only when its endpoint number has no IN twin (an IN endpoint of the
  same number; a double-buffered register is one-way, and two registers
  must not carry one number, RM0481 61.5.3 and 61.6.7). With the CDC
  port's default, one number for both, the port works single-buffered.
- **The configuration is checked at compile time.** The controller's
  `fits()` - which the device asserts where it is named - refuses a
  configuration with more endpoint numbers than the block's seven
  registers past endpoint zero, a packet past 64 bytes, an isochronous
  endpoint, or the two directions of one number with two types
  (`usb_fit()`, `neg/usb_config_*.cpp`); `init<P>()` refuses an APB2 clock
  under 12 MHz.
- **The vector must be bound.** `init<P>()` enables the block's interrupt
  at the NVIC; unbound, the start-up file's weak `USB_DRD_FS_IRQHandler`
  is its `Default_Handler`, which spins for ever: the program stops at the
  first USB interrupt.
- **The port carries nothing while it is closed, and print never waits.**
  The port is closed until the host configures it, while the host has
  the bus suspended, and while the device is detached; a write then takes
  nothing and answers `closed`. On an open port with a full ring a write
  takes what fits and answers `full`. `print` over the port writes what
  fits, counts the rest as dropped in its `PrintOutcome`, and returns. The
  block has no VBUS input (table 685), so a cable pulled from a board with
  its own supply ends no session the device can see: the bus goes idle,
  the block reports a suspend 3 ms later, and the port closes. DTR
  (`Port::line_state().dtr`), which a host raises when a program opens the
  port, says that somebody reads.
- **A restart is a disconnect the host sees.** The device raises the
  pull-up no sooner than 100 ms (`min_detach_ms`) and one tick after it
  last dropped, whether the drop was its own detach or the reset before
  this boot - but for a boot the reset record proves cold, when it raises
  at once ("The drop instant and the boot cause"). A re-initialization is
  `UsbDetach` then `UsbAttach`, and the device makes the wait.

The rest of this page, in order: the documents of record; what the
silicon does; the silicon's offer and what the driver takes; the types
and verbs; endpoint zero at a setup packet; the drop instant and the boot
cause; the cost; how to use it; the bench findings; what is not covered.

## Documents of record

**RM0481** Rev 6 ch. 61 (the USB full-speed host/device block: 61.4 the
functional description and table 685, the block's pins, 61.5.2 the
bring-up, the bus reset, the packet buffers, the endpoint initialization,
the transfers and the control transfers in device mode, 61.5.3 the
double-buffered endpoints with tables 686 and 687, 61.5.7 suspend and
resume, 61.6 the registers, 61.7 the buffer descriptor table), ch. 12
(the CRS, [crs.md](crs.md)), 10.4.6 and 10.11.13 (the VDDUSB supply and
PWR_USBSCR), 11.3.1 and 11.3.2 (what a power reset, a Standby's exit and
a system reset put at their reset values), 11.8.24, 11.8.31 and 11.8.43
(the block's reset, its clock enable and RCC_CCIPR4.USBSEL), 11.4.9 (the
oscillators a Stop turns off); **DS14258** Rev 6 table 16 (USB_DM and
USB_DP at AF10 on PA11 and PA12), table 44 (the HSI48), tables 117 to 119
(the transceiver, tSTARTUP 1 us), table 21 (the block's kernel ceiling),
tables 45 and 46 (the HSI and the CSI); **ES0565** Rev 9 2.20.1 (the one
USB erratum) and 2.10.2 (a timer's ITR to the SOF, stm32h5/tim.hpp's);
**PM0264** Rev 8 4.2 (the NVIC the line guard and the pend use). The
device, the port and the contracts: [../design/usb.md](../design/usb.md);
the reset cause: [reset.md](reset.md). The vendor's library read as the
oracle of shape and cost: ST's STM32H5 HAL v1.7.0
(`stm32h5xx_hal_pcd.c`, `stm32h5xx_ll_usb.c`). The driver:
[`brio/stm32h5/usb.hpp`](../../brio/stm32h5/usb.hpp) over `crs.hpp`,
`pwr.hpp`, `reset.hpp`, `clock.hpp`, `pin.hpp` and `device_tables.hpp`
(the reserve: the facts read off each part's device header). The
reference suite: `test_stm32h5_usb`, with pyserial as the host end.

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
| Double-buffered bulk OUT (61.5.3) | yes, for a bulk OUT with its number to itself | the re-grant (the SW_BUF toggle) is the first store of the completion's service when the port holds a credit beyond the packet received, before the erratum's wait and the copy: the NAK window shrinks to the interrupt entry and two register accesses |
| Two credits on a single-buffered OUT | yes: `out_slots` is 2 on every bulk OUT | the second credit is recorded and the service grants it (STATRX to VALID) once the packet is in the driver's copy - 61.5.2's order, the flag cleared, the count read, the packet processed, then VALID - so a single buffer's NAK window is the service's wait and copy, not the port's work; a credit that finds a packet armed or a completion standing unserved (VTRX) is recorded and never granted, since VALID then would give buffer B over a packet nobody read |
| Double-buffered bulk IN | no | the device hands a controller one IN packet at a time (`in_slots` one, [../design/usb.md](../design/usb.md)); a second buffer has nothing to hold |
| Endpoint numbers free of register indices (EA) | yes | registers handed out in claim order, any number 1..15; both directions of a number share a register, and a double-buffered OUT whose IN twin is claimed later is folded into one shared single-buffered register at that claim |
| The packet memory's free layout | taken as a fixed one | two 64-byte buffers per register, 1088 of 2048 bytes; no claim can exhaust it, so the budget is the eight registers, and nothing is allocated per configuration |
| Endpoint zero's statuses set to NAK by the block at a setup packet, every endpoint disabled at a bus reset (61.5.2) | yes | the controller's withdraw verbs do nothing; its hand-overs on endpoint zero re-read CHEP0R from SRAM against the one race that remains ("Endpoint zero at a setup packet") |
| The pull-up on the block (BCDR.DPPU), no isolation latch | yes | the drop is stamped where the bit is cleared, and a system reset drops it with the block ("The drop instant and the boot cause") |
| SOF and ESOF interrupts | no | a thousand interrupts a second for what FNR holds; the CRS takes the SOF in hardware |
| ERR and PMAOVR interrupts | yes, counted | `tallies()`; the host retries both - PMAOVR withholds the handshake (61.6.2), so no packet acknowledged is lost |
| SUSP, WKUP | yes | 61.5.7's procedure: SUSPEN set at SUSP, cleared at WKUP; the device's port closes while suspended |
| Remote wake-up (L2RES) | offered as a bench verb, its duties the caller's | `remote_wakeup(on)`, which takes the line guard itself; the 1..15 ms, the attribute in the configuration and knowing the host enabled it are the caller's ("Types and verbs") |
| LPM (L1) | no | the descriptors declare USB 2.00 with no BOS descriptor (the descriptor that would advertise LPM), so a host is not told of it and has no reason to send the token |
| Battery charging detection (BCD) | no | born with a program that draws more than a standard port gives |
| The SOF pulse on a pad (USB_SOF, PA8) | no | born with its first user; the pad is one that other functions want |
| STATUS_OUT and STALL-ahead on endpoint zero (61.5.2: an error on a status OUT with data, and the unused direction stalled during a data stage) | no | the contract does not tell the controller which stage a control transfer is in |
| Isochronous endpoints, THR512 (the 512-byte isochronous threshold) | no | no class streams |
| The HSI48 trimmed by the CRS as the 48 MHz | yes, `Usb` | no crystal needed, SYSCLK free; [crs.md](crs.md) |
| PLL1 Q or PLL3 Q as the 48 MHz | yes, `UsbOn<UsbKernel::pll1_q>` or `<UsbKernel::pll3_q>` | from the HSE alone, so at the crystal's accuracy rather than the HSI's or the CSI's, before any host frame and from the PLL's ready flag on ([clock.md](clock.md), "The first milliseconds"); the CRS left off; compiled on every RM0481 part and run on the H562, where the HSI48 path is the H562/H563's |
| VBUS sensing | none in the block | table 685 lists no VBUS pin; the report never carries the cable's supply |
| DMA | none in the block | the CPU copies, 16 word accesses a packet |

## Types and verbs

- `Usb`, a monostate (a type of static members standing for the one
  block): `UsbOn<kernel, known>`, a template so that the 48 MHz source is
  a fact of the type the device names and so that its verbs are refused
  where `known` - the block present and its manual read - is false.
  `UsbKernel::hsi48 | pll1_q | pll3_q` (USBSEL's codes; `usb_pll2_q<>` is
  code 10's name on the H543/H553 and exists there alone,
  `neg/usb_pll2_q_absent.cpp`), `usb_kernel_pll(kernel)`.
- What the device's dispatch calls (the program never does):
  `init<P>(clock)` (the block up, the pull-up down, the line enabled at
  the NVIC last; false when VDDUSB, the HSI48 or the CRS did not come up,
  and then the VDDUSB detector and the HSI48 turned off again where
  `init()` had found them off),
  `release<P>()` (the line disabled first, the pull-up down, the block in
  power-down with its clock closed, the CRS stopped where `init()` started
  it - USBSEL at 11 is what says so - USBSEL back at no clock, the pads to
  analog), `connect<P>(on)` (BCDR.DPPU, inside the `LineGuard`), and,
  from the device's `init()` after a warm boot, `line_down<P>(clock)`.
  `LineGuard`, the block's line disabled at the NVIC for a scope, off
  from its first instruction, and a vector it left pending run before the
  first instruction after it (the DSB and ISB behind each NVIC store,
  Arm's DAI 0321A 4.5 and 4.6).
  `pend()`, the line raised at the NVIC. `boot_cause()` (the reset
  driver's), `cold_line()`, `dropped_at()`, `raised_at()`.
- The vector's verbs, called from inside `Device::isr()`:
  `withdraw_control()` and `withdraw_if_overtaken()` (nothing to do on
  this block, false), `stall_control()`, `set_address`,
  `configure_endpoint(address, type, max)` (a register; refused past the
  seventh, for endpoint zero, a control or isochronous type, a packet of
  0 or past 64, a direction claimed twice, a twin of another type),
  `deconfigure_endpoints` (each register disabled and read back; one
  found enabled keeps its fields until no transaction it took can still
  end, 62 us, the next claim waiting out the rest - "A transfer in flight",
  below), `stall` / `stalled` (the halt keeps what was armed, and what is
  submitted while it stands, and only the host's clear ends it; the
  release arms it all with the data toggle at DATA0, USB 2.0 9.4.5, and
  on a direction not halted writes the toggle alone), `submit_in(number,
  data)` and `submit_out(number, max)`
  answering `offered`, `held` (halted), `refused` or, on endpoint zero,
  `overtaken`, `out_data(number)`, `copy_out_data`, `setup()`,
  `take_events()`, `quiet()`. The constants: `out_slots` 2, `in_slots` 1,
  `address_before_status` false, `min_detach_ms` 100,
  `attached_ceiling` and `suspended_ceiling` both `light` (Sleep: a Stop
  turns the HSI48 and the PLLs off, RM0481 11.4.9), and `fits()`.
- Endpoint zero's hand-over window at a clock type, computed at compile
  time: `handover_window_ns<Clock>(contention)` and
  `handover_closed<Clock>(contention)` (shorter than `usb_host_gap_ns`,
  2410, util/usb/device.hpp), from `usb_handover_longest` (the longest path as the release
  listing counts it), the cost model `usb_path_cycles(path)` /
  `usb_path_ns(path, ...)` over a `UsbPath`, and the other bus masters a
  `UsbContention` names (`usb_alone`, the default; `usb_gpdma_worst`;
  `usb_contention_cycles()`) ("Endpoint zero at a setup packet", below).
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
- `remote_wakeup(on)`, the resume signalling, for 1 to 15 ms while the
  host has the bus suspended: a bench verb, main context, which takes the
  `LineGuard` itself since CNTR is the vector's register. The device
  neither records the host's permission nor acts on it: the program
  declares remote wake-up in its configuration
  (`usb_configuration_head`'s fourth argument, as the suite does) and
  keeps the duty of knowing that the host enabled it.
- The readbacks: `frame`, `locked` (FNR.LCK), `line_state` ([RXDP,
  RXDM]), `address`, `pulled_up`, `clocked` (APB2ENR.USBEN: the block's
  registers read as the block's only while its clock is open), `suspended`,
  `suspend_effective` (SUSPRDY), `register_of(address)`,
  `double_buffered(address)`, `registers_used`, `out_armed(number)` (the
  credits), `chep(r)`, `tallies()` (`UsbBlockTallies`: ERR and PMAOVR,
  16-bit counts that wrap and are never cleared), `erratum_cycles` and
  `drain_cycles`.
- `usb_fit(configuration)` and `UsbFit`, the compile-time judgement
  `fits()` applies; `usb_buffer_a(r)`, `usb_buffer_b(r)`, the layout;
  `pma_write`, `pma_read`, the two copies, public for the suite that
  times them.
- `Pwr::usb_supply(on)`, `usb_supply_ready`, `usb_supply_valid`
  ([pwr.md](pwr.md)); `Crs` ([crs.md](crs.md)); `Reset::boot_cause()`
  ([reset.md](reset.md)).
- The device and the port: `UsbControlPlane<Usb, P, Clock, Descriptors,
  Classes...>`, `UsbCdcPort<Usb, P, interface, ep_notify, ep_data, rx, tx,
  ep_data_in>` ([../design/usb.md](../design/usb.md)).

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
SE0 36). So the second read closes the race exactly when the WINDOW, from
the first read to the corrective store, is shorter than 2410 ns - and that is a figure of the program's clock and of what
else runs on the chip's buses, which the controller computes at compile
time: `handover_window_ns<Clock>(contention)`.

The sequence runs from SRAM (`.ram_text.brio`, `hand_over_control()`,
flattened so that it calls nothing in flash): a fetch from a flash bank
under erase would stall for the erase. Counted in the release listing of
`test_stm32h5_usb` on the stm32h562rg-release and stm32h562vg-release
presets (the same code on both), the longest path - a stall's - is 33
instructions, among them 4 taken branches, 3 literal loads and the 4
CHEP0R accesses (two reads, two stores); the offer's path is 27
(`usb_handover_longest`). The cost model (`usb_path_cycles()`) bounds a
path at two HCLK cycles an instruction, three more a taken branch, two
more a literal load, one more for each register a multiple load or store
moves beyond its first, and for each access to the block four HCLK
cycles and two PCLK2 cycles (the bridge's AHB side, the APB's setup and
access phases); every bus of this stratum runs at the system clock
([clock.md](clock.md)), so the longest path, with the core alone on its
buses, is at most 108 cycles:

| system clock | window, the core alone | against 2410 ns |
|---|---|---|
| 250 MHz | 432 ns | closed |
| 45 MHz | 2401 ns | closed, 9 ns to spare |
| 44 MHz | 2455 ns | open |
| 12 MHz, the least `init()` accepts | 9001 ns | open |

The 9 ns at 45 MHz are under one cycle of that clock: the threshold
holds only as long as the model's counts do, and the listing that gave
them is the one to recount when the hand-over's code changes.

ANOTHER BUS MASTER lengthens the window. The hand-over is fetched from
the SRAM it runs from, and every access the core makes to a slave of the
bus matrix - a fetch, a literal, a store to the stack, an access to the
block behind the AHB1 bridge - can first wait for one transfer of every
other master requesting the same slave, the matrix arbitrating by round
robin (RM0481 2.1.7). The masters a brio program runs are the GPDMAs'
four master ports (2.1.5), whose longest transfer is a burst of half the
channel's FIFO, 16 bytes on channels 4 to 7 (16.4.10): 16 cycles at byte
beats on an SRAM, which the matrix serves with no wait state, 4 at word
beats. The model counts the core's accesses as a fetch and at most one
data transfer (a literal, the stack, the block) per instruction, two more
fetches per taken branch (the target's word and one word fetched past
the branch - the core's manuals give no prefetch depth, so the one word is
an assumption, which letter h checks under load), and every register a
multiple transfer moves beyond its first: 74 on the longest path. The
term is `usb_contention_cycles()`, 74 x masters x the longest transfer:

| load beside the hand-over, at 250 MHz | window | against 2410 ns |
|---|---|---|
| the core alone (`usb_alone`) | 432 ns | closed |
| four ports copying words, letter k's sixteen copies | 5168 ns | open |
| two ports copying words (source and destination on one SRAM) | 2800 ns | open |
| four ports, bursts of 16 bytes (`usb_gpdma_worst`) | 19376 ns | open |

So the window is closed from 45 MHz up only with no DMA on the SRAM the
hand-over runs from: SRAM1, where `.data` carries `.ram_text`
(stm32h5/ld/) and a small image keeps its buffers too. A
program's DMA load, and a clock below 45 MHz, compile: refusing them
would forbid every program that runs the GPDMA and a low-power program
the block's own floor (an APB2 clock of 12 MHz) allows. What they leave
is the same kind of residual window as the RP2040's and the RP2350's
([design/usb.md](../design/usb.md), "Endpoint zero between a setup
packet and its answer"): a host that abandons a control transfer and
sends the next setup packet and its token within the window can meet the
stale status - a root port's host; behind a hub the transaction
translator spaces them by 125 us microframes. Letter h times endpoint
zero's empty packet and its stall with the pull-up down, where no host
can send a token, first alone and then under letter k's sixteen copies,
and judges the slowest of 64 runs of each under the cost model's figure
for its path - plus, under the copies, the contention term for four
ports of word bursts - so each figure is a bound on the chip as
measured; it prints the window at the suite's clock, alone and under
load. The race itself no letter can provoke; the host test plays it
(`test/test_usb_device`, the STM32H5's simulated shape, a setup packet
landing between the read and the store).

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
between keeps its NAK. `test/family_stm32h5/usb.cpp` applies each
release store, by the register's own rule (`usb_chep_stored()`), to the
register as read and to what such a transaction makes of it, over every
status, toggle and flag. What remains is the toggle's own race on a
direction not halted: a transaction ending between the read and the
store flips the toggle the store resets as it read it. Only a host that
clears the halt of an endpoint while a transfer on it is under way
reaches it; Linux's `usb_clear_halt()` asks that none be.

A transaction the block took BEFORE a store and ends after it is the
other case. RM0481 does not decide what the device-mode block does with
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
  `usb_transaction_max_ns` 62 us. The next `configure_endpoint()` waits
  out the rest of that time on the cycle counter and then clears them; a
  late completion that comes first is dropped by its own service, which
  clears that register. A bus reset ends every transaction and clears the
  register file (61.5.2), so nothing drains past one.

The cost is the wait: when a configuration is replaced while its
endpoints are enabled - a repeated SET_CONFIGURATION, or one following
SET_CONFIGURATION(0) within 62 us - the vector spins up to 62 us at the
first claim (15 500 cycles at 250 MHz), every other interrupt held off
with it; the first configuration after a bus reset, the one a host makes
at every enumeration, finds nothing draining and waits nothing. A host
that changes the configuration with transfers still queued would be the
one to reach a late completion at all; Linux disables the endpoints and
kills their transfers before it sends the request.

## The drop instant and the boot cause

The pull-up is BCDR.DPPU, the block's own 1.5 kOhm on D+ (61.6.6), and
the pad follows the bit at once: this block has no isolation latch that
holds the pad through a reset. A system reset of any source and a
Standby's exit put every register of the core domain at its reset value
(11.3.1, 11.3.2), BCDR among them, so the line drops at the reset itself
and there is no way for the block to vanish from the bus short of a
reset of the core domain, which reboots the chip. The controller stamps
the instant the line last dropped, in the device's kernel ticks, where
it happens: `connect(false)` and `release()` where they clear DPPU,
`init()` where its reset pulse drops a pull-up nothing vouched for, and
`line_down()`, which the device's `init()` calls after a warm boot -
a reset pulse from the RCC (no clock of the block's own is needed), the
pads to analog - and which stamps an instant later than the true drop at
the reset, so the first attach waits at least the minimum.

Whether a boot is cold is the reset driver's answer
(`Reset::boot_cause()`, [reset.md](reset.md), which has the whole map):
cold only for a record of BORRSTF with PINRSTF and nothing else, no
Standby flag (PWR_PMSR.SBF), and no mark of an earlier run in `.noinit` -
a power-on or a brown-out that this boot followed. The record is read,
and the mark written, at the image's start, before any constructor and
`main()`: a program that clears the reset flags or the Standby flag at
any moment (`Reset::take_flags()`, `Pwr::clear_mode_flags()`) cannot
change what `boot_cause()` answers. A debugger's flash whose loader
overwrites `.noinit` loses the mark, and the boot after it reads cold:
the first raise then skips the minimum, while the reset and the flash
have held the line down far longer than a hub needs to see the
disconnect ([reset.md](reset.md)). Every other record is
warm: a watchdog, the core's software reset (a debugger's reset through
SYSRESETREQ among them), the pin (a debugger's NRST among them), a
Standby's exit, a low-power security reset, or no flag at all. The
controller's `cold_line()` adds the block: a cold record and its bus
clock found gated (APB2ENR.USBEN clear, the reset value) - a debugger that
loads and starts an image without a reset finds the previous program's
block running, and reads warm whatever the record says. A wrong warm
reading costs a first attach the minimum detach; a wrong cold one would
skip a disconnect the host must see, which is why every uncertainty
reads warm.

## The cost

Measured by letter h (fewest cycles of 64 runs at 250 MHz, interrupts
masked, each run after an untimed one that warms the instruction cache),
the block's accesses and the driver's two copies:

| | cycles |
|---|---|
| a CHEP register read | 6 |
| a packet-memory word read / write | 6 / 4 |
| `pma_write()`, 64 bytes into the packet memory | 82 |
| `pma_read()`, 64 bytes out of it | 145 |
| ES0565 2.20.1's wait, per received packet | 200 |

The two copies are word loops of four instructions, a load, a store, a
compare and one taken branch a word, over 32-bit accesses, which are all
the packet memory takes (61.7). Letter h judges the slowest of 64 runs of
each copy, and of endpoint zero's empty packet and stall, under the cost
model's figure for its path as the listing counts it ("Endpoint zero at a
setup packet"), the packet-memory words at two accesses each for the
arbiter's share (61.4.5); the two hand-over paths again under letter k's
sixteen copies, against the figure plus the contention term for four
ports of word bursts. Counted in the listing between the cycle counter's
two reads:

| timed path | instructions, taken branches, literals, block accesses, extra registers | the model's bound, cycles | under the copies |
|---|---|---|---|
| `pma_write()`, 64 bytes, called | 77, 18, 0, 32, 6 | 406 | - |
| `pma_read()`, 64 bytes, inlined | 66, 15, 2, 32, 0 | 373 | - |
| endpoint zero's empty packet, `submit_in(0)` whole | 69, 17, 5, 5, 27 | 256 | 3440 |
| endpoint zero's stall, `stall_control()` whole | 35, 11, 5, 3, 6 | 137 | 1705 |

The measured figures of the table above are fewest runs; the slowest
runs, which the verdicts judge, and every figure under the copies are
not yet measured on the boards ("Not covered yet").

Counted in the release listing of `test_stm32h5_usb` on the
stm32h562rg-release and stm32h562vg-release presets (the same code on
both), the paths a packet takes in the driver:

| path | instructions |
|---|---|
| a bulk OUT packet's service, double-buffered, a credit beyond it: the register read, the store that clears VTRX and grants the next packet, the count, the report's bit (`service()`) | 105 at most (104 for buffer A), plus the copy's 64 and the erratum's spin |
| a bulk IN packet handed over, 64 bytes from a word boundary, endpoint not halted (`submit_in()`) | 54, plus the copy's 64 |
| endpoint zero's hand-over, from the first CHEP0R read to the corrective store, the longest path (`hand_over_control()`) | 33 |
| the doorbell, per control request and never on the bulk path: the device's test of its two words, the queue's push (19 of its instructions with interrupts masked, the queue's own guard) and the count's store | 37 |

What the two first rows carry beyond the bare packet: the service tests
that the register is claimed (a late completion on a drained register is
dropped there) and the halt the driver keeps, both from the one byte it
loads anyway for the endpoint's number (`ea_`, the halts its bits 4 and
5), a compare and a test, and calls the erratum's spin out of line;
`submit_in()` calls the copy out of line and tests the kept halt too ("A
transfer in flight"). That is some twenty of the service's instructions
and ten of `submit_in()`'s, under 100 cycles a packet between them,
against a packet every 52.6 us (13 150 cycles at 250 MHz). The per-entry
pass never clears its report in memory and calls no memset: no verb
takes the report's address (`service()` returns what it adds), so its
fields live in registers and the pass's few stack slots; a bus reset's
lay-out and a configuration's `deconfigure_endpoints()` fill the
driver's tables with three calls to memset each.

The program's side of the port takes no guard: a write publishes its
bytes and pends the vector when no packet is in flight, a read pends it
once per credit it frees, and neither masks interrupts (letter v counts
the guards a write from idle takes, zero by the port's design).

The vector's whole body per packet - the device's pass, the controller's
report, the port's ring - walked through the same listing by an
emulator of the core over a model of the block (one cycle an
instruction, one more for a taken branch, for a call and for a load whose
value the next instruction uses, n + 1 for a load or store of n
registers; the flash's wait states and the instruction cache's misses
left out), from the vector meter's first cycle-counter read to its last,
as letter v times it:

| path | instructions | the model's cycles |
|---|---|---|
| a bulk IN completion, the next 64-byte packet handed over from the ring | 376 | 576 |
| a bulk OUT completion, double-buffered: the packet into the ring, the next reception granted, the erratum's 200-cycle wait among them | 621 | 902 |
| a 64-byte `write_bulk()` from idle, the write alone: the copy into the ring, the look at the packet in flight, the port's epoch, the pend | 129 | 201 |
| the vector's pass that pend raises: the packet handed over | 294 | 464 |

What the device's pass adds to a packet: the call into `pass()` and its
nine saved registers (some 25 cycles; the pass is out of line, shared
with the panic drain, so the call is inside the meter's interval), one
test of the report's rare events before every branch for them, one turn
of the walk over the report's set bits, the port's `serve()` one load and
a compare when the program asked for nothing since the pass before, the
answer's tag one load and a compare. A vector that posts no edge binds
`isr_without_edges()` and reads no class's edges.

Letter v times the vector between its meter's two cycle-counter reads:
the call into the pass and the pass's register saves are inside that
interval, the core's exception entry and exit outside it. It times a
write from idle in two figures, the write alone and the pass its pend
raises: the write runs with the block's line disabled at the NVIC (its
LineGuard, which masks no other interrupt), so the pend leaves the vector
pending, and the vector runs, metered, when the line is enabled again -
before the next instruction, by the guard's barrier - and the letter
judges that every write's window saw its pass and that each pass handed
the packet over.
None of it has run on the boards yet ("Not covered yet").

Against the bus: full speed carries at most 19 bulk packets of 64 bytes a
frame, 1216 KB/s, one every 52.6 us.

## How to use it

A complete program: a CDC port that greets the host once it opens the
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

**The same program from a PLL** changes two lines, and drops the CRS with
the HSI48:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, board::hse_hz, brio::HseMode::crystal,
                             brio::PllOutputs{.pll3_q = 48'000'000}>;   // in board::Clock's place
using Usb = brio::UsbOn<brio::UsbKernel::pll3_q>;                       // in brio::Usb's place, everywhere
```

**After a Stop** (a program that stops with the port configured, the host's
bus still running; the device's sleep ceiling keeps the idle path out of
Stop while it is attached, so this is a program's own sleep site). On a PLL
output nothing is owed: once the sleep site's `resume_clock()` has locked
the PLL the block counts the host's frames again and the device is still
configured. On the HSI48 the block is deaf - the Stop turned the oscillator
off and nothing puts it back - until the program starts it
(`Rcc::hsi48_enable(true)`, `Rcc::hsi48_wait_ready()`); the CRS kept its
enable bits and the block its registers, and the frames come again. What
works whatever happened is the device taken off the bus and back:
`UsbDetach`, then `UsbAttach`.

The identity 1209:0001 is pid.codes' test pair, meant for a device that
is not a product. The program reads the unique ID at its RM0481 address
(`UID_BASE`, ST's header's name) because the stratum has no verb for it.
With two ports in one device, or another class beside the CDC port,
`fits()` counts the endpoint numbers against the seven registers at
compile time.

## Bench findings

These are the block's and the driver's engine's findings - the register
values, the timings the silicon sets, the copies, the CRS - measured by
`test_stm32h5_usb` on both boards (the console on the probe's UART, the
board's USB-C to a Linux host, cdc-acm bound to the port, pyserial as the
host end), many runs of each letter on each board over several builds,
and both boards enumerated at once, told apart by their serial strings.
The suite's opening comment lists every letter; `z`, the all-key, runs
all the ones that need no host. The active-object device and its port
over this controller have not run on the boards yet: what the suite's
letters would establish of them is under "Not covered yet".

- THE BRING-UP: `init()` in 11 us with the HSI48 already running (its
  start-up is 2.1 us typical, DS14258 table 44), VDDUSB valid, the CRS
  on, USBSEL on the HSI48, the pull-up down; the erratum's wait 200
  cycles at 250 MHz.
- THE ENUMERATION: the host configures the STM32H562RGT6 0.34 to 0.45 s
  after the pull-up rises - two bus resets, 13 setups, 3 stalls
  (requests the device's rules answer with a stall, the device qualifier
  among them) - and reads the eighteen device bytes, the 67
  configuration bytes and the three strings back; the CDC port's three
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
  eight registers, a further claim is refused. Letter b's judgement of
  the deconfiguration - every status disabled at once, the fields kept
  while the registers drain, the next claim clearing them after the
  drain - has not run on the boards ("Not covered yet").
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
- A REQUEST THE DEVICE NEVER SAW: behind the VIA hub a CLEAR_FEATURE of
  letter j now and then comes back to the host as failed while the
  device's counts show it neither received nor stalled; the host script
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
- THE DOUBLE-BUFFERED OUT'S BUFFER ORDER: the driver reads the
  descriptor's first word when DTOGRX reads 1 after a reception, as ST's
  HAL does (`HAL_PCD_EP_DB_Receive`); RM0481 table 687's receive rows,
  read by their descriptor names, put that packet in the second word
  (the rows' parenthesized labels name ADDR_RX/COUNT_RX in both columns).
  The echoes decide for the HAL's reading: they run through the
  double-buffered OUT in chunks of 1 to 300 bytes, and a read of the
  other word would return each packet's predecessor with its count.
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
- A HOST-SIDE TRAP: ModemManager probes a new CDC port that declares the
  AT-commands protocol - the CDC port declares protocol 1
  (util/usb/cdc_port.hpp) - and may take what a program sends when the
  port opens (seen here: four bytes not ours in the port's receive count,
  under the kernel console over this block). A udev rule that sets
  `ENV{ID_MM_DEVICE_IGNORE}="1"` for the device's vendor and product
  keeps it away.
- THE 48 MHZ FROM A PLL, the CRS off: the suite built over PLL3's Q (the
  system at 250 MHz) and over PLL1's Q (the system at 240 MHz, PLL1 a
  480 MHz VCO, P / 2 and Q / 10), each from the 8 MHz crystal, the HSI48
  path beside them, every letter green on each and no bus error counted
  but for one in an enumeration on PLL3's Q of the STM32H562VGT6; `init()`
  in 11 to 12 us with USBSEL 10 or 01 and the HSI48 off.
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
- THE THROUGHPUT (letters v and l, the port's pour and the host's, twelve
  runs of each letter over the two boards): the device poured 832 to 1024
  KB/s into the port in 3 s and took 898 to 968 KB/s from the host in 2 s,
  with sixteen copy engines (letter l) as without (letter v); the vector
  spent some 600 cycles a packet pouring and some 920 taking, so the rate
  is the host's schedule against the bus's 1216 KB/s. The letters' floors
  are these figures' least less their spread (676 and 833 KB/s, the
  arithmetic beside the verdicts).
- CONFIGURED AFTER THE HOST (letter q): the host took SET_CONFIGURATION's
  status stage 800 to 810 us after the device had answered it, on the
  STM32H562RGT6, ten attaches; the device reads CONFIGURED only once it
  has, or once the host's next request shows it moved on
  (util/usb/usb_device.hpp, [design/usb.md](../design/usb.md)), so a
  program that leaves the bus on CONFIGURED leaves after the host's
  request, never inside it, where the host fails the request ("can't set
  config #1": error -32 behind one hub chip, -71 behind another).

## Not covered yet

Driver gaps, each with its reason:

- The HSI48 path on every part but the STM32H562 and H563: the CRS's
  tolerance limit is derived from the HSI48's trimming step, in data
  sheets not read ([crs.md](crs.md)); the PLL path compiles there, not
  run.
- Host mode: brio has no host side, by decision
  ([../design/usb.md](../design/usb.md)).
- Isochronous endpoints and the 512-byte threshold: no class streams;
  refused by `fits()` and `configure_endpoint()`.
- A double-buffered bulk IN: the device's one IN packet per endpoint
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
- Remote wake-up acted on by the device: acknowledged and not recorded,
  `remote_wakeup()` a bench verb ([../design/usb.md](../design/usb.md));
  born with the first program that sleeps through a host's suspend.
- VBUS sensing: the block has none (table 685), so the report never
  carries the cable's supply; what the block reports when a self-powered
  board is unplugged was not measured, since nobody unplugs a cable on
  the bench.
- A low-power suspend (the system into Stop while SUSPRDY stands): the
  CRS freezes in Stop and the HSI48 stops (RM0481 table 128, 11.4.9), and
  the block's wake line was not armed, so both sleep ceilings are `light`;
  a meter and a program that sleeps through a host's suspend would
  measure a deeper one. A Stop with packets in flight is not run either
  ("After a Stop", above).

Implemented but not bench-verified, each with what would measure it:

- The active-object device and its port over this controller, built for
  both presets and host-tested over the STM32H5's simulated shape
  (`test/test_usb_device`): the enumeration with the device's worst answer
  against 50 ms and not suspended after it (letter a); the re-attach, the
  line down more than 99 ms between the detach's reply and the last poll
  that sees the pull-up's bit clear (letter e); the suspend in the attach
  window and its end at the host's reset (letter f); print onto a closed
  and an unread port returning within 200 us (letter n); a write from idle
  taking no guard, the write's two figures and the vector's cycles a
  packet against the counts of "The cost", and the vector's entries
  against the packets and the pends, at least one for every two packets
  in (the second report of a pass) and one a packet out (letter v); the
  echo, the halts, the line
  coding, the NAK flow control, the zero-length packet, the host's suspend
  and the remote wake-up, the two buffers' worth with the port held 20 us
  a packet - both now re-granting before the port runs - and the
  single-buffered OUT's bytes with the port held 100 us a packet, the
  re-arm meeting a completion standing unserved (letters y, j, w, x, t,
  s, u, o, k, l). The suite's runs on both boards, ten to twenty of each
  new or changed letter, would establish them.
- `Reset::boot_cause()`'s cold reading after a power cycle, and warm after
  a pin reset, a watchdog and a Standby's exit: letter a prints the cause
  at each boot; a power cycle of the hub's port, the reset pin and a
  Standby's wake would establish each reading.
- The hand-over's window: computed from the listing's counts and the cost
  model, the model and its contention term judged against the slowest of
  the timed paths, alone and under letter k's sixteen copies, by letter h
  (not yet run on the boards in this form); the race itself needs a host that abandons a
  control transfer within microseconds, which no bench host does - a
  protocol analyser's generator would.
- `deconfigure_endpoints()` and the drain ("A transfer in flight"):
  letter b judges every status disabled at once, the fields kept, and the
  next claim returning no sooner than the drain and clearing the rest; it
  has not run on the boards in this form. The read-back loop's second and
  third passes and a late completion dropped by its service need a host
  that sends SET_CONFIGURATION with a packet in flight on a data endpoint
  - a protocol analyser's generator would.
- A halt that a transaction taken before it turns to NAK, written again
  by that completion's service: needs a SET_FEATURE(ENDPOINT_HALT) landing
  inside a transfer's last packet, which letter j's host sends only by
  chance; a protocol analyser's generator would.
- The halt's release on a direction not halted, the status untouched:
  letter j's host clears the bulk IN with no halt before it, over a packet
  in flight, and judges the bytes; the letter has not run on the boards
  since the release took this form.
- A double-buffered OUT's halt released over a completion standing
  unserved, the buffer recorded at the release and the grant made after
  the copy: the device never reaches it - no packet completes on a
  stalled endpoint, and one that completed before the halt is served by
  the report of the pass that carries out the host's clear, before the
  clear - so only a program that called `stall()` itself would.
- A refused `init()` turning off the VDDUSB detector and the HSI48 it had
  turned on: a board whose VDDUSB is absent, or an HSI48 that does not
  start, would.
- The PLL path on every RM0481 part but the H562 (PLL2's Q on the
  H543/H553 among them): compiled for every header, the block and its
  packet memory identical by RM0481 61.2 and table 684, the pads taken
  from DS14258, which covers the H562/H563 alone; one of those parts on a
  board, its port enumerated, would measure it.
- `configure_endpoint`'s fold refused over an OUT already armed: no class
  claims an IN after arming its OUT; a class written that way would.
- A SETUP of a length other than eight answered with a stall: a host
  never sends one; a protocol analyser's generator would.
- The packet-memory overrun counted above zero: never seen on the bench;
  a CPU held off the packet memory past the arbiter's share would.
- One service per register per report, the second ending the call with
  `more`: a second completion on one register within one call needs a
  call longer than a packet's 50 us, which this clock never makes; a slow
  system clock and a held vector would show it.
