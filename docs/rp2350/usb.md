# USB (RP2350)

This document is for a programmer who wants the RP2350's own USB
connector to carry something: a serial console or a byte link to a
host, with no UART bridge in between. `brio/rp2350/usb.hpp` is the
chip's USB controller in device mode, `Usb`, a monostate (a type with
only static members, used without an object; the chip has one
controller and one PHY on its own two pins). It moves packets and
nothing more: the enumeration, the descriptors and the classes are the
target-independent stack above it, `UsbDevice` in `util/usb/device.hpp`,
and `UsbCdcAcm` in `util/usb/cdc.hpp`, a serial port the host sees as a
CDC ACM device and the program sees as a byte transport, the same
surface a UART has ([design/usb.md](../design/usb.md)). The same source
runs on the Cortex-M33 pair and on the Hazard3 pair.

The smallest use, a serial port on the board's USB-C, is the first block
under "How to use it" below - an excerpt: it assumes the includes, the
platform `P`, the clock's tag object `clock` and the console's
`SerialLines`, and leaves `string()` to write:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll, 150'000'000UL>;   // E12 wants > 52.8 MHz
using Port = brio::UsbCdcAcm<brio::Usb, P>;                            // interface 0, endpoints 1 and 2
struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count), Port::descriptors);
    static std::span<const uint8_t> string(uint8_t index);   // 0 the languages, then the strings
};
using Device = brio::UsbDevice<brio::Usb, Descriptors, Port>;

extern "C" void isr_usbctrl() {
    Device::isr();
    if (Port::take_rx_edge()) { brio::post<SerialLines>(brio::RxActivity{}); }
}

// in main(), after SysClock::init():
if (!brio::Usb::init(clock)) {   // clears MAIN_CTRL.PHY_ISO last of all
    for (;;) {}                  // no PLL lock, or the block did not leave reset
}
brio::enable_interrupts();
Device::start();                 // the pull-up: the host enumerates from here
while (!Port::dtr()) {}          // configured, and a program has opened the port
brio::print(Port{}, "hello", brio::crlf);
```

Line by line: `SysClock` is the program's clock type, here the system
PLL at 150 MHz ([clock.md](clock.md)), and `clock` its tag object;
`Port` is the CDC ACM class over this controller, `P` the program's
platform type ([platform.md](platform.md)), whose critical section the
class's program side takes; `Descriptors` is what the host reads during
enumeration - the device descriptor (1209:0001, pid.codes' test pair,
class 2, communications), the configuration built from a header and the
port's own descriptors, and a `string()` function the program writes;
`Device` is the stack over the controller, the descriptors and the
classes; `Usb::init(clock)` brings clk_usb up from the USB PLL, takes the
block out of reset, configures it, lifts the PHY's isolation last and
leaves the pull-up down; `Device::start()` raises the pull-up, which is
when the host sees a device and enumerates it; `isr_usbctrl` is the
controller's interrupt handler under the crt's name, the same on both
architectures, and `Device::isr()` is the whole stack, enumeration
included, run in that handler; `take_rx_edge()` says a packet has just
filled an empty receive ring, and the handler posts `RxActivity` to the
program's line-assembling active object (`SerialLines` here: an active
object is a component of a brio program with its own event queue,
served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)); and `print`
writes to the port as it would to a UART.

What decides correctness even there. Erratum RP2350-E12 makes the system
clock's rate part of the contract: clk_sys must run at least ten per cent
above clk_usb, 52.8 MHz, while the controller is in use, and `init()`
refuses at compile time a clock type that does not; the erratum's own
boundary, not a margin brio adds. The PHY comes out of reset isolated
(MAIN_CTRL.PHY_ISO), and only `init()`'s whole sequence lifts it in the
order the chapter asks; after a power-down of the switched core domain
the isolation is back, and the way back is `init()` again with the
reconnect forced through the pull-up (the second block below), since
whether the host notices the re-init is not the program's to choose.
The port only takes bytes once the host has configured it: before that its
`write_byte`
refuses every byte, so a `print` issued earlier waits, in the caller's
context, until a host has configured the port - with no host attached,
for ever. Configured is not opened: with nobody reading the port the
transmit ring fills and a `print` waits again; DTR (`Port::dtr()`), which
a host raises when a program opens the port, says that somebody reads,
and `write_bulk()` never waits. And the program side of the class
(`write_byte`, `read_byte`, `print` over them) runs in main context, an
active object's dispatch or `main()`, never in an interrupt handler:
`Device::isr()` is the ring's other end.

The rest of this page, in order: the documents of record; what the
silicon does (the dual-port RAM, the one new duty, the three moved reset
values, DP and DM as pads, erratum RP2350-E12, LINESTATE_TUNING, the
diagnostics, the errata fixed); the types and verbs; the cost; how to use
it; the bench findings, against a Linux host on both architectures; and
what is not covered.

## Documents of record

The RP2350 datasheet (build 80d627281ed5), 12.7 (the
controller: 12.7.1 what it is and the 4 kB of dual-port RAM that is its
whole interface, 12.7.2 "Changes from RP2040" - 12.7.2.1 the errata fixed,
12.7.2.2 the new features, 12.7.2.2.3 the device ones and 12.7.2.2.4 the
error handling -, 12.7.3 the architecture with 12.7.3.7.1 the concurrent
access rule, 12.7.3.7.2 the memory map, 12.7.3.7.3 and 12.7.3.7.4 the
endpoint and buffer control words, 12.7.3.8 the device controller packet
by packet, 12.7.3.10 the VBUS signals, 12.7.5 the registers), 9.4 (the
function tables, and table 679's BANK 1, which is where the DP and DM
pads live), 8.6 (the PLLs), 7.5 (the subsystem resets), 3.2 (the
interrupt line), and Appendix D's **RP2350-E12**, the one item filed
against this block. docs/design/usb.md for the stack and the contracts.
The driver: `brio/rp2350/usb.hpp` (`Usb`, the endpoint controller) over
`clock.hpp` (`Clocks::usb_select`, `PllUsb`) and `resets.hpp`; the stack
`util/usb/device.hpp` and the class `util/usb/cdc.hpp` above it. The
reference suite: `test_rp2350_usb`, the host as the other end, from one
source on both of this chip's architectures (a letter is one command key
of the suite's console and the group of verdicts it runs; `z` is the key
that runs every letter but the four host-assisted ones, `y`, `w`, `v`
and `x`, which run by name, each with a host script at the other end).

## What the silicon does

One controller, one full-speed PHY on the chip's own two pins with its
pull-up, and 4 kB of dual-port RAM that is the whole interface between
the core and the controller: the eight-byte setup packet at offset 0, an
endpoint control word per endpoint and direction (the type, the buffer's
offset, single or double buffered, an interrupt per buffer), a buffer
control word per endpoint and direction (the length, the data PID, FULL,
AVAILABLE, STALL; a second half for the second buffer), endpoint zero's
64-byte buffer at 0x100 and 3840 bytes of buffer space from there - sixty
64-byte buffers, two of them endpoint zero's own pair, so fifty-eight are
left to hand out from 0x180. The registers at 0x50110000 hold the device
address, the muxing onto the PHY, the SIE's control and status (the bus
reset, the setup packet, suspend, resume, the error flags), the interrupt
quartet, and BUFF_STATUS - one bit per endpoint and direction - that says
which buffers completed. The register block answers the atomic aliases of
2.1.3 natively, and the CLEAR alias is the one way every status bit of
this block is cleared - the SIE's flags, BUFF_STATUS, EP_ABORT_DONE,
EP_STATUS_STALL_NAK, the error counters, the watchdog's fired bit - which
is the idiom 12.7.4.2's own listing uses and which leaves whatever else
lives in the register alone. The dual-port RAM answers no alias
(12.7.3.7), so every write into it is a plain store.

A buffer is handed over by writing its control word in two steps, the
length and the PID first and AVAILABLE after a few cycles, because the
controller reads the word at 48 MHz while the core writes it at 150
(12.7.3.7.1 and the warning under table 1305).

**Everything of the RP2040's controller is here and works the same
way** - 12.7.2 says so in as many words - and what is added is the following.

**The one new duty: MAIN_CTRL.PHY_ISO.** It resets to 1, it isolates the
PHY from the switched core power domain, and while it stands the PHY does
nothing at all. Software must clear it at start-up and after a
power-down: it is the one line of RP2040 software that does not carry
over. The driver clears it last of all - after the muxing, the power
overrides, the controller's own enable, the SIE and the interrupt mask -
which is 12.7.2.2.1's "remove isolation once software has configured the
controller", and which leaves the chapter's register order otherwise
exactly as it stands.

**And it is not a disconnect.** Isolating the PHY cuts it from the
switched core domain; it does not take the pull-up off the wire, and
while it stands the host is told nothing. The re-init afterwards is
another matter. The block's reset clears the pull-up bit, `init()` lifts
the isolation with the bit still clear, and `Device::start()` sets it
again: between the two stores the pad's pull-up is off. A hub calls a
disconnect after 2.0 to 2.5 us of SE0 on the line (USB 2.0 7.1.7.3),
and the line first has to fall under the pull-downs of the port the
device is plugged into. Measured, that gap is 38 to 300 cycles at
150 MHz, 0.25 to 2.0 us, varying from run to run; usually the host
misses it - **no bus reset arrives in six seconds**, the host goes on
addressing the address it assigned, while the device's own stack has
been reset to DEFAULT and answers only at address 0 - and sometimes it
catches it and enumerates the device afresh. A program coming back
from a power-down cannot choose between the two, so it must force the
reconnect: drop the pull-up long enough for the host to run its
disconnect debounce, then raise it.
`Device::stop()`, half a second, `Device::start()` is that, and it is
the only way back that does not depend on the host.

**Three reset values moved**, and all three are answered by writing the
register whole rather than setting bits into it:

| Register | RP2040 reset | RP2350 reset | Why it matters to a device |
|---|---|---|---|
| `MAIN_CTRL` | 0x00000000 | 0x00000004 | PHY_ISO set: the PHY is isolated until told otherwise |
| `USB_MUXING` | 0x00000000 | 0x00000001 | TO_PHY already set, to match the PHY's isolation latches |
| `SIE_CTRL` | 0x00000000 | 0x00008000 | PULLDOWN_EN set - the host's termination, so the pins do not float while the block is unused; a device must drop it |

**DP and DM can be ordinary pads.** They are GPIO 56 and 57 of **bank
1** (table 679), whose function-select registers are the IO_QSPI block's
`USBPHY_DP_CTRL` and `USBPHY_DM_CTRL` and whose SIO face is the high
bank's bits 24 and 25; `USB_MUXING.USBPHY_AS_GPIO` is the other half of
the route. Neither is ever taken here: bank 1's FUNCSEL resets to NULL
and nothing in this stratum writes it (`pin.hpp` is bank 0 alone), and
`init()` stores `USB_MUXING` whole, so USBPHY_AS_GPIO, TO_EXTPHY,
TO_DIGITAL_PAD and SWAP_DPDM land clear whatever a previous image left.

**Erratum RP2350-E12 replaces the RP2040's E16, and is stricter.** Eight
SIE_STATUS flags (TRANS_COMPLETE, SETUP_REC, STALL_REC, NAK_REC,
RX_SHORT_PACKET, ACK_REQ, DATA_SEQ_ERROR, RX_OVERFLOW) and six INTR
flags cross from clk_usb to clk_sys without adequate synchronisation and
can be lost when clk_sys is at or below clk_usb. The workaround is a
frequency rule: **clk_sys at least ten per cent above clk_usb** - 52.8
MHz, not 48 - while the peripheral is in use. The quasi-static bus states
(reset, suspend, resume) are exempt. It affects A2, the bench's stepping, A3 and
A4; A3's mitigation covers the signals the bootrom uses, and "software
must not rely on these fixes".

**LINESTATE_TUNING is a register to leave alone.** 12.7.2 says so
plainly, and its reset value 0x0f8 already has every device-side fix on:
wake from suspend on any bus activity, the receive-error quiesce, the SE0
chatter fix, the bit-stuff fix, and the buffer-control DOUBLE READ that
makes the two-step AVAILABLE write unnecessary. The driver reads it and
has no verb that writes it - a negative of the family check asserts the
absence rather than a comment promising it. The two-step write is kept
all the same, because 12.7.3.7.1 still prescribes it.

**The diagnostics the RP2040 had not** (12.7.2.2.4), none of them on the
path a packet takes: a two-bit transmit error count per endpoint and a
receive transaction/sequence pair per endpoint (EP_TX_ERROR,
EP_RX_ERROR) that replicate the host's own error count, so a program can
tell that the host has probably given the endpoint up; a short packet
flagged in its own right (SIE_STATUS.RX_SHORT_PACKET) and, for endpoint
zero, SIE_CTRL.EP0_STOP_ON_SHORT_PACKET; two free-running 21-bit counters
of the 48 MHz domain, one raw and one latched at the last start of frame;
SM_STATE, which exposes the main, bus-control and receive-deserialiser
state machines; and DEV_SM_WATCHDOG, a watchdog on an 18-bit limit of
clk_usb cycles that raises a flag when the device state machine stays out
of idle too long and, if its own RESET bit is set, forces the machine
back to idle as well.

**Every RP2040 USB erratum is fixed** (12.7.2.1): E2 (the device endpoint
abort that would not clear) and E5 among them, so the abort path is
usable here, and E3, E4 and E15, which were the host side's and the
device receive state machine's. Nothing in this driver is a workaround.

The host half of the block (12.7.3.9, with SOF_WR, INT_EP_CTRL,
NAK_POLL, the fifteen polled interrupt endpoints and the new
stop-on-NAK feature of 12.7.2.2.2) is not reachable from this driver, by
design: brio has no host side.

## Types and verbs

- `usb_clk_sys_ok(hz)`: erratum RP2350-E12's rule as a predicate.
  `Usb::init` asserts it at compile time against the clock it is handed.
- `Usb`, a monostate: `init(clock)` (the USB PLL at 48 MHz if it is not
  there already, clk_usb from it, the block out of reset, its RAM
  cleared, then the chapter's own register order - USB_MUXING, USB_PWR
  with VBUS detection forced because the board wires no VBUS pin,
  MAIN_CTRL enabling the controller in device mode, SIE_CTRL, the
  interrupt mask - each of the three written whole so that the moved
  reset values cannot survive, and the PHY's isolation lifted last of
  all, which is what 12.7.2.2.1 asks for; the pull-up stays down),
  `release` (the line dropped, the PHY isolated again, the block back
  into reset - for a block `init()` has taken out of reset, its first
  acts being register writes).
- The `UsbController` contract: `connect(on)` (the pull-up),
  `set_address`, `configure_endpoint(address, type, max)` (64-byte
  buffers handed out in claim order; a bulk OUT endpoint gets two
  halves), `deconfigure_endpoints`, `stall` / `stalled` (endpoint zero's
  armed in EP_STALL_ARM too; a data endpoint's keeps its packets, below),
  `submit_in(number, data)` (the packet copied into the RAM, the PID kept
  per endpoint and direction, endpoint zero's restarted at DATA1 by a
  setup packet), `submit_out(number, max)` (the next half in turn on a
  double-buffered endpoint, its own 16-bit control word),
  `out_data(number)` (the bytes where they lie in the RAM),
  `copy_out_data(to, from, n)` (a copy out of that RAM: on the Cortex-M33
  half the RAM is read on word boundaries, a byte at a time before the
  first and after the last, because it lies in the peripheral region,
  Device memory to that core, where an unaligned load faults
  (3.7.4.3.2), and `memcpy` there reads its source at any offset; on
  Hazard3 it is `memcpy`, whose copy across alignments reads aligned
  words), `setup()`, `take_events()` (the SIE flags and
  BUFF_STATUS read and acknowledged, the completed half and its length
  read first); `out_slots` (two: what a class arms at once).
- The readbacks: `connected`, `suspended`, `vbus_detected`, `pulled_up`,
  `address`, `frame` (the last start-of-frame number), `sie_status`,
  `line_state`, `take_errors` (CRC, bit stuff, overflow, timeout, data
  sequence), `buffers_used`, `buff_status`, `buff_cpu_should_handle`.
- The PHY's isolation and the muxing: `phy_isolated`, `phy_isolate(on)`,
  `controller_enabled`, `phy_as_gpio`, `muxing`.
- LINESTATE_TUNING, read and never written: `linestate_tuning`,
  `buffer_control_double_read_fix`, `wake_on_any_bus_activity`.
- The diagnostics: `endpoint_errors(number)` (a `UsbEndpointErrors`
  record: the transmit count and the two receive flags),
  `clear_endpoint_errors`, `take_endpoint_error`, `take_short_packet`,
  `ep0_stop_on_short_packet(on)`, `sof_timestamp_raw`,
  `sof_timestamp_last`, `since_sof` (their difference, the 21-bit wrap
  taken into account), `sm_state` with `sm_main` / `sm_bus_control` /
  `sm_rx_deserialiser`, and the device state-machine watchdog:
  `arm_device_watchdog(UsbDeviceWatchdogConfig)` (a limit past eighteen
  bits is refused, not truncated), `disarm_device_watchdog`,
  `device_watchdog_armed`, `device_watchdog_limit`,
  `take_device_watchdog_fired`.
- The abort path: `abort(address, on)`, `aborted`, `abort_done`.
- The stall and NAK reporting: `stall_nak_status`, `clear_stall_nak`,
  `ep0_report(on_stall, on_nak)` - endpoint zero's two bits live in
  SIE_CTRL, because endpoint zero has no endpoint control word.
- `remote_wakeup()`: SIE_CTRL.RESUME, the device asking a suspended host
  to wake it.
- The interrupt surface: `interrupt_enable` both ways,
  `interrupt_raw`, `interrupt_status`, `force_interrupt`,
  `forced_interrupts`, `irq()`. The app binds `isr_usbctrl`, which is
  the same name on both architectures.
- The stack and the class are docs/design/usb.md's: `UsbDevice<Usb,
  Descriptors, Classes...>` with `start` / `stop` / `isr` and its
  counters, `UsbCdcAcm<Usb, P, interface, ep_notify, ep_data, rx, tx>`
  as a byte transport.

### A halt keeps the packets

A host's SET_FEATURE(ENDPOINT_HALT) sets the STALL bit of the endpoint's
buffer control word, the same word that says which buffers the controller
holds. `stall()` takes back the buffers still AVAILABLE, remembers them
(the packet's bytes stay in their buffer) and leaves STALL alone in the
word; a half of the double-buffered OUT that came full and waits for the
handler keeps its FULL bit and its length. What is submitted while the
halt stands is remembered too. The release offers them again from DATA0;
with nothing standing full, the double buffer starts over from half 0
with RESET_BUFSEL, as after a configuration. The word is the controller's
while AVAILABLE stands, so the change is made behind EP_ABORT, under
which the controller ignores the word, once EP_ABORT_DONE says the
endpoint is idle: at once, or at the end of a transaction under way, some
60 us; the wait is bounded. The abort is this chip's own verb, `abort()`,
measured on an idle endpoint ("Bench findings"). Read in the chapter and
not run on a board: letter j, below.

## The cost

What one 64-byte packet costs the core: the instructions the code
executes, counted, and the cycles the reference suite's letter v measures
on the WeAct RP2350A with clk_sys at 150 MHz and the code in flash behind
the XIP cache, twenty runs on each half over two sessions (the meter reads
the system timer, which counts clk_sys, by a call of three instructions at
each end, so some ten cycles of the meter lie inside each figure). A
vector's figure is each run's mean, its cycles over its interrupts, the
range across the runs; a masked section's is each run's least across the
runs, the largest single section named beside it. How the instructions
were counted, and why they are neither cycles nor a bound on them, is in
[../design/usb.md](../design/usb.md), "What a packet costs, and how it is
known". The Cortex-M33 first, Hazard3 after it.

| per 64-byte packet | instructions | cycles |
|---|---|---|
| the vector's body, a bulk IN completion that sends the next packet | 646 / 844 | 1002 to 1026 / 1102 to 1117 |
| of those, `submit_in()`'s copy and hand-over | 420 / 559 | not measured apart |
| the vector's body, a bulk OUT packet into the class's ring and the endpoint re-armed | 470 / 544 | 709 / 636 to 637 |
| with interrupts masked, in a `write_bulk()` that launches a packet lying in one run of the ring | 488 / 637 | 759 to 763, at most 1272 in a later run and 3782 in the first after a flash / 849 to 853, at most 1020 in a later run and 3223 in the first after a flash |
| the longer of the two masked sections when the packet wraps around the ring's end | 450 / 596 | 703 to 707, at most 961 / 805 to 809, at most 1065 |
| with interrupts masked, in a write that finds a packet in flight | 4 / 5 | not measured |
| with interrupts masked, in a `consume()` that arms two receptions at once, after a full ring | 224 / 247 | not measured |

One interrupt a packet each way, counted by letter v (as many interrupts
as packets out, 45 015 to 51 005 a run, or one more in three runs of
forty; as many in as came). The cycles are 1.5 to
1.6 times the instructions on the Cortex-M33 and 1.2 to 1.4 on Hazard3,
whose real image is built with the Zb extensions the count leaves out. A
received packet is copied once, out of the controller's RAM into the
class's ring, by `copy_out_data()`; a sent one once, the other way.
`submit_in()` writes that RAM a byte at a time. The masked section of a
launched packet is that byte copy and the two-step hand-over of the
buffer, in the main. At the best rates measured, 17 packets a millisecond
out on the Cortex-M33 and 16 on Hazard3, and 15 in on both, the IN vector
takes some 12 per cent of the core on either half, the OUT vector 7 and
6.

Of the 226 and 285 instructions of an IN interrupt outside
`submit_in()`, 83 and 96 are the class's `in_done()` and the ring's, and
the rest the driver's `take_events()` and the stack's dispatch, which
each stop at the last endpoint that reported.

## How to use it

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll, 150'000'000UL>;   // E12 wants > 52.8 MHz
using Port = brio::UsbCdcAcm<brio::Usb, P>;                            // interface 0, endpoints 1 and 2
struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count), Port::descriptors);
    static std::span<const uint8_t> string(uint8_t index);   // 0 the languages, then the strings
};
using Device = brio::UsbDevice<brio::Usb, Descriptors, Port>;

extern "C" void isr_usbctrl() {
    Device::isr();
    if (Port::take_rx_edge()) { brio::post<SerialLines>(brio::RxActivity{}); }
}

// in main(), after SysClock::init():
if (!brio::Usb::init(clock)) {   // clears MAIN_CTRL.PHY_ISO last of all
    for (;;) {}                  // no PLL lock, or the block did not leave reset
}
brio::enable_interrupts();
Device::start();                 // the pull-up: the host enumerates from here
while (!Port::dtr()) {}          // configured, and a program has opened the port
brio::print(Port{}, "hello", brio::crlf);
```

The port is a `ByteTransport`: a console's `LineReader` runs over it as
over a UART, and the source is the same on both architectures. The
identity 1209:0001 is pid.codes' test pair, meant for a device that is
not a product; a product states its own.

After a power-down of the switched core domain the PHY comes back
isolated, so the way back is the whole of `init()` again - not a poke at
one bit - and then the reconnect forced, since the host may or may not
have noticed the re-init (an excerpt; the half second is the program's
own wait, a time event in an active object):

```cpp
brio::Usb::phy_isolate(true);     // what a power-down leaves behind
Device::stop();
brio::Usb::init(clock);           // the isolation lifted last, once everything is configured again
Device::start();                  // back on the bus, which the host may or may not have noticed,
Device::stop();                   // so the reconnect is forced: the pull-up down...
// ... half a second later, long enough for the host's disconnect debounce:
Device::start();                  // ...and up again: bus resets and a fresh enumeration
```

The diagnostics are a report and not a path. A console command that says
where the bus is:

```cpp
brio::print(s, "phy_isolated=", brio::Usb::phy_isolated(),
               " since_sof=", brio::Usb::since_sof(),          // clk_usb cycles; < 48 000 on a live bus
               " ep2_tx_errors=", brio::Usb::endpoint_errors(2).tx_count,
               " sm=", brio::hex(brio::Usb::sm_state()), brio::crlf);
```

## Bench findings

On an RP2350 in the QFN-80 package, **stepping A2**, clk_sys at 150 MHz
and clk_usb at 48 MHz off the USB PLL, the board's own USB-C into a Linux
host, on BOTH architectures: `test_rp2350_usb` reports **29 pass, 0 fail**
on the Cortex-M33 pair and on the Hazard3 pair, from one source, each on
three flash-and-run cycles, with the three host-assisted letters run
beside them; and on the WeAct RP2350A (QFN-60, **stepping A4**) ten runs
on each half, every host-assisted letter ten runs beside them. Every
verdict reads the same on the two halves.

- **THE CONTROLLER COMES UP IN ABOUT 130 MICROSECONDS**: 133 to 135 us on
  the Cortex-M33 half and 108 to 110 us on the Hazard3 one, with clk_usb
  counted at **48 000 000 Hz** (48 000 062 once) and clk_sys at
  150 000 000 - well over erratum RP2350-E12's edge, which is 52.8 MHz.
  After `init()` MAIN_CTRL reads **0x1** (the isolation lifted, the
  controller enabled in device mode), USB_MUXING **0x9** (TO_PHY and
  SOFTCON, USBPHY_AS_GPIO clear) and SIE_CTRL **0x20000000** - the host's
  pull-downs, which reset SET on this chip, gone.
- **A LINUX HOST ENUMERATES THE DEVICE IN HALF A SECOND TO THREE
  QUARTERS**: 508 to 739 ms from `start()` to CONFIGURED, in **2 bus
  resets and 13 setup packets**, with **3 stalls** - the device qualifier
  and the strings a full-speed device has not, refused by the rules. The
  descriptors are 18 bytes for the device and 67 for the configuration
  (two interfaces, three endpoints) with four strings; the class's four
  buffers are handed out past endpoint zero's; the start-of-frame counter
  advances exactly **10 frames in 10 ms**; and the SIE error word is
  **0x0** through the whole of it.
- **THE TWO FREE-RUNNING 48 MHz TIMESTAMPS.** The raw counter advances
  **14 429 to 14 477 cycles over 300 us** - 48 MHz within half a per
  cent - and `since_sof` reads **18 024 to 40 002 cycles** on a live bus,
  always under the 48 000 that would be a millisecond. SM_STATE reads
  **0x100** and nothing above its three fields: main 0, bus control 0,
  receive deserialiser 1.
- **THE PER-ENDPOINT ERROR COUNTERS ARE CLEAR** after a clean
  enumeration, on endpoint zero and on the bulk pair alike, and
  ENDPOINT_ERROR reads 0; the write-to-clear pair reads back clear.
  LINESTATE_TUNING stands at its reset value **0xF8** - the
  buffer-control double read and wake-on-any-bus-activity fixes both on -
  and no verb here writes it.
- **THE DEVICE STATE-MACHINE WATCHDOG DOES NOT FIRE ON A QUIET MACHINE,
  which the register description leaves open.** Armed at its widest
  18-bit limit it reads back **262 143** and stands; over 20 ms it fires
  **0 times**, and **0 times** again at a millisecond's worth of cycles
  (48 000). So the counter is held while the machine is idle, and a limit
  past eighteen bits is refused instead of truncated.
- **THE ENDPOINT ABORT WORKS, WHICH IS THE RP2040'S ERRATUM E2 FIXED.**
  An idle endpoint's abort completes at once - after **0 or 1 status
  reads**, inside the 1 us step of the microsecond ruler the letter prints
  it on - and LIFTS - on the other chip it stood for ever - and the port
  is still configured with its bulk OUT armed afterwards.
- **A RECONNECT THROUGH THE PULL-UP** takes **528 to 553 ms** from the
  raise to CONFIGURED, with the host's bus reset counted (2 -> 5: three
  more) and a fresh address.
- **A RECONNECT THROUGH THE PHY'S ISOLATION IS NOT DEPENDABLE.** With
  PHY_ISO set for half a second and the whole bring-up run afterwards,
  the pull-up bit still reading 1 while the isolation stood, the pad's
  pull-up is off for **38 to 300 cycles (0.25 to 2.0 us)** between
  `init()`'s lift and `start()`'s connect, against a hub's 2.0 to 2.5 us
  disconnect detection. In 36 runs over both halves with the gap
  measured, the host missed it every time - **no bus reset in six
  seconds**, the device left in DEFAULT while the host goes on addressing
  what it assigned. In six more, the gap not measured, it caught it once,
  the first run after a flash: a disconnect reported a quarter of a
  second after the re-init (the hub reports its ports every 256 ms; none
  at the isolation's start), two bus resets and CONFIGURED in 551 ms. The
  suite judges that each outcome is whole and prints which one it met.
  The way back that does not depend on the host is the device's own
  pull-up, dropped for half a second: **395 to 400 ms** to CONFIGURED,
  three more bus resets, 36 runs.
  The isolation raises **no SIE error** either way.
- **THE PORT AS A BYTE TRANSPORT, AGAINST A LINUX HOST**, on the WeAct
  RP2350A (QFN-60, stepping A4) at the same clocks, through a hub, the
  all-key ten runs green on each half beside it. Echo, in chunks of 1 to
  300 bytes for seven seconds: **2.97 to 3.00 MB byte-exact on the
  Cortex-M33 half and 2.97 to 2.99 MB on the Hazard3 one**, no overrun -
  **424.8 to 428.8 and 424.7 to 427.5 KB/s round trip**, ten runs each.
  Throughput, letter v, the device's own count over a window that opens
  once the host has opened the port: device to host **960 to 962 KB/s on
  both halves** in one session, 15 packets a millisecond, and in other
  sessions with the same images **1048 to 1088 KB/s on the Cortex-M33 half
  and 1024 to 1026 on the Hazard3 one**, 16 to 17 packets a millisecond,
  the vectors' cost the same in all ("The cost"). Host to device **612 to
  964 KB/s on the Cortex-M33 half and 652 to 961 on the Hazard3 one**
  across the sessions, no overrun, the rate changing from run to run
  while the vector's cost stays the same. The other Raspberry Pi
  controller, with the same class, sent 895 to 927 KB/s in sessions of
  its own.
- **WHAT SETS THE RATES.** Host to device the device is not the limit:
  on the RP2040, whose controller this is, the bulk OUT's NAK latch never
  set during the window and was shown to work
  ([../rp2040/usb.md](../rp2040/usb.md), "Bench findings"). Device to host
  it is not established. The rate moves between sessions with the same
  image, so the PC's pace is part of it; and within the second session
  the half with the longer IN vector (Hazard3, 1103 to 1117 cycles
  against the Cortex-M33's 1002 to 1026) was the slower, so the
  turnaround of the single-buffered IN, which answers NAK from a packet's
  end until the vector has offered the next, is likely part of it too
  ("Not covered yet").
- **A CONSOLE'S LINES OF ODD LENGTHS** land at 32 offsets of the receive
  ring, all four positions within a word among them: 32 commands of five
  to nine bytes with their line ends, 248 bytes into the 256-byte ring,
  each of which drew an answer, on the Cortex-M33 half - where a copy out
  of the controller's RAM that read it at any offset would fault
  (`copy_out_data()`, "Types and verbs").
- **THE CLASS REQUESTS ARRIVE THROUGH THE CONTROL DATA STAGE.** A host
  opening the port at 19200 7E2 with DTR and RTS up is read back as
  **19200/7/2/2 dtr=1 rts=1**, the coding-change and line-state counters
  each advancing by one.
- **THE KERNEL CONSOLE RUNS ON THE CHIP'S OWN CONNECTOR, on both
  architectures**, and the serial string names the half: a host that has
  seen both images tells them apart by the device's name alone. Its own
  USB report on a live port reads state 3, an address the host assigned,
  2 bus resets, 16 setups, 3 stalls, the isolation lifted and the last
  start of frame a few thousand 48 MHz cycles old.
- TWO PORTS IN ONE DEVICE (letter x, host-assisted): the device restarted
  with a second `UsbCdcAcm` on interfaces 2 and 3 (notification on
  endpoint 3, the bulk pair on endpoint 4) - one configuration of four
  interfaces, 125 bytes, the descriptors glued in order - enumerates to
  CONFIGURED in 0.35 to 0.73 s, Linux's cdc-acm binding both as two
  ttyACM (by-id `-if00` and `-if02`, with no interface association
  descriptor); ten seconds of chunks of 1 to 200 bytes written to both,
  1.97 to 2.11 MB each way on each port, port A echoing them and port B
  each plus one, every chunk exact at the host with no overrun and no SIE
  error; then the one-port device back. Ten runs on each half.
- **THE HALTS OVER A RUNNING ECHO** (letter j, host-assisted): the PC halts
  and clears both endpoints of the bulk pair by control requests with a
  packet in flight, a queue behind it, the device writing into one halt
  and reading into another - 320 rounds a run, 5644 control requests,
  none failed, every byte back in order and every halt standing until its
  clear. Ten runs on each half.
- **THE STACK'S PASS OVER ENDPOINT ZERO**, with the shortened walk of
  `take_events()`, ran under every enumeration above and letter j's
  control requests, and all of them completed. That shows the pass does
  no harm on the common path; whether the case it exists for - a setup
  packet taken in the same pass as an older endpoint-zero completion -
  occurred in any of those runs, nothing counted ("Not covered yet").

## Not covered yet

Driver gaps, each with its reason:

- An offer of endpoint zero left standing by a control transfer the host
  abandoned is not withdrawn at a setup packet or a bus reset: the
  datasheet does not say that a setup packet clears AVAILABLE. Data of
  the next request that lands in it is served by the stack (above); an
  IN left offered can answer the next request's first IN. Read in the
  chapter and played on the simulated controller, on no board;
  withdrawing the two control words at a setup packet would close it,
  and the moment between the packet and the handler would stay open.
- **Host mode** (12.7.3.9, and the stop-on-NAK feature 12.7.2.2.2 added
  to it): brio has no host side, by decision (docs/design/usb.md). The
  registers that are host-only - SOF_WR, INT_EP_CTRL, NAK_POLL and the
  fifteen ADDR_ENDP of the polled interrupt endpoints - have no verb
  here, and a negative of the family check asserts that MAIN_CTRL's mode
  bit has none either.
- **Writing LINESTATE_TUNING**: declined. 12.7.2 says to leave it at its
  reset value, every device fix in it is already on, and a driver that
  offered the verb would be offering a way to turn a fix off. The
  absence is asserted by the family check.
- **USBPHY_DIRECT, USBPHY_DIRECT_OVERRIDE and USBPHY_TRIM**: the PHY
  driven by hand, pin by pin, and the pull-down trim. Nothing here needs
  the bus bit-banged, and the overrides are a way to break a working
  PHY; born with the first program that has to drive the lines with the
  controller off.
- **Isochronous endpoints and a double-buffered IN**: no class here
  streams, the single-buffered IN carrying 960 to 1088 KB/s, and the
  buffer control's isochronous offset field (table 1305, bits 28:27) goes
  with them. A second half on the IN would be the first thing a streaming
  class asks for.
- **VBUS detection and overcurrent from a pad** (12.7.3.10, and 9.4's
  VBUS functions on bank 0): the board wires neither, so detection is
  forced in USB_PWR; `SIE_STATUS.VBUS_OVER_CURR` has no verb.
- **`buff_cpu_should_handle` as the way to tell the halves apart**: a
  readback and not the path. The completed half of a double-buffered OUT
  endpoint is told from the strict alternation of the halves and each
  half's own FULL bit, which is what the other Raspberry Pi controller
  was measured to do; one mechanism proven on silicon is worth more than
  two, and the register is exposed so a letter can hold them against
  each other.
- **Suspend as a power state**: the suspend and resume events are
  counted and `remote_wakeup()` exists, but the current a suspended
  device draws, and the sleep site that would let the chip sleep with
  the controller armed, belong to the power chapter, and the power
  chapter's sleep sites ([sleep.md](sleep.md)) do not carry them.

Implemented but not bench-verified, each with what would measure it:

- **What on the PC's side moves the host-to-device rate between 646 and
  964 KB/s from run to run**: the device refused no packet in the window
  on the RP2040, its NAK latch read ("What sets the rates"); this chip's
  latch was not read. The same board on another host, or a bus analyser's
  view of the OUT tokens a frame, would show the PC's side.
- **What sets the device-to-host rate, 960 to 1088 KB/s**, under the
  bus's 1216: the PC's pace and the single-buffered IN's turnaround each
  likely have a share ("What sets the rates"), neither measured. The bulk
  IN's NAK latch (EP_STATUS_STALL_NAK, set under IRQ_ON_NAK in the
  endpoint's control register, which no verb here arms on a data
  endpoint) armed in a build of the suite and read through the pour, as
  the RP2040's OUT side was, or a bus analyser, would establish them.
- **The stack's pass over endpoint zero in the case it exists for**, a
  setup packet taken in the same pass as an older endpoint-zero
  completion, which is then settled, dropped or kept: a counter in the
  stack of the completions that pass handled, read after letter j and an
  enumeration, would show whether a run reached it.
- **`take_errors` reporting a real error**: a cable pulled mid-packet,
  which 12.7.3.5 says raises them. Every letter above leaves the SIE
  error word at zero, which is the right answer on a clean bus and no
  proof that the wrong one would be reported. It wants a hand on the
  cable.
- **`ep0_stop_on_short_packet`, `take_short_packet`, `stall_nak_status` /
  `ep0_report` and `remote_wakeup`**: written, and no letter drives
  them - the stack's control machine ends its own data stage and reads the
  length rather than the flag, nothing here wants an interrupt per NAK,
  and a remote wakeup needs a host that has armed it, which this one
  does not.
- **The suspend and resume counters against a host that really
  suspends.** They advance here - the console's own report shows one
  suspend on a live port - but nothing arms an autosuspend on purpose or
  measures what the device draws in it; that pair belongs to the power
  chapter ([sleep.md](sleep.md)), which does not carry it.
