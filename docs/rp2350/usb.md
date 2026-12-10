# USB (RP2350)

This document is for a programmer who wants the RP2350's own USB
connector to carry something: a serial console or a byte link to a
host, with no UART bridge in between. Three layers do it:
`brio/rp2350/usb.hpp`'s `Usb`, the chip's USB controller in device mode,
a monostate (a type with only static members, used without an object;
the chip has one controller and one PHY on its own two pins) that moves
packets and nothing more; `util/usb/usb_device.hpp`'s `UsbControlPlane`,
the USB device as an active object of the program's kernel (an active
object is a component of a brio program with its own event queue,
served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)), which brings the
controller up, shows the device to the host and answers the host's
requests; and `util/usb/cdc_port.hpp`'s `UsbCdcPort`, a serial port the
host sees as a CDC ACM device and the program as a byte port that `print`
and a console's `LineReader` run over
([design/usb.md](../design/usb.md)). The same source runs on the
Cortex-M33 pair and on the Hazard3 pair.

The smallest use, a serial port on the board's USB-C, is the first block
under "How to use it" below - an excerpt: it assumes the includes, the
platform `P`, the program's `Console` active object and its `SerialLines`
(a `LineReader` over the port), and leaves `string()` to write:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll, 150'000'000UL>;   // E12 wants > 52.8 MHz
using Port = brio::UsbCdcPort<brio::Usb, P>;                           // interface 0, endpoints 1 and 2
struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count), Port::descriptors);
    static std::span<const uint8_t> string(uint8_t index);   // 0 the languages, then the strings
};
using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;

extern "C" void isr_usbctrl() {
    if (Device::isr().of<Port>().rx) { brio::post<SerialLines>(brio::RxActivity{}); }
}

// in Console's initial transition: ask for the bus; the answer comes as an event
(void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});

// in any of Console's handlers, once the host has opened the port:
(void)brio::print(Port{}, "hello", brio::crlf);                       // never waits

// in main(), after SysClock::init() and the ticker:
brio::Tenuto<P, Device, Console, SerialLines>::run();                 // the device first
```

Line by line: `SysClock` is the program's clock type, here the system
PLL at 150 MHz ([clock.md](clock.md)); `Port` is the serial port over
this controller, `P` the program's platform type
([platform.md](platform.md)); `Descriptors` is what the host reads during
enumeration - the device descriptor (1209:0001, pid.codes' test pair,
class 2, communications), the configuration built from a header and the
port's own descriptors, and a `string()` function the program writes;
`Device` is the device over the controller, the descriptors and the
classes; `isr_usbctrl` is the controller's interrupt handler under the
crt's name, the same on both architectures, and `Device::isr()` is the
data plane - the bus reset, every packet copy, the port's rings - run in
that handler, returning the port's edges, the receive one of which the
handler posts to the program's line-assembling object; the `UsbAttach`
event asks the device for the bus, and the device brings the controller
up (clk_usb from the USB PLL, the block out of reset, the PHY's isolation
lifted last), raises the pull-up and answers `attached`; `print` returns
at once in every case; and the device is listed first in the kernel's
pack.

What decides correctness even there. The device is an active object: it
is in the kernel's pack, first, and no dispatch of the program runs
anywhere near 50 ms, since the host's requests are answered in the
device's dispatch and USB 2.0 gives a device 50 ms for most of them
(9.2.6.3, 9.2.6.4); `Device::tallies().worst_answer_ticks` is the longest
wait the device saw since the last bus reset. Erratum RP2350-E12 makes the system clock's rate part
of the contract: clk_sys must run at least ten per cent above clk_usb,
52.8 MHz, while the controller is in use, and the controller's `init()`
refuses at compile time a clock type that does not; the erratum's own
boundary, not a margin brio adds. The PHY comes out of reset isolated
(MAIN_CTRL.PHY_ISO), and only the controller's whole bring-up lifts it in
the order the chapter asks; after a power-down of the switched core
domain the isolation is back, the latches holding the pull-up on the
wire, and the device's `init()` takes the line down at once after any
reset but a power cycle; within a run the way back is the device's
`UsbDetach` then `UsbAttach`, the detach taking the pull-up off the pad
and the attach raising it no sooner than the minimum detach after, a
restart the host always sees (the second block below). The port is closed - a write takes
nothing and answers `PortState::closed` - until a host has configured it,
while the bus is suspended and while the device is detached; configured
is not opened: DTR (`Port::line_state().dtr`), which a host raises when a
program opens the port, says that somebody reads. The port's program side
(`write_bulk`, `read_span`, `print` over them) runs in main context, an
active object's dispatch or `main()`, never in an interrupt handler:
`Device::isr()` is the rings' other end. And the device, its port and
the kernel that dispatches it run on one core (an `init()` on the other
core panics in a debug build).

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
pads live), 8.6 (the PLLs), 7.1 to 7.5 (the reset tiers, the chip-level
resets' record and the subsystem resets), 3.2 (the interrupt line), and
Appendix D's **RP2350-E12**, the one item filed against this block.
docs/design/usb.md for the device and the contracts. The driver:
`brio/rp2350/usb.hpp` (`Usb`, the endpoint controller) over `clock.hpp`
(`Clocks::usb_select`, `PllUsb`), `resets.hpp` and `reset.hpp`
(`Reset::boot_cause()`); the device `util/usb/usb_device.hpp` and the
port `util/usb/cdc_port.hpp` above it. The reference suite:
`test_rp2350_usb`, the host as the other end, from one source on both of
this chip's architectures (a letter is one command key of the suite's
console and the group of verdicts it runs; `z` is the key that runs every
letter but the host-assisted ones, `y`, `j`, `w`, `v` and `x`, which run
by name, each with a host script at the other end).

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
while it stands the host is told nothing. A re-init that dropped the
pull-up only for the instants between the block's reset and the next
raise would not be one either: a hub calls a disconnect after 2.0 to
2.5 us of SE0 on the line (USB 2.0 7.1.7.3), the line first has to fall
under the pull-downs of the port the device is plugged into, and a pull-up
measured off for 38 to 300 cycles at 150 MHz (0.25 to 2.0 us) was missed
by the host in 36 runs of 36 - no bus reset in six seconds, the host
going on with the address it assigned - and caught once in six more. So
the device keeps the pull-up down at least its minimum detach, 100 ms,
between the instant the pull-up really left the pad and the next raise
(docs/design/usb.md, "The device as an active object").

**Where the pull-up really leaves the pad.** While PHY_ISO stands the
latches keep the pad as it was, so clearing PULLUP_EN under the isolation
changes nothing on the wire, and a reset of the block (PHY_ISO back to 1)
leaves a raised pull-up latched on. The controller therefore stamps the
drop instant, in the device's kernel ticks, where the pad lets go:
`connect(false)` only when the PHY is not isolated; `release()` after it
clears PULLUP_EN and lifts the isolation, before putting it back, so the
pad follows the cleared bit; `line_down()`, the device's `init()` after a
warm boot, which brings clk_usb up and the block out of reset (a block in
reset cannot be written), writes SIE_CTRL whole with nothing pulled,
lifts the isolation, stamps, isolates again and holds the block in reset;
and `init()` when it lifts the isolation over a pad it cannot vouch for -
at boot, or after `phy_isolate(true)` latched a raised pull-up.

**The cold line.** The controller also keeps `cold_line()`: whether the
pull-up has not risen since a boot that proves it was off the wire for
the whole outage, so that the first raise needs no minimum. It is read
once, at the device's `init()`, before anything brings the block up: a
cold boot by `Reset::boot_cause()` ([reset.md](reset.md): a power-on or a
brown-out with nothing kept since - a switched-core power-down and a
glitch reset read warm) AND the block found held in reset; a block out of
reset at boot was left running by a previous program and a reset that
spared it (SYSRESETREQ resets the core alone, 3.7.5), and reads warm
whatever the record says. `connect(true)` ends the cold line, so every
later raise, by either of two devices over this controller, waits the
minimum after the last drop.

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
abort that would not clear) and E5 among them, so the abort is what
freezes an endpoint around a halt here, and E3, E4 and E15, which were
the host side's and the device receive state machine's. Nothing in this
driver is a workaround.

What the chip offers that bears on cost, each used or declined: the
double-buffered endpoint, used on the bulk OUT (two receptions armed at
once, `out_slots` two) and declined on the bulk IN (`in_slots` one, "Not
covered yet"); the dual-port RAM as a packet's only home, copied into by
the core a word a store (`copy_in()`: whole words while four bytes remain,
the tail as bytes; on Hazard3 an unaligned source read a byte a load) and
out of by `copy_out_data()`, with no DMA -
64 bytes inside the vector that serves the completion, where a channel
would need its own vector and claim; the atomic set and clear aliases,
through which every status bit is cleared and the pull-up raised and
dropped, so no read-modify-write of a register is made; and the core's
own interrupt controller's set-pending bit (the NVIC's on the
Cortex-M33, Xh3irq's force array on Hazard3), which `pend()` writes -
not INTF, the block's force register, which would be a store to a block
that may be held in reset, answered with a bus error (7.5).

The host half of the block (12.7.3.9, with SOF_WR, INT_EP_CTRL,
NAK_POLL, the fifteen polled interrupt endpoints and the new
stop-on-NAK feature of 12.7.2.2.2) is not reachable from this driver, by
design: brio has no host side.

## Types and verbs

- `usb_clk_sys_ok(hz)`: erratum RP2350-E12's rule as a predicate.
  `Usb::init` asserts it at compile time against the clock it is handed.
- `Usb`, the `UsbEndpointController` of util/usb/usb_device.hpp. The
  device's dispatch calls three verbs: `init<P>(clock)` (the USB PLL at
  48 MHz if it is not there already, clk_usb from it, the block out of
  reset, its RAM cleared, then the chapter's own register order -
  USB_MUXING, USB_PWR with VBUS detection forced because the board wires
  no VBUS pin, MAIN_CTRL enabling the controller in device mode,
  SIE_CTRL, the interrupt mask - each of the three written whole so that
  the moved reset values cannot survive, the PHY's isolation lifted, and
  the line enabled at this core's interrupt controller last; the pull-up
  stays down; a debug build panics on the core that is not P's),
  `release` (the line disabled first, the pull-up down, the PHY isolated
  again, the block back into reset) and `connect(on)` (the pull-up, one
  alias store), inside a `LineGuard` (the line disabled at this core's
  interrupt controller for the scope, every other interrupt open; off
  from the scope's first instruction, and a vector the scope left pending
  run before the first instruction after it - rp2350/core.hpp's `Irq`:
  on the Cortex-M33 the DSB and ISB behind each NVIC store, on Hazard3
  the CSR write itself, Privileged Architecture 20211203 3.1.9). `pend()` raises the line at this core's controller;
  `boot_cause()` forwards `Reset::boot_cause()`; `cold_line()` says
  whether the pull-up has not risen since a cold boot that found the
  block in reset ("The cold line", above). The vector's verbs:
  `set_address`, `configure_endpoint(address, type, max)` (64-byte
  buffers handed out in claim order; a bulk OUT endpoint gets two
  halves), `deconfigure_endpoints`, `stall` / `stalled` (endpoint zero's
  armed in EP_STALL_ARM too; a data endpoint's keeps its packets, below),
  `withdraw_control()`, `withdraw_if_overtaken()` and `stall_control()`
  (endpoint zero's, below),
  `submit_in(number, data)` (the packet copied into the RAM, the PID kept
  per endpoint and direction, endpoint zero's restarted at DATA1 by a
  setup packet), `submit_out(number, max)` (the next half in turn on a
  double-buffered endpoint, its own 16-bit control word), each answering
  `offered`, `held`, `refused` or, on endpoint zero, `overtaken`,
  `out_data(number)` (the bytes where they
  lie in the RAM), `copy_out_data(to, from, n)` (a copy out of that RAM:
  on the Cortex-M33 half the RAM is read on word boundaries, a byte at a
  time before the first and after the last, because it lies in the
  peripheral region, Device memory to that core, where an unaligned load
  faults (3.7.4.3.2), and `memcpy` there reads its source at any offset;
  on Hazard3 it is `memcpy`, whose copy across alignments reads aligned
  words), `setup()`, `take_events()` (the SIE flags and BUFF_STATUS read
  and acknowledged, the completed half and its length read first;
  `fault` when a freeze ran out), `quiet()`. The constants: `out_slots`
  two, `in_slots` one, `address_before_status` false, `min_detach_ms`
  100, the sleep ceilings `light`, and `fits()`, the configuration's
  endpoints against the 3712 bytes from 0x180 at compile time.
- `Reset::boot_cause()` (reset.hpp): why the chip last reset, in
  util/reset_cause.hpp's vocabulary, from POWMAN's record of the last
  chip-level reset and a two-word mark in `.noinit` that a reboot keeps
  and a loss of supply does not (the reset.hpp comment has the decode).
- The readbacks, register reads that change nothing: `connected`,
  `suspended`, `vbus_detected`, `pulled_up`, `address`, `frame` (the last
  start-of-frame number), `sie_status`, `line_state`, `sie_errors` (CRC,
  bit stuff, overflow, timeout, data sequence, standing since `init()`),
  `buffers_used`, `buff_status`, `buff_cpu_should_handle`,
  `interrupt_enable`, `interrupt_raw`, `interrupt_status`,
  `stall_nak_status`, `irq()`.
- A bench instrument: the NAK latch of a data endpoint,
  `arm_nak_latch(address, on)` (the endpoint control word's
  interrupt-on-NAK bit, 12.7.3.7.3, set inside the LineGuard; INTE leaves
  the latch's interrupt masked) and `take_nak_latch(address)` (whether
  the host was answered NAK there at least once since the last take, the
  bit cleared through the CLEAR alias), which letter v reads around the
  vector.
- The PHY's isolation and the muxing: `phy_isolated`, `controller_enabled`,
  `phy_as_gpio`, `muxing`, and `phy_isolate(on)`, a bench suite's way to
  leave what a power-down leaves (no vector writes MAIN_CTRL; a program
  never calls it).
- LINESTATE_TUNING, read and never written: `linestate_tuning`,
  `buffer_control_double_read_fix`, `wake_on_any_bus_activity`.
- The diagnostics, read: `endpoint_errors(number)` (a `UsbEndpointErrors`
  record: the transmit count and the two receive flags), `endpoint_error`,
  `short_packet`, `sof_timestamp_raw`, `sof_timestamp_last`, `since_sof`
  (their difference, the 21-bit wrap taken into account), `sm_state` with
  `sm_main` / `sm_bus_control` / `sm_rx_deserialiser`; and the device
  state-machine watchdog, a register no vector writes:
  `arm_device_watchdog(UsbDeviceWatchdogConfig)` (a limit past eighteen
  bits is refused, not truncated), `disarm_device_watchdog`,
  `device_watchdog_armed`, `device_watchdog_limit`,
  `take_device_watchdog_fired`.
- The device and the port are docs/design/usb.md's:
  `UsbControlPlane<Usb, P, Clock, Descriptors, Classes...>` with its
  requests (`UsbAttach`, `UsbDetach`), its replies, `isr()` and its
  readbacks; `UsbCdcPort<Usb, P, interface, ep_notify, ep_data, rx, tx>`.

### A halt keeps the packets

A host's SET_FEATURE(ENDPOINT_HALT) sets the STALL bit of the endpoint's
buffer control word, the same word that says which buffers the controller
holds. `stall()` takes back the buffers still AVAILABLE, remembers them
(the packet's bytes stay in their buffer) and leaves STALL alone in the
word; a half of the double-buffered OUT that came full and waits for the
handler keeps its FULL bit and its length. What is submitted while the
halt stands is remembered too (answered `held`). The release offers them again from DATA0;
with nothing standing full, the double buffer starts over from half 0
with RESET_BUFSEL, as after a configuration. The word is the controller's
while AVAILABLE stands, so the change is made behind EP_ABORT, under
which the controller ignores the word, once EP_ABORT_DONE says the
endpoint is idle: at once, or at the end of a transaction under way. The
wait is bounded in time on the platform timer (`Mtime::micros()`, which
`init()` starts if nothing has): 12.7 gives no figure for EP_ABORT_DONE,
so the bound is the longest full-speed transaction counted in bit times -
a token of 35, a turnaround of at most 18, a 64-byte data packet of 547
and 89 more of worst-case bit stuffing, a turnaround of 18, a handshake
of 19: 726 bit times, 60.5 us at 12 Mb/s (USB 2.0 8.4, 7.1.18) - and the
wait gives up past 200 us, three times that, the timer's one-microsecond
quantization inside the margin. One that runs out is a `fault` in the
next report, and the device ends the session (`dead`).

### Endpoint zero between a setup packet and its answer

A setup packet clears only endpoint zero's stall arm (12.7.3.8.1), a bus
reset nothing in the dual-port RAM, and the controller clears AVAILABLE
only when it has used the buffer (12.7.3.7.1). The active-object device
answers in a dispatch, so whatever the abandoned request left offered
would still stand while the host asks the new one. `withdraw_control()`
takes endpoint zero's two words back, and its stall arm, first thing in
the entry that reports the setup packet or the bus reset, behind
EP_ABORT as a halt does, clearing a word only while it still stands
AVAILABLE or STALL, so a reception the controller completed meanwhile
keeps its length for the report that comes and its bytes are kept as the
new request's data. A late answer handed over after a newer setup packet
arrived and before its report would go out as that request's data, or
stall it: `submit_in()`, `submit_out()` and `stall_control()` on endpoint
zero read SIE_STATUS.SETUP_REC, make the hand-over, read it again, take
the hand-over back when it rose and answer `overtaken`.

### Endpoint zero's windows

The host's next token on endpoint zero follows a setup packet by at
least an inter-packet gap and a token's SYNC, PID, address, endpoint
29 bit times, 2.41 us at the fastest rate full speed allows
(USB 2.0 7.1.18.1, 8.4.1; `usb_host_gap_ns`); SETUP_REC rises when the device takes
the setup packet. So an offer the abandoned request left is harmless if
it is taken back within 2.41 us of the new setup packet's arrival, and
each look at SETUP_REC is worth what lies between it and the take-back.

- Between the two reads of a hand-over. The packet's copy into the
  buffer comes before the first read (a descriptor in flash may miss the
  XIP cache on each of its eight lines, 66 to 82 cycles each), and the
  sequence from the first read to the take-back runs from SRAM
  (`.ram_text.brio`, `hand_over_control()`), never on a cache line: in
  the release listings some ten instructions around the twelve turns of
  the two-step store's spin (four instructions a turn on the Cortex-M33,
  four on Hazard3), under 100 cycles, 0.7 us at 150 MHz; the
  stall's, `stall_control()`, about twenty instructions. A setup packet
  that lands there is caught by the second read.
- After the second read. The device asks the controller once more
  (`withdraw_if_overtaken()`, one register read) as the last thing of
  every pass while an offer stands on endpoint zero, and withdraws first
  in the next entry. From that last read to the next entry's EP_ABORT
  store lie, in the release listings of `test_rp2350_usb`, 74
  instructions of the device's and the controller's on the Cortex-M33
  and 50 on Hazard3 - the last look's return, the pass's end, the next
  pass up to its report (whose fields are locals of the pass, in
  registers and stack slots, with no call to clear them), the report read
  as a setup packet (one test of its rare events, then the setup branch)
  and the withdraw's opening - and the program's own two or three around
  `Device::isr()`; beside them the exception's exit and entry, the core's
  own on the Cortex-M33 and 44 instructions of the crt's trap on Hazard3
  (its sixteen restores and `mret`, then its sixteen saves and the
  dispatch). Some 160 cycles on the Cortex-M33 and 195 on Hazard3, 1.1
  and 1.3 us at 150 MHz, while the path is in the XIP cache.
  That is under 2.41 us. It is not when the path is not: some
  twenty-eight of its eight-byte lines on the Cortex-M33 and some forty
  on Hazard3, 66 to 82 cycles each from flash, make a cold path some 14
  and 20 us.
- Before the vector runs. A setup packet that lands while the vector
  cannot run - another handler running (no interrupt nests over another),
  interrupts masked - waits that long before any look.

What remains, then: a setup packet that arrives while an offer of the
abandoned request stands, and that the vector does not reach within
2.41 us - a cold cache, another handler, a masked section - leaves that
offer to be taken by the new request's first IN token, which the host
then reads as that request's data (or its status). It can matter only
for a host that abandons a control transfer and sends the next setup
packet and its IN token within those microseconds, which is a root
port's host scheduling both in one frame; behind a hub the transaction
translator spaces them by microframes of 125 us. The bench's hosts do
not abandon transfers ("Not covered yet").

## The cost

What the code executes, counted in the release listings of
`test_rp2350_usb`, the Cortex-M33 first and Hazard3 after it; the cycles
and the interrupts a packet are letter v's, measured ("Bench findings").
Letter v times the vector between its meter's two stamps - the
call into the device's pass and the registers the pass saves inside that
interval, the exception's entry and exit outside it - and a write from
idle in two figures: the write alone, run with the controller's line
disabled (its LineGuard, which masks no other interrupt) so that its
pend leaves the vector pending, and the pass that pend raises, metered
when the line is enabled again - the guard's end takes the vector before
the next instruction, and the letter judges that every write's window saw
its pass and that each pass handed the packet over.

- the vector's entry while the device is down: the pass's nine
  instructions on the Cortex-M33 and five on Hazard3, one load of the
  device's word deciding it, the call around them and, in `isr()`, one
  test of the pass's answer before the empty edges are returned; no
  register of the block read;
- the vector's body per packet, walked through the listings by an
  emulator of each core over a model of the block, the program's own
  handler aside (in `test_rp2350_usb` the meter's two stamps and the
  choice between two devices: the meter's interval less those 11
  instructions on the Cortex-M33 and 10 on Hazard3), the packet at a word
  boundary of the ring: a bulk IN completion with the next 64-byte
  packet handed over from the ring, 422 and 384 instructions; a bulk OUT
  completion, the packet copied into the ring and the next reception
  granted, 501 and 440; the pass a write's pend raises, the packet handed
  over, 340 and 311. Around each packet's own work the device's pass adds
  the call and the registers it saves, one test of the report's rare
  events before every branch for them, one turn of the walk over the
  report's set bits (the bit's number by rbit and clz on the Cortex-M33,
  ctz on Hazard3), the port's `serve()` one load and a compare when the
  program asked for nothing since the pass before, and the answer's tag
  one load and a compare. The port's rings sit on a word boundary, so a
  full packet's run in them starts on one;
- the copy of a packet sent, inside `submit_in()`: by words, the RAM
  taking 32-bit stores (12.7.3.7) - on the Cortex-M33 five instructions
  a word whatever the source's alignment (a load and a store that each
  step their pointer, the compare and two branches), 80 for 64 bytes; on
  Hazard3 six a word from a source on a word boundary, 96, and from any
  other fifteen, the bytes assembled in a register, 240 (the byte loop it
  replaced took five and seven a byte, 320 and 448); then the two-step
  hand-over, and on endpoint zero the call into SRAM that reads the setup
  flag before and after it ("Endpoint zero's windows"); the copy of a
  packet
  received: `copy_out_data()` into the port's ring, in one piece, or two
  where the ring's storage ends;
- the pass's last look while an offer stands on endpoint zero: one call
  and one register read; none while nothing is offered there;
- the doorbell: six instructions when a news event is already queued;
  when it rings, the queue's push and, when it queued, the count's
  increment;
- a 64-byte `write_bulk()` from idle: the function is 89 and 74
  instructions long around its `memcpy` into the ring, the port's state
  one load, the look at the packet in flight one load, the port's epoch a
  load and a store, the pend one store (Cortex-M33) or one CSR write
  (Hazard3); no guard, which letter v counts
  (zero guards over thirty-two writes);
- a read: one load and a compare while every reception stands armed, and
  one pend per reception it frees.

What the single IN buffer costs the rate is a question of the bus, not of
the instructions above. With one packet in flight, the endpoint answers
NAK from the host's acknowledgement of a packet until the vector's pass
has handed over the next (12.7.3.8.2: an IN token finds AVAILABLE and
FULL set, or is answered NAK), and the host may ask again within that
time. No order of the pass removes that window: whatever comes first,
the copy of the 64 bytes (80 instructions on the Cortex-M33, 96 on
Hazard3 from a word boundary) and the two-step store lie between the
completion and the offer, behind the exception's entry. Only a packet
already in the endpoint's second buffer when the first is acknowledged
would close it ("Not covered yet"). Letter v reads whether the host asks
inside the window: around every entry of the vector during its pour,
outside the meter's interval, the bulk IN's NAK latch is taken twice -
just before the pass (a NAK between the last pass and this entry: the
latency) and just after it (a NAK during the pass, before the
hand-over) - and the entries that found it set are printed beside the
entries and the pends of the pour. The latch holds one bit, so the counts
are of entries, never of NAKs; the two takes cost the handler a register
load each, and a store when the bit stood, outside the metered interval
but inside the turnaround they observe. Measured on both halves, the
host does not ask inside it: in ten runs each at most one entry in some
45 000 found a NAK before the pass and at most two after it, where an
asking host would set the latch at nearly every entry. The
device-to-host rate, 960 to 968 KB/s - fifteen packets of 64 bytes a
millisecond - is the host's pace, the same on both cores, whose
passes differ, and on the RP2040 and the STM32F411 ("Bench findings"); so the second buffer is not built.

## How to use it

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll, 150'000'000UL>;   // E12 wants > 52.8 MHz
using Port = brio::UsbCdcPort<brio::Usb, P>;                           // interface 0, endpoints 1 and 2
struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count), Port::descriptors);
    static std::span<const uint8_t> string(uint8_t index);   // 0 the languages, then the strings
};
using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;

extern "C" void isr_usbctrl() {
    if (Device::isr().of<Port>().rx) { brio::post<SerialLines>(brio::RxActivity{}); }
}

// Console's initial transition: ask for the bus
(void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
// Console's handler of the reply:
if (r.result == brio::UsbAttachResult::refused) {
    brio::panic<P>(brio::PanicCode::assert_failed);   // the PLL or the block did not come up
}
// later, any handler:
const brio::PrintOutcome out = brio::print(Port{}, "hello", brio::crlf);
if (out.state == brio::PortState::closed) {
    // no host has configured the port: nothing was written
}

// main(), after SysClock::init() and Ticker::init():
brio::Tenuto<P, Device, Console, SerialLines>::run();                 // the device first
```

The port meets util/stream.hpp's `PortSink` and its sources, so a
console's `LineReader` and `print` run over it, and the source is the
same on both architectures. `print` writes what fits, drops the rest and
returns, with a `PrintOutcome`. The identity 1209:0001 is pid.codes' test
pair, meant for a device that is not a product; a product states its
own. The USB console app, `console_usb`, is the whole program, its banner
printed when DTR rises.

After a power-down of the switched core domain the PHY comes back
isolated, the pull-up still on the wire and the host told nothing, so the
way back is the device's detach and attach (an excerpt, in an active
object's handlers; the attach's reply says when the pull-up is up):

```cpp
(void)brio::post<Device>(brio::UsbDetach{brio::reply_to<Console, brio::UsbDetached>()});
// in the handler of UsbDetached: the pull-up down, the block in reset
(void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});
// the device raises the pull-up at least 100 ms and a tick after the drop:
// the host sees the restart, resets the bus and enumerates afresh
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

On an RP2350 in the QFN-80 package (stepping A2) and on the WeAct
RP2350A (QFN-60, stepping A4), clk_sys at 150 MHz and clk_usb at 48 MHz
off the USB PLL, the board's own USB-C into a Linux host, on both
architectures, the controller's facts that do not depend on the stack
above it, every one the same on the two halves:

- **After the bring-up** MAIN_CTRL reads **0x1** (the isolation lifted,
  the controller enabled in device mode), USB_MUXING **0x9** (TO_PHY and
  SOFTCON, USBPHY_AS_GPIO clear) and SIE_CTRL **0x20000000** - the host's
  pull-downs, which reset SET on this chip, gone; clk_usb counted at
  **48 000 000 Hz** and clk_sys at 150 000 000, well over erratum
  RP2350-E12's edge.
- **The two free-running 48 MHz timestamps.** The raw counter advances
  **14 429 to 14 477 cycles over 300 us** - 48 MHz within half a per
  cent - and `since_sof` reads **18 024 to 40 002 cycles** on a live bus,
  always under the 48 000 that would be a millisecond. SM_STATE reads
  **0x100** and nothing above its three fields: main 0, bus control 0,
  receive deserialiser 1.
- **The per-endpoint error counters are clear** after a clean
  enumeration, on endpoint zero and on the bulk pair alike, and
  ENDPOINT_ERROR reads 0. LINESTATE_TUNING stands at its reset value
  **0xF8** - the buffer-control double read and wake-on-any-bus-activity
  fixes both on - and no verb here writes it.
- **The device state-machine watchdog does not fire on a quiet machine,
  which the register description leaves open.** Armed at its widest
  18-bit limit it reads back **262 143** and stands; over 20 ms it fires
  **0 times**, and **0 times** again at a millisecond's worth of cycles
  (48 000). So the counter is held while the machine is idle, and a limit
  past eighteen bits is refused instead of truncated.
- **A pull-up off for under 2 us is not a disconnect the host sees**
  ("What the silicon does", "And it is not a disconnect"): the reason the
  device keeps it down its minimum detach.
- **A console's lines of odd lengths** land at 32 offsets of the receive
  ring, all four positions within a word among them, each answered on
  the Cortex-M33 half - where a copy out of the controller's RAM that read
  it at any offset would fault (`copy_out_data()`, "Types and verbs").

The device and port of this page have their host suite green
(`test_usb_device`: both simulated controller shapes, the interleavings
at the shared words) and the reference suite built for both halves of
both boards; their measurements on the board are the second list below,
but for the recoveries the host stages and letter v's cost, on the WeAct
RP2350A:

- **The cost on the wire** (letter v, ten runs on each half, clk_sys at
  150 MHz, every run green on the device and at the host's end, each
  stream judged whole by its reader), the Cortex-M33 first and Hazard3
  after it: device to host 960 to 968 and 960 to 967 KB/s, one entry of
  the vector a packet (about 45 000 entries for one packet fewer); 701 to
  772 cycles an entry on the Cortex-M33, and on Hazard3 524 to 737 in
  two clusters from run to run, 524 to 543 and 733 to 737, which no
  measurement here separates yet (a pass that runs the port's `serve()`
  against one that does not, or the XIP cache's state, are the
  candidates); host to device 958 to 966 and 803 to 966 KB/s, one entry
  a packet, 782 and 609 cycles an entry in every run. The bulk IN's NAK
  latch found set by at most 1 entry before the pass and 2 after it on
  the Cortex-M33, 1 and 1 on Hazard3, in each run ("The cost").
  Thirty-two writes from idle a run, no guard taken: the write alone 195
  to 212 and 189 to 290 cycles at its least (491 to 2784 and 921 to 2234
  at its most), the pass its pend raised 536 to 557 and 444 to 658 at its
  least (888 to 4453 and 1067 to 4099 at its most), every window holding
  its pass. The device's worst answer 0 or 1 tick of 1 ms.

- **A request abandoned, answered late** (letter l, three runs on the
  Cortex-M33 half, one on Hazard3): sixteen rounds, each the kernel held
  30 ms so the dispatch answers late, the host's request abandoned at
  5 ms and another asked - after the late answer was offered on endpoint
  zero with nobody to take it, or inside the hold. Every second answer
  was its own, byte for byte, on every round: the stale offer withdrawn
  under EP_ABORT as the new setup packet was reported; two setup packets
  a round, no fault, no stale answer.
- **A bus reset under traffic** (letter r, three runs and one): three
  USBDEVFS_RESETs between the packets of an echo, the numbered stream back with no word
  twice or out of order, judged by a host that allowed two breaks after
  each reset (the judge of the resumption is owed below). The device counts
  two bus resets for each, as it does at an attach (letter a; one more
  at the first attach after a flash, on the RP2350A): the
  bench's Linux host resets the port twice in one enumeration, which the
  RP2040's and the STM32H5's controllers count too.
- **A suspend under traffic** (letter s, three runs and one): two
  autosuspends, each with the echo queued and the port closed under it,
  each resumed; two suspends and two resumes counted, no bus reset, the
  stream in order under the same host (the judge of the resumption owed below).

## Not covered yet

Driver gaps, each with its reason:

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
- **Isochronous endpoints and more than one IN packet in flight**
  (`in_slots` one): no class here streams, and the buffer control's
  isochronous offset field (table 1305, bits 28:27) goes with them; a
  second half on the IN is a pure addition (docs/design/usb.md, "Not
  covered yet"). It would close the NAK window of "The cost", which the
  host was measured not to meet (letter v's NAK latch: at most three
  entries in some 45 000 a run), so it would not raise the rate the
  host's pace sets; not built.
- **VBUS detection and overcurrent from a pad** (12.7.3.10, and 9.4's
  VBUS functions on bank 0): the board wires neither, so detection is
  forced in USB_PWR, `take_events()` never reports the cable's supply
  lost or back, and `SIE_STATUS.VBUS_OVER_CURR` has no verb.
- **`buff_cpu_should_handle` as the way to tell the halves apart**: a
  readback and not the path. The completed half of a double-buffered OUT
  endpoint is told from the strict alternation of the halves and each
  half's own FULL bit, which is what the other Raspberry Pi controller
  was measured to do; one mechanism proven on silicon is worth more than
  two, and the register is exposed so a letter can hold them against
  each other.
- **Suspend as a power state, and remote wakeup**: the suspend and
  resume events are counted and the device states its sleep ceiling, but
  the current a suspended device draws, and the sleep site that would let
  the chip sleep with the controller armed, belong to the power chapter,
  whose sleep sites ([sleep.md](sleep.md)) do not carry them; SIE_CTRL's
  RESUME is a private verb of the driver until the device acts on the
  host's DEVICE_REMOTE_WAKEUP.
- **Clearing the error flags and counters from the program**: declined.
  A program-side write to the block would be a second writer beside the
  vector; the flags stand from `init()` and are read.

Implemented but not bench-verified, each with what would measure it:

- **The device and the port on this controller**, every letter of
  `test_rp2350_usb` on both halves: the enumeration, a reconnect through
  the pull-up (letter c), the re-init after the isolation whose detach
  must take the latched pull-up off the pad for the host to see it
  (letter d), print returning at
  once onto a closed and an unread port (letter p), the echo, the halts,
  the line coding, the two ports, ten runs each.
- **The first attach after a power cycle at once, and after any other
  reset the minimum after the device's `init()` took the line down**: a
  power cycle of the hub's port, a watchdog reset and a core reset under
  a configured session, the host's disconnect at the reset and its
  connect timed; and a switched-core power-down, which the reset's record
  names and which reads warm whatever the mark in `.noinit` did.
- **The `overtaken` refusal of an offer and of a stall, and the pass's
  last look** (played on the simulated controller at every point of a
  pass and between the steps of a hand-over; the withdraw of a standing
  offer is measured, letter l): a host cannot place a setup packet inside
  the few dozen cycles of a hand-over, so a build holding the vector off
  across one would; the windows' figures above are counted in the
  listings, not timed - the hand-over and the path to the next withdraw
  timed on a pin against the bus would.
- **Letters r and s under the host's judge of the resumption** (a word
  missing only inside a cut's range, the new session's first OUT packet
  among what may not be missing), r with each reset inside a pour of
  packets back to back and its bus resets judged as three equal groups:
  ten runs each on each half.
- **A freeze that runs out ending the session `dead`**: no run has made
  the controller hold an endpoint past 200 us.
- **`sie_errors` reporting a real error**: a cable pulled mid-packet,
  which 12.7.3.5 says raises them. It wants a hand on the cable.
- **What the device draws while the host has it suspended**: letter s
  counts the suspends and resumes of a real autosuspend, and nothing
  measures the current; that belongs to the power chapter
  ([sleep.md](sleep.md)), which does not carry it.
