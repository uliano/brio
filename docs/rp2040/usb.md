# USB (RP2040)

This document is for a programmer who wants an RP2040 program to talk
to a computer over the chip's own USB connector, with no probe and no
adapter - most often as a serial port the computer sees as
`/dev/ttyACM*`, a console that needs no driver installed. Three layers
do it: `Usb`, this stratum's driver of the chip's device controller;
`util/usb/usb_device.hpp`'s `UsbControlPlane`, the USB device as an
active object of the program's kernel, which brings the controller up,
shows the device to the host and answers the host's requests; and
`util/usb/cdc_port.hpp`'s `UsbCdcPort`, the serial port, a byte port
that `print` and a console's `LineReader` run over
([design/usb.md](../design/usb.md) is the design and its contracts).

The smallest use, a serial port on the connector, from "How to use it"
below - an excerpt: it assumes the includes, the platform `P`, the clock
type `SysClock`, the program's `Console` active object and its
`SerialLines` (a `LineReader` over the port):

```cpp
using Port = brio::UsbCdcPort<brio::Usb, P>;                      // interface 0, endpoints 1 and 2
...
using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;

extern "C" void isr_usbctrl() {
    if (Device::isr().of<Port>().rx) { brio::post<SerialLines>(brio::RxActivity{}); }
}

// in Console's initial transition: ask for the bus; the answer comes as an event
(void)brio::post<Device>(brio::UsbAttach{brio::reply_to<Console, brio::UsbAttachReply>()});

// in any of Console's handlers, once the host has opened the port:
(void)brio::print(Port{}, "hello", brio::crlf);                   // never waits

// in main(), after SysClock::init() and the ticker:
brio::Tenuto<P, Device, Console, SerialLines>::run();             // the device first
```

Line by line: `Port` names the serial port over this chip's controller
and the program's platform `P`; `Descriptors` (written out under "How to
use it") is the device's identity - the device descriptor, the
configuration with the port's own descriptors glued in, the strings -
and `Device` the device over the controller, with the port as its one
class; `isr_usbctrl` is the controller's handler under the pico-sdk's
name: `Device::isr()` runs the controller's data plane - the bus reset,
every packet copy, the port's rings - and returns the port's edges, the
receive one of which the console posts to the object that assembles
lines; the `UsbAttach` event asks the device for the bus, and the device
brings the controller up, raises the pull-up and answers `attached` with
a `UsbAttachReply`; `print` writes to the port and returns at once in
every case; and the device is listed first in the kernel's pack.

What decides correctness even there. The device is an active object: it
must be in the kernel's pack, first, since the host's requests are
answered in its dispatch, and no dispatch of the program may run anywhere
near 50 ms, which USB 2.0 gives a device for most requests (9.2.6.3,
9.2.6.4); `Device::tallies().worst_answer_ticks` is the longest wait the
device saw since the last bus reset. The vector is bound and calls `Device::isr()`, and nothing
else touches the controller: an unbound vector parks the core in the
crt's `Default_Handler` spin at the first bus event. The port is closed -
a write takes nothing and answers `PortState::closed` - until the host has
configured it, while it has the bus suspended and while the device is
detached; and configured is not opened: a host configures the port when
the cable goes in, and its program reads only while it holds the port
open, which it signals with DTR (`Port::line_state().dtr`). So a program
whose first line must be seen prints it when DTR rises, as the USB
console app does. The device, its port and the kernel that dispatches the
device run on one core (an `init()` on the other core panics in a debug
build). clk_sys runs above 48 MHz, erratum E16's condition, which
`init()` refuses at compile time otherwise. And the identity 1209:0001
the descriptors under "How to use it" name is a test pair, not a
product's: a product names its own.

## Documents of record

The RP2040 datasheet (build 3184e62), 4.1 (the USB controller: 4.1.2 the
architecture - the clock, the PHY, the dual-port RAM and its layout, the
endpoint and buffer control words, the device controller's SETUP, IN and
OUT handling, suspend and resume -, 4.1.3 the programmer's model, 4.1.4
the registers), 2.12 and 2.13 (the chip-level resets and the power-on
state machine, which the reset's cause is read from), the errata E2 and
E5 (the B0 and B1 steppings); the ARMv6-M architecture's NVIC (the
set-pending register `pend()` writes) and Arm's memory-barrier guide
for M-profile, DAI 0321A (3.3, 4.5 and 4.6: the barriers after an NVIC
enable and disable);
docs/design/usb.md for the device and the contracts. The driver:
`brio/rp2040/usb.hpp` (`Usb`, the endpoint controller) over `clock.hpp`
(`Clocks::usb_select`, the USB PLL), `resets.hpp` and `reset.hpp`
(`Reset::boot_cause()`); the device `util/usb/usb_device.hpp` and the
port `util/usb/cdc_port.hpp` above it. The reference suite:
`test_rp2040_usb`, the host as the other end (a suite's letter is one
command key of its console and the group of verdicts it runs; the
all-key runs the set, and a host-assisted letter outside it runs only
when asked by name).

## What the silicon does

One controller, one full-speed PHY on the chip's own two pins with
its pull-up, and 4 KB of dual-port RAM that is the whole interface
between the core and the controller: the eight-byte setup packet at
offset 0, an endpoint control word per endpoint and direction (the
type, the buffer's offset, single or double buffered, an interrupt
per buffer), a buffer control word per endpoint and direction (the
length, the data PID, FULL, AVAILABLE, STALL; a second half for the
second buffer), endpoint zero's 64-byte buffer at 0x100 and 3840
bytes of buffers from 0x180. The registers hold the device address,
the muxing onto the PHY, the SIE's control and status (the bus reset,
the setup packet, suspend, resume, the error flags), the interrupt
trio, and BUFF_STATUS, one bit per endpoint and direction, that says
which buffers completed - with BUFF_CPU_SHOULD_HANDLE naming the half
on a double-buffered one. The controller wants clk_usb at 48 MHz and
clk_sys above it (erratum E16). A buffer is handed over by writing
its control word in two steps, the length and the PID first and
AVAILABLE after a few clk_usb periods, because the controller reads
the word at 48 MHz while the core writes it at 125. The controller's
line reaches both cores' NVICs; this driver enables it on the core that
runs `init()` alone.

Three facts measured that the chapter does not state as they stand:
the controller's buffer select of a double-buffered endpoint keeps
its value across a reconfigure, so the first offer after one carries
RESET_BUFSEL or the halves and the host's data toggles disagree; the
halves of a double-buffered OUT endpoint complete in strict
alternation and each half's FULL bit says whether it did, which is
the way to tell the two apart when both completed before the
interrupt ran; and a NAK costs a whole frame behind a hub's
transaction translator, so a single-buffered bulk OUT endpoint takes
some 60 KB/s and a double-buffered one over 900.

What this chip offers that bears on cost, each used or declined:

- The double-buffered endpoint: used on the bulk OUT (two receptions
  armed at once, `out_slots` two, so the host is not answered NAK
  between packets); declined on the bulk IN, where the device keeps one
  packet in flight (`in_slots` one, "Not covered yet").
- The dual-port RAM as the packet's only home: a packet sent is copied
  into it by the core a word a store (`copy_in()`: whole words while four
  bytes remain, the tail as bytes; an unaligned source read a byte a
  load, since the Cortex-M0+ faults on an unaligned word load), and a
  packet received is copied
  out of it into the port's ring with `memcpy` (the RAM takes 8-, 16- and
  32-bit reads); no DMA - the copy is 64 bytes inside the vector that
  serves the completion, and a channel would need its own vector and its
  own claim for that.
- The atomic set and clear aliases of the registers: every status bit is
  cleared through the clear alias and the pull-up raised and dropped
  through them, so no read-modify-write of a register is made.
- The NVIC's per-core set-pending register: what `pend()` writes - one
  store, legal whatever the block's state, where the block's own force
  register (INTF) would be a store to a block that may be held in reset.

## Types and verbs

- `Usb`, the `UsbEndpointController` of util/usb/usb_device.hpp. The
  device's dispatch calls three verbs: `init<P>(clock)` (the USB PLL at
  48 MHz if it is not there, clk_usb from it, the block out of reset, its
  RAM cleared, the PHY muxed in, VBUS detection forced because the boards
  wire no VBUS pin, device mode, the interrupts at the block and, last, at
  this core's NVIC; the pull-up down; false when the PLL did not lock or
  the block did not leave reset; a debug build panics on the core that is
  not P's), `release` (the line disabled first, the pull-up down, the
  block back in reset) and `connect(on)` (the pull-up, one alias store),
  inside a `LineGuard` (the line disabled at this core's NVIC for the
  scope, every other interrupt open; the DSB and ISB behind each NVIC
  store put the line off from the scope's first instruction and run a
  vector the scope left pending before the first instruction after it). `pend()` writes the line's NVIC set-pending bit;
  `boot_cause()` forwards `Reset::boot_cause()`; `cold_line()` says
  whether the pull-up has not risen since a cold boot that found the
  block in reset ("The pull-up's drop instant"). The vector's verbs:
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
  `offered`, `held` (the endpoint halted), `refused` or, on endpoint
  zero, `overtaken`, `out_data(number)`,
  `copy_out_data`, `setup()`, `take_events()` (the SIE flags and
  BUFF_STATUS read and acknowledged, the completed half and its length
  read first; `fault` when a freeze ran out, below), `quiet()` (the line
  off from inside the vector). The constants: `out_slots` two,
  `in_slots` one, `address_before_status` false, `min_detach_ms` 100, the
  two sleep ceilings `light` (the rung that keeps clk_usb), and `fits()`,
  the configuration's endpoints against the 3712 bytes from 0x180 at
  compile time. The readbacks, register reads that change nothing:
  `connected`, `suspended`, `vbus_detected`, `pulled_up`, `address`,
  `frame` (the last start-of-frame number), `sie_status`, `sie_errors`
  (CRC, bit stuff, overflow, timeout, data sequence, standing since
  `init()`), `buffers_used`. A bench instrument beside them: the NAK
  latch of a data endpoint, `arm_nak_latch(address, on)` (the endpoint
  control word's interrupt-on-NAK bit, 4.1.2.7.3, set inside the
  LineGuard; INTE leaves the latch's interrupt masked) and
  `take_nak_latch(address)` (whether the host was answered NAK there at
  least once since the last take, the bit cleared), which letter v reads
  around the vector.
- `Reset::boot_cause()` (reset.hpp): why the chip last reset, in
  util/reset_cause.hpp's vocabulary. The chip's reset registers keep a
  history, not a cause, so the one fact the device needs - did the supply
  go away? - is read from the SRAM: a two-word mark in `.noinit`, written
  at the image's start and found whole at the next boot unless the supply
  went (the reset.hpp comment has the decode, [reset.md](reset.md) the
  map).
- `clock.hpp` has `Clocks::usb_select(aux, div)`, `usb_stop`,
  `usb_enabled`, `usb_source` with `UsbAux`.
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
halt stands is remembered too (answered `held`). The release offers them
again from DATA0; with nothing standing full, the double buffer starts
over from half 0 with RESET_BUFSEL, as after a configuration. The word is
the controller's while AVAILABLE stands, so the change is made behind
EP_ABORT, under which the controller ignores the word, once EP_ABORT_DONE
says the endpoint is idle: at once, or at the end of a transaction under
way. The wait is bounded in time on the system timer (`Timer::now_low()`,
which `init()` starts if nothing has): 4.1.4 gives no figure for
EP_ABORT_DONE, so the bound is the longest full-speed transaction counted
in bit times - a token of 35, a turnaround of at most 18, a 64-byte data
packet of 547 and 89 more of worst-case bit stuffing, a turnaround of 18,
a handshake of 19: 726 bit times, 60.5 us at 12 Mb/s (USB 2.0 8.4,
7.1.18) - and the wait gives up past 200 us, three times that, the timer's
one-microsecond quantization inside the margin. One that runs out is a
`fault` in the next report, and the device ends the session (`dead`). The
B0 and B1 steppings' erratum E2 forbids EP_ABORT, so there (the stepping
read by `init()`) the word is changed without it, and a packet taken in
those few cycles may be offered twice or lost.

### Endpoint zero between a setup packet and its answer

A setup packet clears only endpoint zero's stall arm (4.1.2.8.1), a bus
reset nothing in the dual-port RAM, and the controller clears AVAILABLE
only when it has used the buffer (4.1.2.7.1). The active-object device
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
  XIP cache on each of its eight lines, some fifty cycles each), and the
  sequence from the first read to the take-back runs from SRAM
  (`.ram_text.brio`, `hand_over_control()`), never on a cache line: in
  the release listing eleven instructions around the twelve turns of the
  two-step store's spin (five instructions a turn), some 90 cycles,
  0.7 us at 125 MHz; the stall's, `stall_control()`, twenty instructions.
  A setup packet that lands there is caught by the second read.
- After the second read. The device asks the controller once more
  (`withdraw_if_overtaken()`, one register read) as the last thing of
  every pass while an offer stands on endpoint zero, and withdraws first
  in the next entry. From that last read to the next entry's EP_ABORT
  store lie 75 instructions of the device's and the controller's,
  counted in the release listing of `test_rp2040_usb` - the last look's
  return (4), the pass's end (8), the next pass through the controller's
  report (44: the report's fields are locals of the pass, in registers
  and stack slots, with no call to clear them), the report read as a
  setup packet and the withdraw's opening up to the store (19: one test
  of its rare events, the session's, the setup branch's, the call, and
  the withdraw's eight) - and the program's own two or three around
  `Device::isr()`, beside the core's exception exit and entry: some 170
  cycles, 1.4 us at 125 MHz, while the path is in the XIP cache. That is
  under 2.41 us. It is not when the path is not: some twenty-seven of its
  eight-byte lines, some fifty cycles each from flash, make a cold path
  some 11 us.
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

### The pull-up's drop instant

The controller stamps, in the device's kernel ticks, the instant its
pull-up last left the wire, where that happens: `connect(false)`,
`release()`, `line_down()`, and `init()` when it brings up a block whose
pull-up it cannot vouch for. A core reset or SYSRESETREQ leaves the
peripherals as they were, so after a warm boot the block may still be out
of reset with its pull-up on; the device's `init()` calls `line_down()`,
which disables the line and holds the block in reset - on this chip that
takes the pull-up off the wire, the PHY having no isolation latch, and
needs no clock - and the first attach waits the minimum from that
instant.

The controller also keeps the cold line, `cold_line()`: whether the
pull-up has not risen since a boot that proves it was off the wire for
the whole outage, so that the first raise needs no minimum. It is read
once, at the device's `init()`, before anything brings the block up: a
cold boot by `Reset::boot_cause()` ([reset.md](reset.md): a power-on
with nothing kept since) AND the block found held in reset; a block out
of reset at boot was left running by a previous program and a reset that
spared it, and reads warm whatever the record says. `connect(true)` ends
the cold line, so every later raise, by either of two devices over this
controller, waits the minimum after the last drop.

## The cost

What the code executes, counted in the release listing of
`test_rp2040_usb` (clk_sys at 125 MHz, the code in flash behind the XIP
cache); the cycles and the interrupts a packet are letter v's, measured
("Bench findings"). Letter v times the vector between its meter's two
stamps - the call into the device's pass and the registers the pass
saves inside that interval, the core's exception entry and exit outside
it - and a write from idle in two figures: the write alone, run with the
controller's line disabled at the NVIC (its LineGuard, which masks no
other interrupt) so that its pend leaves the vector pending, and the pass
that pend raises, metered when the line is enabled again - the guard's
end takes the vector before the next instruction, and the letter judges
that every write's window saw its pass and that each pass handed the
packet over.

- the vector's entry while the device is down: the pass's ten
  instructions, one load of the device's word deciding it, the call
  around them and, in `isr()`, one test of the pass's answer before the
  empty edges are returned; no register of the block read;
- the vector's body per packet, walked through the listing by an
  emulator of the core over a model of the block, the program's own
  handler aside (in `test_rp2040_usb` the meter's two stamps and the
  choice between two devices: the meter's interval less those 39
  instructions), the packet at a word boundary of the ring: a bulk IN
  completion with the next 64-byte
  packet handed over from the ring, 512 instructions; a bulk OUT
  completion, the packet copied into the ring and the next reception
  granted, 561; the pass a write's pend raises, the packet handed over,
  400. Around each packet's own work the device's pass adds the call and
  the registers it saves, one test of the report's rare events before
  every branch for them, one turn of the walk over the report's set bits
  (the bit's number by a multiply with a de Bruijn sequence: the
  Cortex-M0+ has no instruction that counts zeros, and the compiler's
  routine is a call), the port's `serve()` one load and a compare when
  the program asked for nothing since the pass before, and the answer's
  tag one load and a compare. The port's rings sit on a word boundary, so
  a full packet's run in them starts on one and is copied by words;
- the copy of a packet sent, inside `submit_in()`: by words, the RAM
  taking 32-bit stores (4.1.2.7) - from a source on a word boundary five
  instructions a word (a load and a store that each step their pointer,
  the compare and two branches), 80 for 64 bytes; from any other the four
  bytes loaded and assembled in a register, sixteen a word, 256 for 64
  bytes (the byte loop it replaced took six a byte, 384); then the
  two-step hand-over, and on endpoint zero the call into SRAM that reads
  the setup flag before and after it ("Endpoint zero's windows"); the
  copy of a packet
  received: `memcpy` from the RAM into the port's ring, in one piece, or
  two where the ring's storage ends;
- the pass's last look while an offer stands on endpoint zero: one call
  and one register read; none while nothing is offered there;
- the doorbell: six instructions when a news event is already queued
  (the two counts loaded and compared); when it rings, the queue's push
  and, when the push queued, the count's increment, three more;
- a 64-byte `write_bulk()` from idle: 94 instructions around the
  `memcpy` into the ring, counted in the release listing of
  `test_rp2040_usb` (the port letter v writes through), the port's state one load, the look at the
  packet in flight one load, the port's epoch a load and a store, and the
  pend one store to the NVIC; no
  guard, which letter v counts (zero guards over thirty-two writes);
- a read: one load and a compare while every reception stands armed, and
  a store to the NVIC once per reception it frees.

What the single IN buffer costs the rate is a question of the bus, not of
the instructions above. With one packet in flight, the endpoint answers
NAK from the host's acknowledgement of a packet until the vector's pass
has handed over the next (4.1.2.8.2: an IN token finds AVAILABLE and FULL
set, or is answered NAK), and the host may ask again within that time.
No order of the pass removes that window: whatever comes first, the copy
of the 64 bytes (80 instructions on the word path) and the two-step
store (some 90 cycles) lie between the completion and the offer, behind
the exception's entry. Only a packet already in the endpoint's second
buffer when the first is acknowledged would close it ("Not covered
yet"). Letter v reads whether the host asks inside the window: around
every entry of the vector during its pour, outside the meter's interval,
the bulk IN's NAK latch is taken twice - just before the pass (a NAK
between the last pass and this entry: the latency) and just after it (a
NAK during the pass, before the hand-over) - and the entries that found
it set are printed beside the entries and the pends of the pour. The
latch holds one bit, so the counts are of entries, never of NAKs; the
two takes cost the handler a register load each, and a store when the
bit stood, outside the metered interval but inside the turnaround they
observe. Measured, the host does not ask inside it: in ten runs at most
one entry in some 45 000 found a NAK before the pass and at most three
after it, where an asking host would set the latch at nearly every
entry. The device-to-host rate, 960 to 985 KB/s - fifteen packets of 64
bytes a millisecond - is the host's pace, and the same rate on the
STM32F411's controller and on both cores of the RP2350 says so too
("Bench findings"); so the second buffer is not built.

## How to use it

The excerpt above with its parts written out - an excerpt still: the
includes, `P`, `SysClock` and the `Console` object around these lines are
the program's, and the USB console app, `console_usb`, is the whole of
one:

```cpp
using Port = brio::UsbCdcPort<brio::Usb, P>;                      // interface 0, endpoints 1 and 2
struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count), Port::descriptors);
    static std::span<const uint8_t> string(uint8_t index);   // 0 the languages, then the strings
};
using Device = brio::UsbControlPlane<brio::Usb, P, SysClock, Descriptors, Port>;
using SerialLines = brio::LineReader<Port, P, Console, 80>;

extern "C" void isr_usbctrl() {
    if (Device::isr().of<Port>().rx) { brio::post<SerialLines>(brio::RxActivity{}); }
}

// Console's initial transition:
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
brio::Tenuto<P, Device, Console, SerialLines>::run();             // the device first
```

The port meets util/stream.hpp's `PortSink` (its writes answer the
port's state, its drain bound is none) and its sources (its runs carry
their gap, `RxRun`; `rx_skips()` is the same gaps as an epoch), so a
console's LineReader and `print` run over it. `print` writes what fits,
drops the rest and returns, with a `PrintOutcome`; a program that must
not lose a line keeps it until the port's transmit edge (`tx_drained`,
returned by `Device::isr()`) says there is room. To re-initialize the
controller - a power-down, a clock change - a program posts `UsbDetach`
and then `UsbAttach`: the device keeps the pull-up down at least the
minimum detach between the two, so the host always sees the restart. The
first raise after a cold boot is made at once; after any other boot the
device's `init()` takes the line down before the kernel's first event,
and the first attach waits the minimum from that instant. Two devices
over this one controller (a bench suite's two configurations) share that
instant and the cold line; nothing claims the controller for one of
them, so the program keeps one detached while the other is attached and
gives each its own port types.

## Bench findings

The silicon's three facts above (the buffer select, the alternation of
the halves, the NAK behind a hub's transaction translator) were measured
on this controller with the WeAct board. The device and port of this page
have their host suite green (`test_usb_device`: both simulated
controller shapes, the interleavings at the shared words) and the
reference suite built for both boards; their measurements on the board
are the second list below, but for the recoveries the host stages and
letter v's cost:

- **The cost on the wire** (letter v, ten runs, clk_sys at 125 MHz, every
  run green on the device and at the host's end, each stream judged
  whole by its reader): device to host 960
  to 985 KB/s, one entry of the vector a packet (45 008 to 46 176 entries
  for one packet fewer), 863 to 1115 cycles an entry - in two clusters
  from run to run, 863 to 891 and 1106 to 1115, which no measurement here
  separates yet (a pass that runs the port's `serve()` against one that
  does not, or the XIP cache's state, are the candidates); host to device
  873 to 954 KB/s, one entry a packet, 969 cycles an entry in every run.
  The bulk IN's NAK latch found set by at most 1 entry before the pass
  and 3 after it in each run ("The cost"). Thirty-two writes from idle a
  run, no guard taken: the write alone 325 to 514 cycles at its least and
  565 to 6652 at its most, the pass its pend raised 727 to 955 at its
  least and 3090 to 9557 at its most, every window holding its pass. The
  device's worst answer 1 tick of 1 ms.

- **A request abandoned, answered late** (letter l, three runs): sixteen
  rounds, each the kernel held 30 ms so the dispatch answers late, the
  host's request abandoned at 5 ms and another asked - after the late
  answer was offered on endpoint zero with nobody to take it, or inside
  the hold. Every second answer was its own, byte for byte, on every
  round: the stale offer withdrawn under EP_ABORT as the new setup packet
  was reported; two setup packets a round, no fault, no stale answer.
- **A bus reset under traffic** (letter r, three runs): three
  USBDEVFS_RESETs between the packets of an echo, the numbered stream back with no word
  twice or out of order, judged by a host that allowed two breaks after
  each reset (the judge of the resumption is owed below). The device counts
  two bus resets for each, as it does at an attach (letter a): the
  bench's Linux host resets the port twice in one enumeration, which the
  STM32H5's controller counts too.
- **A suspend under traffic** (letter s, three runs): two autosuspends,
  each with the echo queued and the port closed under it, each resumed;
  two suspends and two resumes counted, no bus reset, the stream in order
  under the same host (the judge of the resumption owed below).

## Not covered yet

Driver gaps, each with its reason:

- More than one IN packet in flight (`in_slots` one): the bulk IN is
  single buffered, a second half being a pure addition (docs/design/usb.md,
  "Not covered yet"). It would close the NAK window of "The cost", which
  the host was measured not to meet (letter v's NAK latch: at most four
  entries in some 45 000 a run), so it would not raise the rate the
  host's pace sets; not built.
- The cable's supply: the boards wire no VBUS pin, so VBUS detection is
  forced and `take_events()` never reports the supply lost or back;
  VBUS from a pin (2.19's VBUS function on a GPIO) and the overcurrent
  input wait for a board that wires them.
- Host mode (4.1.2.9): brio has no host side, by decision
  (docs/design/usb.md).
- Isochronous endpoints: no class streams.
- Remote wakeup (SIE_CTRL.RESUME) and the suspend current: the sleep
  chapter's meter; the suspend and resume events are counted.
- The errata E2 and E5 of the B0 and B1 steppings: every board on the
  bench is B2, where the silicon fixes both. E2 costs those steppings the
  freeze around a halt and around endpoint zero's withdraw (above); E5
  has no workaround here.

Implemented but not bench-verified, each with what would measure it:

- The device and the port on this controller, every letter of
  `test_rp2040_usb`: the enumeration, the re-attach that waits the
  minimum and is always a fresh enumeration (letter u), print returning
  at once onto a closed and an unread port (letter p), the echo, the
  halts, the line coding, the two ports, ten runs each.
- The first attach after a power cycle at once and after any other reset
  the minimum after the device's `init()` took the line down, and the
  cold line read warm after a SYSRESETREQ that left the block running: a
  power cycle of the hub's port, a watchdog reset and a core reset under
  a configured session, the host's disconnect at the reset and its
  connect timed.
- The `overtaken` refusal of an offer and of a stall, and the pass's last
  look (played on the simulated controller at every point of a pass and
  between the steps of a hand-over; the withdraw of a standing offer is
  measured, letter l): a host cannot place a setup packet inside the few
  dozen cycles of a hand-over, so a build holding the vector off across
  one would; the windows' figures above are counted in the listing, not
  timed - the hand-over and the path to the next withdraw timed on a pin
  against the bus would.
- Letters r and s under the host's judge of the resumption (a word
  missing only inside a cut's range, the new session's first OUT packet
  among what may not be missing), r with each reset inside a pour of
  packets back to back and its bus resets judged as three equal groups:
  ten runs each.
- A freeze that runs out ending the session `dead`: no run has made the
  controller hold an endpoint past 200 us.
- `Usb::sie_errors` reporting a real error: a cable pulled mid-packet,
  which the chapter says raises them.
- The reference suite on a Pico: the console app runs there; the suite's
  letters want the probe's console, which the Pico lends to the WeAct
  board's second core meanwhile.
