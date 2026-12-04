# USB (RP2040)

This document is for a programmer who wants an RP2040 program to talk
to a computer over the chip's own USB connector, with no probe and no
adapter - most often as a serial port the computer sees as
`/dev/ttyACM*`, a console that needs no driver installed. Three layers
do it: `Usb`, this stratum's driver of the chip's device controller;
`util/usb/device.hpp`'s `UsbDevice`, the device stack that answers the
host's enumeration; and `util/usb/cdc.hpp`'s `UsbCdcAcm`, the serial
port class, a byte transport with the same surface as a UART's, so a
console's `LineReader` and `print` run over it unchanged
([design/usb.md](../design/usb.md) is the stack and its contracts).

The smallest use, a serial port on the connector, from "How to use it"
below - an excerpt: it assumes the includes, the platform `P`, the clock's
tag object `clock` and the console's `SerialLines`:

```cpp
using Port = brio::UsbCdcAcm<brio::Usb, P>;                 // interface 0, endpoints 1 and 2
...
using Device = brio::UsbDevice<brio::Usb, Descriptors, Port>;

extern "C" void isr_usbctrl() {
    Device::isr();
    if (Port::take_rx_edge()) { brio::post<SerialLines>(brio::RxActivity{}); }
}

// in main(), after SysClock::init():
if (!brio::Usb::init(clock)) {
    for (;;) {}                                              // no PLL lock, or the block did not leave reset
}
brio::enable_interrupts();
Device::start();                                             // the pull-up: the host enumerates from here
while (!Port::dtr()) {}                                      // configured, and a program has opened the port
brio::print(Port{}, "hello", brio::crlf);
```

Line by line: `Port` names the serial class over this chip's controller
and the program's platform `P`; `Descriptors` (written out under "How to
use it") is the device's identity - the device descriptor, the
configuration with the port's own descriptors glued in, the strings -
and `Device` the stack over the controller with the port as its one
class; `Usb::init()` takes the clock's tag ([clock.md](clock.md)),
starts the USB PLL at 48 MHz unless it runs already, releases the
controller and enables its line, with the pull-up still down;
`Device::start()` raises the pull-up, and the host sees a device
attach and starts enumerating; `isr_usbctrl` is the controller's
handler under the pico-sdk's name: `Device::isr()` answers the host,
and `take_rx_edge()` reports that the port received bytes, which the
console posts to the active object that assembles lines; `print` writes
to the port as to a UART.

What decides correctness even there. The vector is bound and calls
`Device::isr()`: the whole enumeration runs in that handler, and an
unbound vector parks the core in the crt's `Default_Handler` spin at the
first bus event. The port takes bytes only once the host has configured
it: before that `write_byte` and `write_bulk` refuse everything, so a
`print` - which waits until every byte is taken - spins until the host
has enumerated the device and configured the port, for ever with no host.
Configured is not opened: with nobody reading the port the transmit ring
fills and a `print` waits again, so a program whose first line must be
seen waits for the host's terminal to raise DTR (`Port::dtr()`) before it
prints, and one that must not wait at all writes with `write_bulk()`,
which takes what fits. No function of the port is called from an
interrupt handler, the two edges the vector reads after `Device::isr()`
apart ([../design/usb.md](../design/usb.md), the list under its first
example). clk_sys runs above 48 MHz, erratum E16's condition, which
`init()` refuses at compile time otherwise. And the identity 1209:0001
the descriptors under "How to use it" name is a test pair, not a
product's: a product names its own.

## Documents of record

The RP2040 datasheet (build 3184e62), 4.1 (the
USB controller: 4.1.2 the architecture - the clock, the PHY, the dual-
port RAM and its layout, the endpoint and buffer control words, the
device controller's SETUP, IN and OUT handling, suspend and resume -,
4.1.3 the programmer's model, 4.1.4 the registers), the errata E2 and
E5 (the B0 and B1 steppings); docs/design/usb.md for the stack and
the contracts. The driver: `brio/rp2040/usb.hpp` (`Usb`, the
endpoint controller) over `clock.hpp` (`Clocks::usb_select`, the USB
PLL) and `resets.hpp`; the stack `util/usb/device.hpp` and the class
`util/usb/cdc.hpp` above it. The reference suite: `test_rp2040_usb`,
the host as the other end (a suite's letter is one command key of its
console and the group of verdicts it runs; the all-key runs the set,
and a host-assisted letter outside it runs only when asked by name).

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
the word at 48 MHz while the core writes it at 125.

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

## Types and verbs

- `Usb`: `init(clock)` (the USB PLL at 48 MHz if it is not there, clk_usb
  from it, the block out of reset, its RAM cleared, the PHY muxed in,
  VBUS detection forced because the boards wire no VBUS pin, device mode,
  the interrupts at the block and at this core's NVIC; the pull-up down),
  `release`; the `UsbController` contract: `connect(on)` (the pull-up),
  `set_address`, `configure_endpoint(address, type, max)` (64-byte
  buffers handed out in claim order; a bulk OUT endpoint gets two
  halves), `deconfigure_endpoints`, `stall` / `stalled` (endpoint zero's
  armed in EP_STALL_ARM too; a data endpoint's keeps its packets, below),
  `submit_in(number, data)` (the packet copied into the RAM, the PID kept
  per endpoint and direction, endpoint zero's restarted at DATA1 by a
  setup packet), `submit_out(number, max)` (the next half in turn on a
  double-buffered endpoint, its own 16-bit control word),
  `out_data(number)`, `setup()`, `take_events()` (the SIE flags and
  BUFF_STATUS read and acknowledged, the completed half and its length
  read first); `out_slots` (two: what a class arms at once). The
  readbacks: `connected`, `suspended`, `vbus_detected`, `pulled_up`,
  `address`, `frame` (the last start-of-frame number), `sie_status`,
  `take_errors` (CRC, bit stuff, overflow, timeout, data sequence),
  `buffers_used`.
- `clock.hpp` grew `Clocks::usb_select(aux, div)`, `usb_stop`,
  `usb_enabled`, `usb_source` with `UsbAux`.
- The stack and the class are docs/design/usb.md's: `UsbDevice<Usb,
  Descriptors, Classes...>` with `start` / `stop` / `isr` and its
  counters, `UsbCdcAcm<Usb, P, interface, ep_notify, ep_data, rx,
  tx>` as a byte transport.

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
60 us; the wait is bounded. The B0 and B1 steppings' erratum E2 forbids
EP_ABORT, so there (the stepping read by `init()`) the word is changed
without it, and a packet taken in those few cycles may be offered twice
or lost. Read in the chapter and not run on a board: letter j, below.

## The cost

What one 64-byte packet costs the core: the instructions the code
executes, counted, and the cycles the reference suite's letter v measures
with clk_sys at 125 MHz and the code in flash behind the XIP cache, ten
runs (the meter's two reads of the cycle counter, some tens of cycles,
inside each figure). A vector's figure is each run's mean, its cycles
over its interrupts, the range across the runs; a masked section's is
each run's least across the runs, the largest single section named
beside it. How the instructions were counted, and why they are neither
cycles nor a bound on them, is in
[../design/usb.md](../design/usb.md), "What a packet costs, and how it is
known".

| per 64-byte packet | instructions | cycles |
|---|---|---|
| the vector's body, a bulk IN completion that sends the next packet | 834 | 1433 to 1501 |
| of those, `submit_in()`'s copy and hand-over | 505 | not measured apart |
| the vector's body, a bulk OUT packet into the class's ring and the endpoint re-armed | 583 | 1022 to 1023 |
| with interrupts masked, in a `write_bulk()` that launches a packet lying in one run of the ring | 595 | 1032; 1219 at most in one run, 7629 in the first after a flash |
| the longer of the two masked sections when the packet wraps around the ring's end | 548 | 956, 1700 in the first run after a flash |
| with interrupts masked, in a write that finds a packet in flight | 5 | not measured |
| with interrupts masked, in a `consume()` that arms two receptions at once, after a full ring | 272 | not measured |

One interrupt a packet each way, counted by letter v (as many interrupts
as packets out, 41 986 to 42 007 a run, or one more in two runs of ten;
as many in as came). The cycles are 1.7 to 1.8
times the instructions here. A received packet is copied once, out of the
controller's RAM into the class's ring; a sent one once, the other way.
`submit_in()` writes that RAM a byte at a time. The masked section of a
launched packet is that byte copy and the two-step hand-over of the
buffer, in the main. At the best rate measured, 15 packets a millisecond
in, the OUT vector takes some 12 per cent of the core.

Of the 329 instructions of an IN interrupt outside `submit_in()`, 107
are the class's `in_done()` and the ring's, and the rest the driver's
`take_events()` and the stack's dispatch, which each stop at the last
endpoint that reported.

## How to use it

```cpp
using Port = brio::UsbCdcAcm<brio::Usb, P>;                 // interface 0, endpoints 1 and 2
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
if (!brio::Usb::init(clock)) {
    for (;;) {}                                              // no PLL lock, or the block did not leave reset
}
brio::enable_interrupts();
Device::start();                                             // the pull-up: the host enumerates from here
while (!Port::dtr()) {}                                      // configured, and a program has opened the port
brio::print(Port{}, "hello", brio::crlf);
```

The port is a `ByteTransport`: a console's LineReader runs over it as
over a UART. The identity 1209:0001 is pid.codes' test pair, meant
for a device that is not a product; a product states its own.
`Port::write_bulk(run)` queues a run before the first packet goes,
where `write_byte` sends its first byte alone and batches the rest
behind it - and `print` hands it every `string_view` whole and a C
string, every number among them, as its first byte and then the rest,
so a print that finds the port idle sends that byte in a packet of its
own.

## Bench findings

The reference suite is `test_rp2040_usb`, green on the WeAct board:
the enumeration and the reconnect in the all-key (ten runs), and the
host-assisted letters ten runs each against a Linux host (cdc-acm bound
to the port, pyserial as the host end) through a hub.

- THE CONTROLLER: init in 125 us with clk_usb counted at 48 MHz, VBUS
  seen, the pull-up down; raised, the host enumerates the device to
  CONFIGURED in 550 to 720 ms - two bus resets (Linux resets once
  more after the first descriptor), 13 setup packets, three stalls
  (a device qualifier and the strings it has not), the address in
  the twenties -, the class's three endpoints claimed with the bulk
  OUT's two halves armed, the start-of-frame counter advancing a
  frame a millisecond, no SIE error.
- A RECONNECT: the pull-up dropped for half a second detaches the
  device; raised, the host resets the bus three more times and
  enumerates afresh in 710 ms, the port configured again.
- ECHO: every byte of 2.88 to 2.90 MB sent by the host in chunks of 1 to
  300 bytes over seven seconds came back byte-exact, no overrun, no SIE
  error: 411 to 414 KB/s round trip, ten runs.
- THE LINE CODING AND DTR: a port opened at 19200 7E2 reads back
  19200/7/2/2 through the control data stage, DTR and RTS raised
  through SET_CONTROL_LINE_STATE.
- THROUGHPUT, letter v, the device's own count over its window, which
  opens once the host has opened the port: the device pours **895 to 896
  KB/s** into the port with the single-buffered bulk IN, 14 packets a
  millisecond, in every run of one session, and 902 to 927 in another
  (what sets that rate is not
  established: [../design/usb.md](../design/usb.md), "What a packet costs,
  and how it is known"). The host pours **683 to 955 KB/s** into the
  device with the double-buffered bulk OUT over ten runs, no overrun, the
  rate changing from run to run while the vector's cost stays at 1023
  cycles a packet in every one ("The cost"); on another occasion the same
  image took **950 to 962 KB/s** in ten runs, and a series on the image
  before the meter's fix (the same driver and class) 946 to 958; the
  suite with letter v's verdicts on the interrupt count took 787 to 962,
  the vector at 1022 to 1023 cycles. The bus
  carries at most 1216 KB/s.
- THE DEVICE DOES NOT HOLD THE HOST BACK: in a build of the suite
  instrumented for it - the bulk OUT's NAK latch (EP_STATUS_STALL_NAK,
  armed by IRQ_ON_NAK in the endpoint's control register) read every 64
  turns of the drain, with the ring's fill - the latch never set during
  letter v's two-second window in fifty runs, forty draining byte by
  byte and ten by runs (`read_span()` and `consume()`), at 631 to 965
  KB/s: twenty of them came in a session whose rate swung from run to
  run, six under 760 KB/s, and the slow runs refused no more packets
  than the fast ones. The ring held at most 128 of its 2048 bytes in the
  thirty runs that read its fill correctly, one packet in the slow ones.
  With the drain then stopped for 300 ms, the ring full (1984 to 2043
  bytes) and no buffer armed, the same latch set in each of thirty runs.
  So the latch works, the endpoint refused no packet in the window, and
  the host-to-device rate, slow or fast, is the PC's pace.
- THE CONSOLE over the port (the USB console app): HELP, UPTIME, LED,
  ERR and USB answered on /dev/ttyACM with no driver installed, the
  banner held until the host raises DTR - on the WeAct board and on
  the Pico at once, two ports on one host, each enumerated in two
  resets and sixteen setup packets.
- TWO PORTS IN ONE DEVICE (letter x, host-assisted): the device restarted
  with a second `UsbCdcAcm` on interfaces 2 and 3 (notification on
  endpoint 3, the bulk pair on endpoint 4) - one configuration of four
  interfaces, 125 bytes, the descriptors glued in order - enumerates to
  CONFIGURED in 0.35 to 0.73 s, Linux's cdc-acm binding both as two
  ttyACM (by-id `-if00` and `-if02`, with no interface association
  descriptor); ten seconds of chunks of 1 to 200 bytes written to both,
  2.06 MB each way on each port, port A echoing them and port B each plus
  one, every chunk exact at the host with no overrun and no SIE error;
  then the one-port device back. Ten runs.
- THE HALTS OVER A RUNNING ECHO (letter j, host-assisted): the PC halts
  and clears both endpoints of the bulk pair by control requests with a
  packet in flight, a queue behind it, the device writing into one halt
  and reading into another - 318 or 319 rounds a run, 5605 to 5622
  control requests, none failed, every byte back in order and every halt
  standing until its clear. Ten runs.
- THE STACK'S PASS OVER ENDPOINT ZERO, with the shortened walk of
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
- Host mode (4.1.2.9): brio has no host side, by decision
  (docs/design/usb.md).
- Isochronous endpoints and a double-buffered IN: no class streams,
  and the bulk IN at 895 KB/s single buffered is not the bottleneck
  of any program here; a second half on the IN would be the first
  thing a streaming class asks.
- VBUS detection from a pin (2.19's VBUS function on a GPIO) and the
  overcurrent input: the boards wire neither; detection is forced.
- Remote wakeup (SIE_CTRL.RESUME) and the suspend current: the sleep
  chapter's meter; the suspend and resume events are counted.
- The errata E2 and E5 of the B0 and B1 steppings: every board on the
  bench is B2, where the silicon fixes both. E2 costs those steppings the
  freeze around a halt (above); E5 has no workaround here.

Implemented but not bench-verified, each with what would measure it:

- What on the PC's side moves the host-to-device rate between 683 and
  965 KB/s from one series to another (the device refuses no packet in
  the window, "Bench findings"): the same board on another host, or a bus
  analyser's view of the OUT tokens a frame, would show it.
- What sets the device-to-host rate, 895 to 896 KB/s under the bus's
  1216: the PC's pace and the single-buffered IN's turnaround (the
  endpoint answers NAK from a packet's end until the vector, some 12 us
  long, has offered the next) each likely have a share, as on the
  RP2350's copy of this controller, whose rate moved between sessions
  with the same image ([../rp2350/usb.md](../rp2350/usb.md), "Bench
  findings"). The bulk IN's NAK latch armed in a build of the suite and
  read through the pour, as the OUT side's was, or a bus analyser, would
  establish the shares.
- The stack's pass over endpoint zero in the case it exists for, a setup
  packet taken in the same pass as an older endpoint-zero completion,
  which is then settled, dropped or kept: a counter in the stack of the
  completions that pass handled, read after letter j and an enumeration,
  would show whether a run reached it.
- `Usb::take_errors` reporting a real error: a cable pulled mid-packet,
  which the chapter says raises them.
- The reference suite on a Pico: the console app enumerates and
  answers there; the suite's letters want the probe's console, which
  the Pico lends to the WeAct board's second core meanwhile.
