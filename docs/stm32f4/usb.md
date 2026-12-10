# USB OTG, device mode (STM32F4)

This document is for a programmer who wants an STM32F4 to be a USB
device: most often a virtual serial port (CDC ACM) that a host sees as a
COM port and a brio program prints to as it prints to a UART. The
driver, `UsbOtg<core>` (spelled `UsbFs` and `UsbHs` for the two cores a
part may carry), is the endpoint controller the device stack of
[design/usb.md](../design/usb.md) runs on: it moves packets in and out
of the core's FIFOs and reports the bus's events, while the stack
(`util/usb/device.hpp`) answers the host's standard requests and the
class (`util/usb/cdc.hpp`) turns two endpoints into a byte transport.
It is measured on the WeAct STM32F411CE black pill's own connector.

The smallest use, a CDC ACM port on the full-speed core, the "How to use
it" block below - an excerpt: it assumes the includes, the platform `P`
and the clock's tag object `clock`, and leaves `string()` to write:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 96'000'000, 25'000'000>;
static_assert(SysClock::usb_hz == brio::otg_clock_hz);      // the driver asserts it too

using Usb = brio::UsbFs;
using Port = brio::UsbCdcAcm<Usb, P>;                       // interface 0, endpoints 1 and 2
struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor(
        {.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count),
        Port::descriptors);
    static std::span<const uint8_t> string(uint8_t index);  // 0 the languages, then the strings
};
using Device = brio::UsbDevice<Usb, Descriptors, Port>;

extern "C" void OTG_FS_IRQHandler() { Device::isr(); }

// in main(), after SysClock::init():
if (!Usb::init(clock)) {
    for (;;) {}                                             // the core did not answer
}
brio::enable_interrupts();
Device::start();                                            // the pull-up: the host enumerates
while (!Port::dtr()) {}                                     // configured, and a program has opened the port
brio::print(Port{}, "hello", brio::crlf);
```

Line by line: `SysClock` is the clock task's type ([clock.md](clock.md)),
96 MHz from the black pill's 25 MHz crystal, a rate whose PLL gives the
core its 48 MHz, and the `static_assert` checks that when the program is
compiled; `Usb` is the full-speed core; `Port` is the CDC ACM class over
it with the platform `P` ([platform.md](platform.md)), from interface 0
(the class takes two, 0 and 1) with endpoints 1 and 2; `Descriptors` is
what the device tells the host about itself - the device descriptor (the
pid.codes test pair 1209:0001, class 2, communications), the
configuration built from the class's own descriptors, and a string
function the program writes; `Device` is the stack over the core, the
descriptors and the one class. `Usb::init()` brings the core up with the
pull-up still down, `Device::start()` raises it, which is when the host
starts enumerating, and the `extern "C"` function is the core's interrupt
handler under ST's vector name with the stack's body in it. DTR, the line
a host raises when a program opens the port, says that somebody reads it;
`print` then writes to the port as to any byte transport.

What decides correctness even there. The clock: the core needs exactly 48
MHz from the PLL's Q output, and `Usb::init()` refuses at compile time a
clock type that does not give it (`Clock::usb_hz`; 180 MHz gives 45), an
AHB under 14.2 MHz, and a core the part has not got; the PLL that makes
those 48 MHz runs only once the clock task's `init()` has, so
`Usb::init()` comes after it. The vector must be bound by the program, as
above: `init()` unmasks the core's interrupts at the block and at the
NVIC, and the crt's weak `OTG_FS_IRQHandler` is an alias of
`Default_Handler`'s silent spin. `Usb::init()` is a setup verb that
waits: at least 25 ms the chapter asks for after device mode is forced,
plus the core's bounded resets, and false means a step did not answer.
And the port carries nothing until the host has configured it:
`write_byte()` and `write_bulk()` refuse until then, so a `print` before
it waits - in a program with no host attached, for ever (derived from
`util/usb/cdc.hpp` and `util/print.hpp`'s retry). Configured is not
opened: with the port configured and nobody reading it the transmit ring
fills and a `print` waits again, for as long as that lasts. A program
that must not wait writes with `write_bulk()`, which takes what fits. And
no function of the port is called from an interrupt handler, the two
edges the vector reads after `Device::isr()` apart
([../design/usb.md](../design/usb.md), the list under its first example).

The rest of this page, in order: the documents of record; what the
silicon does (the FIFOs, the RAM budget, the clock, the VBUS and ID pads,
the errata); the types and verbs, with the three things the driver does
beyond the contract; the cost; how to use it, with the VBUS option; the
bench findings on the black pill; and what is not covered.

## Documents of record

**RM0383** ch. 22 (the STM32F411's OTG_FS: 22.3 the
core and its PHY, 22.5 the peripheral's states and endpoints, 22.8 the
low-power modes, 22.10..22.14 the FIFOs and their RAM, 22.15 the
interrupt hierarchy, 22.16 the registers, 22.17 the programming model),
**RM0390** ch. 31 and **RM0090** ch. 34 and 35 for the siblings and for
the high-speed core's own full-speed PHY; **ES0287** 2.12, **ES0298**
2.16 and **ES0206** 2.14 and 2.15 (the six OTG errata, two of them live
in device mode); the datasheets' alternate-function tables for the pads
(DS10314 table 9, DS10693 table 11, the F429's table 12);
[../design/usb.md](../design/usb.md) for the stack and the contracts.
The driver: [`brio/stm32f4/usb.hpp`](../../brio/stm32f4/usb.hpp)
(`UsbOtg<core>`, with `UsbFs` and `UsbHs` its two spellings) over
`clock.hpp`, `pin.hpp` and the reserve; the stack `util/usb/device.hpp`
and the class `util/usb/cdc.hpp` above it. The reference suite:
`test_stm32f4_usb`, the host as the other end; `console_usb` is the
kernel console over the same port.

## What the silicon does

A Synopsys DWC2 core with ST's glue, up to two of them: OTG_FS, whose
full-speed PHY is on chip and bonded to PA11 and PA12 at AF10, and
OTG_HS, which drives a ULPI transceiver at high speed and also has a
full-speed PHY of its own on PB14 and PB15 at AF12. Seen from device
mode at full speed the two are one programmer's model at two base
addresses, which is why the driver is one template over the core and
not two drivers; the F410 has neither, the F401/F411/F412/F413 have the
full-speed core alone, the rest have both.

**The interface is FIFOs and nothing else.** Where the RP2040's controller
offers a dual-port RAM the program addresses, this core offers a block
of dedicated RAM reached only through push and pop registers, one 32-bit
window per FIFO, and the packet's length travels beside the data in a
transfer-size register:

- One shared receive FIFO for every OUT endpoint. Each packet is stacked
  behind the last with a status entry on top of it, and the application
  pops the status (GRXSTSP says which endpoint, how many bytes and what
  kind of entry) and then the bytes. A SETUP packet arrives as two
  entries - the eight bytes, then a "setup stage done" - and the
  endpoint's own SETUP interrupt follows the second.
- One transmit FIFO per IN endpoint, each a slice of the same RAM the
  application maps by hand, as a start address and a depth in 32-bit
  words. Nothing checks the map: two FIFOs at one address is a
  configuration the silicon accepts in silence.
- A transfer, not a packet, is what an endpoint register describes: a
  packet count and a byte count the core walks down, with one interrupt
  at the end of the whole thing.

The RAM is 1.25 Kbyte - 320 words - on the full-speed core and 4 Kbyte
on the high-speed one. Endpoint zero's transfer-size register is the
narrow one: one packet-count bit and a seven-bit byte count, so a
control transfer is one packet at a time whatever the others do.

The core needs 48 MHz on its own domain (the main PLL's Q output on this
family) and an AHB above 14.2 MHz, whose rate chooses the turnaround
GUSBCFG.TRDT adds so a slow bus still answers an IN token in time
(RM0383 table 132). Device mode is forced in GUSBCFG, which frees the ID
pad; the VBUS pad is freed by GCCFG, whose bits are the one thing about
this peripheral that was respun twice inside the family - NOVBUSSENS on
the older parts, VBDEN with a session-valid override in GOTGCTL on the
newer ones, and neither where there is no core.

Two errata are live in device mode, and both are answered in code: a
transmit-FIFO write sequence interrupted by an access to an endpoint
register corrupts the next data written (ES0287 2.12.1), and DCFG's
address field does not read back correctly just after it is written
(2.12.6). The other four are host mode's. Separately, ES0206 2.2.14
asks for PA12 to be left unconnected on the impacted F42x/F43x parts and
names the high-speed core in full-speed mode as the way out - which is
the reason `UsbHs` exists here.

## Types and verbs

- `OtgCore` (`fs`, `hs`) and the reserve's `otg_facts(core)`: presence,
  base, the bus its gate sits on, the FIFO words, the endpoint numbers,
  the pads and their AF, and whether GUSBCFG's PHY select is writable.
  Beside it `otg_present`, `otg_irq`, `otg_wakeup_irq`,
  `otg_wakeup_exti_line`, `otg_vbus_style` / `otg_gccfg_device` (the
  three GCCFG generations reduced to the value a device wants),
  `otg_has_session_override` / `otg_session_override_bits` /
  `otg_session_valid_bit`, and `otg_turnaround_for` (table 132).
- `UsbOtg<core>`, with `UsbFs` and `UsbHs` where the part has them:
  `init(clock, sense_vbus = false)` (the gate, the pads, the core soft
  reset, the transceiver, device mode forced with the chapter's 25 ms
  settle, the FIFO map, the interrupts at the block and at the NVIC; the
  pull-up left down), `release`. The `UsbController` contract:
  `connect(on)` (the soft disconnect), `set_address`,
  `configure_endpoint(address, type, max)` (a slice of the FIFO RAM per
  IN endpoint, REFUSED when the budget is spent), `deconfigure_endpoints`,
  `stall` / `stalled`, `submit_in(number, data)`, `submit_out(number,
  max)`, `out_data(number)`, `setup()`, `take_events()` - the ISR body -
  and `out_slots` (eight, what a class may hold armed).
- The budget as constants: `fifo_words`, `rx_words`, `ep0_tx_words`,
  `tx_words_for(packet)`, `endpoint_count`, `max_packet`, `irq_line`.
- The readbacks: `address` (the value the driver wrote, never the
  field), `pulled_up`, `suspended`, `erratic_error`, `enumerated_speed`,
  `frame`, `session_valid`, `in_device_mode`, `core_id`,
  `fifo_words_used`, `out_armed(number)` (the packets the driver's OUT
  transfer is programmed for, not the class's credit), and the counters
  `rx_entries`, `fifo_waits`, `stalls`, `timeouts`, `setup_overruns`,
  `early_suspends`, `mode_mismatches`, `sessions`, `otg_events`,
  `enumerations`, `disable_runouts` (a wait of a disabling sequence that
  ran its bound out) with `last_runout` and `release_runouts` (which wait,
  the endpoint and the core's registers at the last one, and every one of the
  last release in order, `OtgRunOut`), `released_packets` (data of released endpoints
  dropped while they were disabled), `stale_answers` (control answers the
  host gave up on, withdrawn) and `in_empty_tokens` (IN tokens that found
  a data endpoint's FIFO empty).
- The low-power verbs of 22.8: `gate_clocks(on)`, `phy_suspended`,
  `remote_wakeup(on)`.
- The stack and the class are [../design/usb.md](../design/usb.md)'s:
  `UsbDevice<UsbFs, Descriptors, Classes...>` with `start` / `stop` /
  `isr` and its counters, `UsbCdcAcm<UsbFs, P, interface, ep_notify,
  ep_data, rx, tx>` as a byte transport.

### Five things the driver does that the contract does not ask for

**The OUT side counts packets.** A device that arms one OUT packet at a
time NAKs the host between packets, and behind a hub a NAK is expensive.
This core has no double buffer to offer but it has a transfer of several
packets, which it takes back to back into the shared FIFO with no NAK in
between - so `submit_out` counts CREDITS, one per call as the contract
says, and the driver programs a transfer of as many packets as stand
armed the moment the endpoint is idle. The receive FIFO is sized for
exactly `out_slots` packets plus the ten words the chapter reserves for
setup packets, one for the global OUT NAK pattern and one per OUT
endpoint for its completion entry.

**One data packet is reported per pass.** The receive FIFO is one queue
for every endpoint, and the contract carries one packet per endpoint per
call, so the drain pops entries up to and including the FIRST data
packet and leaves the rest where they are. RXFLVL is a level - the FIFO
is not empty - so the interrupt stands and the next pass takes the next
packet. Nothing is lost, and nothing is popped twice.

**A halt keeps the packet in its FIFO.** 22.17.6's stalling sequences
disable the endpoint beside the STALL bit, and its disable sequence ends
with the endpoint's FIFO flushed, the packet with it. The contract wants
the packet to outlast the halt, so `stall()` leaves the transfer
programmed: it puts a running IN endpoint in NAK (SNAK, then the INEPNE
flag waited for, bounded), under which the core stops transmitting even
with data in the FIFO, and sets STALL, which takes priority over NAK; the
release clears STALL, puts the toggle at DATA0 and lifts the NAK. An OUT
endpoint needs STALL alone: what came lies in the receive FIFO, and the
credits are the driver's. What is submitted while the halt stands is
programmed as ever and waits behind STALL. Run on the STM32F411CE by
letter j ("Bench findings").

**An endpoint is released by the chapter's sequence, not a bare
disable.** `deconfigure_endpoints()` - called by `connect(false)` before
the pull-up goes down, by `stop()`, and inside the vector at a bus reset and
at every SET_CONFIGURATION - disables an enabled IN endpoint by 22.17.6's
transfer-stop form (EPDIS, then the EPDISD flag) and every enabled OUT
endpoint under the global OUT NAK: SGONAK, then the receive FIFO popped
by the driver itself until the NAK pattern comes out and GONAKEFF rises
(a SETUP kept for the vector, endpoint zero's data held for the vector's
next pass, the released endpoints' data dropped and counted), then EPDIS
with SNAK and the EPDISD flag, then CGONAK. The endpoints are marked
inactive before any of it, under the guard `submit_in()` and `submit_out()`
test their state under, so a producer that preempts the release (an active
object of a preemptive kernel) is refused and enables nothing the sequence
has disabled. The core's own line is masked
at the NVIC for the sequence when `stop()` runs it from the main context,
every other interrupt left running; each wait is bounded by `flag_spins`
polls and one that runs out is counted in `disable_runouts()` and recorded
in `last_runout()`. Every wait of the release pops the receive FIFO while it
waits, so nothing the core may want taken before it confirms a NAK or a
disable waits behind it. An IN endpoint is disabled by the chapter's
"Transfer Stop Programming" form, EPDIS alone and EPDISD, because the other
form waits for a NAK the core makes effective only on an IN token, which a
host not reading sends none of. A disconnect releases the endpoints before
the pull-up goes down - `connect(false)` runs the release on the live bus,
then sets SDIS - because the global OUT NAK takes effect when the core writes
its pattern at the end of the packet under way, and with the pull-up down
mid-packet it never did ("Bench findings"). At a bus reset the receive FIFO is
flushed before the global OUT NAK, the transfer-stop sequence's first step.
Without the global OUT NAK the OUT endpoint never disables ("Bench findings").
The release first ungates the core's clocks when `gate_clocks(true)` left
them stopped (only the register interface runs then, 22.8, and every wait
would run out), so a `stop()` while gated should reach no run-out - read from
the chapter, not measured ("Not covered yet"). An endpoint
whose disable did run out still stands enabled, which no store clears:
`configure_endpoint()` refuses to claim it, the class's `configure()`
fails, the stack stalls the SET_CONFIGURATION and the port stays closed,
which the class and the host see; the core's reset - `release()` and
`init()` at the program's next attach - is the way back.

**A control answer the host stopped waiting for is withdrawn.** A host
whose control transfer times out sends nothing more for it, and a device
that answered late has left the packet in endpoint zero's FIFO with the
endpoint enabled. The next SETUP finds the endpoint still enabled, and
the driver disables it by the same sequence, flushes FIFO 0 and counts it
in `stale_answers()` before the stack answers the new request.

## The cost

What one 64-byte packet costs the core at 96 MHz, measured by letter v of
the suite on the STM32F411CE over 10 runs (the vector's body from its first
instruction to its last, the exception's entry and return left out; the
masked section timed on the class's own guard by `util/usb/cdc_meter.hpp`):

| per 64-byte packet | cycles |
|---|---|
| a bulk IN completion that sends the next packet, mean | 783 to 815 |
| the bulk OUT interrupts, mean of each | 680 to 703 |
| the same, for each packet received | 851 to 880 |
| with interrupts masked, in a `write_bulk()` that launches a packet lying in one run of the ring | 389 to 422 |
| the longer of the two masked sections when the packet wraps around the ring's end | 325 to 326 |
| the whole `write_bulk()` call from idle, its own copy into the ring included, the least of a run | 664 to 723 |

One interrupt an IN packet (46 270 to 46 520 packets a run, as many
interrupts or one more); 1.25 an OUT one, since at the end of each
OUT transfer (one to eight packets) come its completion entry and the
endpoint's own interrupt. The measured figures are 1.9 to 2.2 times the
instructions counted (the OUT side's taken per packet received), the flash's and the bus's waits in them. The counts,
made before the measurement and kept because the next change is compared
with them ([../design/usb.md](../design/usb.md), "What a packet costs, and
how it is known"):

| per 64-byte packet | instructions |
|---|---|
| the vector's body, a bulk IN completion that sends the next packet | 377 |
| of those, `submit_in()`'s copy and hand-over | 123 |
| the vector's body, a bulk OUT packet into the class's ring and the endpoint re-armed | 438 |
| with interrupts masked, in a `write_bulk()` that launches a packet lying in one run of the ring | 191 |
| the longer of the two masked sections when the packet wraps around the ring's end | 153 |
| with interrupts masked, in a write that finds a packet in flight | 4 |
| with interrupts masked, in a `consume()` that arms eight receptions at once, after a full ring | 330 |

A received packet is copied twice, out of the FIFO into the driver's
buffer and from there into the class's ring; a sent one once, out of the
ring into the FIFO.

The masked section of a launched packet is `submit_in()`'s in the main:
the copy into the core's FIFO. The driver's own section for ES0287 2.12.1
(an InterruptGuard across the register writes and the push) lies inside
the class's, its PRIMASK save and restore a few instructions of it, and is
counted in the table's figures. Whether the class's guard could mask the
core's line alone instead of every interrupt is the CDC class's question
for every controller it runs on, not this driver's, and has not been
measured.

Of the 254 instructions of an IN interrupt outside `submit_in()`, 82 are
the class's `in_done()` and the ring's, and the rest `take_events()`'s
reads of the core's registers and the stack's dispatch.

The FIFO copies, `push()` and `pop()`, are four instructions a 32-bit
word: a load, a store, a compare and one taken branch, the last one to
three bytes handled after the whole words. The driver's own packet
buffers sit on word boundaries, so `pop()`'s words into the receive
buffer, and `push()`'s out of the transmit buffer when a packet waited
for FIFO room, are aligned word accesses; a byte array is otherwise
placed wherever the linker puts it, a byte off its word as easily as
on it. `push()` straight from
the class's ring reads at the ring's position, whatever its alignment.
`submit_in()` is 123
instructions where the STM32H5's driver, counted the same way, hands the
same packet over in 115.

## How to use it

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 96'000'000, 25'000'000>;
static_assert(SysClock::usb_hz == brio::otg_clock_hz);      // the driver asserts it too

using Usb = brio::UsbFs;
using Port = brio::UsbCdcAcm<Usb, P>;                       // interface 0, endpoints 1 and 2
struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor(
        {.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count),
        Port::descriptors);
    static std::span<const uint8_t> string(uint8_t index);  // 0 the languages, then the strings
};
using Device = brio::UsbDevice<Usb, Descriptors, Port>;

extern "C" void OTG_FS_IRQHandler() { Device::isr(); }

// in main(), after SysClock::init():
if (!Usb::init(clock)) {
    for (;;) {}                                             // the core did not answer
}
brio::enable_interrupts();
Device::start();                                            // the pull-up: the host enumerates
while (!Port::dtr()) {}                                     // configured, and a program has opened the port
brio::print(Port{}, "hello", brio::crlf);
```

The port is a `ByteTransport`: a console's LineReader runs over it as
over a UART. THE CLOCK IS THE ONE THING TO GET RIGHT FIRST - the rate a
program picks must give the PLL's Q output 48 MHz exactly, and
`Clock::usb_hz` says what a rate gives: from a 25 MHz root 96 MHz does
and the 100 MHz the same board's other programs run gives 40, from an
8 MHz root 96 and 168 MHz do and 180 gives 45. The identity 1209:0001 is
pid.codes' test pair, meant for a device that is not a product.

`sense_vbus` is false by default, which frees the VBUS pad and makes the
core take a session as valid at all times: a bus-powered board with no
VBUS wire wants that, and it is what leaves PA9 and PA10 to the console
USART. A board that wires VBUS passes true and gets the comparator.

## Bench findings

The reference suite is `test_stm32f4_usb` (a bench program; each of its
tests is a letter, run by that key over its console, the all-key `z` runs
the ones that need no host program, and a host-assisted letter needs one
on the PC), green on the STM32F411CE black pill whose USB-C connector is
the part's OTG FS port: **ALL: 33 pass, 0 fail** in the all-key, ten times,
and ten more verdicts in the six host-assisted letters, each ten to twenty
times, against a Linux host (cdc-acm bound to the port, pyserial as the
host end). The same 33 on the
32F469IDISCOVERY's micro-AB CN13 (the same OTG_FS core on PA11/PA12, the
part at 168 MHz so that the PLL's Q output is 48 MHz): the host
configures the device in 399 ms, address 5 after 27 setups and 6 stalls,
and `console_usb` answers on its CDC port; the host-assisted letters were
run on the black pill alone.

- THE CONTROLLER: `init` in 34.4 ms - all but 200 us of it the 25 ms the
  chapter asks for after device mode is forced, spent in a counted loop
  because a driver cannot assume a timebase - with the core identifier
  reading 0x1200, the mode device, the session valid (forced) and the
  pull-up still down. The FIFO map: 151 words of receive FIFO, 16 for
  endpoint zero's transmit FIFO, 167 of 320 spoken for before a class
  claims anything and 199 after the CDC's three endpoints take 16 words
  each.
- THE ENUMERATION: the pull-up up, the host enumerates the device to
  CONFIGURED in 440 to 700 ms - four bus resets, some thirty setup
  packets and six stalls over the whole all-key, no mode mismatch and no
  control-IN timeout - and `lsusb` reads the eighteen device bytes, the
  0x43 configuration bytes with both interfaces, the CDC functional
  descriptors and all four strings back.
- THE ADDRESS MUST BE IN DCFG BEFORE THE STATUS STAGE. This is the one
  place the silicon and chapter 9 disagree, and it is the whole
  difference between a device that enumerates and one that does not:
  with the address written after the status stage of SET_ADDRESS - which
  is what the specification says and what the stack above does, because
  it is what a controller whose address register bites at once needs -
  the host takes the status, asks its next question at the new address
  and is answered by nobody: seven bus resets and "device descriptor
  read/8, error -32" from the kernel, every attempt. RM0383 22.17.5 puts
  the two steps the other way round, and with DCFG written the moment
  the SETUP packet is popped the same host enumerates in six hundred
  milliseconds. So the driver takes the address out of the SETUP packet
  as it passes - the one place it reads one - and the stack's own
  `set_address`, a status stage later, writes the same value again.
- STUPCNT IS NOT RESTORED BY THE CORE. It counts down one per SETUP
  packet, and a control transfer whose whole answer is a status IN
  (SET_ADDRESS, SET_CONFIGURATION) never touches DOEPTSIZ0 - so after
  three of those the endpoint would stop taking SETUP packets. It is
  topped up at every setup.
- A DETACHED CORE IS NOT A SUSPENDED ONE: with the pull-up down, 200 ms
  of a silent bus raise no early suspend and no SUSPSTS. The suspend
  condition is an idle bus the device is still ATTACHED to - and that
  state is free to measure, in the window between the pull-up going up
  and the host noticing it: SUSPSTS comes up **6007 us** after the
  pull-up rises, which is the chapter's three milliseconds to the early
  suspend and three more to the suspend, and it goes down again 130 to
  180 ms later when the host resets the bus.
- THE CLOCK GATING of 22.8: with the bus suspended, STPPCLK and GATEHCLK
  set, PCGCCTL.PHYSUSP comes up within 1 us; ungated, the same window
  ends with the host enumerating the device as usual. Gated while merely
  DETACHED, PHYSUSP never comes up - the PHY suspends for a suspended
  bus, not for an absent one.
- THE START-OF-FRAME counter: 100 frames in 100001 us.
- A RECONNECT: the pull-up dropped for 500 ms detaches the device;
  raised, the host resets the bus twice more and enumerates afresh in
  520 to 700 ms with the port configured again.
- STALLS: a stall stands on both directions of a bulk endpoint and reads
  back, clears with the data toggle put back, and endpoint zero takes
  one on both directions - the silicon clearing it at the next setup
  token, as chapter 9 wants.
- ECHO (letter y, ten runs): every byte of some 2.9 Mbytes a run, sent by
  the host in chunks of 1 to 300 bytes over seven seconds, came back
  byte-exact at 415 to 425 KB/s round trip, no overrun.
- THROUGHPUT (letter v, 23 runs): the device pours **960 to 993 KB/s** into
  the port, from the port's open, and takes **925 to 959 KB/s** from it
  with no overrun, some 15 packets a millisecond of the 19 the bus can
  carry. The transmit path never once had to wait for the empty-level
  interrupt: a transmit FIFO of one packet and one packet in flight means
  the room is there by construction. Where the other four packets a
  millisecond go is not established: the letter prints the completions
  that found an IN token met an empty FIFO (`in_empty_tokens()`, the
  host asking before the next packet was there) beside the rate, which
  tells a device late with its packet from a host that asks less often.
- THE PORT ON THE HOST'S SIDE (letter v, three runs a port, the suite's
  image from before the FIFO copies were rewritten). Through a USB hub: 880
  to 883 KB/s in and 865 to 867 out. Plugged straight into a port on the
  PC's front panel: 256 in and 234 out, some four packets a millisecond
  each way, no byte lost. The cause is not established: the schedule of
  that port's controller for a full-speed device, or something here that
  only that port shows. Another family's board on the same port would
  tell them apart.
- THE HOST MISSES A SHORT DETACH right after it has configured the device.
  On that same front-panel port, a pull-up down for 200 ms right after the
  configuration brought no bus reset in the letter's 3 s, in eight of nine
  all-key runs over three images of the suite; a second later each of ten
  detaches was seen. The suspend and clock-gating letters wait a second
  first (`settle_host()`).
- THE HALTS OVER A RUNNING ECHO (letter j, twenty runs): the host halts and
  clears both bulk endpoints by control requests with a packet in flight, a
  queue behind it, the device writing into one halt and reading into
  another, some 250 rounds and 4 430 requests a run: every byte came back,
  every halt stood, no request stalled and none failed.
- THE FIRST TRANSFER OF A FRESHLY CONFIGURED OUT ENDPOINT CARRIES ONE
  PACKET, and every one after it as many as stand armed: the class arms
  its eight credits one call at a time, the first of them finds the
  endpoint idle and programs a transfer of one, and the seven that
  follow cannot grow a packet count the core is already walking. The
  endpoint reads back one armed packet after the configuration and eight
  from the next transfer on. One NAK window at the start of a
  configuration, and none after it.
- NAK FLOW CONTROL: with nobody reading, the receive ring takes 1984 bytes
  of its 2047 and the endpoint runs out of armed packets; the host is
  NAKed from there on and its writes eventually time out. When the device
  starts draining, every byte the host wrote, 2.9 to 4.4 Mbytes a run (ten
  runs), arrives with **zero breaks** in the counting pattern and no
  overrun - a NAK costs no byte.
- THE ZERO-LENGTH PACKET (letter t, twenty runs): 1024 bytes - sixteen
  whole packets and not a byte more - go out once the host has opened the
  port, and the host's single read returns in 0.10 s, the 100 ms the letter
  waits after the open and the bytes, with all of them in order and nothing
  behind.
- THE LINE CODING AND DTR: a port set to 19200 7E2 reads back
  19200/7/2/2 through the control data stage, and DTR and RTS lowered
  and raised move the line-state counter.
- WITHOUT THE GLOBAL OUT NAK THE OUT ENDPOINT NEVER DISABLES (letter f,
  two all-key runs, and letter r three runs, with EPDIS and SNAK written
  alone): `stop()` with the bulk OUT armed took 18.9 ms, the 200 000
  polls of one disable run out with EPENA standing, and after the host
  configured the port again the class held its credit while the driver's
  transfer stayed unprogrammed - `rearm_out()` refuses while EPENA stands -
  so the port took no byte for the rest of the letter; a bus reset's
  release held the vector 18.8 ms the same way.
- THE GLOBAL OUT NAK NEVER TOOK EFFECT WITH THE PULL-UP DOWN (letter r, a
  release after the soft disconnect under a running echo, five runs of ten):
  `stop()` took 75 to 121 ms, two or three waits at their bound, the last
  always the bulk OUT's EPDISD with DOEPCTL reading EPENA, EPDIS and NAKSTS
  set, DOEPINT 0, the receive FIFO empty and GINTSTS's GONAKEFF clear - the
  NAK pattern never written; the port came back and every byte was echoed.
  The other five released in 10 us. The release now runs before the pull-up
  goes down (`connect(false)`), and every run-out of a release is recorded in
  order (`release_runouts()`) ("Not covered yet").
- A CONTROL ANSWER LEFT IN FIFO 0 ANSWERS THE NEXT REQUEST (letter k,
  three runs, with nothing withdrawing it): the controller's line masked 10 ms
  in every 20, a GET_DESCRIPTOR with a 2 ms time-out timed out, and the
  host's next request, for string descriptor 2, came back as the device
  descriptor's eighteen bytes - the late answer to the request it had
  given up on.
- THE CONSOLE over the port (`console_usb`): HELP, UPTIME, LED, USB and
  ERR answered on /dev/ttyACM with no driver installed, the banner held
  until the host raises DTR. A HOST-SIDE TRAP, not the device's: on a
  Linux desktop ModemManager probes a new CDC ACM port that declares the
  AT-commands protocol, so the first line a terminal sends may land
  behind a probe's leftovers - send an empty line first.

## Not covered yet

Driver gaps, each with its reason:

- Host mode and the OTG role switch (22.4, 22.6, 22.17.8): brio has no
  host side, by decision ([../design/usb.md](../design/usb.md)).
- Isochronous endpoints: refused by `configure_endpoint`. The even/odd
  frame this core wants programmed per transfer has no place in a
  contract drawn at the packet, and no class here streams; a streaming
  class would be the reason to widen both.
- The internal DMA (GAHBCFG.DMAEN, the high-speed core's): the
  full-speed core has none, and the endpoint FIFOs at 96 MHz are not the
  bottleneck of anything measured here.
- VBUS sensing from the pad, the SOF pulse on OTG_FS_SOF, and the
  session request protocol: the board wires no VBUS and no ID, so the
  pad is given away and `sense_vbus` false is the only path with a
  witness.
- Babble on an OUT endpoint: RM0383's DOEPINTx table names BERR at bit
  12 and the CMSIS device headers declare no such bit, so there is no
  header symbol to name it by and this stratum does not invent register
  facts. The mask bit (DOEPMSK.BERRM) is left masked.
- More than one packet of OUT data in a control transfer's data stage:
  the stack's limit, not this driver's
  ([../design/usb.md](../design/usb.md)).
- A second USB clock source (the F412/F413's and F446's CK48MSEL, which
  can take the 48 MHz from PLLSAI or PLLI2S instead of the main PLL's
  Q): the parts on the bench have no such selector, and the two whose
  manuals are on the desk do not need one.

Implemented but not bench-verified, each with what would measure it:

- `UsbHs`, the high-speed core through its own full-speed PHY: it
  compiles for every part whose header declares the second base address
  and it is written from the same chapters, but no board here cables
  PB14 and PB15 to a host. A board with a second USB connector, or the
  STM32F429I-DISC1's own OTG HS receptacle, would measure it - and it is
  also the way out of ES0206 2.2.14 on an impacted F42x/F43x part.
- `sense_vbus = true`: the code path is there and the GCCFG value
  differs, but a board that wires VBUS to the pad is what would show the
  session coming and going with the cable.
- The release of the endpoints by 22.17.6's sequences and the
  withdrawal of a control answer the host gave up on: letters f, r and k
  judge them (`disable_runouts()` unchanged, the bulk OUT programmed again
  after every event, a bus reset, a SET_CONFIGURATION and a suspend under
  a running echo, the vector's longest entry under 1 ms, every answer
  after a time-out the request's own); the runs of the three letters on
  the STM32F411CE with the sequences in place would measure them.
- `in_empty_tokens()` beside letter v's IN rate: printed, not yet read
  on a run.
- The release before the soft disconnect, the IN endpoints' transfer-stop
  form, and the receive FIFO drained during every wait of a release: letter
  r, ten runs, would judge them (no run-out under the echo, every run-out of
  `stop()`'s release printed in order if one comes).
- The release's ungating of clocks `gate_clocks(true)` stopped: read from
  RM0383 22.8, not run; letter h's window gated, then a `stop()` with
  `disable_runouts()` read before and after, would measure it.
- `remote_wakeup`: a host that suspends the port and then lets the
  device wake it. The port here is never suspended by the host, only by
  the window before it notices the pull-up.
- The turnaround values below 0x6 (table 132's slower AHB bands): every
  rate that gives the core its 48 MHz on this family is above 32 MHz, so
  only the fastest band is ever chosen; a part clocked from a slower
  root would take the others.
- The empty-level interrupt finishing a packet the FIFO had no room for:
  with one packet in flight and a transmit FIFO of one packet the room
  is always there, so `fifo_waits` stayed zero through every measure. A
  transmit FIFO deliberately made smaller than a packet would exercise
  it.
- Endpoints 3 and above, and a second class in one device: the CDC port
  claims one interrupt and one bulk pair, which is three of the four the
  full-speed core has. A second `UsbCdcAcm` on interfaces 2 and 3 would
  need endpoint 3 for both its notification and its bulk pair, which
  this core cannot give - the high-speed core's six endpoints can.
