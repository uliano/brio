# USB device controller (CH32V203)

This document is for a programmer who wants a CH32V203 to appear to a
host computer as a USB device on the chip's own connector: in practice
a serial port, a console or a byte transport, which a Linux host binds
to its own cdc-acm driver with nothing installed. It covers the
part's USB device controller, which the CH32V303 has not got (that
part's one full-speed controller is [usbfs.md](usbfs.md)'s). The
driver, `Usbd<pma_bytes>`, is a monostate (a class with only static
members, never instantiated: one block, one set of state) that moves
packets and nothing above them. The protocol is the stack's
([design/usb.md](../design/usb.md)): `UsbDevice` of
[util/usb/device.hpp](../../brio/util/usb/device.hpp) answers the
host's enumeration over the controller, and `UsbCdcAcm` of
[util/usb/cdc.hpp](../../brio/util/usb/cdc.hpp) is the serial-port
class, a byte transport with a UART's surface, so `print` and a
`LineReader` run over it unchanged.

The smallest use, the block under "How to use it" below with the
descriptors' bytes left out - an excerpt: it assumes the includes, `P` and
`clock`:

```cpp
using Usb = brio::Usbd<>;                                  // 384 bytes, CAN-safe
using Port = brio::UsbCdcAcm<Usb, P>;                      // interface 0, endpoints 1 and 2
struct Descriptors {
...
};
using Device = brio::UsbDevice<Usb, Descriptors, Port>;

using SysClock = brio::Clock<brio::ClockSource::pll, 96'000'000, 8'000'000>;   // the crystal: 2500 ppm
BRIO_CH32_VECTOR(usb_lp_can1_rx0_handler) { Device::isr(); }

// in main(), after SysClock::init():
if (!Usb::init(clock)) {
    for (;;) {}                                              // the budget cannot hold endpoint zero
}
brio::enable_interrupts();
Device::start();                                             // the pull-up: the host enumerates from here
while (!Port::dtr()) {}                                      // configured, and a program has opened the port
brio::print(Port{}, "hello", brio::crlf);
```

Line by line: `Usb` names the controller type with its default budget,
384 of the 512 bytes of packet memory the block shares with the CAN
controller, the top 128 being left to the CAN's filter table ("And the
memory is shared with the CAN controller" below). `Port` is the CDC ACM
class over that controller; `P` is the platform
([platform.md](platform.md), `using P = brio::Ch32vx03Platform<>;`),
whose critical section the class's program side takes when it arms an
endpoint (the two rings need none, each index having one writer), and the
class's template defaults put its communications interface at 0, its
notification endpoint at 1 and its bulk pair at 2. `Descriptors` holds
the bytes the host reads while it enumerates the device - the device
descriptor (pid.codes' test identity 1209:0001, class 2), the
configuration glued from `usb_configuration_head` and the class's own
descriptor bytes, and `string(index)` - spelled out under "How to use it"
(the `...` stands for them). `Device` is the stack, the control-endpoint
machine over the controller with the class it routes to. `SysClock` is
the clock task's type, the PLL at 96 MHz from the board's 8 MHz crystal
(the third argument), and `clock` its tag object, declared `constexpr
SysClock clock;` as in [clock.md](clock.md)'s smallest use.
`Usb::init(clock)` brings the block up - its clock gate, PA11 and PA12
left floating inputs with port A's clock open, the wake from power-down,
endpoint zero laid out, the interrupts armed and the vector's PFIC line
enabled - with the pull-up still down, so the host sees no device yet; it
answers false only when the budget cannot hold the descriptor table and
endpoint zero's two buffers (a `pma_bytes` under 192), which the default
can, and the example stops there. `Device::start()` clears the stack's
state, resets the class and raises the pull-up: from that call the host
sees a full-speed device and enumerates it; the loop after it waits for a
host that configures the port and a program that opens it. The
`BRIO_CH32_VECTOR` line binds the controller's low-priority vector,
interrupt 36, which it shares with CAN1's receive FIFO 0, under the name
the crt (the startup code that runs before `main()`,
[startup_ch32vx03.S](../../ch32vx03/src/glue/startup_ch32vx03.S)) gives
it, to `Device::isr()`: the whole stack runs in that interrupt body, the
enumeration, the class's requests and its packets
([design/usb.md](../design/usb.md), "Where it runs"), and a program whose
lines a `LineReader` assembles also posts its `RxActivity` from there
when `Port::take_rx_edge()` reports the receive ring's empty-to-non-empty
edge. `Port{}` is an empty tag object of the class type, the argument
`print` takes to pick the port, as a UART's tag is; `brio::crlf` is the
line ending.

`init()` and `start()` go in `main()`, after `SysClock::init()`; the
suite enables interrupts before `Device::start()`. `print` is called
from `main()` or from an active object's event handler (an active
object is a component of a brio program with its own event queue,
served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)), never from an
interrupt handler, because the class's transmit ring has one producer.
It copies the text and waits until the ring has taken every byte, and
the class takes none until the host has configured the port, so a
`print` issued before that waits until the host does, for ever with no
host attached (derived from util/usb/cdc.hpp's `write_byte` and
`write_bulk` and util/print.hpp's delivery policy).

What decides correctness even there:

- **The clock task first, and a tree the type alone vouches for.**
  `init()` checks the clock type at compile time, twice: its USB rate
  must be 48 MHz (a PLL at 48, 96 or 144 MHz, which USBPRE divides by
  1, 2 or 3) and its HCLK at least `usbd_min_hclk_hz`, 24 MHz, the
  floor measured below; a type that fails either does not compile. It
  reads the type and not the hardware. The clock task's `init()` is
  what starts the PLL and writes USBPRE, before any USB gate is open
  in the order 3.4.2 asks for, so a `Usb::init()` called before
  `SysClock::init()` opens the gate first, and what the block does then
  is not measured; and a `SysClock::init()` that answered false leaves
  the chip off the rate the type claims while `Usb::init()` still
  answers true (the suite reads both answers). Nor is the source
  checked: a PLL on the HSI compiles, and the clock chapter measures
  every HSI-rooted tree of the CH32V203C8T6 0.42 to 0.46 % fast against
  the 2500 ppm full speed allows, so the program takes its PLL from a
  crystal, as the excerpt does, and nothing refuses the other.
- **The vector bound by the program.** `init()` enables the vector's
  PFIC line, and the crt's table entry is a weak alias of
  `default_handler`, a spin loop, until the program defines it: a
  program that forgets the binding stops in that spin at the
  controller's first interrupt, with no fault and no message (the probe
  names the line: [README.md](README.md), "Debugging").
  `BRIO_CH32_VECTOR(name) { body }`, or one of its two forms, is the one
  spelling of a binding on this target ([platform.md](platform.md)).
- **No sleep while the device is attached, by mechanism.** From the
  pull-up to the detach the controller holds one count in the
  platform's count of bus masters at work (the bus-master count,
  [bus_activity.hpp](../../brio/ch32vx03/bus_activity.hpp),
  [sleep.md](sleep.md)), and the kernel's `idle()` returns at once
  while it stands, because with the core asleep this block cannot reach
  its packet memory ("The core must not sleep while the controller
  works" below). The program may run the kernel's ordinary loop; an
  attached device spins in it instead of sleeping, and the current a
  sleep would save is the price.
- **The budget states whether the CAN is used.** When it is, the CAN's
  filter table takes the top 128 bytes of the packet memory, and
  nothing in this driver can see whether it is: `Usbd<>` stays out of
  them, and `Usbd<512>` is for a program with no CAN ("How to use it").

The rest of this page, in order: the documents of record; what the
silicon does (ST's controller under WCH's names, the packet memory and
its window, the share with the CAN, the status fields written by XOR, the
toggles and a halt's release, the pads that are port A's, the one clock
rate, the sleep the controller does not survive, the overflow and the
driver's repair, the suspend handshake, the two vectors); the types and
verbs; the cost; how to use it; the bench findings, on the CH32V203C8T6;
and what is not covered.

A full-speed USB device controller that is, register for register, the
one on the STM32F1 and F0 lines under WCH's names.

## Documents of record

The CH32FV2x_V3xRM reference manual V2.3, chapter 21 whole - one manual
covers four families and what this page states is the CH32V20x_D6
class's (a device class is the manual's grouping of parts; this stratum
spans three, the CH32V20x_D6, the CH32V20x_D8 and the CH32V30x_D8),
every part up to the CH32V203C8 - with 21.2.1 for the packet
memory it shares with the CAN, 21.2.2 for the wake from power-down,
21.2.4 for the suspend and wake process, 21.3 for the registers and
33.2.1 for the pull-up, which lives outside the chapter; the datasheet CH32V203DS0 V2.8 table 2-1 for which parts
carry the block and its pin tables for the pads; and
[../design/usb.md](../design/usb.md) for the contract this driver
realizes. Driver:
[brio/ch32vx03/usb.hpp](../../brio/ch32vx03/usb.hpp) (`Usbd`), with the
stack [util/usb/device.hpp](../../brio/util/usb/device.hpp) and the
class [util/usb/cdc.hpp](../../brio/util/usb/cdc.hpp) above it, the
clock tree of [clock.md](clock.md) feeding it and
[sleep.md](sleep.md)'s count of bus masters keeping the core awake for
it. Reference suite: `test_vx03_usb` (a suite's letter is one command
key of its console and the group of verdicts it runs; `z` is the key
that runs `a`, `u`, `d` and `k`, `d` among them wanting the host at the
connector too, and the other letters, which want a script at the host's
end, are run by name), the console on the probe's
UART and the board's own connector under test; the enumeration's own
apparatus is `usb_probe`, the instrument that asks the controller what
it is doing while a host tries to enumerate it.

## What the silicon does

### ST's controller under other names

Eight endpoint registers whose status fields are toggles, a control
register and a status register, a device address, a frame counter, the
table offset, and a packet memory the CPU and the engine share and the
program lays out itself. Nothing here is the Synopsys core of the
STM32F4 and nothing is the RP2040's: it is a third shape, and the
reason it lives in this stratum rather than in one of its own is that
an IP stratum is born at the second family that carries the IP.

The part table says which packages have it
([parts/](../../brio/ch32vx03/parts/), `device::has_usbd`): every one
of the nine but the CH32V203F8, whose TSSOP20 bonds neither PA11 nor
PA12. A part without it refuses the type at compile time. The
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
endpoint left as the hardware leaves it therefore has no size any more,
which is why the driver rewrites that field every time it arms a
reception - measured: an endpoint armed without it acknowledges the
next packet and stores none of it, the count arriving in an otherwise
untouched memory.

### And the memory is shared with the CAN controller

Per 21.2.1, when the CAN controller is used its filter table takes the
top 128 bytes of the 512 and the USB keeps the low 384. Whether CAN is
in use is not a fact this file can see, so it is a parameter and not a
guess: `Usbd<>` budgets 384 bytes and refuses the endpoint that would
not fit, and a program with no CAN says `Usbd<512>` and gets the rest.
A CDC ACM port spends 328 of them - the table's 64, endpoint zero's two
buffers of 64, the notification's 8 and the bulk pair's two of 64.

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

A host's CLEAR_FEATURE(ENDPOINT_HALT) asks the same of the halted
endpoint, and on a data endpoint `stall(address, false)` does more: it
writes back the status the halt replaced, at DATA0. A reception the class
had armed before the halt is armed again - released to NAK it was lost
for good while the class went on counting it armed, the host's next
packet NAKed until a reconnect (measured) - and a packet armed for an IN
is offered again, never having been taken. A packet or a reception
submitted while the halt stands is recorded and leaves it standing: the
endpoint answers STALL until the host clears it (letter j, "Not covered
yet"). Endpoint zero's halt is the protocol stall a SETUP clears, released
to NAK.

`deconfigure_endpoints()`, the stack's answer to a bus reset and to a
configuration taken away or repeated, clears the two completion flags of
every data endpoint with the rest: one left standing would be taken after
the next configuration for a packet of the fresh endpoint. And
`submit_in()` refuses an endpoint nothing has claimed, whose transmit
offset would be 0, the descriptor table.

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
cannot ([clock.md](clock.md)). Full speed wants that 48 MHz within 2500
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
sleeping case's own signature. So 24 MHz is the floor, `init()` refuses
a slower tree at compile time (`usbd_min_hclk_hz`), and what the
program gives up on this family is not throughput but sleep.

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
site refuses to arm over it ([sleep.md](sleep.md)). `connect()` is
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
and the store keeps the count it wrote there. `service()` drops a
reception that completed over a zero size field - the buffer then holds
what the block did not write, the previous packet's bytes - and arms the
receiver again. Both repairs are counted, `rx_repairs()` and
`rx_dropped()`, and the port is a port again the moment the cause stops. Whether the packet itself is lost is the
host's business: RM 21.3.2 says the host retransmits a packet the block
did not acknowledge, yet under the vendor's own example a device that
slept lost bulk bytes the host had written ("Bench findings"); what a
bulk transfer loses under this driver is not measured, letter d's pour
not being a counted stream.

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
event handler and guards the one case that would ruin it - a reception
already standing in the buffer, whose length would be destroyed by
rewriting the size field over it (measured with the handler held at a
breakpoint: the reset and the first SETUP can both be pending when it
finally runs, and a SETUP of length zero is a request the stack can
only stall).

## Types and verbs

`Usbd<pma_bytes>` is the controller, everything static; `pma_bytes` is
what the program gives the USB of the shared memory, 384 by default
(the CAN-safe budget) and 512 for a program with no CAN. `init(clock)`
is the block's clock, 21.2.2's wake from power-down, the two pads
through port A, the control endpoint laid out and the interrupts armed
- with the pull-up left down, because the host must not see a device
before the program can answer it; `release()` gives all of it back.
Both of the compile-time refusals live in `init()`: the 48 MHz the tree
must make, and `usbd_min_hclk_hz`, the measured floor of the bus.

The [design/usb.md](../design/usb.md) contract is realized verbatim:
`connect(on)` (the pull-up in EXTEN, and the bus-master count),
`set_address`, `configure_endpoint(address, type, max)` (a buffer out
of the budget, the endpoint left at NAK), `deconfigure_endpoints`,
`stall` / `stalled`, `submit_in(number, data)` (one packet copied into
the shared memory and the endpoint armed to answer the next IN token;
an empty span is the zero-length packet), `submit_out(number, max)`,
`out_data(number)`, `setup()` and `take_events()` - which drains the
status register in a bounded loop, because several events stand at once
and CTR falls only with the endpoint's own flag, and which is also
where the two repairs live: FSUSP set and cleared around the host's
suspend, and the receive buffers' size written back on an overflow.

The readbacks are what a program and a suite ask: `frame()` (the
host's start-of-frame number), `address()`, `pulled_up()`,
`buffer_used()` / `buffer_free()` (the shared memory spent and left),
`errors()` (the block's error flag, counted), `overruns()` (the
packet-memory overflow, counted), `rx_repairs()` (the receivers whose
wiped size the repair wrote back) and `rx_dropped()` (the receptions
dropped because they completed over a wiped size, each a packet the host
was told it delivered, lost). The counters saturate - a counter
that wrapped would report a healthy bus - and all count from `init()`,
so what they carry is what this bring-up of the block has seen and not
what the last one did.

`usbd()` is the register view - `Usbd::regs()` the same block reached
through the type - and `usbd_pma(offset)` the window into the shared
memory, for an instrument that has to look at what a driver has no
reason to read.

Above them nothing is this stratum's: `UsbDevice<Usbd<>, Descriptors,
Classes...>` is the control-endpoint machine and `UsbCdcAcm<Usbd<>, P,
...>` the serial-port class, both of [design/usb.md](../design/usb.md).

## The cost

What one 64-byte packet costs the core: the instructions the code
executes, counted, and the cycles the suite's letter v measures on the
CH32V203C8T6 at 96 MHz, ten runs - the vector's body with the interrupt
meter of `util/bench.hpp`, the masked sections with the class's own guard
(`util/usb/cdc_meter.hpp`). The meter sits inside the handler's body:
the exception's entry and return, the vector's trampoline and the body's
own register saves and restores lie outside its figure, and one read of
the cycle counter inside it. How the instructions were counted, and why
they are neither cycles nor a bound on them, is in
[../design/usb.md](../design/usb.md), "What a packet costs, and how it is
known".

| per 64-byte packet | instructions | cycles |
|---|---|---|
| the vector's body, a bulk IN completion that sends the next packet | 824 | 1064 to 1090 |
| of those, `submit_in()`'s copy and hand-over | 357 | not measured apart |
| the vector's body, a bulk OUT packet into the class's ring and the endpoint re-armed | 780 | 1304 to 1314 |
| with interrupts masked, in a `write_bulk()` that launches a packet lying in one run of the ring | 438 | 676 to 677 |
| the longer of the two masked sections when the packet wraps around the ring's end | 394 | 616 to 617 |
| with interrupts masked, in a write that finds a packet in flight | 5 | not measured |
| with interrupts masked, in a `consume()` that arms the reception, after a full ring | 98 | not measured |

The whole `write_bulk()` call from idle, its own copy into the ring
included, takes 970 to 1072 cycles, the least of a run.

One interrupt a packet each way, counted by letter v (as many interrupts
as packets out, 41 992 to 42 004 a run, one more in one run of ten; as
many in as came). The cycles are 1.3 to 1.7 times the instructions here,
the most on the OUT side, whose 32 loads of the packet memory cross the
peripheral bus. A received packet is copied twice, out of the packet
memory into the driver's buffer and from there into the class's ring; a
sent one once, a halfword at a time. The two copies of the packet memory
walk a pointer, 8 instructions a received halfword and 9 a sent one, and
the size's encoding a reception arms is computed once, when the receiver
is claimed. The masked section of a launched packet is that halfword
copy and the endpoint's status, in the main. Two clusters show in the
runs - 1064 or 1089 cycles an IN interrupt, 970 or 1070 a whole call -
which on the CH32V303, measured, is the class's ring position on a word
boundary or not ([usbfs.md](usbfs.md), "The cost"); on this part that is
inferred and not measured. At the best rates measured, 15 packets a
millisecond each way, the IN vector's metered body takes some 17 per cent
of the core and the OUT one's some 21, what lies outside the meter adding
to both.

Of the 463 instructions of an IN interrupt outside `submit_in()`, 98 are
the class's `in_done()` and the ring's, and the rest the driver's
`take_events()` and the stack's dispatch, which stops at the last
endpoint that reported.

## How to use it

A console on the chip's own connector - the whole of it, because the
stack is where everything above the packet lives:

```cpp
using Usb = brio::Usbd<>;                                  // 384 bytes, CAN-safe
using Port = brio::UsbCdcAcm<Usb, P>;                      // interface 0, endpoints 1 and 2
struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
        brio::usb_configuration_head(9 + Port::descriptor_bytes, Port::interface_count), Port::descriptors);
    static std::span<const uint8_t> string(uint8_t index);   // 0 the languages, then the strings
};
using Device = brio::UsbDevice<Usb, Descriptors, Port>;

using SysClock = brio::Clock<brio::ClockSource::pll, 96'000'000, 8'000'000>;   // the crystal: 2500 ppm
BRIO_CH32_VECTOR(usb_lp_can1_rx0_handler) { Device::isr(); }

// in main(), after SysClock::init():
if (!Usb::init(clock)) {
    for (;;) {}                                              // the budget cannot hold endpoint zero
}
brio::enable_interrupts();
Device::start();                                             // the pull-up: the host enumerates from here
while (!Port::dtr()) {}                                      // configured, and a program has opened the port
brio::print(Port{}, "hello", brio::crlf);
```

The port is a `ByteTransport`: a `LineReader` and a console run over it
exactly as over a UART, and the line coding and DTR the host sets are
reported and not obeyed - a virtual port has no baud rate. The identity
1209:0001 is pid.codes' test pair, meant for a device that is not a
product; a product states its own.

A program that also uses the CAN leaves the top 128 bytes alone by
saying nothing, and one that does not may take them:

```cpp
using Usb = brio::Usbd<512>;      // no CAN in this program: the whole memory
```

And a program with a USB does not have to remember not to sleep. It
may call the kernel's idle path like any other program: the attached
controller holds one bus-master count and the platform's `idle()`
returns at once while it does ([sleep.md](sleep.md)). What such a
program gives up is the current a sleep would have saved, not the loop
it is written in.

## Bench findings

Measured on a CH32V203C8T6 with the board's USB-C in a Linux host, the
core on the board's 8 MHz crystal through the PLL at 96 MHz with the
USB fed 48 - and, in letter `k`, at 48 MHz with USBPRE at /1. The reference suite is `test_vx03_usb`, whose console is
the probe's UART because the connector is the thing under test and
whose host-assisted letters have a pyserial script at the other end;
beside it two apparatus programs, the console over a CDC ACM port (the
stack and the class above this driver, unchanged from the other
targets' use of them) and `usb_probe`, which carries the same stack
under a UART console and can switch its loop between spinning, WFI and
the platform's WFE idle on command.

- **THE PORT ENUMERATES AND CARRIES BYTES.** The host binds cdc-acm to
  the device, the port answers on /dev/ttyACM with no driver installed,
  the banner is held until the host raises DTR, and the console's
  commands are answered with no packet-memory overflow and no bus
  error.
- **THE PADS ARE PORT A'S.** With port A's clock shut the host still
  sees the device attach - the pull-up is EXTEN's - and then every
  packet fails: the SETUP counted, its first halfword never stored,
  sixteen overflows in one attempt, the host abandoning the enumeration
  with a protocol error.
- **THE SLEEP.** With the core in WFI or in the platform's WFE idle the
  controller loses the host's bytes and an enumeration dies in its
  first control transfer; the same image spinning enumerates,
  configures and carries data with not one overflow. Both idle forms
  fail and a busy-wait works, so it is the core being asleep and not
  the idiom.
- **THE SAME UNDER THE VENDOR'S OWN CODE.** The EVT's SimulateCDC
  example, built with WCH's compiler and unchanged but for one `wfi`
  in its loop, never reaches CONFIGURED: SET_ADDRESS gets through, the
  descriptor reads do not, the overflow counted 18 to 26 times. Its own
  `__WFE()` fails the same; a busy-wait of the same length works; a
  variant that sleeps only once configured loses every one of the 4096
  bytes the host writes; and the loss happens with the core woken at
  least once per USB frame, so it is neither the depth nor the length
  of the sleep that matters.
- **THE MITIGATIONS THAT DO NOT WORK**, each measured on that same
  example: the overflow interrupt unmasked (the core wakes, the packet
  is gone, the host does not retry the burst), ten and a hundred
  milliseconds awake after the overflow, the endpoint held at NAK
  across the sleep, the endpoint re-validated afterwards.
- **THE ONE THAT DOES: A SLOWER BUS.** The device enumerates and
  carries 4096 bytes with HCLK at 96, 48 and 24 MHz and the USB clock
  at 48, and fails at 12 MHz with the sleeping case's own signature.
  That is what makes 24 MHz the compile-time floor.
- **THE DEBUG MODULE'S KEEP-THE-CLOCKS-ALIVE BIT COULD NOT BE TRIED**:
  a `csrw` to CSR 0x7C0 from the running program resets the part, so
  the three bits of 34.2.1 are read here and never written.

- **THE ENUMERATION.** `init()` takes 2 us and leaves the pull-up
  down; from `start()` the host has the device CONFIGURED in 363 to 628
  ms, spending twenty-odd setup packets and stalling the half-dozen
  requests this device has not got (a device qualifier, a string past
  the four). A CDC port with its three endpoints and the control pair
  spends 328 of the 384 bytes the CAN-safe budget leaves, 56 free. The
  host's frame counter advances 9 or 10 in 10 ms, and the whole
  enumeration passes with no packet-memory overflow. The bus error
  counter is printed beside it and not judged: it counts packets the
  block saw damaged (a missing handshake, a CRC, a bit-stuffing or a
  frame-format error), which RM 21.3.2 says the block and the host both
  retry and a program may ignore. It reads 0 in most enumerations and 1
  in about one in ten to thirty, the non-zero counts clustered in time,
  with the enumeration completing every time (letters `a`, `k` and `x`
  print it the same way).
- **THE COUNT, AND THE LOOP IT FREES.** With the device attached the
  platform reports one bus master, and a thousand `idle()` calls out of
  the kernel's own idle path cost 0 to 1 ms - a thousand tick periods
  is what they would cost if the count were zero - with the port still
  configured and not one overflow behind them.
- **A RECONNECT.** `stop()` drops the pull-up, the count with it, and
  the device is detached; `start()` half a second later brings three
  bus resets and a fresh enumeration in 363 to 586 ms, with the host
  handing back THE SAME address it had given before.
- **THE PORT AS A BYTE TRANSPORT** (ten runs of each letter): some 3.7
  million bytes echoed in nine seconds, byte-exact at the host end (chunks
  of 1 to 300 bytes, 406 to 411 KB/s round trip), with no ring overrun, no
  bus error and no overflow. Pouring one way from the port's open the
  device sends 956 to 959 KB/s of the bus's 1216 in one session and 895 to
896 in another, one packet per IN token
  and no double buffer on this block (what sets a device-to-host rate is
  open on every family: [../design/usb.md](../design/usb.md), "Not
  covered yet"); draining the other it takes 876 to 953 KB/s over
  twenty runs in two sessions, 876 to 895 in nine runs of the first (944
  in its tenth) and 938 to 953 in the second, with no ring overrun,
  because the OUT endpoint is armed only while a whole packet fits and
  USB's own NAK is the flow control. The OUT vector's cost was the same
  in both sessions, and on the RP2040, against the same PC, the device
  refused no packet in the window with its NAK latch read
  ([../rp2040/usb.md](../rp2040/usb.md), "Bench findings"), so the
  host-to-device rate here is very likely the PC's pace too - an
  inference: this controller's NAKs were not counted.
- **THE HALTS OVER A RUNNING ECHO** (letter `j`, twenty runs): the host
  halts and clears both bulk endpoints by control requests with a packet
  in flight, a queue behind it, the device writing into one halt and
  reading into another, 322 rounds and 5 678 requests a run: every byte
  came back, every halt stood and the device stalled no request. In one
  run one request failed on the host's side and was sent again (5 679),
  which the device never saw: the host reported "Other error", and the
  cause is not established.
- **THE DIVIDER AT 1** (letter `k`, ten runs): the tree rebuilt with the
  PLL at 48 MHz on the crystal writes USBPRE code 00 (/1; /2 at the
  suite's 96 MHz) before the gate opens, and the host enumerates the
  device in 612 to 647 ms, nine or ten frames in 10 ms, no bus error, no
  overflow - then the 96 MHz tree and an enumeration again.
- **TWO PORTS IN THE WHOLE 512 BYTES** (letter `x`, ten runs): `Usbd<512>`
  under one device of two CDC ports - four interfaces, a 125-byte
  configuration - spends 464 bytes, the second port's bulk buffers lying
  above the 384 the default budget leaves; twelve seconds of echo on
  each port (port B adding one to every byte) carried some 1.7 MB each
  way, byte-exact at the host, no ring overrun, no bus error, no
  overflow.
- **THE BULK HALT FROM THE HOST** (letter `h`, ten runs, the host's
  libusb with cdc-acm detached): SET_FEATURE(ENDPOINT_HALT) on the bulk
  OUT and IN set both STAT fields to STALL, GET_STATUS read 1, and a
  write and a read each met a STALL handshake; CLEAR_FEATURE put both
  toggles back to DATA0 (they stood at DATA1 after one echoed packet),
  the OUT endpoint VALID as before the halt, and the packet the host
  wrote next came back exact - after the zero-length packet the device
  had armed before the halt, offered again first. Before the driver's
  release wrote that status back, the same clear left both toggles at
  DATA1 and the OUT endpoint at NAK, and the host's next packet was
  never taken. The reconnect that ends the letter finds the toggles a
  new configuration starts with at DATA0 every time, the post-clear
  packet having left DTOG_RX at DATA1 behind it.
- **THE LINE CODING IS REPORTED AND NOT OBEYED.** A host opening the
  port at 19200 7E2 with DTR and RTS up is read back as 19200/7/even/2
  with both lines raised, while this console - a real UART at its own
  115200 - goes on unchanged.
- **THE SUSPEND AND ITS RESUME.** With the host's runtime power
  management armed on the port, the controller reports the bus going
  idle within a second and a half and the wake-up when the host touches
  the port again; the device is configured, its frame counter running
  and its counters clean on the other side. A suspended controller
  still holds its bus-master count, deliberately: the count is the
  attachment's and not the traffic's.
- **THE OVERFLOW, STAGED ON PURPOSE** (letter `d`, 73 runs). Under a host
  pouring at full speed, 50 ms with the core awake carry 40 to 44 kB into
  the port; 50 ms of a bare `wfi` - the instruction the platform's idle
  path would not have taken, with the count standing - carry 0 to 192
  bytes and count 709 to 750 packet-memory overflows. The receive buffer's
  size halfword reads 0x8440 after it, which is the driver's repair
  standing (0x8400 for a whole 64-byte buffer, and the 64 of the last count
  under it), and with the core awake again the port takes 163 to 175 kB in
  200 ms with the overflow counter standing still. In the last twenty runs
  the driver's counters were printed: the repair wrote a wiped size back
  747 to 765 times a window, once for each overflow counted (747 to 764),
  and dropped no reception over a wiped size.
- **A RECEIVER HELD AT NAK OVER A ZERO SIZE.** Under a repair that
  skipped receivers held at NAK, some runs ended the wfi window with the
  bulk OUT at NAK, the class holding it there with its ring at 192 bytes,
  and its COUNTn_RX reading the bare count 0x0040, the size zero. How the
  size got there is inferred and not established: a packet that arrived
  after the overflow and before the repair and completed over the zero
  blocks, or one that completed whole and lost its size to an overflow
  while CTR_RX stood - RM 21.2.2 has a packet longer than its buffer
  answered STALL and not completed, against the first. On this
  block every OUT the host retries at that NAK then raises the overflow
  again: in an instrumented build the overflow counter climbed by 150
  between each of fifteen prints, 2 250 in all, the endpoint reading NAK
  at every print and never seen VALID, until the class armed it. RM
  21.2.2 says only that a NAKed OUT's data is not written into the
  buffer; it names no overflow for it. That repair left this in 8 of 65
  runs of the letter (4 of 25 of the plain image, 4 of 40 of two
  instrumented ones); the repair covers receivers at NAK now
  (`restore_rx_buffers()`), and 0 of the 73 runs above showed it; the
  repair counter of the last twenty says each of them reached a wiped
  size some 750 times.

## Not covered yet

Driver gaps, each with its reason:

- **The double buffer (EP_KIND on a bulk endpoint) and the isochronous
  endpoints**, and with them the high-priority vector they arrive on. A
  CDC console needs neither, and the double buffer changes what DTOG
  means on every access; it is written when a program needs the
  bandwidth and can measure the difference.
- **Remote wake-up (CNTR.RESUME) and the suspend's low-power half**
  (LPMODE, the regulator, the wake-up line's EXTI 18). The handshake is
  kept as far as FSUSP, which is what the suspend and the wake-up
  events need; what a suspended controller would let the program sleep
  through is a question for a meter, and no program here asks the host
  to be woken.
- **The 1-wire (single-ended) mode of CNTR**, which the manual gives to
  another family's lot numbers, and the low-speed bit beside the
  pull-up in EXTEN: this stratum is a full-speed device.
- **A class that is not a serial port.** The stack routes by interface
  and endpoint and the descriptors are the application's to glue (two
  ports of one device are measured above), so nothing here is missing;
  it is born with the first program that wants another class.

Implemented but not bench-verified, each with what would measure it:

- **The pass that ends at endpoint zero.** That a flag left standing pends
  the interrupt again at the handler's return is not stated in WCH's
  manual; the all-key, letter j and the enumeration run green with it,
  which does not show the case where it would matter. A letter that holds
  the vector until a second event stands behind an endpoint-zero service,
  and counts the handler's entry again, would measure it.
- **The eight parts other than the CH32V203C8.** The block is a part
  fact only in its presence (`device::has_usbd`), the whole stratum
  compiles for all nine both ways the hardware prologue can be built
  (`brio check ch32vx03`), and the suite links for the 32 KB tier in its
  two groups (25 900 and 26 136 bytes of flash of the 28672 such a part
  leaves the linker). What would measure them is a board.
- **WHICH endpoint overflowed.** The status register does not say, so
  the repair looks at every claimed receiver - two on a CDC device,
  endpoint zero's OUT and the bulk OUT - and writes the wiped ones. What
  would measure that walk where it costs something is a device with
  several classes armed at once.
- **The drop of a reception completed over a wiped size.** `service()`
  drops it and counts it in `rx_dropped()`, but twenty runs of letter d,
  some 15 000 overflows, counted none: whether this block ever completes
  a reception over a zero size field is not shown, so the drop has not
  run, and how the receiver held at NAK got its zero size ("Bench
  findings") is still open. The instrumented build reading COUNTn_RX and
  CTR_RX at the overflow and at the service, with letter d's pour made a
  counted stream the host checks, would decide both.
- **What moves the host-to-device rate between sessions and runs**, 876
  to 895 KB/s in one session, 938 to 953 in another and 658 to 871 from
  run to run in a third, inferred to be the PC's pace
  ("Bench findings"): this endpoint's NAKs counted over letter v's
  window, or a bus analyser, would establish it.
