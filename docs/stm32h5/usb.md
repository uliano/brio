# USB device (STM32H5)

This page is for a programmer who wants an STM32H5 to be a USB device on
its own connector: most often a virtual serial port (CDC ACM) that a host
sees as a COM port and a brio program prints to as it prints to a UART.
The driver, `Usb` in `brio/stm32h5/usb.hpp`, is the endpoint controller
the device stack of [design/usb.md](../design/usb.md) runs on: it moves
packets between the block's packet memory and the stack and reports the
bus's events, while the stack (`util/usb/device.hpp`) answers the host's
standard requests and the class (`util/usb/cdc.hpp`) turns two endpoints
into a byte transport. Its 48 MHz comes from the internal HSI48 oscillator
trimmed to the host's frames by the clock recovery system,
[crs.md](crs.md): no crystal is needed and the system clock keeps its own
rate. It is measured on both WeAct boards' USB-C connectors.

The smallest use, a CDC ACM port (an excerpt of the complete example
under "How to use it", which compiles as written):

```cpp
using Port = brio::UsbCdcAcm<brio::Usb, P, 0, 1, 2, 256, 256, 3>;   // bulk OUT 2, bulk IN 3
using Device = brio::UsbDevice<brio::Usb, Descriptors, Port>;

if (brio::Usb::init<Descriptors>(clock)) {   // after SysClock::init()
    Device::start();                         // the pull-up: the host enumerates
}
extern "C" void USB_DRD_FS_IRQHandler() { Device::isr(); }
```

`Port` is the CDC class over the controller with the platform `P`
([platform.md](platform.md)): interface 0, the notification endpoint 1,
the bulk OUT endpoint 2 and - the last parameter - the bulk IN endpoint
3. `Descriptors` is what the device tells the host about itself (the
complete example has it). `init<Descriptors>()` brings the block, its
supply and its clock up with the pull-up down, `Device::start()` raises
the pull-up, and the program binds the block's vector to the stack's
interrupt handler body.

What decides correctness even there:

- **The bulk OUT and IN on two numbers.** The block double-buffers a bulk
  OUT only when its endpoint number has no IN twin (a double-buffered
  register is one-way, and two registers must not carry one number,
  RM0481 61.5.3 and 61.6.7). With the class's default, one number for
  both, the port works single-buffered; the bench finding below says
  when that costs throughput.
- **The configuration is checked at compile time.** `init<Descriptors>()`
  refuses a configuration with more endpoint numbers than the block's
  seven registers past endpoint zero, a packet past 64 bytes, an
  isochronous endpoint, or the two directions of one number with two
  types (`usb_fit()`), and an APB2 clock under 12 MHz.
- **The vector must be bound.** `init()` enables the block's interrupt at
  the NVIC; the crt's weak `USB_DRD_FS_IRQHandler` is the silent default
  handler.
- **The port carries nothing until the host configures it.** `write_byte()`
  and `write_bulk()` refuse until then, so a `print()` before it waits -
  for ever with no host (util/usb/cdc.hpp); a program that must not wait
  asks `Port::configured()` first.
- **A detach the host must see lasts.** The pull-up dropped and raised
  again within microseconds (stop(), release(), init() and start() back
  to back take about 15 us) was not always noticed through this desk's
  hubs: the host kept the old configuration and never reset the bus. The
  suite holds the pull-up down 100 ms; the programmer's duty, not
  checked.

The rest of this page, in order: the documents of record; what the
silicon does; the silicon's offer and what the driver takes; the types
and verbs; the cost; how to use it; the bench findings; what is not
covered.

## Documents of record

**RM0481** Rev 6 ch. 61 (the USB full-speed host/device block: 61.4 the
functional description, 61.5.2 the bring-up, the bus reset, the packet
buffers, the endpoint initialization, the transfers and the control
transfers in device mode, 61.5.3 the double-buffered endpoints, 61.5.7
suspend and resume, 61.6 the registers, 61.7 the buffer descriptor
table), ch. 12 (the CRS, [crs.md](crs.md)), 10.4.6 and 10.11.13 (the
VDDUSB supply and PWR_USBSCR), 11.8.43 (RCC_CCIPR4.USBSEL); **DS14258**
Rev 6 table 16 (USB_DM and USB_DP at AF10 on PA11 and PA12), table 44 (the
HSI48), tables 117 to 119 (the transceiver, tSTARTUP 1 us); **ES0565**
Rev 9 2.20.1 (the one USB erratum) and 2.10.2 (a timer's ITR to the SOF,
stm32h5/tim.hpp's). The stack and the contracts:
[../design/usb.md](../design/usb.md). The vendor's library read as the
oracle of shape and cost: ST's STM32H5 HAL v1.7.0 (`stm32h5xx_hal_pcd.c`,
`stm32h5xx_ll_usb.c`). The driver: [`brio/stm32h5/usb.hpp`](../../brio/stm32h5/usb.hpp)
over `crs.hpp`, `pwr.hpp`, `clock.hpp`, `pin.hpp` and the reserve. The
reference suite: `test_stm32h5_usb`, the host the other end;
`console_usb` is the kernel console over the same port.

## What the silicon does

One block per part, on APB2, present on every class RM0481 covers; the
H5Ex/H5Fx have an OTG core instead and no such block, and the H503's is
RM0492's - the driver is refused by name on both (`neg/usb_manual_unread.cpp`).

**Endpoint registers, not endpoints.** Eight registers CHEP0R..CHEP7R,
each answering the endpoint number its EA field names, with a type, a
status and a data toggle per direction. The status fields (STATRX,
STATTX) and the toggles (DTOGRX, DTOGTX) invert on a written one and stay
on a zero; the completion flags (VTRX, VTTX) clear on a zero and stay on
a one; and above them a host-mode half with flags of the same kind. So no
field can be written plainly: every store computes the change it wants
over the invariant value (61.6.7's "load instruction where all the bits
which can be modified only by the hardware are written with their
invariant value"). Register 0 is endpoint zero, the control endpoint.

**A packet memory of 2048 bytes in 32-bit words.** The buffer descriptor
table sits at offset 0 - two words per register, an address and a count
per direction - and the buffers anywhere above it; the CPU reaches it
only with word accesses. A receive descriptor gives the buffer's size as
blocks (BLSIZE, NUM_BLOCK) and the hardware writes the received count
beside them, leaving the size alone.

**The flow is a handshake per packet.** A completed reception sets
VTRX, toggles DTOGRX and turns STATRX to NAK; the host is NAKed until
software sets VALID again. A completed transmission does the same on the
transmit side. A SETUP is accepted on a control endpoint whatever its
STATRX (unless a completion stands unserved), and sets both directions
to NAK with the toggles at DATA1 for the IN and DATA0 for the OUT.

**Double-buffered bulk.** With EPKIND set on a bulk register, the
register is one-way and its two descriptor words are two buffers of one
direction; DTOG picks the hardware's buffer and the other toggle, called
SW_BUF, the software's. The hardware refuses a token (NAK) while the two
are equal - a buffer conflict - and a completion makes them equal, so
the software toggles SW_BUF once per packet to give a buffer back. The
first transaction after EPKIND is set follows the single-buffered flow.

**The clock, the bus, the supply.** USB_ker_ck must be 48 MHz (USBSEL:
PLL1 Q, PLL3 Q or the HSI48), and APB2 at least 12 MHz (61.5.2's note).
The transceivers run on VDDUSB, 3.0 to 3.6 V, and stay isolated from the
block until PWR_USBSCR.USB33SV is set, after the level detector
(USB33DEN) reports USB33RDY (10.4.6). The pull-up on D+ is the block's
own (BCDR.DPPU), so a soft disconnect needs no external part.

**The erratum.** ES0565 2.20.1: during OUT transfers the CTR interrupt
"is triggered a little before the last USB SRAM accesses have
completed"; the workaround is 800 ns at full speed before the packet
memory is read. ST's library waits ten turns of a volatile countdown
(`PCD_RX_PMA_CNT`): a load, a decrement and a store on the stack each
turn, some 50 cycles by its instructions (an estimate, not measured
here), 200 ns at 250 MHz - less than the erratum asks.

## The silicon's offer, and what this driver takes

| The offer | Taken? | Why |
|---|---|---|
| Double-buffered bulk OUT (61.5.3) | yes, for a bulk OUT with its number to itself | the re-grant (SW_BUF) is the first store of the completion's service, before the erratum's wait and the copy: the NAK window shrinks from the class's whole packet to the interrupt entry - measured to matter when the class is slow (letter u) |
| Double-buffered bulk IN | no | the stack hands a controller one IN packet at a time ([../design/usb.md](../design/usb.md)); a second buffer has nothing to hold, and the single-buffered IN already runs at the rate the host gives a double-buffered OUT here |
| Endpoint numbers free of register indices (EA) | yes | registers handed out in claim order, any number 1..15; both directions of a number share a register, and a double-buffered OUT whose IN twin is claimed later is folded into one shared single-buffered register at that claim |
| The packet memory's free layout | taken as a fixed one | two 64-byte buffers per register, 1088 of 2048 bytes; no claim can exhaust it, so the budget is the eight registers, and nothing is allocated per configuration |
| SOF and ESOF interrupts | no | a thousand interrupts a second for what FNR holds; the CRS takes the SOF in hardware |
| ERR and PMAOVR interrupts | yes, counted | `errors()`, `overruns()`; the host retries both |
| SUSP, WKUP | yes | 61.5.7's procedure: SUSPEN set at SUSP, cleared at WKUP |
| Remote wake-up (L2RES) | yes, as a raw verb | `remote_wakeup(on)`; the 1..15 ms is the caller's |
| LPM (L1) | no | the stack's descriptors declare USB 2.00 with no BOS descriptor, so no host sends an LPM token |
| Battery charging detection (BCD) | no | born with a program that draws more than a standard port gives |
| The SOF pulse on PA8 | no | PA8 is the bench pair's wire; born with a first user |
| STATUS_OUT and STALL-ahead on endpoint zero (61.5.2) | no | the contract does not tell the controller which stage a control transfer is in |
| Isochronous endpoints, THR512 | no | no class streams |
| The HSI48 trimmed by the CRS as the 48 MHz | yes | no crystal needed, SYSCLK free; [crs.md](crs.md) |
| PLL1 Q or PLL3 Q as the 48 MHz | no | the clock task builds neither; the CRS-trimmed HSI48 meets full speed's tolerance on every board; born with a program that needs the 48 MHz before a host's frames arrive |
| DMA | none in the block | the CPU copies, 16 word accesses a packet |

## Types and verbs

- `Usb` (`UsbOn<known>`), a monostate. `init<Descriptors>(clock)`,
  `release()`. The `UsbController` contract: `connect(on)` (DPPU),
  `set_address`, `configure_endpoint(address, type, max)` (a register,
  REFUSED past the seventh, for endpoint zero, a control or isochronous
  type, a packet of 0 or past 64, a direction claimed twice, a twin of
  another type), `deconfigure_endpoints`, `stall` / `stalled` (the
  release puts the status back at DATA0, USB 2.0 9.4.5),
  `submit_in(number, data)`, `submit_out(number, max)`, `out_data(number)`,
  `setup()`, `take_events()` - the interrupt body's - and `out_slots`
  (two: the credits a class may hold on a double-buffered OUT).
- `remote_wakeup(on)`.
- The readbacks: `frame`, `locked` (FNR.LCK), `line_state` ([RXDP,
  RXDM]), `address`, `pulled_up`, `suspended`, `suspend_effective`
  (SUSPRDY), `register_of(address)`, `double_buffered(address)`,
  `registers_used`, `out_armed(number)`, `chep(r)`, the counters
  `errors`, `overruns`, `suspends`, `wakeups`, and `erratum_cycles`.
- `usb_fit(configuration)` and `UsbFit`, the compile-time judgement
  `init<>()` applies; `usb_buffer_a(r)`, `usb_buffer_b(r)`, the layout.
- `Pwr::usb_supply(on)`, `usb_supply_ready`, `usb_supply_valid`
  ([pwr.md](pwr.md)); `Crs` ([crs.md](crs.md)).
- The stack and the class: `UsbDevice<Usb, Descriptors, Classes...>`,
  `UsbCdcAcm<Usb, P, interface, ep_notify, ep_data, rx, tx, ep_data_in>`.

## The cost

Counted in the release disassembly and measured by letter h (fewest
cycles of 64 runs at 250 MHz, interrupts masked):

| | cycles |
|---|---|
| a CHEP register read | 6 |
| a packet-memory word read / write | 6 / 4 |
| 64 bytes into the packet memory (`submit_in`'s copy) | 82 |
| 64 bytes out of it (the reception's copy) | 145 |
| ES0565 2.20.1's wait, per received packet | 200 |
| the CDC class's ring: 64 bytes pushed one by one / popped one by one | 830 / 1217 |

and by letters v and l with the vector timed by the cycle counter (ten
runs on each board; the suite's class wrapper of letter u adds a load
and a compare to each OUT packet), one interrupt per packet in both
directions:

| | cycles an interrupt | interrupts a packet |
|---|---|---|
| a bulk IN packet (the class gathers 64 bytes from its ring) | 1951..1954 (worst 1990) | 1 |
| a bulk OUT packet (the wait, the copy, the class's ring) | 1899..1900 (worst 1934) | 1 |
| the same under sixteen GPDMA copies (letter l) | 2980..3021 IN, 2847..2863 OUT (worst 3914) | 1 |

The controller's part of a packet is about 300 cycles (the copy, the
status stores, the erratum's wait on a reception); two thirds of the
interrupt are the class moving the 64 bytes through its ring one byte at
a time (util/usb/cdc.hpp over util/ring.hpp), a cost every family's CDC
port pays and this page does not own. The hot path calls nothing per
byte: the copies are word loops, the descriptor stores one word each.

Against the bus: full speed carries at most 19 bulk packets of 64 bytes
a frame, 1216 KB/s. Measured through this desk's hubs: **960 to 1011
KB/s device to host and 949 to 970 KB/s host to device** (ten runs on
each board, the runs with the host's CPU busy building left out), about
four fifths of the bus both ways and the same single- or
double-buffered (letter u), so the rest of the bus's figure is the
host's schedule, not the device's NAKs. The RP2040
measured 559 KB/s in and 907 out, the STM32F4 658 and 440; their letters
started pouring before the host opened the port, which this suite's
letter v first did too and read 646 KB/s - the difference in the IN
figures is that wait, not the silicon.

## How to use it

A complete program: a CDC port that echoes every byte, the serial-number
string the chip's unique ID so two boards on one host are told apart.

```cpp
#include <span>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/usb.hpp"
#include "util/usb/cdc.hpp"
#include "util/usb/device.hpp"

using P = brio::Stm32h5Platform<>;
using SysClock = board::Clock;                      // 250 MHz from the crystal
constexpr SysClock clock;

using Port = brio::UsbCdcAcm<brio::Usb, P, 0, 1, 2, 256, 256, 3>;   // bulk OUT 2, bulk IN 3

uint8_t serial_string[2 + 2 * 24];                  // the unique ID in hex, built in main()

struct Descriptors {
    static constexpr auto device = brio::usb_device_descriptor(
        {.vendor_id = 0x1209, .product_id = 0x0001, .device_class = 2});
    static constexpr auto configuration = brio::usb_concat(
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
    for (;;) {
        uint8_t b = 0;
        if (Port::read_byte(b)) {
            while (!Port::write_byte(b) && Port::configured()) {}
        }
    }
}
```

The identity 1209:0001 is pid.codes' test pair, meant for a device that
is not a product. With two ports in one device, or another class beside
the CDC, `usb_fit()` counts the endpoint numbers against the seven
registers at compile time.

## Bench findings

The reference suite is `test_stm32h5_usb`, the console on the probe's
UART and the board's USB-C to a Linux host (cdc-acm bound to the port,
pyserial as the host end): **ALL: 31 pass, 0 fail** ten times on each
board, and every host-assisted letter (y, w, v, x, t, s, u, k, l) ten
times on each board, green; then both boards enumerated at once, told
apart by their serial strings (the figures below).

- THE BRING-UP: `init()` in 12 us with the HSI48 already running (its
  start-up is 2.1 us typical, DS14258 table 44), VDDUSB valid, the CRS
  on, USBSEL on the HSI48, the pull-up down; the erratum's wait 200
  cycles at 250 MHz.
- THE ENUMERATION: the host configures the STM32H562RGT6 0.40 to 0.41 s
  after the pull-up rises - two bus resets, 13 setups, 3 stalls (requests
  the rules answer with a stall, the device qualifier among them) - and
  reads the eighteen device bytes, the 67 configuration bytes and the
  three strings back; the class's three endpoints take three registers,
  the bulk OUT double-buffered with its two credits armed. The
  STM32H562VGT6 takes 0.62 s, and 2.2 to 2.7 s in four runs of ten,
  with a third bus reset and a fourteenth setup each time, no bus error
  or packet-memory overrun counted and nothing in the host's kernel log.
  The two boards sit behind different hub models on this desk (a 34d1:0609
  and a VIA 2109:2822); that the spread follows the hub port and not the
  board is an inference a cable swap would test.
- THE REGISTERS: a bulk OUT alone reads back CHEP 0x2105 (EA 5, bulk,
  EPKIND, receive NAK), its IN twin folds it to 0x2025 (both directions
  NAK, EPKIND clear); the eighth register is refused; `deconfigure_endpoints()`
  leaves every register at zero.
- THE FRAMES: 100 frame numbers in 100 ms, FNR locked.
- SUSPEND IN THE ATTACH WINDOW: the pull-up up, the host not yet talking
  (its debounce), SUSP comes **3002 to 3011 us** later on both boards - the
  chapter's 3 ms - and the host's reset raises WKUP before the
  enumeration. Detached (pull-up down, the lines at SE0), 200 ms raise
  neither a suspend nor a bus reset.
- THE HOST'S SUSPEND AND THE REMOTE WAKE-UP: with the kernel's runtime
  autosuspend armed on the closed port (a delay of 1 s), the host
  suspends the device; SUSPEN set, SUSPRDY confirmed, the frame number
  frozen for 500 ms; L2RES driven 5 ms wakes the host, which resumes the
  bus (frames again, FNR locked 17 ms after the signalling ended) with
  the configuration kept.
- STALLS AND TOGGLES: both directions of the bulk pair stall and read
  back; the release puts the IN at NAK with DTOGTX 0 and the
  double-buffered OUT at VALID with DTOGRX 0 and SW_BUF 1 (its grant);
  endpoint zero takes a stall on both directions.
- ECHO: every byte of 2.3 to 3.0 MB sent by the host in chunks of 1 to
  300 bytes over seven seconds came back byte-exact, 330 to 430 KB/s
  round trip, no overrun; twenty runs, twenty byte-exact.
- THROUGHPUT: 960 to 1011 KB/s device to host, 949 to 970 host to
  device (letter v), the host's counting check unbroken in every run;
  one interrupt a packet both ways.
- WHAT THE DOUBLE BUFFER IS WORTH (letter u): with the bulk pair on one
  number the OUT is single-buffered and still takes **953 to 970 KB/s** - its
  re-arm, some 6 us after the packet ends, comes inside the gap the
  host's schedule leaves between packets (a packet every 67 us at this
  rate, some 45 us of it on the wire). Held 20 us in the class at every
  packet, the single buffer falls to **511 to 512 KB/s** (eight packets a
  millisecond: one a microframe) and the double buffer keeps **953 to
  969**: it re-grants at the service's first store, before the class
  runs. Held 20 us in the vector before the service, both fall to 511 to
  512: no grant can precede the service, because a completion
  leaves DTOG equal to SW_BUF and only a store undoes it.
- NAK FLOW CONTROL: with nobody reading, the ring takes 1984 bytes of its
  2047 and the endpoint holds no credit; the host is NAKed and all 3.6 to
  4.6 MB it writes arrive with no break in the counting pattern.
- THE ZERO-LENGTH PACKET: 1024 bytes, sixteen whole packets, reach the
  host's single read of 1024 in 0.10 s (the 100 ms the letter waits after
  the open, then the bytes), nothing after them.
- THE LINE CODING AND DTR: 19200 7E2 reads back through the control data
  stage, DTR raised.
- UNDER THE GPDMA (letters k and l, item 7b): sixteen copy engines - every
  channel of both controllers at the highest priority, 230 000 to 270 000
  blocks of 2 Kbytes a second - leave the echo byte-exact and the rates at
  839 to 901 KB/s in and 952 to 969 out, no packet-memory overrun. The
  block has no DMA and its packet memory is served by its own arbiter on
  APB2, so the copies reach the USB only through the CPU: the interrupt
  grows from about 1950 to 3000 cycles (the class's ring in SRAM shares
  the bus matrix with the copies), which costs the single-buffered IN a
  tenth of its rate - its refill window is that interrupt - and the
  double-buffered OUT nothing.
- BUS ERRORS: ISTR.ERR counted once in ten all-key runs on one board
  and once in twenty echoes on the same board, never on the other; the
  host retried each and no byte was lost (the echo byte-exact). The
  suite prints the count and does not judge it; PMAOVR, which "must never
  occur during normal operations" (61.6.2), stayed at zero in every run.
- BOTH BOARDS AT ONCE: each on its own by-id name, the all-key green on
  both three times while the other ran it too (both re-enumerating
  several times in each run), the echo byte-exact on both at once, and
  817 to 937 KB/s in, 660 to 940 out on each board while the other
  poured.
- THE CONSOLE over the port (`console_usb`): HELP, UPTIME, LED, USB and
  ERR answered on both boards at once, on the by-id names
  `usb-brio_brio_console_<UID>-if00`. A HOST-SIDE TRAP: ModemManager
  probes a new CDC port that declares the AT-commands protocol unless a
  udev rule excludes it, and may take the banner the console sends at
  DTR (seen here: four bytes not ours in the port's receive count).

## Not covered yet

Driver gaps, each with its reason:

- Host mode: brio has no host side, by decision
  ([../design/usb.md](../design/usb.md)).
- Isochronous endpoints and the 512-byte threshold: no class streams;
  refused by `usb_fit()` and `configure_endpoint()`.
- A double-buffered bulk IN: the stack's one IN packet per endpoint
  ([../design/usb.md](../design/usb.md)); a streaming class would be the
  reason to widen the contract.
- LPM (L1 suspend): the descriptors declare USB 2.00 with no BOS, so no
  host sends the token; LPMEN stays clear.
- Battery charging detection: no program here draws more than a standard
  port's 100 mA.
- PLL1 Q or PLL3 Q as the kernel clock: the clock task builds neither
  output; the HSI48 with the CRS serves every board.
- The SOF output on PA8: that pad is the bench pair's wire.
- STATUS_OUT and the STALL-ahead of 61.5.2 on endpoint zero: the
  contract does not carry the control transfer's stage.
- A low-power suspend (the system into Stop while SUSPRDY stands): the
  CRS freezes in Stop and the HSI48 stops (table 128, 11.4.9); a meter
  and a program that sleeps through a host's suspend would measure it.

Implemented but not bench-verified, each with what would measure it:

- `configure_endpoint`'s fold refused over an OUT already armed: no class
  claims an IN after arming its OUT; a class written that way would.
- A SETUP of a length other than eight answered with a stall: a host
  never sends one; a protocol analyser's generator would.
- `overruns()` above zero: never counted on the bench; a CPU held off
  the packet memory past the arbiter's share would.
