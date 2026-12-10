# UART (RP2350)

This document is for a programmer who needs a serial port on an RP2350:
the console a program prints to, a line-oriented link, or a byte
transport to another chip, on either of the chip's two processor
architectures. The chip carries two ARM PL011 UARTs. Their driver is
written once for every family that carries the block, in the PL011 IP
stratum ([../pl011/README.md](../pl011/README.md)); this page and
`brio/rp2350/uart.hpp` are what the RP2350 adds to it - the pads, the
reset bits, the interrupt lines, the DMA request numbers and which clock
the divisor is computed from - and the two names a program writes:
`Pl011<n>`, the instance, and `Uart<n, pins, ...>`, the task over it (a
task, in brio, is a driver layer with state of its own, served from its
peripheral's interrupt, that an active object or `print` calls; an
active object is a component of a brio program with its own event queue,
served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)). The task is a
byte transport with a transmit ring and a receive ring, both served from
the instance's interrupt, with the same public surface as the other
families' UART tasks, which is what lets `util/line_reader.hpp` and
`print()` run here unchanged ([design/serial.md](../design/serial.md)).

The smallest use, the console on GP0/GP1 (the Debug Probe's UART
bridge), is the first block under "How to use it" below:

```cpp
constexpr brio::UartPins console_pins{
    .tx = {0, brio::PinFunction::uart},
    .rx = {1, brio::PinFunction::uart},
};
using Serial = brio::Uart<0, console_pins>;
constexpr Serial serial;

extern "C" void isr_uart0() { (void)Serial::isr(); }

int main() {
    SysClock::init();
    Serial::init(clock, 115200);
    brio::enable_interrupts();
    brio::print(serial, "hello", brio::crlf);
}
```

Line by line: `console_pins` names the two pads, each with the function
code that routes a UART to it (function 2, `PinFunction::uart`, on these
two; a wrong pad or a wrong code for the pad does not compile);
`Serial` names the transport type (`0` the instance, the pads, and every
other template argument at its default: the ring sizes, no DMA engines,
the code in the flash); `serial` is an empty tag object of that type,
the argument `print` takes to pick the port, since the type's functions
are all static and it has no object of its own; the `extern "C"`
function is the interrupt handler, under the crt's name for UART0's
line, which is the same on both architectures; `SysClock::init()` is
the clock task ([clock.md](clock.md)), and `clock` its tag object;
`Serial::init()` takes the clock's tag and the baud rate; `brio::crlf`
is the line ending.

What decides correctness even there. `init()` comes after the clock
task and before interrupts are enabled: the divisor is computed from
the clk_peri rate the clock type claims (`Clock::pclk_hz`), not read
from the hardware, so a port initialized before the clock task is set
for a rate the hardware has not got, and nothing refuses it. `init()`
answers false when the rate cannot be produced at this clock or the
block did not come out of reset, and the example discards that answer.
The program binds `isr_uart0` itself; a port whose vector is left
unbound sends its line's first interrupt into the crt's default spin
and the program stops there. `isr()` returns true when a received byte
made the receive ring non-empty, the edge an active object is told of:
the smallest use discards it, and the third block below posts it to
`LineReader`. `init()` hands both pads over itself, the isolation latch
dropped and the receive pad pulled up ("What the silicon does" below).
`print` waits until the transmit ring has taken every byte, so a long
message printed from an active object's handler holds every other
active object for that long ([design/serial.md](../design/serial.md));
and the transmit ring has one producer, so `write_byte`, `write_bulk`
and `print` over them are called from `main` and from active objects,
never from an interrupt handler, and each copies, the caller's buffer
being free when the call returns. Arming the transmit interrupt is one
store through the SET alias of the interrupt mask (2.1.3), so the
interrupt transport masks nothing; with a transmit engine, the engine's
claim is taken under the platform's critical section, and with a
receive engine `harvest()` takes the same critical section for the few
instructions it shares the receive ring with the DMA line's handler;
nothing else masks.

The rest of this page, in order: the documents of record; what the
silicon does (the two function columns, the isolated pads, the DMA
request numbers, the shared interrupt numbering); the types and verbs
this stratum adds; how to use it; the bench findings, most of the page,
both architectures; and what is not covered. What the block itself does
is the IP stratum's page.

## Documents of record

The RP2350 datasheet (build 80d627281ed5), 12.1 (UART: two ARM PL011s,
revision r1p5 - the FIFO depths and the feature list in its opening, the
programmer's model and the registers below it), 9.4 (the GPIO function
table, which is where this chip differs most from its predecessor),
12.6.4.1 (the system DREQ table), 7.5 (the reset controller), 3.2 (the
interrupt lines), 2.1.3 (the atomic register aliases). The driver is
ARM's and not this chip's, so it lives in the IP stratum:
`brio/pl011/uart.hpp` holds the resource and the byte transport
([../pl011/README.md](../pl011/README.md)), and `brio/rp2350/uart.hpp`
holds what this chip owes it - the pin table with both of its function
columns, the `Rp2350Pl011` chip traits over `pin.hpp`, `resets.hpp`,
`clock.hpp`, `core.hpp` and `dma_engine.hpp`, and the public names
`Pl011<n>` (the resource) and `Uart<n, pins, ...>` (the task), this
chip's aliases of the two templates there. The reference suite:
`test_rp2350_serial`, which runs on both of this chip's architectures
from one source (the second instance under the loop-back for the
formats, the ladder, the FIFOs, a break, an overrun and bulk traffic;
the second function column on its own pads; the desk partner's
`uart_peer` on the pair's UART wires; the host at the console's other
end). A letter of a suite is one command key of its console and the
group of verdicts it runs; `z` is the key that runs the letters of this
board alone, whatever the partner runs, `x` the two on the wire, `p` and
`s`, with the partner on `uart_peer`, each proving its peer first by the
pattern only `uart_peer` sends on the mode line's rising edge; the two
the host drives, `y` and `w`, run by name.

This page says what is the RP2350's. What the block itself does - the
fractional divider, the disabled-write rule, the transmit interrupt that
is an edge latched until cleared and the transmit policy built on it,
the per-entry error flags, the engine parameters - is the IP stratum's page
and is not restated here; the measurement that settled the transmit
interrupt was made on this chip and is below.

## What the silicon does

The block is the same one the RP2040 carries, at the same revision and
with the same 32-deep FIFOs (12.1: 32x8 transmit, 32x12 receive), clocked
from clk_peri as UARTCLK with its registers on clk_sys. Four things about
it are this chip's:

**Two function columns carry UART data.** The pads march in groups of
four - TX, RX, CTS, RTS - and the groups cycle UART0, UART1, UART1,
UART0 and again, over the whole bank: GP0..GP3 are UART0's, GP4..GP7
UART1's, GP8..GP11 UART1's, GP12..GP15 UART0's, up to GP47 on the QFN-80.
That much is the RP2040's rule over a longer bank. What is new is that
every group's flow-control pads carry data too, under a second code: the
CTS pad is also that instance's transmitter and the RTS pad also its
receiver, under function 11 where the first two pads use function 2. So
GP2/GP3 are a second UART0 pair, GP6/GP7 a second UART1 pair, and a
QFN-80 part offers twelve transmit pads and twelve receive pads per
instance against the RP2040's four. Which column a pad uses is not a
choice: a pad carries a UART signal under exactly one code, and the pad
number says which.

**The pads come up isolated** (9.11, and [README.md](README.md)): a pad
answers nothing until the isolation latch is cleared, which every
configuring verb of `pin.hpp` does as it writes. The transport's receive
pad is handed over with a pull-up, because this chip's pads reset pulled
down and a receiver enabled over a low line takes a break.

**The DREQ numbers are not the RP2040's** - not one row of the table is.
A third PIO and twelve PWM slices against eight move everything above the
first PIO's rows: the UARTs sit at 28..31 where they sat at 20..23.
`rp2350/dma_engine.hpp` carries the table so that a transport can name a
request without including a controller, and the engines that take those
requests are [dma.md](dma.md)'s.

**The interrupt numbering is shared between the architectures** (3.8.4.2),
so UART0_IRQ is line 33 and UART1_IRQ line 34 whichever processor pair is
running, and an app binds `isr_uart0` / `isr_uart1` once for both. The
controller behind those names is not the same object - an NVIC on the
Cortex-M33 half, Hazard3's own on the other - which is exactly why the IP
stratum's concept takes the controller as a type.

## Types and verbs

What the IP stratum names (the frame vocabulary, the divisor arithmetic,
the register bit layouts, the resource's and the transport's verbs) is in
[../pl011/README.md](../pl011/README.md). This stratum adds:

- `UartPins` - a `PinSel` for each direction, each carrying the pad
  number and the function that routes a UART to it.
- `uart_pad_instance(pin)` - which instance the four pads of that pin's
  group belong to.
- `uart_pad_function(pin)` - which column routes a UART signal to that
  pad: `PinFunction::uart` (2) on the first two pads of a group,
  `PinFunction::uart_alt` (11) on the other two.
- `uart_tx_pin(n, pin)`, `uart_rx_pin(n, pin)` - the table of 9.4 as
  constexpr facts, over both columns.
- `uart_pins_valid(n, pins)` - a legal pin set for instance n: a
  transmit pad and a receive pad of that instance, each named under its
  own column. Naming GP6 under function 2 asks for UART1's CTS and not
  its transmitter, and does not compile. The package is not asked here:
  the table is the die's, and a pad the QFN-60 has not bonded is refused
  one level down by `Pin<n>`'s own static_assert, which says so in those
  words.
- `UartColumn` and `UartPad<pin>` - what `pad_function` is on this chip.
  The IP file calls it "the function code that routes a UART to a pad"
  and keeps it opaque; here the code is a property of the PAD, so the
  chip's answer is a tag meaning "the column that carries a UART signal"
  and the pad type turns it into the one code that routes a UART there.
  The IP file needed no change for it.
- `Rp2350Pl011` - the chip traits, which nothing above this file names.
  The transport's receive engine arms at HIGH_PRIORITY and its transmit
  engine at normal; the Uart takes no level option ([dma.md](dma.md)).
- `Pl011<n>` and `Uart<n, pins, rx_size = 64, tx_size = 256, TxEngine,
  RxEngine, Placement>` - the public names, this chip's aliases of the
  two IP templates, with `NoDmaEngine` in both engine parameters and `InFlash` by
  default (`Placement`: util/placement.hpp's tag, [platform.md](platform.md),
  "A handler in SRAM").

## How to use it

The console, on the first column:

```cpp
constexpr brio::UartPins console_pins{
    .tx = {0, brio::PinFunction::uart},
    .rx = {1, brio::PinFunction::uart},
};
using Serial = brio::Uart<0, console_pins>;
constexpr Serial serial;

extern "C" void isr_uart0() { (void)Serial::isr(); }

int main() {
    SysClock::init();
    Serial::init(clock, 115200);
    brio::enable_interrupts();
    brio::print(serial, "hello", brio::crlf);
}
```

The same source builds for both architectures; `isr_uart0` is a
vector-table slot on one half and a dispatch entry on the other.

The second column is named and nothing else changes - the pads that carry
UART1's CTS and RTS under function 2 are its transmitter and receiver
under function 11:

```cpp
constexpr brio::UartPins alt_pins{
    .tx = {6, brio::PinFunction::uart_alt},
    .rx = {7, brio::PinFunction::uart_alt},
};
using Link = brio::Uart<1, alt_pins>;
```

With the kernel, the edge feeds `LineReader`:

```cpp
extern "C" void isr_uart0() {
    if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
}
```

## Bench findings

Everything below is `test_rp2350_serial` on the bench part (a QFN-80
stepping A2 at clk_sys and clk_peri 150 MHz) unless it names another
instrument, and every one of it is the same on both architectures unless
a number is given for each.

- THE DIVISOR at clk_peri 150 MHz for 115200 is 81 + 24/64, read back in
  UARTIBRD/UARTFBRD, which is 115207 baud - 60 ppm of the rate asked
  for. The reach runs from 144 baud (65104 + 11/64) to 9375000
  (clk_peri / 16, divisor 1 + 0/64); 143 and 9500000 are refused, and the
  generator's own reach runs to 9448818 before the rounding would make
  the integer part zero.
- SEVERAL STANDARD RATES ARE EXACT AT THIS CLOCK, which the RP2040's
  125 MHz did not make them: 9600, 1 M, 2 M, 3 M and 4 Mbaud all divide
  150 MHz with nothing left over. An exact rate leaves none of the
  rounding margin an inexact one hides a fraction of a bit in, which is
  why the suite's lower time bound allows the one bit period a receiver
  does not wait out (at 9600, 64 frames took 66661 us against the 66666
  the frames nominally occupy).
- Every frame format - 5..8 bits, none/even/odd parity, 1 or 2 stop bits,
  twenty-four of them - byte-exact on the loop-back at 115200, no error
  flagged.
- THE LADDER on the loop-back, each rung byte-exact and taking its
  frames' time: 144 baud (143 real), 300, 9600, 115200 (115207), 921600
  (921658), 2 M, 4 M and 9375000.
- THE RATE ASKED, which a loop cannot tell (both ends share one divisor),
  timed on the ruler from the first write to `tx_idle()`: every rung's
  frames in 999 to 1003 thousandths of their wire time from 144 baud to
  9375000, the bulk rungs to 3 Mbaud in 1000 to 1001, 256 frames of every
  format in 999 to 1000 - the parity and stop bits really sent - and
  1000 on the alternate pads; eight start bits at 9600 lie seven frames
  apart within half a per mille on the pad. Both architectures alike.
- THE TWO DELIVERIES: a lone byte reaches the ring 367 us after its write
  at 115207 baud - one frame (87 us) plus the 32-bit receive timeout
  (278 us); a burst of sixteen is delivered by the LEVEL, its first byte
  only when the sixteenth has landed (1396 us), all sixteen within
  1402 us.
- A 1 ms break counts one BE (and one FE, on the same entry) and delivers
  no byte. Forty-eight frames into the 32-deep FIFO with the line masked
  count one OE, and the look after them skips what the ring held:
  nothing handed out, one skip, the four bytes after it whole.
- THE TRANSMIT INTERRUPT, measured over the debug port with no firmware
  in the way: the core halted, UART1 configured by hand in loop-back at
  IBRD 0xFFFF (about 143 baud, 70 ms a frame, so the probe's reads
  resolve the FIFO's level as it drains), the transmit level at an
  eighth (4 entries), `UARTIMSC` zero so `UARTRIS` is read raw.
  Enabled and never written, TXRIS reads 0; eight bytes written, 0;
  three frames into the drain - the FIFO falling through 4 entries - it
  reads 1, and stays 1 with the FIFO empty. Cleared through `UARTICR`
  with the FIFO empty it reads 0 and STAYS 0 (100 ms later): the level
  alone does not set it. Two bytes written into the empty FIFO and sent
  leave it 0 - data leaving below the level is no edge. With TXRIS
  latched, two bytes written (the FIFO still at or below its level)
  leave it 1; six more, above the level, clear it; the next fall through
  sets it again. And `TXIM` armed over an empty FIFO with TXRIS cleared
  leaves `UARTMIS` at 0 - such a mask never fires. The block's transmit
  interrupt is therefore an EDGE THAT STAYS LATCHED, which is what the
  transport's transmit policy is built on
  ([../pl011/README.md](../pl011/README.md)).
- THE CONSOLE'S PRINT (`bench_rp2350`'s letter p, 115200 8N1): 4096
  bytes take 146 entries of the console's handler on both halves - the
  first 32 bytes straight into the idle FIFO, then one entry per fall
  through the level, each refilling 28 - and 65170 cycles of handler
  bodies on the Cortex-M33 half, 68666 on the Hazard3 half (446 and 470
  an entry, stamps included), against a wall of 53.3 M cycles the wire
  sets; 256 bytes take 8 entries, and a print of 1 or of 16 bytes takes
  none.
- BULK TRAFFIC, 4096 bytes round the loop, byte-exact with nothing
  overrun at every rung tried - 460800, 921600, 1 M, 2 M and 3 Mbaud -
  with the code running out of the flash through the interface the
  bootrom leaves set up (EBh quad-I/O reads at CLKDIV 3, which is 50 MHz
  of SCK at this clk_sys - [flash.md](flash.md); there is no
  second-stage bootloader on this chip and no chapter reprograms the QMI
  yet). 402 interrupts at every rung to 2 Mbaud on both halves, which is
  146 falls through the transmit level (each refilling 28) plus 256
  receive levels of 16 with no entry serving both; at 3 Mbaud 385 to 402
  on both halves, in 13670 to 13682 us against the wire's own 13653 -
  about 9 interrupts per hundred bytes, a refill and a receive level
  sometimes landing in one entry at that rate, by how many depending on
  the build's own timing.
- THE SECOND FUNCTION COLUMN, with UART1 moved onto GP6/GP7: both pads
  read back FUNCSEL 11 and out of isolation, and THE TRANSMITTER REALLY
  REACHES THE PAD - read through the bank, which always reads the pad
  whoever owns it, the line idles HIGH, a break pulls it LOW and clearing
  the break lets it back up. The block is the same block there: 256 bytes
  round the loop byte-exact in 22254 us.
- ON THE PAIR'S WIRES, against the WeAct RP2040's `uart_peer` (UART1
  crossed, the peer's role chosen on GP21 into its mode line,
  [../boards/weact-rp2350b.md](../boards/weact-rp2350b.md)), the suite's
  letters p and s at 115200 8N1, each end on its own crystal:
  - 512 bytes to the peer's echo and back byte-exact, no error, in 45854
    to 45861 us on the Cortex-M33 half and 45851 to 45853 on the Hazard3
    half against the 45830 derived - 528 frames at 115207 baud, the peer
    echoing a run of sixteen (its receive level) behind this end: the two
    crystals agree on the rate, which no loop-back can show;
  - listening at 7E1 to the peer's 64 pattern frames at 8N1: a parity
    error counted, and the frame dropped, exactly where the byte has an
    odd number of ones (30 of 64), no frame error - and nothing handed
    out, since every run of sixteen the handler moved held an error and
    the ring skipped each whole (four skips, the receive ring's contract,
    [../pl011/README.md](../pl011/README.md));
  - the other way round, 64 frames sent at 7E1 into the peer's 8N1 echo
    back exact with no error, in 6963 to 6966 us on both halves against
    the 6944 of 80 frames: a 7E1 frame is an 8N1 frame whose eighth bit is
    the parity.
- THE LOOP-BACK IS ASKED FOR AT THE BRING-UP in every suite letter on
  it: with the far board dark, a 3 Mbaud receive engine brought up on the
  pad and switched to the loop-back after took a 0xFF nobody sent at the
  head of its run in five bring-ups of five (`test_rp2350_dma` letter j),
  and none in twelve on either half once the loop-back was chosen at
  `init()`; and under the loop-back the GP4 pad still carries every frame
  (eight start bits for eight frames) - the IP's findings
  ([../pl011/README.md](../pl011/README.md)).
- `rebase` UNDER A RUNNING PORT (letter r, ten runs on each half):
  clk_peri moved from clk_sys to the crystal under both UARTs, each
  rebased to its baud - the console printing on, the loop byte-exact,
  1024 frames in their wire time at 115107 baud (6 + 33/64 of 12 MHz) -
  and back to clk_sys.
- THROUGH THE DEBUG PROBE'S BRIDGE, the console's own ladder fed by the
  host: byte-exact at 115200, 460800, 921600, 1 M, 2 M and 3 Mbaud, with
  no frame error, no hardware overrun and no ring overrun at any rung
  (144000 bytes at 3 Mbaud host to board on the Cortex-M33 half, 142500
  on the Hazard3 half); and board to host, the host judging, a quarter
  of a second of line at each rung - 2880 bytes at 115200 to 75 000 at
  3 Mbaud - every byte exact on both halves. The bridge sends 8N1 whatever parity the host
  asks for, so a parity-error leg through it measures the probe and not
  the UART
  ([../probes/raspberry-pi-debug-probe.md](../probes/raspberry-pi-debug-probe.md)).
- The transport carries the kernel console and the pin-check tool on both
  architectures at 115200 through that bridge, with every error counter
  and the ring overrun at zero.
- THE OVERRUN UNDER A RECEIVE ENGINE (`test_rp2350_dma` letter o), as on
  the RP2040 and on both architectures: UARTRSR's sticky OE, cleared
  through UARTICR alone, hides every overrun after the first; the vector
  now clears it and masks the source until the next publish - one entry
  and one count each of three episodes, the vector quiet after them
  ([../pl011/README.md](../pl011/README.md)).
- THE TWO DMA ENGINE SLOTS are measured in [dma.md](dma.md), whose suite
  puts an engine in each parameter of the second instance under the loop-back
  (4096 bytes at 3 Mbaud exact) and runs its own console's transmitter on
  one: the block start there is the engine's CLAIM alone under the mask
  and the block programmed after it
  ([../pl011/README.md](../pl011/README.md)).
- THE RECEIVE SIDE AND ITS EDGE (`bench_rp2350` letter u, UART1 under
  LBE at 150 MHz, one source on both architectures, the meter's stamps
  inside `isr`): 256 bytes through the interrupt receiver in 16 level
  entries and the time-out's, its cycles a byte owed (below); the
  receive engine about 200 cycles for the same 256. The edge from
  the burst's last stop bit: the time-out's 3.2 frames at 115200 and 1
  Mbaud on both; under the engine `UARTRIS.RTRIS` never rose, so the
  engine's burst edge is its owner's poll
  ([../pl011/README.md](../pl011/README.md), "The receive side").
- THE TRANSMIT SIDE through the same letter: 4096 bytes in 146 refills
  at 17 cycles a byte on either core, wire-bound to UARTCLK / 16 = 9.375
  Mbaud; through the transmit engine 47 blocks, under two cycles a byte.
- `tx_idle()` ON THE PAD (`test_rp2350_serial` and `test_rp2350_dma`
  letter t, eight frames of 0xFF at 9600 on GP4 with the loop-back off,
  the pad read through SIO): true within 1 us of the last stop bit's end
  on both architectures, through the interrupt transmitter and the
  transmit engine alike.
- THE COPY INTO THE RING: the byte loop 6 cycles a byte on both cores,
  48 and 51 for 8 bytes, 72 and 75 for 12, 96 and 99 for 16, 120 and
  123 for 20. On the M33 the runtime's `memcpy` is one leaf that reads
  the source at any offset ([design/runtime.md](../design/runtime.md),
  "The copy across alignments"): 51, 51 and 59 for 8, 12 and 16 bytes
  with the two ends aligned alike, 47, 52 and 53 with the destination a
  byte past a word, ahead from 12 bytes at either alignment. On Hazard3
  it merges aligned source words: 56 and 63 for 16 and 20 bytes aligned
  alike, 117 and 115 with the destination a byte past a word; the ring's
  head at any offset of its word, the ends aligned alike one time in
  four, it is ahead from 20. So `copy_crossover` is the core's, 12 on
  the M33 and 20 on Hazard3, decided on `core.hpp`'s constant.
- A FRAME NOBODY SENT, from the pad and not from the loop-back: brought
  up on its pad and switched to the loop-back after, the instance held a
  byte in its receive FIFO before one was written - a 0xFC in six
  bring-ups of eight at 9.375 Mbaud on the Cortex-M33 half; on the
  Hazard3 half a 0xFC in one of eight at 9.375 Mbaud and a 0xFF in one of
  eleven at 1 Mbaud (`bench_rp2350` letter u, the far board's pad at reset) -
  and none in thirty on each half with the loop-back chosen at the
  bring-up: the receiver's own enable over a pad still rising, the IP's
  finding ([../pl011/README.md](../pl011/README.md)).
- AGAINST THE VENDOR: the pico-sdk 2.3.1's `uart_read_blocking` and
  `uart_write_blocking`, POLLED loops, on the same board and loop in a
  scratch program: 34 and 29 cycles a byte reading characters already in
  the FIFO (M33, Hazard3), 29 and 25 writing into an empty one, the CPU
  the loop's for the whole wire time; this transport 17 a byte
  transmitting, its receiving figure owed (below), the core free between
  entries.

## Not covered yet

Driver gaps, each with its reason. The ones that belong to the block
rather than to this chip - hardware flow control, IrDA, the modem status
signals, the stick-parity bit - are in
[../pl011/README.md](../pl011/README.md) and are not repeated here.

- Hardware flow control has a second cost here that it has nowhere else:
  claiming a group's CTS and RTS pads for flow control is claiming the
  same two pads that are the instance's SECOND data pair, so a program
  cannot have both on one group.

Implemented but not bench-verified, each with what would measure it:

- The interrupt receiver's cycles a byte, its drain filling the ring's
  free run and publishing once: `bench_rp2350` letter u's receive lines
  on both halves, and `test_rp2350_serial` whole.
- `tx_room()` and `tx_drained()` on this silicon: the IP file's own
  verbs, judged on the host over the simulated PL011 (test/test_pl011:
  the room falling by what the ring queued and rising a FIFO refill at a
  time, the edge told once, under the interrupt transmitter and a
  transmit engine) and measured on another family's silicon ([the
  STM32F4 USART page](../stm32f4/usart.md), letter h); a letter that
  writes a run with interrupts masked, reads the room under the mask and
  the edge after the wire time would measure them here.
- THE RECEIVE HALF OF THE SECOND COLUMN. The transmitter is proven on its
  alternate pad by watching the pad itself; the receiver on an alternate
  pad is proven only as far as the pad register - no wire of this bench
  joins an alternate transmit pad to an alternate receive pad of the same
  instance. A wire from GP6 to GP7 (or any such pair) and the suite's
  letter f would close it.
- The alternate column on UART0 (GP2/GP3 and the rest): the table is one
  rule over both instances and letter f exercises UART1's; UART0 is the
  console on every image of this target, so its alternate pads want a
  program that gives the console up.
- The QFN-60's pin table: the stratum compiles for that package and
  refuses the pads it has not got, but no suite has run yet on the
  QFN-60 board of the bench, the WeAct RP2350A.
- `rebase` under a dynamic clock: this target has no dynamic clock,
  so the verb is exercised by moving clk_peri (letter r, above), never
  by a clk_sys that changes under a running port.
