# USART, UART and LPUART (STM32H5)

This document is for a programmer who needs a serial port on an
STM32H5: the console a program prints to, a line-oriented link, a byte
transport to another chip. `Uart<n, pins, ...>` is the task (a task, in
brio, is a driver layer with state of its own, served from its
peripheral's interrupt, that an active object or `print` calls; an
active object is a component of a brio program with its own event
queue, served one event at a time by the kernel,
[../learn/introduction.md](../learn/introduction.md)): a byte transport
with a transmit ring and a receive ring, both served from one interrupt
body, with the surface every target's serial task has, so
`util/line_reader.hpp` and `print()` run over it unchanged
([../design/serial.md](../design/serial.md)). `Usart<n>` is the
instance underneath, one function per register fact. The block is the
STM32G0's, register for register, so its driver is written once in the
IP stratum `st_usart/` (a directory of `brio/` named for a peripheral
design rather than a chip): what the block does, the types and verbs,
the options, the engine slots and what a family owes are
[../st_usart/README.md](../st_usart/README.md)'s. This page keeps what
the STM32H5 adds - its instances and the rows each carries, its clock
gates and kernel clocks, its traits type `Stm32h5Usart` - and what was
measured on it.

The smallest use, the console of the WeAct boards, a complete program
but for the clock line its board file supplies:

```cpp
#include "board.hpp"                    // board::Clock, board::console_tx/rx
#include "stm32h5/clock.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"

using SysClock = board::Clock;          // PLL1 from the 8 MHz crystal to 250 MHz
constexpr SysClock clock;

constexpr brio::UartPins console_pins{
    .tx = {'A', 9, brio::PinFunction::af7},    // USART1_TX, DS14258 table 15
    .rx = {'A', 10, brio::PinFunction::af7},   // USART1_RX
};
using Serial = brio::Uart<1, console_pins>;
constexpr Serial serial;

extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }

int main() {
    if (!SysClock::init()) { for (;;) {} }         // the rate the divisor assumes, or nothing
    if (!Serial::init(clock, 115200)) { for (;;) {} }
    brio::enable_interrupts();
    brio::print(serial, "hello", brio::crlf);
    for (;;) {}
}
```

`console_pins` names the two pads with the alternate function the data
sheet gives USART1 on them, which nothing in the code can check;
`Serial` is the task type (`1` the instance, every other template
argument at its default: 64 bytes of receive ring and 256 of transmit,
no DMA engine - [dma.md](dma.md) has the engines - and the default
options); `serial` is the empty tag object `print` takes; the handler is the vector's, under ST's name; `isr()`'s
result says whether bytes arrived, which only a line reader needs.

What decides correctness even there: `init()` after the clock task's,
since the divisor is computed from the rate the clock type claims, and
a port initialized while the chip still runs at its 32 MHz reset rate
speaks at an eighth of the rate asked; the pads' alternate-function
numbers; the vector bound to `isr()`. `print()` waits while the
transmit ring is full, so a program that prints into a port whose
`init()` failed hangs once the 256-byte transmit ring has filled - the
example checks. A port moved off the default kernel clock adds one condition: its source must run when `init()` is called, or `init()` answers false and touches nothing. For the CSI and the LSE that is the program's business, and for a PLL output the `Clock` type's, which must ask for it (both below).

## Documents of record

RM0481 Rev 6 ch. 56 (USART/UART: 56.4 the instance implementation,
tables 624 and 625) and ch. 57 (LPUART), 11.8.29 to 11.8.32 (the clock
gates), 11.8.40 to 11.8.42 (the kernel-clock selectors), 11.8.1 (HSIDIV,
which divides the HSI's kernel clock too), 11.4.3 and 11.4.9 (the CSI,
and which oscillators run in Stop); DS14258 Rev 6
tables 15 and 16 (the alternate functions); ES0565 Rev 9 2.16.1 to
2.16.5 and 2.17.1 to 2.17.2 (below); for the STM32H523, DS14540 Rev 3
tables 14 and 15 and ES0621 Rev 3, whose 2.15.1 to 2.15.4 and 2.16.1 to
2.16.2 are ES0565's 2.16.1, 2.16.2, 2.16.4, 2.16.5, 2.17.1 and 2.17.2
(no smartcard item, 2.16.3). The section-by-section comparison
with the STM32G0's chapters that the factoring rests on is
[../st_usart/README.md](../st_usart/README.md)'s. Driver:
`stm32h5/usart.hpp` (`UartPins`, `UsartClock`, `Stm32h5Usart`,
`Usart<n>`, `Uart`, `UartOptions`, `Rs485`, `SyncHost`, `IrdaLink`,
`AutoBaud`, `Smartcard`, `Lpuart<n>`, `LpUart`), over the reserve's
`usart_present`, `usart_base`, `usart_irq`, `usart_is_full`,
`usart_bus_clock`, `usart_clock_select` and their `lpuart_` twins
(`stm32h5/device_tables.hpp`). The reference suite is
`test_stm32h5_platform`, whose console is this task and whose letter s
measures it; `test_stm32h5_serial`, with `usart_peer` on a second board,
judges USART2 across the wire (PA2 and PA3 crossed to the partner's link
pads: the STM32G0B1CB's PA9 and PA10 in the STM32H523CE's pair).

## What the silicon does

**Twelve instances and LPUART1 on the STM32H562**, in one numbering:
USART1, 2, 3, 6, 10 and 11 are full, UART4, 5, 7, 8, 9 and 12 basic
(table 624), LPUART1 low-power; the device header decides which a part
has (the H503 has USART1 to USART3 and LPUART1). **A basic instance of
this family is not the STM32G0's**: table 625 gives it the FIFOs, IrDA,
LIN, the receiver time-out and Modbus, auto-baud, the dual clock domain
and the wake from Stop, and withholds only the synchronous and smartcard
modes - so the traits state every row per instance and the IP refuses a
verb on the row it needs.

**Every instance has eight-deep FIFOs and a kernel-clock multiplexer**
with the same six codes (11.8.40 to 11.8.42): the instance's bus clock
(PCLK2 for USART1, PCLK1 for the APB1 instances, PCLK3 for LPUART1; the
reset value and this task's default), PLL2's and PLL3's Q outputs, the
HSI's and the CSI's kernel clocks and the LSE. Under the clock task
every bus runs at HCLK, so the default kernel clock is the system's rate
and follows a rate change. **The HSI's kernel clock is the HSI after its
divider** (RM0481 11.8.1), and the clock task sets that divider: the
system's own rate under an `hsi` clock (8, 16, 32 or 64 MHz), 32 MHz
under every other. Its rate is therefore the clock type's, and the task
asks the type for it: `init(clock, baud)` and the clock-tag forms
`set_baud(clock, baud)`, `can_baud(clock, baud)` and `actual_baud(clock)`
compute the divisor from it, while the forms that take a rate alone
(`set_baud(hz, baud)` and its two siblings) do not compile for a port on
the HSI. The CSI's kernel clock is 4 MHz and the LSE 32768 Hz under
every clock, but neither oscillator is the task's: the clock task
switches the CSI off unless something in its type uses it - the system
clock or a PLL - and starts the LSE never (`Rcc::lse_enable()` does), so a
port on either needs the program to start it (`Rcc::csi_enable(true)`, and
again after a later `Clock::init()`; a Stop turns the CSI off and the sleep
site's `resume_clock()` brings back one the program had on). **PLL2's and
PLL3's Q outputs run where the program's
`Clock` type asks for them** (`PllOutputs`, [clock.md](clock.md)), so
their rate is the type's as the HSI's is: `init(clock, baud)` and the
clock-tag forms compute the divisor from it, and a port on a Q output the
type does not run does not compile at its `init()` (the IP's refusal: its
kernel clock is worth 0 there, the port would be dead). DS14258 table 21
gives the USART and the LPUART a kernel ceiling equal to the PLL's own at
every scale, which the type enforces. A Q output stops in Stop with every
PLL (RM0481 11.4.9), so a port on it cannot wake the chip (the IP refuses
the wake at compile time; on this family no instance states a wake line
yet in any case). The resource's `kernel_clock()` verb writes every code
the field defines, the PLLs' too (on the H543/H553, which have no PLL3,
11.8.40 calls PLL3's code reserved for USART1, 2, 3, 6 and UART4, 5, 7, 8),
checking nothing against a clock type
it does not know. The polled personalities (`SyncHost`, `IrdaLink`,
`Smartcard`) always run on the bus clock, and `AutoBaud` selects none.

**Under a dynamic clock** a port its `DynamicClock` drives is one of the
listed users. On the bus clock it follows the rate: `prepare()` answers
busy while a byte is on its way out, and the commit reloads BRR for the
new rate. On the HSI, the CSI, the LSE or a Q output nothing moves - the
pack holds the HSI's divider and PLL2 and PLL3 still ([clock.md](clock.md))
- and the commit writes nothing. The rate-alone forms (`set_baud(hz,
baud)`) take the rate in force, `SysClock::hz()`, for a port on the bus
clock. The polled personalities, which have no commit, refuse a dynamic
clock at their `init()` (`neg/usart_sync_on_a_dynamic_clock.cpp`).

**The clock gates**: USART1 on APB2, LPUART1 on APB3, UART9 and UART12
on APB1's high register (RCC_APB1HENR), the other nine on its low one.

The silicon's offer, each item used or declined (the block's own
features - the FIFO thresholds, the receiver time-out, the error flags
and their clears - are used as the IP's page says):

| feature | | why |
|---|---|---|
| the FIFOs and their thresholds | used | the task refills the transmit FIFO from its threshold and drains the receive one with the time-out; measured below |
| the bus clock as kernel clock | used, the default | it follows the clock task's rate |
| the HSI, CSI and LSE kernel clocks | offered (`UartOptions::kernel_clock`) | a port whose rate does not follow a change between two clocks: the CSI and the LSE never move, the HSI stays at 32 MHz under every clock but an `hsi` one; the LSE for a low-power LPUART link |
| PLL2's and PLL3's Q outputs as kernel clocks | offered (`UartOptions::kernel_clock`), where the `Clock` type runs them | checked at `init()` against the type's rate; measured on USART3 at 1 Mbaud from 60 and 40 MHz: every byte, the byte 2500 cycles of the 250 MHz core, 1024 bytes within 23 cycles of 2560000 (`test_stm32h5_pll` letter c) |
| the DMA requests (GPDMA) | used, when a program names an engine | `stm32h5/dma.hpp`'s `DmaTxEngine` and `DmaRxEngine` on any of the sixteen channels, the requests from RM0481 table 142 ([dma.md](dma.md)); the receive engine a ring with no CPU between laps, without the kick - DMAR dropped and raised to restart a stalled receive request, the STM32G0's cure (`rx_request_restart` false: RM0481 56.5.20 forbids DMAR cleared before a transfer's end) |
| the wake from Stop | declined for now | born with its first user, a program that wakes a Stop on a received byte; the EXTI's wake lines for the instances (25 to 37, RM0481 table 157) are stated by no instance until then, and RM0481 10.8.5 ties such a wake to SVOS3 ([pwr.md](pwr.md)) |
| the autonomous mode | absent | the STM32H562's USART has no AUTOCR |
| the identification registers (HWCFGR1/2, VERR, IPIDR, SIDR) | not read | they describe the block's synthesis, which the traits state from the manual |

ES0565, each with what it means here: 2.16.1 (revisions Z, X and W) - a
glitch to zero shorter than half a bit inside the second half of a stop
bit may corrupt the received byte; the workaround is a noiseless line or
a filter, the board's business, and the erratum does not say which
flag, if any, the corrupted byte carries (on the STM32G0, whose sheet
has the same item, it carried none, [../stm32g0/usart.md](../stm32g0/usart.md)).
2.16.2 and 2.17.1 - a USART or LPUART does not raise its DMA
requests after DMAT is cleared and set again; the IP sets DMAT once and
never clears it on a running transport. A bus clock closed over a
transmit request a channel has served loses it the same way, and
`init()` brings it back by raising UE from clear after its reset
([dma.md](dma.md), "The release contract here"). 2.16.4 - clearing ABREN may corrupt a byte
being received: `AutoBaud`'s off verb refuses while the instance is
enabled. 2.16.5 - the noise flag may rise with ONEBIT set: a noise count
under one-bit sampling may overstate. 2.17.2 - the LPUART's transmitter
may misbehave at a low BRR (its kernel clock three to four times the
baud, 9600 baud on the LSE): a rate to avoid on the LPUART. 2.16.3 is
revision A's alone.

## Types and verbs

The verbs are the IP's ([../st_usart/README.md](../st_usart/README.md),
"Types and verbs"). What this header adds:

- `UartPins{tx, rx}` (two `PinSel`s), `uart_pins_valid`,
  `uart_pins_valid_single`.
- `UsartClock::pclk | pll2_q | pll3_q | hsi | csi | lse` (the selector
  codes), `usart_kernel_clock_offered(code)` (false for the two reserved
  codes), `usart_kernel_clock_hz<Clock>(code)` (a PLL output's rate the
  type's, 0 where it does not run it).
- `Stm32h5Usart`, the traits type: the instances, their lines and gates,
  the per-row feature table, the kernel clocks, the pads as
  `stm32h5/pin.hpp`'s `Pin`, `fifo_depth` 8, `copy_crossover` 8 (the
  run length from which a write is copied with `memcpy`, measured
  below), the GPDMA requests of table 142, the engines' levels (`high`
  receive, `low_weight_high` transmit) and `rx_request_restart` false.
- `Usart<n>`, `Lpuart<n>`; `UartOptions` (the IP's `StUartOptions` over
  this family), `uart_with_driver_enable`, `uart_half_duplex`; the tasks
  `Uart<n, pins, rx_size, tx_size, TxEngine, RxEngine, opts,
  Placement>` and `LpUart<...>`, `Rs485<...>`; the polled personalities
  `SyncHost`, `IrdaLink`, `AutoBaud`, `Smartcard` (the last and
  `SyncHost` on a full instance only).

## How to use it

The console, above. A line-oriented console is `util/line_reader.hpp`
over the same task: the vector posts the line reader an `RxActivity`
event when `isr()` reports bytes, the reader, an active object of its
own, drains the receive ring and assembles lines, and posts each line to
the program's consumer:

```cpp
using SerialLines = brio::LineReader<Serial, P, Console, 80>;   // P the platform, Console the consumer, 80 the longest line
extern "C" void USART1_IRQHandler() {
    if (Serial::isr()) {
        brio::post<SerialLines>(brio::RxActivity{});
    }
}
```

(an excerpt: `Serial` is the task above, `P` the platform
([platform.md](platform.md)), `Console` the program's active object
that receives the lines, `util/line_reader.hpp` the reader's contract
and the event it posts). A port on the HSI's kernel clock, whose rate
stays 32 MHz under every clock but an `hsi` one:

```cpp
constexpr brio::UartOptions on_hsi{.kernel_clock = brio::UsartClock::hsi};
using Link = brio::Uart<2, link_pins, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, on_hsi>;

if (!Link::init(clock, 9600)) { for (;;) {} }        // the divisor from the clock type's HSI rate
const uint32_t baud = Link::actual_baud(clock);      // the clock tag, not a rate: the HSI's is the type's
```

(an excerpt: `link_pins` are the program's pads, `clock` the clock
task's tag; compiled in the family fixture under `hsi` clocks at 64,
32, 16 and 8 MHz and under PLL1 from the HSI, not run on the bench). A port
on a PLL output names it the same way, and the type names the rate:

```cpp
using SysClock = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal,
                             brio::PllOutputs{.pll2_q = 60'000'000}>;
constexpr brio::UartOptions on_pll{.kernel_clock = brio::UsartClock::pll2_q};
using Fast = brio::Uart<3, link_pins, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, on_pll>;
// after SysClock::init(): Fast::init(clock, 1'000'000) - 60 kernel periods a bit
```

(an excerpt: `link_pins` are the program's pads and `clock` an object of
`SysClock`; `test_stm32h5_pll` letter c runs this port at 1 Mbaud).

A port on the GPDMA names its engines in the two slots and binds the
channels' vectors to `dma_isr()`; [dma.md](dma.md), "A serial port on the
GPDMA", is the complete example, and its bench findings the measured
cost (USART3 at 10 Mbaud, two receive interrupts a 512-byte lap, about
0.6 cycles a byte in the two vectors).

## Bench findings

`test_stm32h5_platform` (its console is this task; a suite is a test
program driven over the console, each of its tests named by a letter,
[README.md](README.md), "Build"), run fifteen times on each board (the STM32H562RGT6 and the STM32H562VGT6) at 115200 baud
from PLL1 at 250 MHz, every run green; and a line-oriented console
program over the excerpt above, on the STM32H562RGT6:

- **The console works both ways**: the console program answered its
  commands (a help text, the uptime, the LED on and off, the error
  counters), every error counter 0, the actual rate 115207 baud (BRR
  2170 at 250 MHz, 64 ppm above 115200); the suite's console carries
  its letters on both boards.
- **The cost of the transport** (letter s), the same on all thirty runs:
  256 bytes written through the task take **34 interrupts** - one per
  eight bytes, the transmit FIFO refilled whole each time it empties
  (32), plus the first and the drained edge - and **5237 cycles** in the
  interrupt body: **20 cycles a byte, 154 an entry**. At 115200 baud a
  byte is 86.8 us on the wire, 21700 cycles at 250 MHz, so the
  transmitter costs the core under 0.1 % at its full rate.
- **The wire time** is the divisor's: 256 frames of ten bits at BRR
  2170 are 5 555 200 cycles; the span from the first write to the
  drain's answer measured 5555358..5555382, 158..182 cycles (about
  0.7 us) more - the drain's own poll.
- **The copy crossover** (letter s), in cycles, identical on all thirty
  runs:

  | bytes | 4 | 8 | 32 | 64 |
  |---|---|---|---|---|
  | byte loop | 43 | 75 | 267 | 523 |
  | `memcpy` | 42 | 47 | 63 | 90 |

  The byte loop costs 8 cycles a byte. At 4 bytes the two tie, which
  the suite's rule (the first length at which `memcpy` is no slower)
  prints as the crossover; the traits' `copy_crossover` is 8, the first
  length at which `memcpy` leads by a clear margin (28 cycles) - a
  judgment, not the rule's output.
- **A port whose oscillator is off is mute, and does not start it**: with
  no test of the source in `init()`, USART3 on the HSI, the CSI or the LSE,
  the oscillator turned off first, sent nothing of eight bytes, and the
  oscillator's ready flag was still clear afterwards; turned on, the eight
  came back exact (three runs on each board). An I2C starts the CSI by
  itself ([i2c.md](i2c.md)); a USART does not. `init()` reads the
  source's ready flag and answers false (letter k of `test_stm32h5_pll`).

**USART2 between two STM32H562 boards** (`test_stm32h5_serial` against `usart_peer`,
each board in turn the one judged: `y` ten times in each orientation,
111 verdicts each run, and `z`, the link's pads and the instance, once
each, every run green). Each end times the other's frames on its own
crystal:

- **The two crystals' offset** at 1 Mbaud, three gapless runs of 40000
  frames: 0 ppm (once 1), each run within 3 ppm.
- **The rate ladder on the bus clock**, 9600 baud to 10 Mbaud (BRR 26042
  to 25 at 250 MHz, OVER16): each transmitter's rate on the far ruler is
  the divisor's - -12 ppm at 9600, +64 at 115200, +986 at 921600, 0 from
  1 Mbaud up - within each run's derived error, the far blast whole on
  the polled receiver, and 1024 frames whole through the interrupt
  receiver and through the receive engine at every rung. 12.5 and 15.625
  Mbaud are printed, not judged: whole every run.
- **The kernel clocks timed by the far crystal** (letter k), both ends
  asked for the rate the divisor actually gives: the HSI +2456 to +2954
  ppm on the STM32H562RGT6 and +389 to +935 on the STM32H562VGT6, the CSI
  +1890 to +3040 and +2594 to +3500, all inside DS14258's accuracy; the
  LSE at 1200 and 600 baud (BRR 27 and 55, the far end's prescaler at /4
  and /8, table 625's prescaler row) -67 and -57 ppm on both boards, one
  crystal within the two runs' errors. Asked for the nominal rate, the
  two LSE legs had read +72 and -56 ppm: the figures fit a span error of
  m / (frames - 1), m the part between the sender's actual rate and the
  receiver's set rate, and that residual, now a few hundred ppm with the
  actual rates asked of both ends, is charged in every kernel leg's
  bound. Its mechanism inside the receiver is not established.
- **The frame matrix** (letter f): the twelve formats - 8N1, 8E1, 8O1,
  7N1, 7E1, 7O1, 6E1, 9N1, 8N2, 8E2, 8N0.5, 8N1.5 - echoed byte-exact at
  115200 and at 1 Mbaud, and each frame's length on the wire timed by the
  far receiver against an 8N1 run: 0 ppm within 8.
- **A foreign sender's errors** (letter e): a foreign parity flagged PE
  on every frame with the data intact, a stop bit at 0 flagged FE, and
  the task dropping both, counting them and moving its skip epoch - an
  epoch never cleared, `init()` included, so the letter judges its move
  during the leg; ORE with the FIFO on keeping the first eight frames and
  with it off the first; a masked task counting its overrun; a far break
  one frame flagged FE with word 0, LIN's 11-bit detection on a 20-bit
  break and not on 10.25 bits, which the 10-bit detection takes; this
  end's break request one FE frame at the far receiver.
- **The idle line and the receiver time-out** (letter i), four far
  bursts at 115200 and at 1 Mbaud: one IDLE and one RTOF each, IDLE 9.97
  to 10.03 bit times after the last character, RTO 10 at 9.97 to 10.04
  and RTO 30 at 29.97 to 30.02.
- **A numbered stream at 10 Mbaud** (letter s): 65536 frames every one
  in its place through the interrupt receiver (16384 or 16385 entries of
  the USART's vector), through the receive engine (128 channel entries,
  one or two of the USART's), and through the engine again under
  thirteen GPDMA copies at its level (some 15640 blocks of 2 Kbytes, every
  word equal), no skip, no overrun.
- **The receive-integrity contract** (letter g): a consumer that stops
  eight times and a vector masked 300 us, on both receivers: every byte
  handed out in its place or after a move of the epoch, none off the
  stream unflagged, the stream's last byte after the last jump.
- **A program that arms a vector it does not bind hangs**: the first
  image of `usart_peer` bound no `USART1_IRQHandler`, and its first
  console print, which arms the transmit interrupt, entered the crt's
  default handler and spun there before a byte left the console.

### The receiver's deferred report (letter `E`, outside both all-keys)

ON A GAPLESS STREAM FROM A FASTER SENDER, THE STM32H523CE's USART2 NOW
AND THEN DEFERS ITS REPORT OF A CHARACTER from the end of its stop bit to
some 7/16 of a bit after the next start edge (6/16 under OVER8), in a
share of the frames that grows with the two rates' parting; with the
receiver faster, or the sender at two stop bits, never. It is the
block's, measured on this USART and the STM32G0B1CB's USART1 alike, and
stated once, with its table, at the IP stratum
([../st_usart/README.md](../st_usart/README.md), "The receiver's
deferred report"); the STM32H562's boards are not measured.

Letter `E` measures it here: the STM32G0B1CB's `usart_peer` blasts, and
one polled loop on this board stamps both the start bit's falling edge
on PA3 (read from IDR: the pad is sampled there in its alternate
function too, RM0481 13.3.10) and RXFNE (RXNE with the FIFO off), on the
cycle counter, each stamp trailing its event by one turn of the loop at
most (some 30 cycles, the release listing). Each leg first times the
sender's bit from its start edges, sets this receiver's divisor to that
bit times the ratio asked (RM0481 56.5.8), and prints the ratio it
measured: at 9600, 100 000 frames at the sender's bit, a thousandth and
three thousandths slower, and the same faster; 20 000 frames a leg at a
thousandth slower for the contrasts (every frame 0xFF; the sender alone
at 8N2; this receiver alone at 8N2; the FIFO off; OVER8, the
oversampling the link does not choose, there and at three thousandths);
4800, 19200 and 115200 at a thousandth slower.

So a program that stamps characters when RXFNE rises reads one now and
then up to half a bit late against the others, and a span between two
such stamps errs by as much. The suites take each end of a span as the
median of three stamps (`usart_link.hpp`'s `robust_span`), which one
deferred stamp does not move, and charge the half bit whole all the same
("THE BOUND A RATE ACROSS THE WIRE IS JUDGED WITHIN" in
`test_stm32h5_serial`'s header): two of three come deferred near parity
and once the two rates part by some 2000 ppm.

### The peer's engine (`usart_peer`, the instrument a far board's suite drives)

`stm32h5/src/apps/usart_peer.cpp` (firmware 0x0A02) serves the whole of
`usart_link.hpp`'s repertoire but the synchronous roles, standby and
`hold_pad`, its engine written from this chapter and RM0481's timer and
GPDMA chapters:

| the silicon's offer | in the peer |
|---|---|
| the 8-deep FIFOs (56.5.4) | USED: echo, sink and calibrate drain the receive FIFO polled, the ISR word read before each RDR and its flags cleared before the pop; send and blast keep the transmit FIFO topped up, gapless with no DMA |
| USART_PRESC (56.8.12) | USED below 3815 baud, where 250 MHz over the rate passes BRR's 16 bits: the smallest code whose divisor fits |
| OVER8 | for range alone, above 15.6 Mbaud or under the protocol's clk2x flag: it adds no resolution (56.5.7) |
| IrDA SIR (56.5.18) | IREN to 115200, PSC from the filter or the low-power pulse asked, the FIFO off; NO inversion - the ENDEC as the chapter draws it, so a DUT's TXINV and RXINV are what its letter judges |
| the address mark (56.5.10) | `send_mpcm`: nine-bit address frames and their data from the transmit FIFO |
| HDSEL (56.5.15) | `onewire` and `collide`: the single wire on PA2, open drain on its pull-up, PA3 dark |
| TIM2's CH3 and CH4 on PA2 and PA3 (AF1, DS14540 table 14) | USED: THE WAVEFORM ENGINE for bitbang, glitch, drive_rxd, collide and stage - the 32-bit counter at 250 MHz, toggle mode, the first compare by the CPU and every later one by GPDMA1 channel 0 on the channel's own request (RM0481 table 142: 74 and 75) from a table of ABSOLUTE compares, the CPU counting the pad's transitions meanwhile |
| the plain break | brk and autobaud_tx's: one low span on the pad's GPIO, timed on the cycle counter |

The engine's floor is the GPDMA's turn, measured by the peer's console
command `4` on the STM32H523CE: two edges 14 cycles apart play, 12 apart
stall the channel - a compare written behind the counter never matches -
every run alike; the peer keeps 28 cycles (112 ns, a ninth of a bit at 1
Mbaud). Its deadlines are folded milliseconds of the cycle counter, so
an action outlasts the counter's 17 s (the STM32G0's five-minute stream
of letter `7`), and its receive window's idle turn - twelve
instructions, one APB load - stamps a frame within 40 cycles.

**Against the STM32G0B1CB** (`test_stm32_serial`'s second all-key `t`
on that board, the H523's `usart_peer` its instrument, and `y` here
against the STM32G0's `usart_peer`, 113 verdicts, twenty runs green; the
bounds derived for each partner in the suites): what no pair of two STM32H5
boards could measure - a FOREIGN receiver and sender, a divisor lattice
of 64 MHz over a whole number against this one's 250 MHz (the rungs
where they meet: 2, 3.05 and 6.4 Mbaud, 8 Mbaud the far receiver's
ceiling, printed), a far time base that is an RC oscillator tracked
against a 32.768 kHz crystal (the offset of this board's 8 MHz crystal
against that LSE measured at every entry), the LSE kernel legs at 1200
and 600 baud read by a ruler whose window is two seconds (both legs held
to 1.94 s against it, their runs' errors 2 and 3 % wider than against an
STM32H5 peer), and this end's IrDA, RS-485 and wake-up letters' far end: those run on
the STM32G0 side, with this board's peer the far ENDEC, sender and
staged line.

## Not covered yet

Driver gaps:

- **The wake from Stop**: born with its first user, a program that
  wakes a Stop on a received byte (the Stop is [pwr.md](pwr.md)'s).
- **The vector the task needs, stated in the image**: the task enables
  its USART's line itself, so a program that does not bind the vector
  spins in the crt's default handler at its first transfer (Bench
  findings, the peer that hung). No driver of this stratum states its
  lines (`util/vector_need.hpp`) and the family's recipe runs no vector
  needs guard ([../design/overview.md](../design/overview.md)); with both,
  such an image would be refused at its link.

Implemented but not bench-verified:

- **The rungs past the STM32G0 partner's ceiling**: against the
  STM32G0B1CB the rate ladder stops at 8 Mbaud, printed (its receiver's
  64 MHz / 8), and letter `s`'s numbered stream at 10 Mbaud is not run;
  both are measured against an STM32H5 partner alone.
- **The peer's refusals**: `usart_peer` refuses the synchronous roles (no
  CK wire between the boards), the multiprocessor-mute and inverted-clock
  flags, standby and hold_pad; a far suite's letters that need them
  print a skip with the reason.

- **A character of fewer than eight data bits, without its parity bit.**
  M counts the parity bit and the parity bit takes the word's most
  significant position (the chapter's parity control and its table of
  frame formats), so a 7E1 character - `UartBits::eight` with parity -
  carries it as bit 7 of the byte RDR gives: the task's interrupt
  receiver hands on the format's data bits alone (`uart_data_mask()`, a
  mask `init()` keeps), and a task with a receive engine, whose channel
  moves the byte whole, refuses a format of fewer than eight data bits
  with a parity at `init()`, nothing touched; 7N1 runs on the engine,
  RDR's register description naming the parity bit alone in the word's
  most significant position - that the bit above a seven-bit word reads
  zero is that reading, unmeasured, no letter bringing an engined task
  up in 7N1. `IrdaLink` masks its received byte the same way. Letter `e` sends sixteen 7E1
  frames of 0x5B, whose parity bit is a one, first polled through the
  resource, the first and the last raw word judged 0xDB, then into the
  task, every byte judged as sent; its runs would measure it.

- **Every instance but USART1, USART2 and USART3, and every personality
  but the asynchronous task and the half-duplex wire**: the other nine
  USART/UART instances and LPUART1; RS-485, the synchronous master,
  IrDA, auto-baud, smartcard. Compiled in the family fixtures over every
  H5 header, not run on these boards (USART3's half-duplex wire on PB10
  runs in `test_stm32h5_dma` and `test_stm32h5_pll`; every instance but
  USART1 and USART3 raises its transmit DMA request on table 142's number,
  `test_stm32h5_dma` letter r, [dma.md](dma.md)); a suite with a second
  board (or a loop between two instances) would measure them, as the
  STM32G0's serial suite does there.

