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
no DMA engine, the default options); `serial` is the empty tag object
`print` takes; the handler is the vector's, under ST's name; `isr()`'s
result says whether bytes arrived, which only a line reader needs.

What decides correctness even there: `init()` after the clock task's,
since the divisor is computed from the rate the clock type claims, and
a port initialized while the chip still runs at its 32 MHz reset rate
speaks at an eighth of the rate asked; the pads' alternate-function
numbers; the vector bound to `isr()`. `print()` waits while the
transmit ring is full, so a program that prints into a port whose
`init()` failed never returns - the example checks.

## Documents of record

RM0481 Rev 6 ch. 56 (USART/UART: 56.4 the instance implementation,
tables 624 and 625) and ch. 57 (LPUART), 11.8.29 to 11.8.32 (the clock
gates), 11.8.40 to 11.8.42 (the kernel-clock selectors); DS14258 Rev 6
tables 15 and 16 (the alternate functions); ES0565 Rev 9 2.16.1 to
2.16.5 and 2.17.1 to 2.17.2 (below). The section-by-section comparison
with the STM32G0's chapters that the factoring rests on is
[../st_usart/README.md](../st_usart/README.md)'s. Driver:
`stm32h5/usart.hpp` (`UartPins`, `UsartClock`, `Stm32h5Usart`,
`Usart<n>`, `Uart`, `UartOptions`, `Rs485`, `SyncHost`, `IrdaLink`,
`AutoBaud`, `Smartcard`, `Lpuart<n>`, `LpUart`), over the reserve's
`usart_present`, `usart_base`, `usart_irq`, `usart_is_full`,
`usart_bus_clock`, `usart_clock_select` and their `lpuart_` twins
(`stm32h5/device_tables.hpp`). The reference suite is
`test_stm32h5_platform`, whose console is this task and whose letter s
measures it.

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
and follows a rate change; the HSI's kernel clock is the HSI after its
divider (32 MHz for every clock but an `hsi` one), the CSI 4 MHz, the
LSE 32768 Hz. **PLL2 and PLL3 are refused** (`Uart` and `LpUart` do not
compile with them): the clock task does not run them.

**The clock gates**: USART1 on APB2, LPUART1 on APB3, UART9 and UART12
on APB1's high register (RCC_APB1HENR), the other nine on its low one.

The silicon's offer, each item used or declined (the block's own
features - the FIFO thresholds, the receiver time-out, the error flags
and their clears - are used as the IP's page says):

| feature | | why |
|---|---|---|
| the FIFOs and their thresholds | used | the task refills the transmit FIFO from its threshold and drains the receive one with the time-out; measured below |
| the bus clock as kernel clock | used, the default | it follows the clock task's rate |
| the HSI, CSI and LSE kernel clocks | offered (`UartOptions::kernel_clock`) | fixed rates for a port that must not move with the system clock; the LSE for a low-power LPUART link |
| PLL2 and PLL3 kernel clocks | refused | the clock task does not run them |
| the DMA requests (GPDMA) | declined for now | the GPDMA chapter is this stratum's next phase; every engine slot is `NoDmaEngine` |
| the wake from Stop | declined for now | the EXTI lines (25 to 37, RM0481 table 157) and the power modes are the next phase; no instance states its wake line |
| the autonomous mode | absent | the STM32H562's USART has no AUTOCR |
| the identification registers (HWCFGR1/2, VERR, IPIDR, SIDR) | not read | they describe the block's synthesis, which the traits state from the manual |

ES0565, each with what it means here: 2.16.1 (revisions Z, X and W) - a
glitch inside a stop bit may corrupt a received byte, with no
workaround; the noise flag is what such a line shows, and the task
counts it. 2.16.2 and 2.17.1 - a USART or LPUART does not raise its DMA
requests after DMAT is cleared and set again; no engine runs here yet,
and the IP sets DMAT once. 2.16.4 - clearing ABREN may corrupt a byte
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
  codes), `usart_kernel_clock_hz<Clock>(code)`.
- `Stm32h5Usart`, the traits type: the instances, their lines and gates,
  the per-row feature table, the kernel clocks, the pads as
  `stm32h5/pin.hpp`'s `Pin`, `fifo_depth` 8, `copy_crossover` 8 (the
  run length from which a write is copied with `memcpy`, measured
  below).
- `Usart<n>`, `Lpuart<n>`; `UartOptions` (the IP's `StUartOptions` over
  this family), `uart_with_driver_enable`, `uart_half_duplex`; the tasks
  `Uart<n, pins, rx_size, tx_size, TxEngine, RxEngine, opts,
  Placement>` and `LpUart<...>`, `Rs485<...>`; the polled personalities
  `SyncHost`, `IrdaLink`, `AutoBaud`, `Smartcard` (the last and
  `SyncHost` on a full instance only).

## How to use it

The console, above. A line-oriented console is `util/line_reader.hpp`
over the same task, posted from the vector when `isr()` reports bytes:

```cpp
using SerialLines = brio::LineReader<Serial, P, Console, 80>;   // P the platform, Console the consumer
extern "C" void USART1_IRQHandler() {
    if (Serial::isr()) {
        brio::post<SerialLines>(brio::RxActivity{});
    }
}
```

(an excerpt of the project's console app, `stm32h5/src/apps/console.cpp`,
whose Console active object consumes the lines). A port on a fixed
kernel clock, so that a later change of the system's rate does not move
its baud rate:

```cpp
constexpr brio::UartOptions on_hsi{.kernel_clock = brio::UsartClock::hsi};
using Link = brio::Uart<2, link_pins, 64, 256, brio::NoDmaEngine, brio::NoDmaEngine, on_hsi>;
```

(an illustration: `link_pins` are the program's pads; compiled in the
family fixture, not run on the bench).

## Bench findings

`test_stm32h5_platform` (its console is this task) and the console app,
on both boards at 115200 baud from PLL1 at 250 MHz, the platform suite run fifteen times on each board:

- **The console works both ways** under the console app: `HELP`,
  `UPTIME`, `LED ON`/`OFF` and `ERR` answered, every error counter 0,
  the actual rate 115207 baud (BRR 2170 at 250 MHz, 60 ppm above
  115200).
- **The cost of the transport** (letter s), the same on all thirty runs:
  256 bytes written through the task take **34 interrupts** - one per
  eight bytes, the transmit FIFO refilled whole each time it empties
  (32), plus the first and the drained edge - and **5237 cycles** in the
  interrupt body: **20 cycles a byte, 154 an entry**. At 115200 baud a
  byte is 86.8 us on the wire, 21700 cycles at 250 MHz, so the
  transmitter costs the core under 0.1 % at its full rate.
- **The wire time** is the divisor's: 256 frames at BRR 2170 are 5555217
  cycles; the span from the first write to the drain's answer measured
  5555358..5555382, 141..165 cycles (under 0.7 us) more - the drain's
  own poll.
- **The copy crossover** (letter s): a byte loop costs 8 cycles a byte
  (43 for 4 bytes, 523 for 64), the runtime's `memcpy` 42 for 4, 47 for
  8, 63 for 32, 90 for 64, so the traits' `copy_crossover` is 8 - the
  first length at which `memcpy` is clearly ahead.

## Not covered yet

Driver gaps:

- **DMA engines**: the GPDMA chapter is the stratum's next phase; until
  it lands every engine slot is `NoDmaEngine`. RM0481 56.5's note that
  DMAT and DMAR must not be cleared before the DMA's end of transfer
  meets the IP's receive-engine restart, and is that chapter's to
  answer.
- **The wake from Stop**: the EXTI and the power modes are the next
  phase.
- **PLL2 and PLL3 as kernel clocks**: the clock task does not run them.

Implemented but not bench-verified:

- **Every instance but USART1, LPUART1 included, and every personality
  but the asynchronous task** (RS-485, the synchronous master, IrDA,
  auto-baud, smartcard, the half-duplex wire, the fixed kernel clocks):
  compiled in the family fixtures over every H5 header, not run on these
  boards; a suite with a second board (or a loop between two instances)
  would measure them, as the STM32G0's serial suite does there.
