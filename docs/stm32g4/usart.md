# USART, UART and LPUART (STM32G4)

This document is for a programmer who needs a serial port on an STM32G4:
a console to print to, a line-oriented link, a byte transport to
another chip. The block is version 4 of ST's USART, with the low-power UART
that comes with it, and their drivers and documents are the version's: **read
[../st/usart_v4.md](../st/usart_v4.md) first**, and
[../st/lpuart_v4.md](../st/lpuart_v4.md) for the LPUART, for what the silicon
does, the types and verbs, the options and the suite that judges them. This
page holds what the STM32G4 decides around the block - the instances, their
clock gates and kernel clocks, their DMA requests - and what was measured on
it.

The console of the WeAct board, USART2 on PA2/PA3 at AF7 (DS12288
table 13), the pads the board file names:

```cpp
#include "board.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/usart.hpp"
#include "util/print.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;
constexpr brio::UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = brio::Uart<board::console_usart, console_pins>;
constexpr Serial serial;

extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }

int main() {
    if (!SysClock::init() || !Serial::init(clock, 115200)) { for (;;) {} }
    brio::enable_interrupts();
    brio::print(serial, "hello", brio::crlf);
    for (;;) {}
}
```

`Serial::init()` turns the instance's clock gate on, resets it, selects
its kernel clock, writes the divisor for the clock's rate and arms the
receive interrupt; `print()` writes into the transmit ring and returns
once the bytes are in it; the interrupt body moves bytes between the
rings and the FIFOs. Who may call what, and from where, is on the
version's page.

## Documents of record

- RM0440 Rev 9: chapter 40 (USART/UART; 40.4 and table 370 the
  instances' features, 40.8 the registers), chapter 41 (LPUART), 7.4.17
  to 7.4.19 (the clock gates), 7.4.26 (RCC_CCIPR, the kernel clock), 13.3.2
  and table 93 (the DMAMUX requests).
- DS12288 Rev 6: table 13 (the alternate functions), table 56 (the
  output speeds).
- ES0430 Rev 10: 2.16.1 to 2.16.4 (USART) and 2.17.1 (LPUART).

Code: `stm32g4/usart.hpp`, the family's two tables of facts and the names, over
`stm32g4/device_tables.hpp`, which reads what each part has off its device
header. Family fixture: `test/family_stm32g4/usart.cpp` and the units that must
not compile, under `brio check stm32g4`. Test suite: the version's,
`test_st_usart_v4`, which no board has run
([../st/usart_v4.md](../st/usart_v4.md), "The suite"); it joins USART3 to
USART1, on the nets `tx_rx`, `rx_tx` and `cts_rts` of the board's table
(`test/st/nets_stm32g4.hpp`).

## What the silicon does

The inventory of what bears on the transport's cost, each item used or
declined:

- **The instances** (table 370): USART1, 2 and 3 full; UART4 and 5
  basic (no synchronous or smartcard mode); LPUART1 low-power (no IrDA,
  LIN, receiver time-out, Modbus or auto-baud). Which a part has is its
  device header's: the STM32G474 has all six, the G431 no UART5, the
  G411 no USART3 and no UART5, the GBK1CB no UART4 or 5. An instance the
  header does not declare does not compile.
- **The FIFOs**, eight characters each way on every instance (table
  370): USED. The transmit side refills at the FIFO's empty threshold,
  so an interrupt moves up to eight bytes.
- **The kernel clock** (7.4.26): two bits per instance in RCC_CCIPR,
  PCLK (the reset value), SYSCLK, the HSI16 or the LSE (`UsartClock`).
  PCLK and SYSCLK are HCLK at every rate of this stratum's clock task;
  the HSI16 and the LSE are the program's to keep running, and `init()`
  answers false, touching nothing, when the one it asks for is not
  ready. Under a dynamic clock ([clock.md](clock.md), "A dynamic clock")
  a task is one of the clock's users, refused at compile time when the
  clock's list leaves it out: on PCLK or SYSCLK it computes its divisor
  again at every switch (a disable, the new BRR, an enable, on an idle
  line - its `prepare()` answers busy while a byte is on its way); on the
  HSI16 or the LSE nothing moves, because no switch turns either off.
  `SyncHost`, `IrdaLink` and `Smartcard` have no `commit()` and are
  refused under a dynamic clock.
- **The prescaler** (USART_PRESC, every instance): offered.
- **DMA**: offered. `Uart`'s two engine slots take a `DmaTxEngine` and a
  `DmaRxEngine` of `stm32g4/dma.hpp` ([dma.md](dma.md)); empty, the default,
  the receive and transmit paths are the interrupt's. The requests (table
  93), receive and transmit: USART1 24 and 25, USART2 26 and 27, USART3 28
  and 29, UART4 30 and 31, UART5 32 and 33, LPUART1 34 and 35.
- **The wake from Stop**: declined, the stratum has no Stop.
- **The errata** (ES0430): 2.16.2, a glitch on RX in the second half of
  a stop bit may corrupt the byte (a clean line is the board's
  business); 2.16.3, clearing ABREN may corrupt a byte (`AutoBaud`'s);
  2.16.4, NE set with ONEBIT; 2.16.1, TC early in SPI slave mode (no
  slave mode here); 2.17.1, the LPUART's transmitter with a kernel clock
  between three and four times the baud rate (a rate for `LpUart` to
  avoid).

## The names

`stm32g4/usart.hpp` gives the version's templates the names a program writes -
`Usart<n>`, `Uart<n, pins, ...>`, `Lpuart<1>`, `LpUart<1, pins, ...>`, `Rs485`,
`SyncHost`, `IrdaLink`, `AutoBaud`, `Smartcard`, `UartOptions` - with this
family's vocabulary in them: the pads `UartPins`, the kernel clock
`UsartClock`. Refused at compile time, each with a unit that proves it: an
instance the device header does not declare, TX and RX on one pad.

## Bench findings

Measured by `test_stm32g4_platform` - the platform's bench suite, a menu
of single-letter tests over the console, each a LETTER - with its letter
s, on the STM32G474CEU6, the
console at 115200 on PCLK1 = HCLK = 170 MHz (BRR 1476, an actual rate of
115176 baud), twenty runs of `z`, every one green:

- **256 bytes written through the task: 34 interrupts, 23 cycles a byte
  in the interrupt body, 174 an entry.** 34 is the derived figure: one
  entry for every eight bytes the FIFO takes, one where the threshold's
  interrupt is armed with the FIFO already empty, one at the end that
  finds the ring empty.
- The span from the first write to the drain is the frames' own time at
  the actual baud to within 201 cycles in forty spans (3,778,735 to
  3,778,761 against 3,778,560; the letter's bound is one bit short to one
  frame long), so the wire never waits on the core.
- **The console following a dynamic clock's switch** (`test_stm32g4_clock`,
  twenty runs of `z`): at each of six rates its divisor the rate asks for
  115200 and a line printed at it (letter c); `set_baud()` answering busy
  under a line and done on the idle wire, the tail from the dry ring 693
  us against a derived 1016 (letter u); a round waiting for the line on
  its way out, then switching (letter v).
- The console of every program of the project that has one answers at
  115200 over the WeAct MiniDebug's virtual COM port.

## Not covered yet

Driver gaps:

- **The wake from Stop**: no Stop on this stratum yet.
- **`SyncHost`, `IrdaLink` and `Smartcard` under a dynamic clock**: none
  follows a switch (no `commit()`), so each is refused; each is born a
  user with the first program that moves the rate under one.
- **The pads' alternate-function numbers**: the data sheet's, unchecked
  by the build.

Implemented but not bench-verified:

- **Every instance but USART2, every personality, the LPUART, the HSI16
  and LSE kernel clocks, the prescaler**: compiled on every header, not
  run; the version's suite on this chip would judge them.
- **This driver's present form**: "Bench findings" was measured before the
  registers were described and the suite written.
- **The receive engine's kick** is stated for this family
  (`rx_request_restart`) because its DMA controller and DMAMUX are the
  STM32G0's; whether its receive FIFO wedges behind a starved channel is not
  measured.
- **The receive side's cost under a stream**: the letters that send a
  stream to the board need a peer.
- **`copy_crossover`**, the run length from which the transport copies
  with `memcpy`, set to 8 and not measured on this core; a letter timing
  a byte loop against `memcpy` would measure it.
