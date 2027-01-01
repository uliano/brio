# GPIO - the ports and pins (STM32F4)

The STM32F4's GPIO is version 2 of ST's block, and its driver and its document
are the version's: **read [../st/gpio_v2.md](../st/gpio_v2.md) first**, for the
types and verbs, which context may call what, the examples and the costs. This
page holds what the STM32F4 decides around the block: which ports a part has,
their clocks, and what a pad is out of a reset.

The smallest use, the LED, the user button and the console's transmit pad of
the STM32F429I-DISC1:

```cpp
#include "stm32f4/pin.hpp"

using Led = brio::Pin<'G', 13>;              // LD3
Led::output();                               // push-pull, low speed, no pull
Led::toggle();
using Button = brio::Pin<'A', 0>;            // B1
Button::input(brio::PinPull::down);          // the board pulls it up when pressed
using Tx = brio::Pin<'A', 9>;                // USART1_TX
Tx::function(brio::PinFunction::af7, {.speed = brio::PinSpeed::high});
```

## Documents of record

RM0090 Rev 22 ch. 8 (RM0390 Rev 6 ch. 7 and RM0383
Rev 4 ch. 8 are its twins), the datasheets' alternate-function tables
(DocID024030 Rev 10 table 12 for the F429, DS10693 Rev 11 table 11 for
the F446, DS10314 Rev 8 table 9 for the F411) for what AFn means on a
pad, and the errata's 2.2.7 for the enable readback; ES0287 2.2.13 and
2.2.14 (PB5's and PA0's input-voltage limits in Standby) are pad facts
of the F411 no verb here can guard.

Code: `stm32f4/pin.hpp`, the chip's table (`Stm32f4Gpio`) and the names, over
`gpio_port_base`, `gpio_port_present` and `gpio_port_clock_mask` of
`stm32f4/device_tables.hpp`. The family fixture is `test/family_stm32f4/pin.cpp`
with the negatives that refuse a port the header has not got and a seventeenth
pin. Test suite: the version's, `test_st_gpio_v2`, which no STM32F4 has run.

## What this family has of its own

**No BRR.** A pin is cleared through BSRR's upper half (RM0090 8.4.7): still one
store, still atomic against a handler that drives another pin of the port.

**The port's clock** is RCC_AHB1ENR's GPIOxEN (7.3.10), off at reset: with it
clear every register of the port reads as zero and ignores writes, silently. The
read-back that follows the enable is what the errata's 2.2.7 asks for.

**A pad comes out of a reset as a floating input, not analog** (8.4.1: MODER
resets to 0 on every pin but PA13, PA14, PA15, PB3 and PB4, the debug port's,
which come up in their alternate function with pulls). So a pad nothing
configures floats, and `release()`, which parks a pad in analog, the
lowest-power state (8.3.12), does not give back the state it came up in.

**No Type-C pull-down.** No part of the family has a UCPD.

**Two rows of the alternate function tables every console needs**: USART1 to
USART3 are AF7, UART4, UART5, UART7, UART8 and USART6 are AF8.

**The output driver's four slew classes** are about 2, 25, 50 and 100 MHz per
the data sheets' I/O characteristics, load and supply dependent; `low` is the
reset value of every pin but the debug port's, and the console's TX runs at it.

**Which ports exist is a bonding fact the header states**: A, B, C and
H on every part; D from the 64-pin F412 up and on every F401/F411; E
from the 100-pin bondings and again on every F401/F411; F and G on the
F405 class, the F412Zx, the F413/F423 and the F446; I on the F405
class and the big packages; J and K on the F42x/F43x and F469/F479
alone. Which pins of a present port a package bonds is finer than that
and stays open.

**There is no pin interrupt in GPIO**: edge and level senses are the EXTI's
(RM0090 ch. 12), through SYSCFG's multiplexer ([exti.md](exti.md)).

## Bench findings

- LD3 on PG13 (DISC1), LD2 on PA5 (Nucleo-F446RE) and the PC13 LED of
  the black pill blink under the blink app's time events and answer
  the console's `LED ON|OFF|TOG`; the black pill's LED lights when the
  pin is LOW (the LED hangs from 3.3 V).
- The console pads PA9/PA10 at AF7 on the two USART1 boards and PA2/PA3
  at AF7 on the Nucleo: MODER 10 and AFRH nibbles 7 read back over SWD
  (GPIOA MODER 0xA8280000 with the debug pads' 10s beside them, AFR[1]
  0x770), and the consoles run byte-exact - the AF numbers the
  datasheets give are the ones the silicon takes.
- The RX pad's pull-up: an unconnected RX (the black pill before its
  wires were crossed right) read idle, no framing noise, zero received.
- The pulls, open drain, analog mode, `PinSet` and a toggle of two pins at once
  are measured on the STM32F446RE: [../st/gpio_v2.md](../st/gpio_v2.md), "Bench
  findings".
- `PinRef` from a bus event: the SPI host's Request carries its select
  and its D/C line as `PinRef`s, and `test_st_spi_v2` drives both
  through them ([spi.md](spi.md)).

## Not covered yet

The driver's own gaps are on the version's page
([../st/gpio_v2.md](../st/gpio_v2.md), "Not covered yet"). This family's:

Driver gaps:

- A per-package table of bonded pads: the header states ports, not pins, and the
  data sheets' pin tables are not carried as data. A Pin on an unbonded pad
  compiles, and configures a register nobody wired.
- The compensation cell (SYSCFG_CMPCR, for I/Os toggling at 50 MHz and
  above at 3.3 V - RM0090 9.2.6): nothing here toggles that fast yet.

Implemented but not bench-verified:

- The version's suite, on any STM32F4. One jumper runs it on the black pill
  (PA4 to PB12, the net `nss`) and on the Nucleo-F446RE (PA10 to PC10, the net
  `rx_tx`), both in the boards' tables of wires (`test/st/nets_stm32f4.hpp`); the
  two discovery boards have no net it could use.
- `PinSpeed` above `low` - the SPI's and the USART's pads run at `high` and
  `very_high` on the desk's link ([spi.md](spi.md)), and what a class changes is
  the edge's slope, which nothing here can see (a scope on a pad would).
