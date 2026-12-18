# GPIO - the ports and pins (STM32G4)

This document is for a programmer who drives an STM32G4's pins: which
pins a build may name, what each pin type does, which pads are not plain
GPIOs out of reset, and what the stratum does about each. A pin is a
type, `Pin<'C', 6>`, whose verbs are one store each; whether the pad
exists on the package the build names is decided when the program
compiles.

```cpp
#include "stm32g4/pin.hpp"

using Led = brio::Pin<'C', 6>;     // the WeAct board's LED, lit high

void led_on() {
    Led::output();   // the port's clock gate and MODER, once
    Led::set();      // one BSRR store
}
```

## Documents of record

- RM0440 Rev 9, chapter 9 (GPIO): 9.3.1 (the reset state, the debug
  pads), 9.4.1 to 9.4.11 (the registers), 7.4.15 (RCC_AHB2ENR, the ports'
  clock gates); 46.4.6 and 47.4.3 (the UCPD's dead-battery pull-downs,
  PB4 the JTAG's NJTRST), 6.4.3 (PWR_CR3.UCPD1_DBDIS).
- DS12288 Rev 6: table 12 (the pinout of every package, note 6 for the
  dead-battery pads), table 13 (the alternate functions), table 56 (the
  output speeds).
- ES0430 Rev 10: 2.2.8 (transitions on PC13 disturb the LSE).

## What the silicon does

- **Ports A to G** on every G4 header (`port_exists()`), each with its
  clock gate in RCC_AHB2ENR, off at reset: the first verb that
  configures a pin turns it on (`Port::clock()`), with a read-back.
- **Set and clear without a read**: BSRR and BRR (9.4.7, 9.4.11), so
  `set()`, `clear()` and an output's level touch nothing else of the
  port and need no critical section. `toggle()` is a read of ODR and one
  BSRR store.
- **Four modes, four speeds, three pulls, sixteen alternate functions**
  (9.4.1 to 9.4.10), each a field of its own register; a mode change is
  a read-modify-write of MODER (and of OTYPER, OSPEEDR, PUPDR and AFR as
  the change needs) with NO mask around it, since none of those registers
  has set and clear twins. Two contexts configuring pins of one port at
  once can lose a field, so a program configures pins from its setup and
  from an active object's handler (a component of a brio program with
  its own event queue, served one event at a time by the kernel), never
  from an interrupt handler that may interrupt another configuring call.
- **The packages** (DS12288 table 12, the totals of its table 2): the
  UFQFPN48 bonds 42 GPIO pads (ports A and B whole, PC4, PC6, PC10, PC11,
  PC13 to PC15, PF0, PF1, PG10), the LQFP48 38 (no PC4, PC6, PC10 or
  PC11), the LQFP64 52, the LQFP80 66, the WLCSP81 67, the LQFP100 and
  TFBGA100 86, the UFBGA121 102, the LQFP128 107. The two 48-pin
  packages differ, so a 48-pin build names which
  (`BRIO_STM32G4_PACKAGE_UFQFPN`); a pad the package does not bond is a
  compile error. The pads read are the STM32G474's: a package named for
  another part is refused, and a build that names none is checked by
  port alone.
- **The alternate functions** are a table of the data sheet (table 13),
  which the device header does not carry: a pin's function number is
  the program's, and the bench is its check.

### The pads that are not plain GPIOs out of reset

| pad | what it is at reset | what the stratum does |
|---|---|---|
| PA13, PA14 | SWDIO, SWCLK (AF0, pulls, 9.3.1) | nothing: the debug port stays; a program that takes them loses the probe |
| PA15, PB3 | JTDI, JTDO (AF0) | nothing; free to configure |
| PB4 | NJTRST (AF0, pull-up) and UCPD1_CC2: a 5.1 kOhm pull-down armed by a HIGH level on PA10 (UCPD1_DBCC2) | `ucpd_dead_battery(false)` releases it (PWR_CR3.UCPD1_DBDIS, 6.4.3), once, before the program relies on the pad's level |
| PB6 | UCPD1_CC1: the same pull-down, armed by a high level on PA9 (UCPD1_DBCC1) | the same call |
| PB8 | BOOT0 at reset when FLASH_OPTR.nSWBOOT0 is set | nothing; on the WeAct board a key with 10 kOhm to ground |
| PG10 | NRST unless FLASH_OPTR.NRST_MODE makes it a GPIO | nothing: the bench chip's option bytes keep it NRST |
| PF0, PF1 | the HSE's pads when it runs | the clock task takes them |
| PC14, PC15 | the LSE's pads when it runs | the clock task takes them |
| PC13 | a plain GPIO, but its transitions disturb the LSE (ES0430 2.2.8) | stated: no test measuring against the LSE drives PC13 or asks for the key |

PA9 and PA10 are USART1's pads (AF7) as well as the dead-battery
commands: a UART's idle line, high, is enough to arm the pull-down on
PB6 or PB4. Nothing in the stratum sets UCPD1_DBDIS on its own: it is a
power-domain bit a UCPD driver will own (46.4.6 programs the UCPD before
setting it), and no such driver exists yet; `ucpd_dead_battery()` lives
in `pin.hpp` because its subject is the pad. On the G411 and G414
headers the bit does not exist and the call answers false.

## Types and verbs

| name | what it is |
|---|---|
| `Port<L>` | the port's clock gate and its whole-mask stores |
| `Pin<L, n>` | `output()`, `output(level)`, `input(pull)`, `analog()`, `function(fn, config)`, `pull()`, `release()`, `set()`, `clear()`, `toggle()`, `read()` |
| `PinMode`, `PinPull`, `PinSpeed`, `PinFunction`, `PinConfig` | the vocabulary of 9.4 |
| `PinSel` | a pad named by value (port, pin, function), what a driver takes |
| `ucpd_dead_battery(on)` | the dead-battery pull-downs on PB4 and PB6, released with `false` |
| `port_exists()`, `pad_bonded()`, `package_port_pads()` | the reserve: `stm32g4/device_tables.hpp`, the one file that reads the device header's macros and states what each part and package has, as constants the drivers ask |

Refused at compile time, each with a negative: a port the header does
not declare, a pad the named package does not bond (PC0 on either 48-pin
package, PC6 on the LQFP48, port E on the LQFP64), a package of a part
whose data sheet was not read, a 48-pin build that does not say which
pinout, a pin count no package has.

## How to use it

Name pads in the board file (`boards/g474ce/board.hpp`) and take them
from there. A program that uses PB4 or PB6 calls
`brio::ucpd_dead_battery(false)` once at boot. A program that keeps the
LSE as a reference leaves PC13 alone while it measures.

## Bench findings

On the WeAct STM32G474CEU6 board: `blink` drives PC6, read back over the
debug port with the core halted between samples (MODER bit 13:12 = 01,
ODR bit 6 alternating across samples taken 150 ms apart). The
non-plain pads above are stated from the documents; none has a test of
its own in the platform's bench suite.

## Not covered yet

Driver gaps:

- **An EXTI driver**, and the SYSCFG multiplexer it needs: born with its
  first user.
- **The pads' alternate-function table**: a function number is the
  program's, unchecked by the build, as no header symbol carries it.
- **The pads of every package but the STM32G474's**: a build for
  another part is checked by port alone, until a board carries one.

Implemented but not bench-verified:

- **The dead-battery pull-down and its release**: a test that drives
  PA10 high and reads PB4's pull would measure it; on the pair PA10 is
  the far board's TX.
- **Every pad but PC6, the four speeds, the pulls**: no pin-waving tool
  or pin suite exists on this stratum; one with a jumper between two
  pads would measure them.
