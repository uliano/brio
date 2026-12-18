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
| PB4 | NJTRST (AF0, pull-up) and UCPD1_CC2: a 5.1 kOhm pull-down armed by a HIGH level on PA10 (UCPD1_DBCC2) | every verb that configures it sets PWR_CR3.UCPD1_DBDIS (6.4.3) first, which releases the pull-down; a program debugged over JTAG rather than SWD leaves PB4 to the debug port and calls `ucpd_dead_battery(false)` at boot, since with PA10 high the pull-down holds NJTRST low (47.4.3) |
| PB6 | UCPD1_CC1: the same pull-down, armed by a high level on PA9 (UCPD1_DBCC1) | the same |
| PB8 | BOOT0 at reset when FLASH_OPTR.nSWBOOT0 is set | nothing; on the WeAct board a key with 10 kOhm to ground |
| PG10 | NRST unless FLASH_OPTR.NRST_MODE makes it a GPIO | nothing: the bench chip's option bytes keep it NRST |
| PF0, PF1 | the HSE's pads when it runs | the clock task takes them |
| PC14, PC15 | the LSE's pads when it runs | the clock task takes them |
| PC13 | a plain GPIO, but its transitions disturb the LSE (ES0430 2.2.8) | stated: no test measuring against the LSE drives PC13 or asks for the key |

PA9 and PA10 are USART1's pads (AF7) as well as the dead-battery
commands: a UART's idle line, high, is enough to arm the pull-down on
PB6 or PB4.

**The verbs that configure PB4 or PB6 release the pull-down.** This
stratum has no UCPD driver, so `output()`, `output(level)`, `input()`,
`analog()`, `function()`, `release()` and `pull()` on either pad, and
`Port<'B'>::configure_mask()` and `PinSet::configure()` for a mask that
names one, see that UCPD1_DBDIS stands first: PWR's registers cannot
be read with its clock gate shut (7.2.17), so the release reads
RCC_APB1ENR1.PWREN and, where it stands, the bit, and writes nothing
when both stand; otherwise it opens the gate (`Pwr::clock_on()`, a
read-modify-write of RCC_APB1ENR1 and its read-back) and sets the bit
by one read-modify-write of PWR_CR3. So the first configuring verb on
either pad writes the two registers, and every later one writes none:
in the release listing a call to a shared body of ten instructions,
two loads of peripheral registers and two branches, against some twenty
instructions, five loads and two stores the first time. The rule that
makes that safe: the first configuring verb on PB4 or PB6 is made in
main context, as every driver's `init()` makes it, and so is
`ucpd_dead_battery()`; a handler's first release can cut a main-context
read-modify-write of RCC_APB1ENR1 or PWR_CR3 (`stm32g4/pin.hpp`, the
header comment, says what each race loses). This is configuration,
never an operation: `set()`, `clear()`, `toggle()` and `read()` never
touch it. For a `Pin`, the form every
driver's pad takes, the choice is made when the program compiles
(`Pin<L, n>::dead_battery`): a verb on any other pad carries no code for
it. The mask form tests its mask when it runs on port B alone, a test
and a branch that fold away where the call is inlined with a constant
mask. The bit acts on both pads, so configuring one releases the other.
A pad no verb configures keeps its reset state, pull-down included, as
every other pad does. The bit is read-write and a system reset clears
it (6.4.3: reset value 0x0000 8000; a Standby exit and RCC's PWRRST
leave it), so the release is made anew by each program's set-up, and `ucpd_dead_battery(true)` gives the pull-downs back
until a verb configures one of the pads again. `ucpd_dead_battery(false)`
releases them without configuring a pad. On the G411 and G414 headers
the bit does not exist: no verb carries the release and the call answers
false.

### A board powered from its Type-C port resets in a loop

The dead-battery pull-down is the Rd of a USB Type-C sink: the resistor
on a CC line that tells a source to turn VBUS on. The chip shows it on a
CC pad while that pad's arming pad is high, so a board designer who
wants the chip to be its own sink before any program runs ties each CC
line to its CC pad AND to its arming pad - PB6 with PA9 (UCPD1_DBCC1),
PB4 with PA10 (UCPD1_DBCC2) (DS12288 table 12, note 6; RM0440 46.4.6).
On such a board:

- A pad nobody configures keeps the pull-down, so a board powered from
  that port keeps its supply while its program leaves the block's pads
  alone.
- Configuring ANY pad of the block releases the pull-down of the WHOLE
  block, PB4 and PB6 (UCPD1, the one instance): a `Pin` verb,
  `Port<'B'>::configure_mask()` or `PinSet::configure()` with a mask
  naming the pad, or `ucpd_dead_battery(false)`.
- The source then sees a detach and removes VBUS: the board loses its
  supply, comes back with the bit cleared by the reset, and the program
  configures the pad again.

Two ways a board gets there: a board with ONE CC line (a captive cable
or a plug in place of a receptacle) wired to one CC pad, whose program
uses the block's other pad - PB4 as SPI1's MISO with PB6 on the CC line;
and a wrong pad number in a program. THE SYMPTOM: the board resets in a
loop when it is powered from its Type-C port, and runs normally when it
is powered from the probe or a bench supply.

What a program can do on this family: `ucpd_dead_battery(true)` clears
UCPD1_DBDIS again, but by then the source may already have removed the
supply; it is no remedy. Neither pad carries an analog function (DS12288
table 12: no ADC channel, comparator or op-amp input, UCPD1_CC1 and
UCPD1_CC2 their only additional functions), so nothing in brio reads a
CC line, and a program has no reason to configure the pad its board
wires to one: a board with both CC lines on the block leaves both pads
unconfigured. On the one-line board above the block's other pad is
lost with it: configuring it cuts the supply the same way, and nothing
lets a program keep the pull-down while it uses that pad ("Not covered
yet"). The WeAct STM32G474CEU6 board is not exposed: its
receptacle's CC lines go to 5.1 kOhm resistors of their own, not to the
chip ([../boards/weact-g474ce.md](../boards/weact-g474ce.md)).

## Types and verbs

| name | what it is |
|---|---|
| `Port<L>` | the port's clock gate and its whole-mask stores, `configure_mask()`, `dead_battery_pads` (the port's pads that carry the Type-C pull-down on this part and package) |
| `Pin<L, n>` | `output()`, `output(level)`, `input(pull)`, `analog()`, `function(fn, config)`, `pull()`, `release()`, `set()`, `clear()`, `toggle()`, `read()`; `dead_battery` (whether its configuring verbs release the pull-down) |
| `PinMode`, `PinPull`, `PinSpeed`, `PinFunction`, `PinConfig` | the vocabulary of 9.4 |
| `PinSel` | a pad named by value (port, pin, function), what a driver takes |
| `ucpd_dead_battery(on)` | the dead-battery pull-downs on PB4 and PB6, released with `false` and given back with `true`, without configuring either pad |
| `port_exists()`, `pad_bonded()`, `package_port_pads()` | the reserve: `stm32g4/device_tables.hpp`, the one file that reads the device header's macros and states what each part and package has, as constants the drivers ask |

Refused at compile time, each with a negative: a port the header does
not declare, a pad the named package does not bond (PC0 on either 48-pin
package, PC6 on the LQFP48, port E on the LQFP64), a package of a part
whose data sheet was not read, a 48-pin build that does not say which
pinout, a pin count no package has.

## How to use it

Name pads in the board file (`boards/g474ce/board.hpp`) and take them
from there. A program that uses PB4 or PB6 configures them as any other
pad, and the verb releases the pull-down. A program that keeps the
LSE as a reference leaves PC13 alone while it measures.

## Bench findings

On the WeAct STM32G474CEU6 board: `blink` drives PC6, read back over the
debug port with the core halted between samples (MODER bit 13:12 = 01,
ODR bit 6 alternating across samples taken 150 ms apart.
`test_stm32g4_port` is this chapter's suite (a menu of single-letter
tests over the console). Its letter `t`, 20 runs of 20 on the
STM32G474CEU6: with PA9 driven high, PB6 under its pull-up fell LOW
within a microsecond each time `ucpd_dead_battery(true)` gave the
pull-downs back (8 rounds a run), and read HIGH again once the verb
configured it (8 of 8); every configuring verb on PB4 or PB6 set
UCPD1_DBDIS, and none on PB5 or PA9 did; a verb that does not release
leaves the bit clear and PB6 low, and the letter counts both. With the
bit standing, ten second verbs on PB6 or PB4 wrote neither PWR_CR3 nor
RCC_APB1ENR1: two DWT comparators watch the two words for writes, a
plain read of both raises neither, and the first verb after the
pull-downs are given back raises both - the watch's two controls, which
held in every run. The other non-plain pads above are stated from the
documents.

## Not covered yet

Driver gaps:

- **A UCPD driver.** No brio program can use USB Power Delivery on this
  stratum. The day a driver exists, it takes PB4 and PB6 through its own
  sequence - the UCPD programmed before UCPD1_DBDIS is set (46.4.6) - and
  a pad given both to it and to a pin verb is to be refused at compile
  time.
- **Keeping the pull-down while the block's other pad is used.** A board
  whose supply needs the chip's Rd on one CC pad while its program
  configures the other pad of the block has no way to say so: the verb
  releases the whole block (above, "A board powered from its Type-C port
  resets in a loop").
- **An EXTI driver**, and the SYSCFG multiplexer it needs: born with its
  first user.
- **The pads' alternate-function table**: a function number is the
  program's, unchecked by the build, as no header symbol carries it.
- **The pads of every package but the STM32G474's**: a build for
  another part is checked by port alone, until a board carries one.

Implemented but not bench-verified:

- **PB4's pull-down, staged**: its arming pad PA10 is the far board's
  TX on the pair, which this board does not drive, so letter `t` stages
  PB6 alone; PB4's release is judged by the register.
- **Every pad but PC6 and PB6, the four speeds, the pulls**:
  `test_stm32g4_port` has the one letter `t`; a letter with a jumper
  between two pads would measure them.
