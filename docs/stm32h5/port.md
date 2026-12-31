# GPIO - the ports and pins (STM32H5)

The STM32H5's GPIO is version 2 of ST's block, and its driver and its document
are the version's: **read [../st/gpio_v2.md](../st/gpio_v2.md) first**, for the
types and verbs, which context may call what, the examples and the costs. This
page holds what the STM32H5 decides around the block: which ports and pads a
part has, their clocks, the pads that are not plain ones, and the USB Type-C
pull-down on PB13 and PB14.

A program includes `stm32h5/pin.hpp` and writes `Pin<L, n>`, `Port<L>`,
`PinRef` and `PinSel`. The smallest use, the LED, the key and the console pad
of the WeAct boards with an STM32H562 (their board file names the first two as
`board::Led` and `board::Key`):

```cpp
using Led = brio::Pin<'B', 2>;               // the blue LED, lit high
Led::output(false);                          // starting dark
using Key = brio::Pin<'C', 13>;              // the user key, pressed = high
Key::input(brio::PinPull::down);             // nothing holds it low when released
using Tx = brio::Pin<'A', 9>;                // USART1_TX
Tx::function(brio::PinFunction::af7);        // DS14258 table 15
```

## Documents of record

RM0481 Rev 5 ch. 13 (GPIO: 13.3 the functional description, 13.3.18 the
compensation cell, 13.4 the registers), 14.3.4 (SBS, the compensation
cell's control), 11.8.27 (RCC_AHB2ENR, the port clocks), 10.11.10
(PWR_UCPDR, the dead-battery pull-downs), 67.3 (the package register);
DS14258 Rev 6 4.1 (the pinouts, figures 5 and 8), table 14 (the pin
definitions and their notes), tables 15 and 16 (the alternate
functions), table 63 (the output timing per speed); for the STM32H523, DS14540 Rev 3
4.1 and table 13 (the LQFP48's pinout and pin definitions), tables 14
and 15. ES0565 Rev 9 2.2.1
(the LSE disturbed by a toggling PC13 on the LQFP packages) and 2.3.1
(PA1's input hysteresis, revision A only); ES0621 Rev 3 2.2.1, the same
PC13 item, and no hysteresis item.

Code: `stm32h5/pin.hpp`, the chip's table (`Stm32h5Gpio`), the names, and
`ucpd_dead_battery_release()`, over `gpio_port_present`, `gpio_port_base`,
`gpio_port_enable_bit`, `package`, `package_port_pads` and `pad_bonded` of
`stm32h5/device_tables.hpp`. The family fixture, a file compiled for every H5
device header with no hardware, is `test/family_stm32h5/pin.cpp`, with the
negatives - files that must fail to compile, run by the same check - that
refuse PB11 on both packages read, port E on the LQFP64 and port E on the H503,
whose header has none, PB11 and PC0 on the LQFP48, and a 48-pin package named
for an STM32H562 or H563, which come in none. Test suite: the version's,
`test_st_gpio_v2`, which no STM32H5 has run.

## The ports and the pads

**Each port's clock** is a bit of RCC_AHB2ENR (11.8.27), off at reset; with it
off the port's registers are not accessible (11.4.16).

**After a reset** every pad is analog except the debug port's, which come up in
their alternate function: PA13 (SWDIO, pulled up), PA14 (SWCLK, pulled down),
PA15 (JTDI, pulled up), PB3 (JTDO/SWO), PB4 (NJTRST, pulled up) (13.3.1). The
STM32H523 and STM32H533 have a GPIOB_MODER reset value of their own, 0xFF3FFEBF:
it differs in PB11, which those parts do not have.

**The ports a part has** are the header's: A to D and H on every H5, E to
G from the H523 class, I on the H56x/H57x and above. **The pads a
package bonds** are the data sheet's, stated in the reserve for the two
packages read: the LQFP64 has ports A and C whole, port B without PB9
and PB11, PD2 alone, PH0 and PH1 (49 pads, the data sheet's own count);
the LQFP100 has ports A, C, D and E whole but PE1, port B without PB11,
PH0 and PH1 (80 pads); the STM32H523's LQFP48 has port A whole, port B
without PB9 and PB11, PC13 to PC15, PH0 and PH1 (35 pads, DS14540 4.1). The build names its package
(`BRIO_STM32H5_PACKAGE_PINS`, from the part number); a build that names
none (the compile fixtures over every header) is checked at the port
level only.

**PC13, PC14 and PC15** are supplied through the backup domain's power
switch and sink little: as outputs they run at 2 MHz at most into 30 pF
and must never source current (DS14258 table 14, note 3; DS14540 table
13, note 2). PC14 and PC15 carry the LSE crystal on the WeAct boards, and
on these packages a toggling PC13 may disturb the LSE (ES0565 2.2.1,
ES0621 2.2.1). The 48-pin board's LED is on PC13, lit by a low pad, so
the pad sinks its current.

## The dead-battery pull-downs

After
a reset the USB Type-C "dead battery" behaviour is enabled and may
pull PB13 (UCPD1_CC1) and PB14 (UCPD1_CC2) down (RM0481 10.11.10,
DS14258 table 14), harder than the pads' own 30..50 kOhm pulls (DS14258
table 58), while the arming pad is high: UCPD1_DB1 on PA9 for CC1,
UCPD1_DB2 on PC9 for CC2. The option bit USBPD_DIS, set to 1, removes
the behaviour from CC1 alone (RM0481 7.11.23); it reads 1 on the
STM32H523CET6 (FLASH_OPTSR2_CUR 0xC300015C, printed by
`test_stm32h5_exti`'s letter `t`) and in the STM32H562s' option word on
record (0xC300017C). The STM32H523's LQFP48 bonds PB13 and PB14 as UCPD1's CC1 and CC2 too
but not PC9 (DS14540 table 13). The H503 has no UCPD, and nothing below
is compiled for it.

This stratum has no UCPD driver, so **every verb that configures PB13 or
PB14 sets PWR_UCPDR.UCPD_DBDIS first**: `output()`, `output(level)`,
`input()`, `analog()`, `function()`, `release()` and `pull()` on the pad,
and `Port<'B'>::configure_mask()` and `PinSet::configure()` for a mask
that names one. The release reads PWR_UCPDR (PWR has no clock gate on
this family) and writes it only while the bit is clear, the value read
with the bit set: the first configuring verb on either pad writes the
register, and every later one writes nothing - in the release listing a
call to a shared body of seven instructions, one load of a peripheral
register and one branch, the store skipped. Nothing else in brio writes
the register; a program's own write of it (clearing the bit to put the
behaviour back) is main context's, as the first configuring verb is
(`stm32h5/pin.hpp`, the header comment). This is configuration, never an
operation: `set()`, `clear()`, `toggle()` and `read()` never touch it. For a `Pin`,
the form every driver's pad takes, the choice is made when the program
compiles (`Pin<L, n>::dead_battery`): a verb on any other pad carries no
code for it. The mask form tests its mask when it runs on port B alone,
a test and a branch that fold away where the call is inlined with a
constant mask. The bit acts on both pads, so configuring one releases the
other. A pad no verb configures keeps its reset state, pull-down
included, as every other pad does; `ucpd_dead_battery_release()` sets the
bit without configuring a pad and answers whether it reads back. A
system reset clears the bit again (a Standby exit leaves it, 10.11.10),
and the release is made anew by the program's own set-up.

### A board powered from its Type-C port resets in a loop

The dead-battery pull-down is the Rd of a USB Type-C sink: the resistor
on a CC line that tells a source to turn VBUS on. The chip shows it on a
CC pad while that pad's arming pad is high, so a board designer who
wants the chip to be its own sink before any program runs ties each CC
line to its CC pad AND to its arming pad - PB13 with PA9 (UCPD1_DB1),
PB14 with PC9 (UCPD1_DB2) (DS14258 table 14, DS14540 table 13; RM0481
10.11.10). On such a board:

- A pad nobody configures keeps the pull-down, so a board powered from
  that port keeps its supply while its program leaves the block's pads
  alone.
- Configuring ANY pad of the block releases the pull-down of the WHOLE
  block, PB13 and PB14 (UCPD1, the one instance): a `Pin` verb,
  `Port<'B'>::configure_mask()` or `PinSet::configure()` with a mask
  naming the pad, or `ucpd_dead_battery_release()`.
- The source then sees a detach and removes VBUS: the board loses its
  supply, comes back with the bit cleared by the reset, and the program
  configures the pad again.

Two ways a board gets there: a board with ONE CC line (a captive cable
or a plug in place of a receptacle) wired to one CC pad, whose program
uses the block's other pad - PB14 as SPI2's MISO with PB13 on the CC
line; and a wrong pad number in a program. THE SYMPTOM: the board resets in a
loop when it is powered from its Type-C port, and runs normally when it
is powered from the probe or a bench supply.

What a program can do on this family: UCPD_DBDIS is read-write, so a
program can clear it again (no brio verb does), but by then the source
may already have removed the supply; clearing it is no remedy. Neither
pad carries an analog function (DS14258 table 14, DS14540 table 13: no
ADC channel and no comparator input, UCPD1_CC1 and UCPD1_CC2 their only
additional functions), so nothing in brio reads a CC line, and a
program has no reason to configure the pad its board wires to one: a
board with both CC lines on the block leaves both pads unconfigured. On
the one-line board above the block's other pad is lost with it:
configuring it cuts the supply the same way, and nothing lets a program
keep the pull-down while it uses that pad ("Not covered yet"). Where
USBPD_DIS reads 1, as on every bench chip, CC1's behaviour is off from
the start, and the LQFP48 bonds no PC9 for CC2's. The three WeAct boards
are not exposed: their receptacles' CC lines go to 5.1 kOhm resistors of
their own, not to the chip ([../boards/weact-h523ce.md](../boards/weact-h523ce.md),
[../boards/weact-h562rg.md](../boards/weact-h562rg.md),
[../boards/weact-h562vg.md](../boards/weact-h562vg.md)).

## What else the chip offers a pad

| feature | | why |
|---|---|---|
| the I/O compensation cell (SBS, RM0481 14.3.4) | declined | it trims the output stage against process, voltage and temperature to lower supply noise, and needs the CSI running; DS14258 table 63 states every speed's maximum frequency without it, while the peripheral timing tables that assume it (SPI, OCTOSPI, SDMMC, FMC) make it the business of the first such peripheral's driver |
| HSLVR, the high-speed low-voltage mode | declined | for a supply below 2.7 V; the boards run at 3.3 V |
| SECCFGR | declined | TrustZone is out of this stratum |
| the EXTI's pin interrupts | not here | [exti.md](exti.md) |

## Bench findings

On the two boards (the STM32H562RGT6 and the STM32H562VGT6), PLL1 at
250 MHz:

- **The LED** on PB2 lit and went dark on the commands of the console
  program of [usart.md](usart.md), on the STM32H562RGT6; on both STM32H562
  boards GPIOB_ODR read 0 over SWD with the LED dark at the end of the runs.
- **USART1's pads**, PA9 and PA10 at AF7, carry the platform suite's
  console both ways at 115200 on both STM32H562 boards ([usart.md](usart.md)).
- **The package register** reads 0 on the STM32H562RGT6 and 2 on the
  STM32H562VGT6, the codes of the LQFP64 and the LQFP100 (RM0481 67.3),
  each equal to the package the build names (the platform suite's
  letter a).
- **Every free pad** (`test_stm32h5_exti` letter p, ten runs on each
  board): every bonded pad with no job on the board and no wire of the
  pair - 24 on the LQFP64, 55 on the LQFP100 - follows its pull up and
  down, floats to its pull and sinks low in open drain and reads both
  driven levels, PB13 and PB14 among them, their dead-battery pull-downs
  released; PA11 and PA12, on the USB-C connector, are driven but their
  pulls not judged. On the STM32H523CET6 the letter sweeps 17 pads, PB13
  and PB14 among them; there the pull-downs never stand (USBPD_DIS reads
  1, PC9 is not bonded), so the run tells nothing of a release.
- **The release the pin verbs make** (`test_stm32h5_exti` letter `t`, 20
  runs of 20 on the STM32H523CET6): every configuring verb on PB13 or
  PB14 set PWR_UCPDR.UCPD_DBDIS, none on PB12 did, and the explicit verb
  set it and read it back; a verb that does not release leaves the bit
  clear, and the letter counts it. With the bit standing, ten second
  verbs on PB13 or PB14 did not write PWR_UCPDR: a DWT comparator
  watches the register's word for writes, a plain read does not raise
  it, and the first verb after the bit is cleared does - the watch's two
  controls, which held in every run. The letter printed FLASH_OPTSR2_CUR
  0xC300015C (USBPD_DIS 1) and skipped its level verdict, neither pad
  staging on this chip.

## Not covered yet

The driver's own gaps are on the version's page
([../st/gpio_v2.md](../st/gpio_v2.md), "Not covered yet"). This family's:

Driver gaps:

- **A UCPD driver.** No brio program can use USB Power Delivery on this
  stratum. The day a driver exists, it takes PB13 and PB14 through its
  own sequence - its Rd or Rp programmed into the UCPD before UCPD_DBDIS
  is set (RM0481 10.11.10) - and a pad given both to it and to a pin
  verb is to be refused at compile time.
- **Keeping the pull-down while the block's other pad is used.** A board
  whose supply needs the chip's Rd on one CC pad while its program
  configures the other pad of the block has no way to say so: the verb
  releases the whole block (above, "A board powered from its Type-C port
  resets in a loop").
- **The pads of the packages not read** (the LQFP144, the UFBGA169, the
  LQFP176 and the other classes' packages; the STM32H523's UFQFPN48
  bonds the LQFP48's pads, DS14540 figures 5 and 6, and is built as it): a build for one of them is
  checked at the port level only; their pinouts are read when a board
  carries one.
- **The I/O compensation cell and HSLVR**: declined above, each with its
  reason.

Implemented but not bench-verified:

- **The version's suite, on any STM32H5.** One jumper, PC6 to PA3, runs it on
  either board with an STM32H562.
- **The pin verbs' release of a pad that stands staged**: on the bench
  chips the pads cannot be staged low - USBPD_DIS stops CC1's behaviour,
  and CC2's arming pad PC9 is unbonded on the LQFP48 and unwired on the
  LQFP64 boards - so `test_stm32h5_exti`'s letter `t` skips its level
  verdict; its register verdicts are measured (above).
- **The STM32H523CET6's pads beyond the suites' wires**: the package code
  (5, RM0481 67.3) and the flash size are read and judged on the board by
  the platform suite, and the pin suites run there; the pads no letter
  drives are compiled and asserted only.
- **The key's input with its pull-down**: the bench has no hand to press
  it; a suite with a wire from another pad to PC13 would measure it.
- **The four speeds, and the pads with a job on the board or a wire of
  the pair** (PA2..PA8, PB6 and PB7, PA13/PA14, PC8..PC12 and PD2, PC13,
  PC14/PC15 and PH0/PH1; PB2, PA9 and PA10 are measured above), and
  PA11's and PA12's pulls, which a host on the USB-C cable pulls: a speed
  needs an edge timed on the pad, and those pads cannot be driven while
  their job stands; the drive-one-end, read-the-other check of a pin
  suite with a jumper between two pads would measure them.
