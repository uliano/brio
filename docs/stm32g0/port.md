# GPIO (STM32G0)

The STM32G0's GPIO is version 2 of ST's block, and its driver and its document
are the version's: **read [../st/gpio_v2.md](../st/gpio_v2.md) first**, for the
types and verbs, which context may call what, the examples and the costs. This
page holds what the STM32G0 decides around the block: which ports and pads a
part has, their clocks, the USB Type-C pull-downs on four pads, and what each
bench board showed.

The smallest use, the LED and the button of the Nucleo-64 boards:

```cpp
#include "stm32g0/pin.hpp"

using Led = brio::Pin<'A', 5>;          // LD4
Led::output();                          // opens GPIOA's clock, push-pull, low speed
Led::toggle();
using Button = brio::Pin<'C', 13>;      // B1, held high by the board, low when pressed
Button::input();
```

## Documents of record

RM0444 Rev 6, GPIO ch. 7: 7.3.1 (the reset state), 7.3.16 (the dead-battery
pads), 7.5 (the registers); 5.2.17 (the port clocks), 8.1.1 (SYSCFG_CFGR1, the
strobes). The EXTI is ch. 13 and has its own driver and document. DS13560
tables 13 to 24, the alternate functions, and table 12's note 4, the
dead-battery pull-downs. Errata ES0548 Rev 3 item 2.3.1 (GPIO after a Standby
wake-up: revision A only, so not this silicon's; the Standby itself is
[pwr.md](pwr.md)'s).

Code: `stm32g0/pin.hpp`, the chip's table (`Stm32g0Gpio`), the names, and
`ucpd_dead_battery()`, over `stm32g0/device_tables.hpp`, which reads the ports
off the device header and holds the packages' bonded pads, from the data sheets'
pin tables: DS13560 table 12 (the G0B1), DS12232 table 12 (the G071) and
DS12992 table 12 (the G031). The family fixture is
`test/family_stm32g0/pin.cpp` plus the negatives under `brio check stm32g0`.
Test suite: the version's, `test_st_gpio_v2`, which no STM32G0 has run.

## What the chip decides

**The port's clock** is RCC_IOPENR's GPIOxEN, off at reset (5.2.17): with it
clear every register of the port reads as zero and ignores writes, in silence.

**Five ports everywhere, six on the G0B1/G0C1.** Ports A, B, C, D and
F exist on every STM32G0 (the device header's GPIOx_BASE, read by the
reserve); E is bonded on the G0B1/G0C1 class only; there is no G or H.
A `Pin` on an absent port is refused at compile time on the header
where it is absent - the family fixture proves it on all three.

**Which pads a port brings out is the PACKAGE's, and the build names
it.** The part number's pin-count letter (the tenth character:
`stm32g0b1cb` is a C, 48 pins) is read by
`stm32g0/cmake/stm32g0-parts.cmake` and handed to every image as
`BRIO_STM32G0_PACKAGE_PINS`; the reserve turns it into `brio::package`
and `package_port_pads(port)`, the mask of a port's bonded pads, and a
`Pin` on a pad the package does not bond is refused at compile time. The
masks are written for the packages the bench carries, from each data
sheet's table 12, general-purpose pinout:

| Package | Port A | Port B | Port C | Port D | Port F | Port E |
|---|---|---|---|---|---|---|
| G0B1 LQFP48 (the STM32G0B1CB) | all | all | PC6, PC7, PC13..PC15 | PD0..PD3 | PF0..PF2 | none |
| G0B1 and G071 LQFP64 (the G0B1RE, the G071RB) | all | all | all | PD0..PD6, PD8, PD9 | PF0..PF2 | none |
| G031 LQFP32 (the G031K8) | all | PB0..PB9 | PC6, PC14, PC15 | none | PF2 | none |

PF2 is NRST on every one of them. A build that names no package (the
device header alone, as the family sweep compiles most variants) is
checked at port level only, and so is one that names a package this
stratum has no table for on that class (a G0B1 in an LQFP32, a G071 in
an LQFP48): every pad of a present port compiles there. Only a pin count
no G0 ordering code has does not compile, and the parts table
(`stm32g0/cmake/stm32g0-parts.cmake`) refuses at configure a part it
does not list. The package code the factory writes at
0x1FFF7500 (PKG[3:0], RM0444 41.3) has its encoding in the reserve too,
`package_code()`, for a program that wants to confirm the build against
the silicon; nothing reads it yet. A PinSel (a pad and a function, pure
data) is checked at port level, so an optional pad of a driver's pin set
on an unbonded pad is refused where the driver forms its `Pin`, not
taken as absent.

**After a reset every pad is analog** - input buffer off, no pull - except
PA13 and PA14, the SWD's, at AF0 with their pulls (port A: MODER 0xEBFFFFFF,
PUPDR 0x24000000, OSPEEDR 0x0C000000).

**The pads of the two consoles**: PA2 AF1 is USART2_TX, PA3 AF1 USART2_RX; AF0
on the same pads is SPI1 and SPI2.

**There is no pin interrupt in GPIO** - edges are the EXTI's
([exti.md](exti.md)), reached through THE EXTI'S OWN port multiplexer
(`EXTI_EXTICRx`, 13.5.11: on this family SYSCFG has nothing to do with
it, unlike the older STM32 lines), and there is no level sense
anywhere. What a pad keeps is its mode: the EXTI watches the port's
INPUT, which stays live in input, output and alternate modes alike
(7.3.1), so a line can watch a pad that an application drives or that a
peripheral owns - measured. Only ANALOG mode, with the input buffer
off, hides a pad from its line.

**Four pads are not ordinary GPIOs out of a power-on, and the verbs
that configure them make them ordinary.** 7.3.16 and SYSCFG_CFGR1's
strobe bits (8.1.1): "upon power on, internal pull-down resistors on
UCPD1 CC1 and CC2 pins are enabled (connected)". On this family that is
PA8 and PB15 for UCPD1 and PD0 and PD2 for UCPD2 - a USB Type-C
dead-battery Rd of a few kilohms against the tens of kilohms of the
port's own pull-up. Each has an ARMING PAD: PA9, PA10, PD1 and PD3
respectively, the data sheet's UCPD1_DBCC1, UCPD1_DBCC2, UCPD2_DBCC1 and
UCPD2_DBCC2. DS13560 table 12's note 4 gives the pull-down while the
arming pad is high, and 7.3.16 says the arming pad is tied to ground to
disable it; measured on PA8 and PB15, the pull-down stands with the
arming pad high and with it left unconnected, and is gone only while the
arming pad is driven low ("Bench findings").
The two CC pads of one instance form a BLOCK: UCPD1's PA8 and PB15,
UCPD2's PD0 and PD2. UCPD - the
Type-C and Power Delivery controller, chapter 38 - exists, two
instances, on the G071, G081, G0B1 and G0C1 alone, the parts whose
device headers declare UCPD1_BASE and UCPD2_BASE: the stm32g070xx.h and
stm32g0b0xx.h headers declare the strobe bits too and no UCPD, so the
reserve's `ucpd_present(n)` asks for both the strobe bit and the
instance.

The chapter's advice is that "in applications that do not use the UCPD
peripheral, disable the internal pull-down resistor Rd at startup
through the strobe bits in SYSCFG registers", and this stratum has no
UCPD driver. So **every verb that configures one of the four pads sets
its instance's strobe first**: `output()`, `output(level)`, `input()`,
`analog()`, `function()`, `release()` and `pull()` on the pad, and
`Port::configure_mask()` and `PinSet::configure()` for a mask that names
it. The release opens SYSCFG's clock gate, where the register is (5.2.17),
and sets the strobe bit, a read-modify-write of CFGR1. The strobe bits
are write-only (8.1.1's map), so nothing can be read first: every
configuring verb on one of the pads writes both registers, a call to a
shared body of 13 instructions in the release listing - three loads and
two stores of peripheral registers, nothing masked. The rule that keeps
that safe: the first configuring verb on a block's pad is made in main
context, as every driver's `init()` makes it; after it SYSCFG's gate
stands (nothing in brio closes it), and a release in a handler writes
back what it read and loses nothing (`stm32g0/pin.hpp`, the header
comment, says what each race loses). This is configuration, never an
operation: `set()`, `clear()`, `toggle()` and `read()` never touch it.
Where the pad is a type, as it is for every `Pin` and every driver's pad
but the comparator's inputs (below), the choice is made when
the program compiles: `Pin<L, n>::dead_battery` says whether the pad has
one, and a verb on any other pad - or on a part with no UCPD - carries no
code for it. Where the pad reaches a verb as a value, the mask form, the
test is made when the verb runs on port A, B or D of a part with a UCPD
(a test and a branch, folded away where the call is inlined with a
constant mask) and is not compiled for any other port. The one driver
that writes a pad's mode by value, the comparator's `claim_inputs()`,
reaches none of the four: a static_assert in `stm32g0/comp.hpp` checks
every input pad of the three comparators' tables against them on every
header.

Three consequences. The strobe acts on the INSTANCE, so configuring PA8
releases PB15 too, and PD0 releases PD2 (on a board powered through
these pads, that cuts the supply: the next section). A pad no verb
configures keeps its reset
state, pull-down included, like every other pad: a program that wants
the pull-down gone from a pad it leaves alone says so with
`ucpd_dead_battery()`. And the strobe only ever RELEASES: the bit is
write-only and reads back nothing (8.1.1's map). What connects the
pull-down again the documents state two ways: 8.1.1's bit description
"upon power on", DS13560 table 12's note 4 "upon reset". Measured on the
STM32G0B1CB, it is the power-on: a system reset leaves a released
pull-down released ("Bench findings").

### A board powered from its Type-C port resets in a loop

The dead-battery pull-down is the Rd of a USB Type-C sink: the resistor
on a CC line that tells a source to turn VBUS on. A chip with no supply
shows it on a CC pad while that pad's arming pad is high, so a board
designer who wants the chip to be its own sink before any program runs
ties each CC line to its CC pad AND to its arming pad (DS13560 table 12,
note 4; RM0444 7.3.16). On such a board:

- A pad nobody configures keeps the pull-down, so a board powered from
  that port keeps its supply while its program leaves the block's pads
  alone.
- Configuring ANY pad of the block releases the pull-down of the WHOLE
  block: a `Pin` verb, `Port::configure_mask()` or `PinSet::configure()`
  with a mask naming the pad, or `ucpd_dead_battery()`. The blocks are
  UCPD1, PA8 and PB15, and UCPD2, PD0 and PD2.
- The source then sees a detach and removes VBUS: the board loses its
  supply, powers on again with the pull-down back, and the program
  configures the pad again.

Two ways a board gets there: a board with ONE CC line (a captive cable
or a plug in place of a receptacle) wired to one CC pad, whose program
uses the block's other pad - PA8 as the MCO or a timer channel with PB15
on the CC line; and a wrong pad number in a program. THE SYMPTOM: the board
resets in a loop when it is powered from its Type-C port, and runs
normally when it is powered from the probe or a bench supply.

What a program can do on this family: nothing in software puts the
pull-down back. The strobe only releases, and a power-on connects the
pull-down again where a system reset does not. None of the four pads
carries an analog function either (DS13560 and DS12232 table 12: no ADC channel and no comparator input; PB15's
other one is RTC_REFIN), so nothing in brio reads a CC line, and a
program has no reason to configure the pad its board wires to one: a
board with both CC lines on a block leaves both pads unconfigured. On
the one-line board above the block's other pad is lost with it:
configuring it cuts the supply the same way, and nothing lets a program
keep the pull-down while it uses that pad ("Not covered yet"). The WeAct STM32G0B1CB is
not exposed: its receptacle's CC lines go to 5.1 kOhm resistors of their
own, not to the chip ([../boards/weact-g0b1cb.md](../boards/weact-g0b1cb.md)).

`ucpd_dead_battery(instance, on)` - release the Type-C dead-battery
pull-downs of UCPD1 or UCPD2 without configuring their pads (`on` false;
the strobe cannot connect them again, so true is refused, and so is an
instance the part has not got). It opens SYSCFG's clock gate, which is
where the register lives. `ucpd_present(n)` in the reserve says whether
the part has UCPDn.

## Bench findings

PA5 (LD4) driven high over SWD through IOPENR + MODER + BSRR and read
back on IDR, and toggled from firmware at the 500 and 250 ms cadences
(sampled over SWD at 100 ms). PA2/PA3 handed to USART2 at AF1 by
`Pin::function` read back as MODER 10 / AFRL 0x1100 with PA3's pull-up
in PUPDR, and the console answers through them (usart.md). Port A's
reset values read as the chapter states them (MODER 0xEBFFFFFF,
OSPEEDR 0x0C000000, PUPDR 0x24000000).

An input pad with nothing attached follows its own pull, which is what
makes a wireless bench possible on this board (the suites call reading a
pad under its own pull-up and then its pull-down a pull-walk): PA0, PB0,
PB3, PB7 and PA8 each read high under an internal pull-up and low under
a pull-down (`test_stm32_exti` letter b - a letter is one command key of
a suite's console and the group of verdicts it runs), and a pad driven in OUTPUT mode is
readable by another peripheral through the same input path (7.3.1),
where analog mode turns that path off. PC13 (the user button B1) is the
one pad of the survey that does NOT follow: the board holds it high
with an external pull-up stronger than the internal pull-down, so a
press is a falling edge. Bonding, measured over SWD on the LQFP64:
every pin of ports A, B and C answers, port D answers on 0..6, 8 and 9,
and port F only on 0 and 1.

- **PA8 and PB15 come up holding the dead-battery Rd**: with the Rd
  connected the pad does NOT follow its own internal pull-up, and does
  once the strobe has released it; a push-pull driver wins either way.
  On a Nucleo-G0B1RE with PA9 and PA10 left floating the pull-up read
  low about one run in three; the level a floating arming pad drifts to
  would explain it, and that cause was not measured.
- **What the arming pad does, before any strobe.** On the STM32G0B1CB,
  the other board of its bench pair (an STM32H523CE, wired to it for the
  serial and bus suites) setting PA9 and PA10 through the pair's serial
  wires, PA8 and PB15 read under pull-ups set by raw register stores
  after one power-on. Both pads agreed in all nine readings: LOW, the Rd
  standing, with the arming pads high (3 readings) and with the far pads
  in analog mode, nothing driving the wires (4); HIGH, the Rd gone, with
  the arming pads driven low (2). The Rd came back each time the low was
  taken away, so an arming pad held low hides the pull-down and does not
  release it.
- **A power-on connects the pull-down, a system reset does not connect it
  again.** In that same power cycle the strobe turned both pads from LOW
  to HIGH with the arming pads high, and after a system reset (SYSRESETREQ;
  RCC_CSR SFTRSTF and PINRSTF), the arming pads still high, both read
  HIGH at boot, before any verb ran. Without the control of a standing Rd
  beside them, the same reading after a reset is HIGH in 10 runs of 10
  with the arming pads held high through the reset, and in 10 of 10 with
  them held low through it and raised after the boot. 8.1.1's "upon power
  on" is what this silicon does, not the "upon reset" of DS13560 table
  12's note 4.
- **The release the pin verbs make**, `test_stm32_exti`'s letter `t`:
  every configuring verb on a CC pad, and none on PA9 or PA10, opens
  SYSCFG's clock gate - the one trace the release leaves in a register,
  the strobe bits being write-only - 20 runs of 20 on the STM32G0B1CB; a
  verb that does not release leaves the gate shut, and the letter counts
  it. Part 1 STAGES the pads - reads each low under its own pull-up, the
  Rd standing as a power-on leaves it - and judges the verb releasing
  them. Run after a power-on, once: PA8 and PD0 low, then high once the
  verb had configured them; PB15 and PD2, read after them, high already,
  the strobe acting on the block. With pin verbs that do not release, also
  after a power-on, all four read low before and after the verb, and the
  verdict fails. Part 1 is a SKIP once both blocks' strobes are spent in
  the power cycle. In a power cycle that had spent UCPD1's alone, after
  several resets, it found PD0 low and PA8 and PB15 high: the block not
  released keeps its Rd through a reset, the released one stays released.

**A pad that is not in alternate function mode reads low at its peripheral's
input**, whatever its own level is: measured here, and told on the version's
page ([../st/gpio_v2.md](../st/gpio_v2.md), "Bench findings").

**Open-drain outputs are measured**, and by two users at once: an
I2C bus IS an open-drain pair (both ends of `test_stm32_i2c`'s self-link
run at AF6 with `open_drain`, carrying bytes at 100 k, 400 k and 1 M),
and that suite's `unstick()` drives the same pads as open-drain GPIO -
low by ODR, released to the bus's own pull-ups - to clock a stuck client
free. See [i2c.md](i2c.md).

**A SECOND DRIVE STRENGTH LIVES IN SYSCFG AND NOT IN GPIO**, which is
worth knowing before reading `OSPEEDR` as the whole story:
`SYSCFG_CFGR1` carries fast-mode-plus bits that raise an I2C pad's sink
to 20 mA, in two flavours - per pad (PB6, PB7, PB8, PB9, PA9, PA10 and
nothing else on this family) and per instance (`I2C1_FMP`, `I2C2_FMP`,
`I2C3_FMP`, which reach every pad configured for that instance). 8.1.1
adds that **with Fm+ enabled the pad's own speed control is ignored**.
The reserve publishes both (`i2c_pad_fmp_bit()`,
`i2c_instance_fmp_bit()`) and `I2cHost::fast_plus_drive()` spends them;
PA11 and PA12 - this bench's own I2C2 pads - have no per-pad bit, so
there the instance-wide one is the only route. One of those bits has a
second claimant: PB9's is also `irtim.hpp`'s high-sink LED driver
([irtim.md](irtim.md)), so a program driving an infrared LED on PB9
cannot also run an Fm+ bus there.

## On the STM32G071RB

The Nucleo-G071RB (DEV_ID 0x460, REV_ID 0x2000) is the same LQFP64
package with the same pads, and every bench suite that walks one behaves
identically there - the same bonding, the same live input path in every
mode but analog, the same UCPD dead-battery Rd on PA8 and PB15. ONE PORT
IS MISSING: `gpio_port_present('E')` is false, which also takes PWR's
PUCRE and PDCRE with it (see [pwr.md](pwr.md)); no suite of this stratum
drives a port-E pad, the LQFP64 bonding none of them.

**A PAD WITH AN EXTERNAL PULL-UP IS NOT A PAD A SUITE CAN PULL-WALK**,
and two suites of this stratum rest on that. `test_stm32_tim`'s letter
`l` states the rule for PB8 and PB9 - held up by the desk's 2.2 kOhm I2C
pull-ups, sinking when a push-pull output drives them low - and
`test_stm32_serial`'s letter `o`, whose IR_OUT pad is PB9 (PA13 being
SWDIO, so there is no other), uses the same criterion: the precondition
is DRIVABILITY and not the internal pull's authority, because
drivability is the electrical question an alternate-function output
actually asks.

## On the STM32G0B1CB

WeAct's G0B1CB core board ([../boards/weact-g0b1cb.md](../boards/weact-g0b1cb.md))
carries the G0B1 die in the **LQFP48**, which bonds the first table's
row: ports A and B whole, and of ports C, D and F only PC6, PC7,
PC13..PC15, PD0..PD3 and PF0..PF2 (DS13560 table 12). Its UCPD pads are
the G0B1RE's - PA8 and PB15 for UCPD1, PD0 and PD2 for UCPD2 - and the
FDCAN suite, whose CAN pads move to PD0/PD1 there, has UCPD2's strobe
spent by the pin verb that claims PD0. The suites that measure this
chapter on the Nucleos pass on that board too, the EXTI suite's pad walk
and the RTC suite's PB15 among them ([README.md](README.md), "The WeAct
STM32G0B1CB"); those runs do not tell the pin verbs' release from an
earlier one in the same power cycle ("Bench findings").

## On the STM32G031K8

The Nucleo-G031K8 (DEV_ID 0x466, REV_ID 0x1003) is an **LQFP32**, and
what changes is the BONDING and nothing else in this chapter: PA0..PA15,
PB0..PB9, PC6, PC14, PC15 and PF2 (NRST) are pins, and PB10..PB15,
PC0..PC5, PC7, PC13, PD0..PD3, PF0 and PF1 are not (DS12992 table 12) -
so `gpio_port_present('D')` is TRUE on a part whose port D reaches no
pin at all, and it is the package the build names that refuses
`Pin<'D', n>` there. The input path behaves as on the LQFP64 parts;
there is no UCPD here, so PA8 and PB15 carry no dead-battery Rd, no pin
verb carries the release, and `ucpd_dead_battery()` REFUSES rather than
writing a strobe bit that does not exist.

**A CONFIGURING VERB OPENS THE PORT'S CLOCK BEFORE ANY STORE IT MAKES,
THE LEVEL STORE INCLUDED.** A BSRR/BRR store into a port whose
RCC_IOPENR bit is clear is dropped in silence (5.2.17), so
`Pin::output(bool)` opens the clock, then writes the level, then hands
the pad over - and a pad on a port nothing else has touched comes up
driving the level asked for. This board is where the rule is
measurable: its user LED is on PORT C, which nothing else opens, so
`output(true)` followed by `read()` on PC6 is a test the two Nucleo-64s
(LED on port A, whose clock the console opens before any letter runs)
cannot fail; it reads HIGH here, and low when driven low.
`test_stm32_tim`'s letter `a` runs that check on whatever pad the
board's LED is on.

**THE USER LED'S PAD IS A PAD LIKE ANY OTHER ONCE ITS PORT IS CLOCKED.**
LD3 and its series resistor to ground load PC6, and the load is enough
to beat the port's own 40 kOhm pull-up - so that pad is never
PULL-WALKED - but a push-pull output still owns it: driven high it reads
HIGH, driven low it reads low, and under a TIMER at AF2 it reads its own
PWM back through IDR at 0/250/500/750/1000 per mille exactly, with an
EXTI line counting the same waveform's edges. Drivability and the
internal pull's authority are two different questions, and this pad
answers yes to the first and no to the second.

## Not covered yet

The driver's own gaps are on the version's page
([../st/gpio_v2.md](../st/gpio_v2.md), "Not covered yet"). This family's:

Driver gaps (not built):

- **A UCPD driver.** No brio program can use USB Power Delivery on this
  stratum. The day a driver exists, it takes PA8/PB15 and PD0/PD2
  through its own sequence - its Rd or Rp programmed into the UCPD
  BEFORE the strobe, which then loads that configuration rather than
  releasing (7.3.16, 8.1.1) - and a pad given both to it and to a pin
  verb is to be refused at compile time.
- **Keeping the pull-down while the block's other pad is used.** A board
  whose supply needs the chip's Rd on one CC pad while its program
  configures the other pad of the same block has no way to say so: the
  verb releases the whole block (above, "A board powered from its
  Type-C port resets in a loop").
- **Package tables for the packages no bench board carries** (the SO8,
  the WLCSPs, the TSSOP20, the UFQFPN28, the LQFP80 and LQFP100, and the
  LQFP32, LQFP48 and LQFP64 of the classes not on the desk, and the
  N-pinout variants whose ordering code the part string does not carry).
  A build naming one is checked at port level, as a build naming no
  package is; the table is written from the data sheet when a board
  carries it.
- **The wake-up pins' bonding.** `Pwr::wakeup_pin()` takes a WKUP number
  and asks the part, not the package: WKUP3 (PE6) is bonded by none of
  the desk's packages and WKUP5 (PC5) not by the LQFP48, and the verb
  arms either without refusing.
- **The 5 V-tolerance map** (DS13560's FT pins). A datasheet fact this
  driver does not encode: read the table before a mixed-voltage bench,
  never assume. Born with its first mixed-voltage user.

Implemented but not bench-verified:

- **The version's suite, on any STM32G0.** One jumper, PB1 to PB2, runs it on
  the STM32G0B1CB.
- **The pin verbs' release of a pad whose pull-down stands** (a pad
  that reads low under its own pull-up): `test_stm32_exti`'s letter `t`,
  part 1, judges it on the first run after a power-on only, and has not
  run after one; that run would also be the control the system-reset
  reading lacks ("Bench findings").
- **`ucpd_dead_battery()`, the explicit verb**: no letter calls it; the
  verbs' own release goes through the same strobe helper.
