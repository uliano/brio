# GPIO, version 2 of ST's block

This page is for a programmer who needs a pin: an LED, a button, a pad handed
to a peripheral. The block is ST's GPIO port, sixteen pads with their mode,
output type, slew class, pull and alternate function. The STM32F4, STM32G0,
STM32G4 and STM32H5 carry it, and one driver, `brio/st/gpio_v2.hpp`, serves
the four ([README.md](README.md) says what a version is and how its
description is proven). Section numbers on this page are RM0481's, the
STM32H5's manual: 13.4.n is 9.4.n in RM0440 (STM32G4), 7.5.n in RM0444
(STM32G0) and 8.4.n in RM0090 (STM32F4).

What a chip decides around the block - which ports and pads it has, which bit
opens a port's clock, what a pad is out of a reset, which pads hold a USB
Type-C pull-down - is on the family's page: [STM32F4](../stm32f4/port.md),
[STM32G0](../stm32g0/port.md), [STM32G4](../stm32g4/port.md),
[STM32H5](../stm32h5/port.md).

A program includes its family's `pin.hpp` and writes the names that header
gives. `Pin<'B', 2>` names pin PB2 as a type, the letter and the number fixed
when the program is compiled; its functions configure the pin and drive or
read it. `Port<'B'>` works on a whole port at once, and `PinRef` is a small
run-time handle for a pin that must travel by value inside a request.

```cpp
#include "stm32h5/pin.hpp"                   // or stm32f4/, stm32g0/, stm32g4/

using Led = brio::Pin<'B', 2>;               // an LED lit by a high pad
Led::output(false);                          // push-pull, low speed, starting dark
Led::toggle();
using Key = brio::Pin<'C', 13>;              // a key that ties the pad to 3.3 V
Key::input(brio::PinPull::down);             // nothing else holds it low when released
using Tx = brio::Pin<'A', 9>;                // USART1_TX
Tx::function(brio::PinFunction::af7);        // the number is the data sheet's
```

`Led` is a name for PB2's type, and naming it configures nothing.
`output(false)` opens port B's clock, writes the level and then makes the pad a
push-pull output at the default options (`PinConfig{}`: no pull, push-pull, the
`low` slew class); `toggle()` flips it. `Key` is PC13 as an input with the
pad's pull-down. `Tx` is PA9 handed to USART1.

What decides correctness even there:

- **A port has a clock, off at reset**, and with it off a store into the port is
  lost. Every configuring function (`output`, `input`, `analog`, `function`,
  `release`, `Port<L>::configure_mask`) opens the clock before any store it
  makes, the level of `output(level)` included. `pull()` rewrites one field and
  opens nothing, so it comes after one of the others; the value functions
  (`set`, `clear`, `toggle`, `read`) rely on a configured pin in the same way.
- **The configuring functions belong to one context.** They read and rewrite
  registers the sixteen pins share, so two of them racing on one port can lose a
  field: call them from setup or from an active object's handler (an active
  object is a component of a brio program with its own event queue, served one
  event at a time by the kernel,
  [../learn/introduction.md](../learn/introduction.md)), never from an interrupt
  handler that may interrupt another one.
- **The value functions belong to any context.** `set` and `clear` are one
  store and `read` one load. `toggle` is a load of the output register and one
  store that writes its own pin alone: a handler may drive another pin of the
  port in between, but two contexts toggling the same pin can lose a toggle.
- **The alternate function number is the data sheet's**, for that signal on that
  pad, and no device header carries the table: nothing in the code can check it.
- **A pad the package does not bond is a compile error**, where the build names
  a package whose pads were read (the family's page).

## Documents of record

RM0481 Rev 5 chapter 13, RM0440 Rev 9 chapter 9, RM0444 Rev 6 chapter 7 and
RM0090 Rev 22 chapter 8. RM0390 and RM0383, the manuals of the STM32F446 and of
the STM32F411, have the last one's text (chapters 7 and 8), but for one reset
value: the STM32F446's GPIOA_OSPEEDR is 0 (RM0390 7.4.3). The slew classes'
frequencies and the pulls' resistances are the data sheets', named on each
family's page.

Driver: `brio/st/gpio_v2.hpp` over the description `brio/st/regs/gpio_v2.hpp`.
A chip's table is in the family's `pin.hpp`.

## What the silicon does

**One store drives a pin.** BSRR sets a pin with its low half and clears it
with its high half, and where a word asks for both the pin is set (13.4.7); BRR
clears alone (13.4.11). Both ignore the bits written as zero, so a pin is
driven with no read and no critical section. The STM32F4 has no BRR: there a
pin is cleared through BSRR.

**The input follows the pad in every mode but analog** (13.3.8 to 13.3.11).
`read()` on an output reads the pad it drives; on a pad a peripheral owns, the
wire; on an analog pad, 0.

**The order of a configuration.** The alternate function first, then the type,
the speed and the pull, and the mode last (13.3.2), so the pad never spends a
cycle on the wrong function.

**Analog is where a pad rests**: input buffer off, no pull, the lowest power.
`release()` puts a pad there. It is also the reset state of the STM32G0, the
STM32G4 and the STM32H5; a pad of the STM32F4 comes out of a reset as a floating
input. On all four the debug port's pads come up in their alternate function,
with pulls.

**What the four families do not share:**

| | STM32F4 | STM32G0 | STM32G4 | STM32H5 |
|---|---|---|---|---|
| BRR | no | yes | yes | yes |
| HSLVR, the high-speed mode for a low supply | no | no | no | yes |
| SECCFGR, for the TrustZone | no | no | no | yes |
| a pad after a reset | floating input | analog | analog | analog |
| the debug port's pads | PA13 to PA15, PB3, PB4 | PA13, PA14 | PA13 to PA15, PB3, PB4 | PA13 to PA15, PB3, PB4 |
| pads with a Type-C pull-down | none | PA8, PB15, PD0, PD2 | PB4, PB6 | PB13, PB14 |

**The Type-C pull-downs.** On a part with a UCPD, the USB Type-C controller,
some pads can come out of a reset with a "dead battery" pull-down stronger than
the port's own pull-up. No family here has a UCPD driver, so every function that
configures one of those pads releases the pull-down first, as the manuals advise
for a program that does not use the UCPD. For a `Pin` the choice is made when
the program compiles, and any other pad carries no code for it. The mask form
tests its mask when it runs, on a port that has such pads alone. The value
functions never touch it. What the release writes, what it costs, and the one
kind of board on which it must not happen are on each family's page.

**The configuration lock** (13.3.5, 13.4.8). LCKR freezes the mode, type,
speed, pull and function of chosen pads until the next reset, after a key of
three word writes and a read. That read is the key's last step and answers 0;
LCKK reads 1 from the second read on. The RM0440, RM0444 and RM0090 list both
reads, the RM0481 the second alone, as optional: a program that leaves the reads
out has locked nothing ("Bench findings"). The driver has no verb for it ("Not
covered yet"); the suite turns the key by hand and proves what it freezes.

## Types and verbs

| `Pin<L, n>` | what it does |
|---|---|
| `output(cfg)` | an output, push-pull and slow unless `cfg` says otherwise, at the level the output register holds: zero on a pad nothing has written |
| `output(level, cfg)` | the same, the level written before the pad begins to drive |
| `input(pull)` | an input, with no pull unless one is named |
| `analog()`, `release()` | analog, no pull |
| `function(fn, cfg)` | the pad handed to a peripheral |
| `pull(pull)` | the pull alone, on a pin configured before |
| `set()`, `clear()`, `toggle()` | the level |
| `read()`, `read_out()` | the pad; what the output register holds |
| `is_output()`, `has_function()` | the mode, read back |
| `ref()` | the pin as a `PinRef` |
| `max` (1), `duty(v)` | a dimmer of one step, for a driver that asks for a PWM channel (`util/pwm_channel.hpp`): any `v` but 0 is high |
| `mask`, `port_letter`, `pin_number`, `P` | the pin's bit, letter, number and port |
| `dead_battery` | whether its configuring functions release a Type-C pull-down |

| `Port<L>` | what it does |
|---|---|
| `in()`, `out()` | the sixteen pads; the output register |
| `out_set(mask)`, `out_clear(mask)`, `out_toggle(mask)` | the pins of a mask, in one store |
| `configure_mask(pins, mode, cfg, fn)` | the whole configuration of a mask of pins, one read and one write a register |
| `clock(on)`, `clock()` | the port's bus clock. Closing it is a decision of the whole program: nothing here does |
| `bonded`, `dead_battery_pads` | the pads the package brings out; those with a Type-C pull-down |
| `regs()` | the registers, for a driver above this one |

The rest of the vocabulary: `PinMode`, `PinPull`, `PinSpeed` (`low`, `medium`,
`high`, `very_high`), `PinFunction` (`af0` to `af15`),
`PinConfig{pull, open_drain, speed}`; `PinSet<Pins...>::configure(mode, cfg)`,
for pins of several ports; `port_exists(letter)`.

`PinRef` has `set()`, `clear()` and `valid()`. A default-made one is no pin, and
its two edges do nothing: an optional pin costs a driver one branch.

`PinSel{port, pin, function}` is how a driver's configuration names a pad. Its
`valid()` says whether the part has the port, and a default-made one is no pad.
On the STM32H5 it asks also that the package bond the pad, and that family's
drivers refuse a host on pads that fail it. On the other three a pad of a
present port that the package does not bond is still valid, and is refused where
the driver forms its `Pin`.

Refused when the program compiles: a port the part has not got, a pin above 15,
a pad the named package does not bond.

## How to use it

An LED that starts dark whatever its polarity, and a key read with the pull the
board needs, both from a board file:

```cpp
board::Led::output(!board::led_active_high);
board::Key::input(board::key_pull);
const bool pressed = board::Key::read() == board::key_pressed_high;
```

A chip select that travels in a request. The handle drives a pin and configures
nothing, so the pin is configured first:

```cpp
brio::Pin<'A', 4>::output(true);                // push-pull, deselected
brio::PinRef cs = brio::Pin<'A', 4>::ref();
cs.clear();      // select
cs.set();        // deselect
```

An open-drain line of a bus, on the pad's own pull-up; the function number is
the STM32G0B1's for I2C1_SDA (DS13560 table 15):

```cpp
using Sda = brio::Pin<'B', 9>;
Sda::function(brio::PinFunction::af6, {.pull = brio::PinPull::up, .open_drain = true});
```

Four pins of a port as a parallel output, written together. The two stores are
two instants on the wires; what reads them needs a strobe:

```cpp
using Bus = brio::Port<'C'>;
Bus::configure_mask(0x000F, brio::PinMode::output, {});
Bus::out_clear(~value & 0x000Fu);
Bus::out_set(value & 0x000Fu);
```

(excerpts: `value` is the program's).

## What it costs

In accesses to the port's registers, counted on the model and the same for
every family:

| | reads | writes |
|---|---|---|
| `set()`, `clear()`, `PinRef`'s edges | 0 | 1 |
| `read()` | 1 | 0 |
| `toggle()`, `out_toggle(mask)` | 1 | 1 |
| `pull()` | 1 | 1 |
| `output(cfg)`, `input()`, `analog()`, `configure_mask()` | 4 | 4 |
| `function()` | 5 | 5 |

A configuring function adds the clock gate's read, write and read-back, and, on
a pad with a Type-C pull-down, its release. None masks interrupts and none
waits.

`set()` is one store of a constant to a constant address on the Cortex-M0+, the
Cortex-M4 and the Cortex-M33, read in the compiler's output of a release build:
two constants loaded and the store. In a debug build, where nothing is inlined,
it is one call to those same instructions. Cycles have not been measured.

## The suite

One suite judges the driver for every chip that carries the block,
`test/st/gpio_v2_suite.hpp`. It is written against the block's description, and
no verdict depends on the core that runs it. **It passes on
the block's model and on an STM32H562.** A letter is one group of verdicts, and on a board
one command key of the console:

| Letter | What it judges |
|---|---|
| `a` | every port's registers as the program found them, against the chip's table: modes, speeds and pulls after a reset, everything else zero |
| `b` | each configuring function with every option: the pin's fields as asked, every other bit of the port as it was |
| `c` | the sixteen function numbers, in both registers |
| `d` | a pad walked by its own pulls; an input without one follows the wire; analog mode reads 0 on a high wire; an output low wins over a pull-up |
| `e` | over the jumper: push-pull against a pull the other way, open drain, `set()`, `clear()` and `toggle()` from both levels |
| `f` | a set of pads at once: configured, set, cleared, toggled, the port's others untouched; the output register read and toggled where the pads differ from it; BSRR's set over its reset; `PinSet` |
| `g` | `PinRef`, `duty()`, `PinSel::valid()` |
| `h` | the port's clock opened by every configuring function |
| `k` | the configuration lock: four wrong keys, the right one, what it freezes and what it does not |
| `p` | the cycles of a call, printed: it judges nothing |

**On a PC** the ports are the model's (`brio/host/sim_gpio_v2.hpp`), acting on
simulated pads and wires. The letters run on two chips made of RAM, one with the
STM32H5's ports and one with the STM32F4's, at four core speeds. The model lists
every rule of the manual the driver breaks: a port used with its clock off, a
reserved code, a pull left on an analog pad, a pad moved that the package does
not bond, a register the chip has not got. Beside the letters the program stages
what no board can: the wire's edges while a pad changes hands, a handler at
every instant of a toggle, a Type-C pull-down that stands until it is released.

The suite's own strength was measured by breaking the driver and its
description on purpose, one place at a time. Of 112 changes the program on the
PC notices 109, twelve of them by not compiling. The other three make no
difference: a pin cleared through BSRR on a chip that has BRR too, for a `Pin`
and for a `PinRef`, and a mask left uncut before a shift that drops the same
bits.

```bash
(cd test && cmake --preset host && cmake --build --preset host --target test_st_gpio_v2)
build-cmake/host/test_st_gpio_v2
```

**On a board** it is the application `test_st_gpio_v2` of the family's project.
It wants one jumper with no pull-up on it, PC6 to PA3 on an STM32H562, and a few
pads that nothing holds. The jumper is a net of two pads in the board's table of
wires (`test/st/nets_<family>.hpp`); the others are pads the table keeps bare, or
on a net whose other pads are released. Letter `a`
wants a reset before it. Letter `k` freezes one pad until the next reset; run
again without one, it skips the key and judges the rest.

**What it leaves out**: the slew classes, whose codes are read back and whose
edges are not timed; the Type-C release, which is each chip's and has its own
letter in the family's suites; the function numbers' meaning.

## Bench findings

Measured on the chips named, with other suites than this one.

- **A pad that is not in alternate function mode reads low at its peripheral's
  input, whatever the pad's own level is** (STM32G0B1). The port's input path is
  live in every mode but analog; a peripheral's input is another route,
  connected only when MODER says alternate. An SPI master whose NSS pad is a
  plain output sitting high raises its mode fault the instant it looks at that
  input. To give a peripheral a level, hand it the pad.
- **The pulls, open drain and analog mode** (STM32F446RE, two pads read back
  through their own input buffers, ten runs of ten): a pad follows its pull up
  and its pull down; in open drain a high reads 0 over the pull-down and 1 over
  the pull-up, and a low is driven, where push-pull drives the high over the
  pull-down; a pad parked by `release()` reads 0 under a pull-up.
- **`output(level)` on a port nothing had opened** (STM32G031K8): the pad comes
  up at the level asked for, which it can do only because the clock is opened
  before the level is stored.
- **The configuration lock takes hold at the first read of LCKR**
  (STM32H562RG, a pad's pull changed after each step). After the three writes
  alone the pull still moves, a millisecond later too, and a read of another
  register of the port changes nothing. The first read of LCKR answers LCKK 0
  and the pull is frozen from there; the second answers 1. Four wrong keys, each
  read twice, answer 0 and freeze nothing.
- **Two bits of the reset state on which ST's documents disagree** wait for
  letter `a` on a chip: GPIOB's OSPEEDR on the STM32G4, 0 in RM0440 9.4.3 and
  0xC0 in the SVD file, and GPIOA's on the STM32F411, STM32F429 and STM32F469,
  0x0C000000 in RM0383 8.4.3, RM0090 8.4.3 and RM0386 7.4.3 and 0 in the SVD
  files. The tables follow the manuals. On the STM32F446 the two agree on 0.

## Not covered yet

Driver gaps:

- **The configuration lock** as a verb: no program has asked for one.
- **HSLVR** (STM32H5), for a supply under 2.7 V: set above it, "may be
  destructive" (13.4.12). A driver that offers it has to know the supply.
- **SECCFGR** (STM32H5): with the TrustZone off it reads zero and ignores
  writes.
- **The alternate function tables as data.** The numbers are the data sheet's,
  and no header carries a table to check a copy against.

Implemented but not bench-verified:

- **The three families but the STM32H5, with this driver**: the suite has run
  for them on the model alone.
- **The slew classes**: a class changes an edge's slope, which no letter can
  see.
