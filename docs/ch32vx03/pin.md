# GPIO, the remaps and the EXTI (CH32V203 and CH32V303)

This document is for a programmer who needs a pin of a CH32V203 or a
CH32V303: an LED, a button, an analog input, a pad handed to a
peripheral, and for one who moves a peripheral's signals to other pads,
gives up the debug port, or takes a pad's edge as an interrupt or a
wake. Three words are kept apart here: a pad is one of the die's I/O
cells, named by its port and its number (PA9); a pin is that number
within its port (the 9 of PA9, sixteen pins a port); and a package pin
is the lead of the package a pad is bonded to. A package brings out
some of each port's pads, and on the CH32V203's smallest packages one
package pin carries more than one I/O function (the datasheet's note 7,
"Not covered yet" below). `Pin<'A', 9>` names pad PA9 as a type (the
letter and the number in the angle brackets are fixed when the program
is compiled, and a `using` alias gives the type a name), and its
functions configure the pad and drive or read it; `Port<'B'>` works on
a whole port at once, and `PinRef` is a small run-time handle a bus
request carries ([pin.hpp](../../brio/ch32vx03/pin.hpp)). `Afio`
([afio.hpp](../../brio/ch32vx03/afio.hpp)) selects a remap column (one
code of a peripheral's field moves all of that peripheral's pads
together), with the columns as constant tables a driver takes its pads
from; it also holds the debug port's field and tells each pin line of
the EXTI which port feeds it. `Exti`, `ExtiLine<n>` and `ExtInt<Pin>`
([exti.hpp](../../brio/ch32vx03/exti.hpp)) make a pad's edge, or a
peripheral's wake-up, an interrupt or a wake event.

The smallest use, the first lines of the block under "How to use it"
below, an LED and a button:

```cpp
using Led = brio::Pin<'B', 2>;
Led::output();                                   // push-pull, 50 MHz
Led::toggle();

using Button = brio::Pin<'A', 1>;
Button::input(brio::PinPull::up);                // the pull is OUTDR's bit
if (Button::read()) { /* ... */ }
```

Line by line: `Led` names PB2, the WeAct board's LED and, through a
jumper, the evaluation board's ([README.md](README.md), "The boards");
the `using` line configures nothing, and a pad this part's package
does not bond does not compile (the part table, `brio/ch32vx03/parts/`,
the per-part facts `device::` exposes, says which pads each package
bonds). `Led::output()` makes the pad a
push-pull output of the fastest speed class, 50 MHz (the two defaults,
`PinDrive::push_pull` and `PinSpeed::fast`), opening port B's clock
gate first, so a configured pin works with no separate step.
`Led::toggle()` flips the level: one load of OUTDR and one store into
BSHR. `Button` names PA1; `input(PinPull::up)` makes it a pulled input,
whose direction is that pin's bit in OUTDR, written before the
configuration; `read()` is one load of INDR, the level the pad is at.
These lines run in `main()` at setup or from an active object's handler
(an active object is a component of a brio program with its own event
queue, served one event at a time by the kernel,
[docs/learn/introduction.md](../learn/introduction.md)).

What decides whether that works:

- **Which verbs are single accesses, and which race a handler.**
  `set()`, `clear()` and `read()` (and `read_out()`, and the same verbs
  of a `PinRef`) are one store into BSHR or BCR, or one load, legal from
  any context, an interrupt handler included; `toggle()` is a load and
  one store, which another pin's handler cannot split. The configuring
  verbs - `output()`, `input()`, `analog()`, `function()`, `release()`,
  `lock()` and the port's `configure()` and `configure_pins()` - carry
  read-modify-writes with no guard of their own: of the configuration
  register whose eight pins the configured one shares (all but
  `lock()`, whose key sequence is three stores into LCKR), and, through
  `Port::clock_on()`, of RCC_PB2PCENR, whose gate bits every port shares
  with AFIO, ADC1 and ADC2, TIM1, SPI1, USART1 and, on the CH32V303RC
  and VC, TIM8, TIM9 and TIM10. So a configuring verb belongs to setup
  or to one active object, and one that must run beside an interrupt
  handler that configures any port, or opens or closes any gate of that
  register, is masked (pfic.hpp's `InterruptGuard`). `Port::out_write()`
  is one store, but of OUTDR whole: it takes every pin of the port with
  it.
- **The gate, and a level asked before the first configuration.** A
  store into a port whose gate is shut is lost: measured on the
  CH32V203C8T6 with PB5, a `set()` made before the port's first
  configuration leaves OUTDR's bit 0 and the pad low, while the same
  store after `Port<'B'>::clock_on()` lands (the CRC behind its shut
  gate drops a store the same way, [crc.md](crc.md)). So the level verbs
  `set()`, `clear()`, `toggle()` and `read()` are for a configured port,
  and `output(level)` and `input(pull)` with a pull open the gate
  themselves before they store the level or the pull's direction and
  configure the pin: a pin's first configuration gives the level asked
  from the first instant, and a pull whose bit is written lands.
- **The lock is silent.** A pin frozen by the configuration lock keeps
  its nibble through every configuring verb, which writes and is
  ignored (measured, below), and stays frozen until the next reset.
- **For a line, the vector bound by the program.** The EXTI example
  under "How to use it" binds `exti1_handler`, the crt's name for that
  vector (the crt is the startup code that runs before `main()`,
  [startup_ch32vx03.S](../../ch32vx03/src/glue/startup_ch32vx03.S)),
  with `BRIO_CH32_VECTOR(name) { body }` or one of its two forms, the
  one spelling of a binding ([platform.md](platform.md)). A line enabled
  with its vector left unbound runs the crt's weak `default_handler`, a
  spin loop, with no fault and no message. On the CH32V303's images,
  built with the F extension and the hardware prologue on (the project's
  `CH32VX03_HPE` option, a CMake option of the `ch32vx03/` project,
  chosen at configure, on by default), `BRIO_CH32_VECTOR` makes a naked
  trampoline (a handler with no prologue of its own, which calls the
  body as an ordinary function) whose body must do no floating-point
  work; a body
  that does binds with `BRIO_CH32_VECTOR_FLOAT`, and a leaf (a handler
  that calls no function and touches no floating-point register) may
  bind with `BRIO_CH32_LEAF_VECTOR`, as the suite's handlers do.

The rest of this page, in order: the documents of record; what the
silicon does, the pad, the remaps and the lines; the types and verbs of
the three headers; how to use it, one block per use; the bench findings;
and what is not covered.

The pads of RM chapter 10 and the external interrupt lines of 9.4:
sixteen pins a port over five ports, four configuration bits a pin,
pulls that live in the output register, two remap registers that move
whole peripherals between pad sets, and twenty-two lines of which
sixteen are pins.

## Documents of record

The CH32F/V20x_V30x_V31x reference manual V2.3 (10.1 and 10.2 for the
modes, 10.2.11 and 10.3.2 for the remaps with tables 10-15 to 10-46,
10.3.1 for the registers and the lock, 9.4 and 9.5.1 for the lines with
table 9-3 for what lies above the pins), the CH32V203 datasheet V2.8 (3.2's pin tables for the
bonding and for which remapped function reaches which pad of each
package, note 4 for the oscillator's pads, note 7 for the shorted pins
of the small packages), the CH32V303/305/307/317 datasheet V3.5 (3.2's
pin tables, whose note 4 says the LQFP100's PD0 and PD1 are pads of
their own, and 3.3's table 3-4 of alternate and remapped functions), and
the device class notes all three are full of - CH32V20x_D6 for every
part up to the CH32V203C8, CH32V20x_D8 for the CH32V203RB and
CH32V30x_D8 for the four CH32V303. Drivers:
[brio/ch32vx03/pin.hpp](../../brio/ch32vx03/pin.hpp),
[afio.hpp](../../brio/ch32vx03/afio.hpp),
[exti.hpp](../../brio/ch32vx03/exti.hpp). Reference suite:
`test_vx03_pin` (a suite's letter is one command key of its console and
the group of verdicts it runs; `z` is the key that runs every letter
but `k`, which wants a finger on the KEY, in the order they are
registered, `e` last because it locks PC13 until the next reset).

## What the silicon does

### The pad

- **One nibble a pin, CNF above a two-bit MODE** (10.3.1.1), sixteen
  pins a port split over CFGLR (0..7) and CFGHR (8..15). MODE carries a
  speed: 00 input, 01 output at 10 MHz, 10 at 2 MHz, 11 at 50 MHz. CNF
  under an input means analog (00), floating (01) or pulled (10), with
  11 reserved; under an output it means push-pull (00), open-drain
  (01), alternate push-pull (10) or alternate open-drain (11). Fifteen
  configurations in all, and the reset one is 0x4, a floating input.
  The block is the same on the three device classes.
- **Pulls have no register**: an input with CNF 10 is pulled, and the
  direction is that pin's bit in OUTDR - 1 up, 0 down (10.3.1.4).
  Setting a pull therefore writes the output data register of a pin
  that is an input. Measured both ways on four pads, and on every
  free pad of ports C, D and E of the LQFP100 at once.
- **The pulls are the input driver's** (10.2.7: an output mode disables
  them), so a released open-drain output is not held anywhere by the
  chip. Measured: from a low level, an open-drain output with a one in
  OUTDR leaves its pad low - there is no P-MOS and no pull to take it
  up - and the same pad reads high the moment it becomes a pulled-up
  input.
- **An analog pad's input driver is off**: INDR reads zero on it
  whatever the pad is at (10.2.9). Measured on a pad that read high an
  instant earlier.
- **BSHR sets from its low half and clears from its high half**, BCR
  clears, and both are write-one: a zero touches nothing, so a masked
  store leaves every other pin of the port alone. There is no toggle
  register - `toggle()` reads OUTDR and writes both halves of BSHR in
  one store, which is atomic against a handler on another pin. Writing
  OUTDR whole is the other kind of verb and takes every pin with it.
- **A port's clock gate is closed out of reset** and every configuring
  verb opens it - port E's gate, IOPEEN, the LQFP100's alone, like the
  other four. Measured on ports C, D and E: the gate closed by hand,
  then the pads configured, then the gate reads open. And a level asked
  as a port's first configuration lands: the gate closed by hand again,
  `output(true)` on PC13, OUTDR's bit and the pad read 1 (the verb opens
  the gate before the store; a store behind a shut gate is lost, measured
  on the CH32V203C8T6 as "What the silicon does" says).
- **The unbonded pins of a port do not read the manual's reset value.**
  Measured on the CH32V203C8T6's LQFP48, whose port C brings out three
  pins: after a peripheral reset pulse GPIOC reads CFGLR = 0x00000000
  and CFGHR = 0x44400000 - three nibbles of 0x4 for PC13..PC15 and zero
  everywhere else, where 10.3.1.1 gives 0x44444444 for both registers.
  On the CH32V303VCT6's LQFP100, which bonds all sixteen, the same pulse
  leaves 0x44444444 in both. A program that checks a whole
  configuration register against the manual is checking the package.
- **Whether the oscillator's pads are PD0 and PD1 is the part's
  question** (both datasheets' note 4). On most parts OSC_IN and OSC_OUT
  can be handed to port D through a remap (below); the CH32V203RB's
  "cannot be reused as PD0 and PD1", the smallest CH32V203 packages
  bring out no oscillator pad at all, and on the CH32V303VC's LQFP100
  PD0 and PD1 are pads of their own beside two oscillator pads that are
  not port D's - measured, every pad of port D of that package driven
  both ways and pulled both ways. The part table states which
  (`device::osc_pads_as_pd0_pd1`).
- **The configuration lock is a one-way door** (10.2.5, 10.3.1.7). The
  key sequence - write LCKK with the mask, write the mask, write LCKK
  with the mask, then read twice - freezes the nibbles of the pins in
  the mask, and only a reset undoes it: there is no unlock. Measured on
  PC13 of both parts: LCKR reads 0x00012000 afterwards and a
  configuration write leaves the nibble where it was.

### The remaps

- **A remap is a column, not a pin**: AFIO_PCFR1 and AFIO_PCFR2 hold one
  field per peripheral and its value selects a whole column of the
  chapter's tables (10.2.11), so SPI1's four signals move together and
  TIM1's nine do. The datasheets' own pin tables name the remapped
  function on each pad of each package, which is the per-package half
  of the same statement.
- **Which columns exist is the device class's question.** On the
  CH32V20x_D6: USART1 has two columns and not four (its high bit is
  AFIO_PCFR2 bit 26, which 10.3.2.2 excludes for the D6, the D8 and the
  D8W alike); UART4 reads table 10-27 and not 10-26, so its default pads
  are PB0/PB1 and its remap is PA5/PB5 - and only the CH32V203C8 of the
  small parts has a fourth serial port at all. On the CH32V30x_D8 the
  same fields reach further: USART1 has all four columns, UART4 reads
  table 10-26 (PC10/PC11 by default, PB0/PB1 and port E's PE0/PE1 as
  remaps), and the class's own blocks bring their own fields - TIM8's
  two columns, TIM9's and TIM10's four each (tables 10-20 to 10-22, the
  upper two port D's and "only LQFP100"), UART5..UART8's (tables 10-28
  to 10-31), SPI3's two with I2S3 moving beside it, the four ADC
  trigger remaps that hand an ADC's external trigger from an EXTI line
  to TIM8 (tables 10-37 to 10-40), and FSMC_NADV (10-42). Those exist
  on the parts that have the block, which the part table says. CAN2's
  field and the Ethernet's belong to blocks no part of the two series
  carries, and are named only to be refused.
- **Two of those class notes are the silicon's, not the manual's.**
  Measured on the CH32V203C8: USART3's two bits and TIM2's
  internal-trigger bit are read-only at zero - a write of 01 into
  USART3_RM reads back 00, and a write of 1 into TIM2ITR1_RM reads back 0.
  The first settles 10.3.2.2's ambiguous note (4), "default mapping
  (00b) only exists for CH32V20x_D6, CH32F20x_D6", in favour of "on this
  class the default mapping is all there is"; the second contradicts its
  note outright, which gives the bit to "CH32F2x, CH32V2x ... whole
  series chips". On the CH32V303VCT6 both fields take the same writes
  and read them back. The driver refuses both on the D6 and offers them
  on the other two classes, which is what the silicon of each answers.
- **A column whose pads this package does not bond is a
  disconnection**, not a remap: TIM1's complete mapping is port E, which
  only the LQFP100 has; TIM3's is PC6..PC9, which only the 64- and
  100-pin parts bond; USART2's and USART3's upper columns need
  PD3..PD12. Wherever the manual states the limit in words - "only
  LQFP100", "64-pin and above" - the bonding table says the same thing,
  so the driver asks the bonding. The CH32V303's three extra advanced
  timers are judged by their four channel pads, because TIM10's upper
  columns start on PD0/PD1, which the 64-pin package bonds only as its
  oscillator's.
- **The oscillator's two pads become GPIO through a remap** (10.2.11.2,
  both datasheets' note 4): where the part shares them (above), PD0/PD1
  are OSC_IN/OSC_OUT after every reset and PCFR1 bit 15 hands them to
  port D. The parts the documents name are exactly the parts whose
  package shares them; on every other part the field is refused, there
  being nothing to hand over.
- **SW_CFG (PCFR1 26:24) gives the debug port away.** 100 turns the
  two-wire port off and makes PA13/PA14 plain pads until the next
  reset; the field is read here and written only through a verb spelled
  long enough that nobody reaches it by accident.
- **AFIO_ECR is an event output** (10.3.2.1): EVOE brings a core
  "EVENTOUT" signal out on a pad of ports A..D (the field's other codes
  are reserved). The register takes a port and a pin and reads them
  back, measured on both parts; what raises that signal on the QingKe V4
  is named in no document of this family - the signal is the
  Cortex-M3's, of the CH32F20x half of this manual.

### The lines

- **Twenty-two lines** (table 9-3, 9.5.1's registers carry bits [21:0]):
  sixteen pin lines, then the PVD (16), the RTC alarm (17) and the
  peripheral wake-ups - the USB device controller's (18), which on the
  CH32V30x_D8, a class with no such controller, the table's note gives
  to the USBFS/OTG one; the Ethernet's (19); the USBFS controller's
  (20); and on the CH32V20x_D8 alone the internal 32 kHz calibration's
  (21). Which of them a part has follows its peripherals, and the part
  table states it (`device::exti_lines`): the CH32V303 has 18 and 20 and
  neither 19 nor 21. On the CH32V303VCT6 line 18's software trigger
  pends interrupt 58 and line 20's pends 84, read over the debug port
  ([README.md](README.md)), and a host's resume raises line 18 alone
  ([usbfs.md](usbfs.md)).
- **The line number is the pin number and the port is a choice**
  (10.2.3): PA1, PB1, PC1, PD1 and PE1 all reach EXTI1 and only one of
  them at a time, chosen four bits at a time in AFIO_EXTICR1..4 - port
  E's code, 0100, reachable only on the package that bonds it. The
  silicon does not arbitrate - the last write takes the line - so the
  driver refuses a claim on a line another port is using and offers a
  `steal()` that says what it does. Measured: with the line stolen, the
  old pad's toggles arrive nowhere; with line 5 pointed at port E, PE5's
  edges arrive and PB5's do not.
- **The vectors**: lines 0..4 have one each, 9..5 share one and 15..10
  share another; the PVD's, the RTC alarm's and the two USB wake-ups
  take the vector of the peripheral they belong to. A shared handler
  reads the flags of its own lines, clears them and dispatches on what
  fired - measured, ten edges over two lines of one vector, each
  counted on its own line.
- **There is no level sense and no clock gate.** RTENR and FTENR are
  the whole of the trigger selection, and there is no EXTIEN bit in
  RCC_PB2PCENR: the block is simply there, and its edge detection is
  asynchronous.
- **A line enabled nowhere raises no flag** - measured, for a pad's edge
  and for the software trigger alike - although 9.5.1.5 says a software
  trigger sets the flag whatever the enables hold. A line enabled in
  INTENR with its vector masked at the controller does raise the flag,
  which is how a program polls one; the flag is write-one-clear.
- **The software trigger's bit stands until the flag is cleared.**
  Measured: after `SWIEVR` is written, the bit reads back 1, and
  clearing the line's flag clears it - the STM32F1's rule for this
  register, and not the sister family's self-clearing store. The
  driver's `trigger()` is a read-modify-write of one bit for that
  reason.
- **An edge from another pad costs what a pad's own edge costs.**
  Measured on the CH32V303VCT6 with PA6 strapped to PA1: a rising edge
  written on PA6 reached the handler's first statement on PA1's line 17
  to 20 core cycles after the store, 64 times out of 64 - the same 17
  to 20 as PA1 raising its own line.
- **A line in EVENR ends a WFE with no handler and no flag** (9.4.2).
  Measured: from a latched line event to the platform's `idle()`
  returning, 15 core cycles on the CH32V203C8T6 and 34 on the
  CH32V303VCT6, with the flag down and the controller's pending bit
  down on both.

## Types and verbs

[pin.hpp](../../brio/ch32vx03/pin.hpp): `Pin<'A', 1>` - `output(level,
drive, speed)`, `input(pull)`, `analog()`, `function(drive, speed)`,
`release()`, `set()`/`clear()`/`toggle()`, `read()`/`read_out()`,
`nibble()`, `lock()`/`locked()`, `ref()` for the runtime `PinRef` a bus
request carries (`set`/`clear`/`write`/`toggle`/`read`, all of which do
nothing and read low on a null one), and the constexpr `Pad` the remap
tables are made of; a `PwmChannel` with max 1, so a bare pin drives an
`RgbLamp`. `Port<'B'>` -
the registers, `clock_on()` (called by every configuring verb),
`in()`/`out()`, the masked stores `out_set`/`out_clear`/`out_toggle`,
the whole-port `out_write`, `configure(pin, nibble)` and
`configure_pins(mask, nibble)`, `nibble(pin)`, and the lock in both
faces (`lock<Mask>()` checked at compile time, `lock(mask)` at run
time) with `locked()`/`locked_pins()`. `pin_nibble(mode, drive, speed)`
is the encoding, `pad_bonded(pad)` the bonding question. A port the
package does not bond, port E included, is a compile error.

[afio.hpp](../../brio/ch32vx03/afio.hpp): the columns as constexpr data -
`afio_tim1_pads(code)` .. `afio_tim4_pads`, `afio_tim5_pad_set`,
`afio_tim8_pads`, `afio_tim9_pads`, `afio_tim10_pads`,
`afio_usart1_pads` .. `afio_usart3_pads`, `afio_uart4_pads` (whose
table is the class's), `afio_uart5_pads` .. `afio_uart8_pads`,
`afio_usart_pads(instance, code)` and `afio_usart_code_for(instance,
tx)` (the code whose column puts TX on a pad, 0xFF where none does),
`afio_spi1_pads`, `afio_spi3_pads`, `afio_i2s3_pads`, `afio_i2c1_pads`,
`afio_can1_pads`, `afio_can2_pads`, and the fixed columns
`afio_spi2_pad_set` / `afio_i2s2_pad_set` / `afio_i2c2_pad_set` of the
instances with no remap field - plus `Remap`, the enumeration of the
fields the two series have, `afio_field_present(remap)` (the class),
`afio_remap_has_code(remap, code)` (the class and the bonding),
`afio_column_fully_bonded()`, `afio_advanced_timer(n)`, and `Afio`:
`remap(r, code)` refusing what the part has not, `remap<R, Code>()`
refusing it at compile time, `remap_code(r)` and its compile-time face
`remap_code<R>()` (USART1's code read across both registers where the
class has the high bit), `exti_source(line, port)` and its read-back,
`event_output(port, pin)`, `debug_config()`/`debug_port_enabled()` and
`disable_debug_port_until_reset()`.

[exti.hpp](../../brio/ch32vx03/exti.hpp): `Exti` - `implemented(line)`,
`implemented_mask()`, `irq(line)` (an optional: a line with no vector
named in this stratum answers nothing), `vector_lines(irq)`,
`sense(line, ExtiSense)` and its read-back, `interrupt(line, on)`,
`event(line, on)`, `trigger(line)`/`triggered(line)`,
`pending()`/`clear()`/`clear_lines()`, `select(line, port)` /
`steal()` / `selected()` / `in_use()`, `isr(lines)` for a vector's body
and `served(fired, line)` for its dispatch, `release(line)`.
`ExtiLine<n>` names a line as a constant (a line this part has not got
is a compile error) and `ExtInt<Pin>` names one through its pad -
`claim(pull)`, `select()`, `steal()`, `configure(sense)`, `arm(on)`,
`event(on)`, `trigger()`, `pending()`, `clear()`, `served(fired)`,
`release()`. `exti_lines_distinct<...>()` is the compile-time check an
application puts on its own set of lines.

## How to use it

A pad, and a pad handed to a peripheral:

```cpp
using Led = brio::Pin<'B', 2>;
Led::output();                                   // push-pull, 50 MHz
Led::toggle();

using Button = brio::Pin<'A', 1>;
Button::input(brio::PinPull::up);                // the pull is OUTDR's bit
if (Button::read()) { /* ... */ }

using Tx = brio::Pin<'A', 9>;
Tx::function();                                  // alternate push-pull
```

A whole port at once, and a configuration frozen for good:

```cpp
brio::Port<'B'>::configure_pins(0x00F0u,
    brio::pin_nibble(brio::PinMode::output, brio::PinDrive::push_pull,
                     brio::PinSpeed::fast));
brio::Port<'B'>::out_set(0x00F0u);               // the other pins untouched

(void)brio::Pin<'C', 13>::lock();                // until the next reset
```

A peripheral on a remapped column - the code and the pads from the same
table:

```cpp
constexpr brio::SpiPadSet pads = brio::afio_spi1_pads(1);   // PA15/PB3/PB4/PB5
static_assert(brio::afio_remap_has_code(brio::Remap::spi1, 1));
brio::Afio::remap<brio::Remap::spi1, 1>();
```

A serial port asked for by its pad, whichever class the part is:

```cpp
constexpr uint8_t code = brio::afio_usart_code_for(4, brio::Pad{'C', 10});
static_assert(code != 0xFFu, "no column of this part puts UART4's TX on PC10");
```

A pad as an interrupt, and the same line as a wake event:

```cpp
using Sense = brio::Pin<'A', 1>;
using Line = brio::ExtInt<Sense>;

Line::claim(brio::PinPull::up);                  // input + pull + EXTICR
(void)Line::configure(brio::ExtiSense::falling);
(void)Line::arm(true);
brio::Pfic::enable(*Line::irq());                // exti1

BRIO_CH32_VECTOR(exti1_handler) {
    const uint32_t fired = brio::Exti::isr(brio::Exti::vector_lines(brio::Irq::exti1));
    if (brio::Exti::served(fired, Line::line)) { /* ... */ }
}

(void)Line::arm(false);
(void)Line::event(true);                         // ends idle() with no handler
```

util/input_scanner.hpp's `InputScanner` takes any type with a `read()` -
`struct Contact { static bool read() { return Sense::read(); } };` - and
publishes an `InputEdge` per debounced flip, which is the polled way to
the same question.

## Bench findings

The reference suite is `test_vx03_pin`: **30 pass, 0 fail, 1 skipped**
in `z` on the CH32V203C8T6 and on the CH32V303CBT6, ten runs alike on
each - the skip the PA6-PA1 strap's letter, the strap absent on both
boards, and their LQFP48 bonding no free pad of ports C, D or E for the
letter that walks them. Those two letters were measured on the
CH32V303VCT6 alone, which was not run with today's suite; the findings
that name it were measured on it. The letter `k` is by name, since it
needs a finger. The suite
runs with NO WIRE but one optional strap: a pad reads its own level
through the input register in every mode but analog, and that pad's own
output feeds the EXTI line of its number, so senses, edges, flags and
the event mode are all measurable on a bare board. The strap, PA6 to
PA1, carries an edge from one pad to another pad's line; the letter
that uses it tests for it first and says "no wire" otherwise. The tree
runs on the HSI's PLL at 144 MHz because one of the remaps hands the
crystal's pads to GPIO. `z` is repeatable: run twice in a row on the
CH32V203C8T6 it gave the same verdicts, the second time with PC13
already locked from the first.

- **The nibble**: a configuring verb opens the port's clock gate; a
  reset port holds 0x4 in the nibble of every pin it bonds, and on the
  CH32V203C8T6's LQFP48 ZERO in the others (GPIOC: CFGLR 0x00000000,
  CFGHR 0x44400000) where the CH32V303VCT6's LQFP100, bonding all
  sixteen, reads 0x44444444 twice - and so does the CH32V303CBT6's
  LQFP48, which bonds PC13..PC15 alone: the zeros are the CH32V203's
  die, not the package; all fifteen configurations of
  10.3.1.1 land as `pin_nibble()` spells them, 15 of 15 in the low
  register (PA1) and 15 of 15 in the high one (PB12), on both parts;
  BSHR's two halves, BCR and `toggle()` do what the chapter says.
- **The pulls**: four floating pads read high pulled up and low pulled
  down a microsecond after each switch, and the direction is OUTDR's bit
  under nibble 0x8, both ways, on both parts.
- **The open drain**: a push-pull output drives its own pad both ways;
  an open-drain output with a one in OUTDR does not drive it high (the
  pad stayed low at the store and 100 us after it) and does pull it low;
  the same pad reads high once it is a pulled-up input; an analog pad's
  input register reads zero on a pad that read high an instant before.
- **The whole-port verbs**: `configure_pins()` writes one nibble into
  the six pins of a mask; the mask set, cleared, toggled and written
  whole reads back on INDR (0x1F8 for PB3..PB8); the three masked
  stores leave the pin beside the mask alone and the whole-port store
  takes it with them.
- **Ports C, D and E on the LQFP100**: port C's thirteen free pads
  (PC0..PC12), all sixteen of port D and all sixteen of port E, each
  port as one mask, followed the output register high, low and in the
  0x5555 pattern, and the pulls up and down, read back on their own
  input; each port's gate was closed by hand and opened by the verb.
  PE5 pointed at line 5 through EXTICR's port-E code raised 5
  rising edges for ten toggles, and PB5's four toggles after it raised
  none.
- **The remaps on the CH32V203C8T6**: nine columns written, read back
  and restored (SPI1, I2C1, UART4, TIM1, TIM2, TIM3's partial, both of
  CAN1's and the oscillator's pads as GPIO); twenty-six refused as absent
  (USART2's and USART3's remapped columns, UART4's codes 2 and 3, TIM1's
  port-E column, TIM3's full one, TIM4's, TIM5's channel 4, TIM2's
  internal trigger, the Ethernet's pulse-per-second and the CH32V303's
  fields); USART3_RM and TIM2ITR1_RM written RAW read back zero, which is
  why the driver refuses them there - and so did UART4's field's high
  bit: its code 2, table 10-27's x0 with that bit set, read back 0, so
  the class's codes 2 and 3 name no column and are refused.
- **The remaps on the CH32V303VCT6**: thirty-one columns written, read
  back and restored - every field the chapter gives the class, TIM8's,
  TIM9's and TIM10's, UART4..UART8's, SPI3's, the four ADC trigger
  remaps and FSMC_NADV among them - and four refused as absent: the
  oscillator's pads as GPIO (not this package's field), the Ethernet's
  pulse-per-second, CAN2's and the Ethernet's receive pads; PCFR1 and
  PCFR2 read zero after the restore; USART3_RM written 01 and
  TIM2ITR1_RM written 1 read back as written, which is what the driver
  offers on this class; and USART1's code read across both registers
  as 0, its upper columns never written because each moves this
  console's TX off PA9.
- **The remaps on the CH32V303CBT6**: ten columns written, read back and
  restored and twenty-five refused as absent; USART3_RM written 01 and
  TIM2ITR1_RM written 1 read back as written, as on the CH32V303VCT6,
  and USART1's code read 0 across both registers.
- **On every part**: the debug port's field reads 0 through all of it,
  and AFIO_ECR takes a port and a pin, reads them back and turns off
  again, ports A..D alone.
- **The lines**, the same numbers on every part: ten toggles of PA1 on
  its own line 1 are five rising, five falling and ten of both edges,
  one interrupt each; a line with neither edge enabled is silent under
  a toggling pad; the flag of a line armed in INTENR with its vector
  shut stands for a poller and is cleared by writing one; an edge on a
  line enabled nowhere raises no flag; the software trigger raises the
  flag of an armed line, its own bit stands until the flag is cleared,
  and one trigger is one interrupt; the 9..5 vector counted three edges
  of PB5 and two of PB6 with neither line stealing the other's, in five
  entries, and the 15..10 vector six of PB12 and four of PB13 in ten;
  and a line taken from PA1 by `steal()` counted none of its four
  toggles afterwards.
- **The wire** (CH32V303VCT6): twenty toggles of PA6 counted twenty
  edges on PA1's line, and a rising edge reached the handler 17 to 20
  core cycles after the store that made it, 64 of 64 - against 17 to 20
  for PA1 raising its own line.
- **The event mode**: `idle()` with nothing armed waits one kernel tick;
  with a line's event already latched it returns, with no tick at all,
  no flag raised and no pending interrupt, after 67 core cycles on the
  CH32V203C8T6 and the CH32V303CBT6 alike - timed by the kernel's cycle
  count read on each side, the two reads included - and after 34 on the
  CH32V303VCT6, timed by two raw reads of the core timer.
- **The KEY's pad** (letter `k`, by name, on the CH32V203C8T6's board):
  a thousand samples at 10 ms with nobody pressing the button read low
  every time; pressed, the pad under its pull-down read high through
  every press and low between them, and under its pull-up never moved
  ([../boards/weact-ch32v203c8.md](../boards/weact-ch32v203c8.md)).
- **A port's reset pulse undoes a standing lock, whole** (letter e, three
  runs on each of the CH32V203C8T6 and the CH32V303CBT6, a reset between):
  PC13's nibble locked, LCKR 0x12000 and a configuration write ignored;
  port C's reset pulse over the lock left LCKK 0 and LCKR 0, the nibble
  at its reset value, and the next write took - a write takes exactly
  when LCKK no longer stands. A lock mask naming a pad the package does
  not bond is refused.
- **The device controller's wake-up is line 18** (`test_vx03_usb` letter
  s on the CH32V203C8T6, in each of its ten turns with the host): with
  lines 18 and 20 armed under a host's suspend, the host's resume reached
  the core through line 18 - at the resume, not at the suspend - and
  never through line 20 ([usb.md](usb.md)).

## Not covered yet

Driver gaps, each with its reason:

- **What the KEY on PA0 does when pressed on the CH32V303's evaluation
  board** (the WeAct CH32V203C8T6 board's is measured, above). The
  evaluation board's KEY, jumpered to the same pad, ties it to ground
  through 10 kOhm when pressed and leaves it floating otherwise (its
  schematic), so a program reads it through the pad's own pull-up; a
  press during letter `k` would measure it.
- **PC14/PC15 as GPIO** (10.2.11.1: the LSE's pads are port C's pins
  with LSEON clear): both boards carry a 32 kHz crystal on them and the
  backup domain's own chapter runs on it ([rtc.md](rtc.md)), so
  stopping that oscillator to take the two pads would cost that
  chapter its clock.
- **The remap columns no chapter has followed a signal onto**: CAN1's
  two, which have no driver here; I2C1's second, whose pads carry no
  bus on either board ([i2c.md](i2c.md)); and of the CH32V303's, every
  column the timer chapter did not drive - TIM8's second, TIM9's and
  TIM10's upper three - with UART5..UART8's, SPI3's second and the ADC
  trigger remaps, which belong to chapters that name their own column.
  The tables are data here and the fields are verbs whose write and
  read-back are measured; where a chapter uses a column it measures
  the signal on the pad - the fourth serial port's second column
  ([usart.md](usart.md)), SPI1's second and TIM2's partial remap under
  it ([spi.md](spi.md)), and TIM8's, TIM9's and TIM10's default
  columns and TIM3's external trigger on PD2 ([tim.md](tim.md)).
- **The fields of absent blocks**: CAN2's and the Ethernet's receive
  pads. Each belongs to a block no part of the two series carries, so
  no verb reaches them - and on the CH32V203's classes the CH32V303's
  own fields are refused the same way.
- **What drives the event output.** AFIO_ECR is implemented and
  measured as a register; no document of this family names an
  instruction or a signal that raises EVENTOUT on the QingKe V4 core, so
  a program that enables it has connected a pad to something this
  project cannot describe.
- **The shorted pins of the three smallest packages.** The CH32V203
  datasheet's note 7 says the 20- and 28-pin packages tie at least two
  I/O functions to one physical pin and that driving both is a hazard;
  the part tables state the bonding pin by pin, and nothing here
  refuses to configure both halves of such a pin.

Implemented but not bench-verified, each with what would measure it:

- **The ten parts other than the CH32V203C8, the CH32V303CB and the
  CH32V303VC.**
  The stratum compiles for all thirteen both ways the hardware prologue
  can be built, and the refusals are checked per part by the family
  fixture; what would measure the rest is a board. Two answers are the
  CH32V203RB's alone - its class's reading of the USART3 and UART4
  fields, and EXTI lines 19 and 21 - and one is the smaller CH32V303's:
  the oscillator's pads handed to port D, which the LQFP100 has no field
  for.
- **USART3's partial column 10b on the CH32V303.** The field takes the
  code and the driver offers the column where the package bonds it; its
  TX and RX are PA13 and PA14, the debug port's own pads, and the
  manual gives the column to some lots alone - its V2.5 revision to
  some lots of the D8 classes alone. A program that gives the debug
  port away, on a die of a known lot, would measure it.
- **Line 20 on the CH32V203**, the host/device controller's wake-up on
  that part: the device controller's resume comes on line 18 (above), and
  the host/device controller's pads PB6/PB7 carry no connector on the
  WeAct board; a board with one would measure it.
- **The configuration lock on a whole mask**: the suite locks one pin of
  one port, which is all it can afford when the lock stands until a
  reset or the port's reset pulse.
