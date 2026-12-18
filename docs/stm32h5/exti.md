# EXTI (STM32H5)

This document is for a programmer who wants an interrupt from a pin on
an STM32H5 - a button, an edge from a sensor, a line that wakes the chip
- or an event that ends a `WFE`. The STM32H5 keeps no interrupt in GPIO:
every edge sense, pending bit and wake-up line is the extended interrupt
and event controller's (EXTI, RM0481 ch. 18), driven by
`brio/stm32h5/exti.hpp`. `ExtInt<Pin>` is the line of one pad as a type,
`Exti` the block for a program that names a line by number.

The smallest use, the WeAct boards' user key on PC13 (pressed reads
high), an excerpt that assumes the clock is set and interrupts are
enabled:

```cpp
#include "stm32h5/exti.hpp"

using KeyInt = brio::ExtInt<brio::Pin<'C', 13>>;    // line 13, port C

void key_setup() {
    (void)KeyInt::claim(brio::PinPull::down);       // input with its pull, EXTICR -> port C
    (void)KeyInt::configure(brio::ExtiSense::rising);
    (void)KeyInt::arm(true);                        // EXTI_IMR: the line interrupts
    brio::Nvic::enable(KeyInt::irq());              // EXTI13_IRQn
}

extern "C" void EXTI13_IRQHandler() {
    if (brio::Exti::isr(KeyInt::mask).rising != 0u) {
        // post an event to the active object that owns the key
    }
}
```

The verbs - the driver's functions, each named for what it does -
answer `false` for a refusal (a direct line has no trigger, a
port the part has not got has no EXTICR code); the casts above discard
answers that cannot be false for this pad. `ExtInt`'s `configure()` is
`Exti::sense()` and its `arm()` is `Exti::interrupt()`, each for the
pad's own line.

PC13 is the pad ES0565 2.2.1 names on the LQFP packages: toggling it
may disturb the LSE crystal on the neighbouring pads. A key read now and
then is not a toggling output, but a program that runs the RTC or the
LPTIM timebase on the LSE keeps PC13's edges rare (the board file,
`boards/h562rg/board.hpp`, says the same).

**The prerequisite that decides correctness: a line is one pin number
shared by every port.** PA3, PB3 .. PI3 all reach line 3, and the last
write to EXTICR decides which; nothing warns. A program that arms two
pads with the same pin number states
`static_assert(brio::exti_lines_distinct<A, B>())` and gets a compile
error instead of a quiet pad. And an edge sets a pending bit only while
the line's interrupt is unmasked (18.4.1, measured below): a line cannot
be polled without being armed.

## Documents of record

- RM0481 Rev 6, ch. 18 (EXTI): 18.3.2 table 157 (the line connections),
  18.4 (the configurable and direct inputs), 18.4.3 (the multiplexer),
  18.5 table 158 (the masks), 18.7 (the registers).
- ES0565 Rev 9, revision X: nothing touches the EXTI itself; 2.2.32
  (LPTIM2_CH1 on line 49) is acted on in `stm32h5/lptim.hpp`. ES0621
  Rev 3, the STM32H523's, carries it as 2.2.17, and PC13's as 2.2.1.
- PM0264 Rev 8, 2.4.7.1 (exception entry: the stack frame pushed and the
  vector fetched) for what the latency contains; neither PM0264 nor the
  Cortex-M33 TRM prints the entry's cycle count.
- The device headers (`third_party/cmsis-device-h5/`): `EXTI_TypeDef`,
  the per-class `EXTI_IMRn_IM_Msk` and the `EXTI_RTSRn_RTx` bits the
  reserve reads (`stm32h5/device_tables.hpp`).

## What the silicon does

Sixteen GPIO lines, lines 0..15, each a CONFIGURABLE input (rising and
falling trigger bits, a software trigger, two pending registers, an
interrupt mask and an event mask), and on the STM32H562 42 more lines of
peripherals, 16..57 (table 157): the PVD on 16, the RTC and TAMP on
17..20, the serial blocks', SPIs' and I2Cs' wake-ups, the LPTIMs on 38,
39 and 54..57, the Ethernet wake-up on 46, the USB and UCPD, LPTIM2's
channel 1 on 49, the DTS on 50 and the UVM on 53. On the STM32H562 the
configurable ones among them are 16, 46, 50 and 53; every other is
DIRECT: the peripheral keeps the flag and raises its own interrupt, and
the EXTI only wakes the system. (Line 49 is configurable on the
H543/H553 alone, table 157's footnote 4, as are 58 and 59.)

The inventory, each feature used or declined:

- **The port multiplexer** (EXTICR, codes 0x00 port A to 0x08 port I):
  used - `Exti::select()`, `ExtInt::select()`; a port the header does not
  declare is refused at compile time by `ExtInt` and at run time (false,
  nothing written) by `Exti::select(line, port)`.
- **Rising, falling, both** (RTSR, FTSR): used - `ExtiSense`. No level
  sense exists (18.7.1's note).
- **Two pending registers** (RPR, FPR, write-one-to-clear): used - the ISR
  body returns the two halves apart, so a both-edges line says which edge
  came.
- **The software trigger** (SWIER): used - `trigger()`, a rising edge that
  pends only an unmasked line.
- **One vector per GPIO line** (EXTI0_IRQn .. EXTI15_IRQn on every part of
  the family): used - a handler serves exactly one line. `isr(lines)`
  still takes a mask, as it must on a family whose lines share a vector
  (the STM32G0's EXTI0_1, for one), and `exti_vector_lines()` gives the
  one bit each vector owns here.
- **The CPU event** (EMR, the EVG to the core's event input): EMR is
  written - `event()`; a `WFE` ends on it with no interrupt and no
  pending bit (measured below). The `WFE` itself is the program's (the
  excerpt below) or `stm32h5/pwr.hpp`'s, whose `Pwr::enter()` takes one.
  Configurable lines only: EXTI_EMR2 implements EM46, 49, 50, 53, 58 and
  59 across the classes (18.7.30), 49, 58 and 59 being configurable on
  the H543/H553 alone - the STM32H562 header's `EXTI_EMR2_EM_Msk`
  (0x03FFFFFF) says otherwise, and the register description is followed:
  `event()` refuses a line that is not configurable on the part.
- **Wake from Stop**: used - a GPIO line in interrupt mode with its NVIC
  line enabled ends a Stop at every regulator scale (measured on line 4,
  a pad's edge made by LPTIM1's PWM: [pwr.md](pwr.md)); the Stop is
  `stm32h5/pwr.hpp`'s.
- **The third register group** (RTSR3 .. EMR3, lines 64..66 of the
  H543/H553 and H5Ex/H5Fx): used where the header declares it, through
  the reserve's pointer (the reserve being the family's table of what
each part has, `stm32h5/device_tables.hpp`), null elsewhere.
- **The mux outputs to other peripherals** (exti[15:0], 18.4.3: available
  whatever IMR and EMR say): a fact for the peripherals that take them;
  no verb.
- **Security and privilege** (SECCFGR, PRIVCFGR, LOCKR): declined -
  TrustZone is off on these parts and out of this stratum.

Facts that shape the driver (the header's opening comment states them
with their sections): the block has no clock gate and no reset in RCC
(it runs on hclk, table 155); EXTI_IMR1 comes out of reset at
0xFFFE0000 and EXTI_IMR2 with every direct line unmasked, so every mask
verb writes one bit and never a whole register; an edge that arrives
while RTSR or FTSR is being written sets no pending bit (18.7.1's note),
so a program that must not miss the first edge reads the pad after
arming.

## Types and verbs

`brio/stm32h5/exti.hpp` is the reference; in short:

- `ExtiSense` (none, rising, falling, both), `ExtiPending` (the rising and
  falling masks of one vector).
- `Exti` - `sense()`, `trigger()`, the pending reads and clears,
  `interrupt()` (IMR), `event()` (EMR), `select()` / `selected()`,
  `isr(lines)`, `release()`, and the reserve's `implemented()`,
  `configurable()`, `irq()`, `vector_lines()`.
- `ExtInt<Pin>` - one pad's line: `select()` (the multiplexer alone),
  `configure(sense)` (= `sense()`), `arm(on)` (= `interrupt()`),
  `event(on)`, `trigger()`, `clear()`, the pending reads, `irq()` and
  `mask`; plus `claim(pull)` (input with a pull, then the multiplexer)
  and `release()` (the line's sense and masks cleared, the pad back to
  analog - the reset state of every pad but the debug ones).
- `exti_lines_distinct<Ints...>()`, the compile-time check of a program's
  set of lines.

Contexts: the configuring verbs are read-modify-writes of registers with
no set/clear twins. Those of the EXTI block's own registers (`sense()`,
`interrupt()`, `event()`) mask interrupts for their load and store, a few
instructions, so none loses another context's bit; the multiplexer's
(EXTICR) has no guard of its own and is called from setup in `main()` or
from an active object's handler (an active object being a brio task the
kernel serves one event at a time), never from an interrupt handler that
may interrupt another configuring call. The pending clears and the
trigger are single stores, legal from any context; `isr()` is the
interrupt handler's. Nothing waits, and nothing masks but those
read-modify-writes.

## How to use it

A pad a peripheral already owns, watched without touching its mode -
here TIM2's output on PA0 timestamped on both edges (an excerpt; the
timer is set up elsewhere, `stm32h5/dwt.hpp` is included and
`brio::CycleCounter::init()` has run):

```cpp
using Wave = brio::ExtInt<brio::Pin<'A', 0>>;
volatile uint32_t last_rise = 0, last_fall = 0;

void wave_setup() {
    (void)Wave::select();                       // EXTICR only: PA0 stays in AF1
    (void)Wave::configure(brio::ExtiSense::both);
    (void)Wave::arm(true);
    brio::Nvic::enable(Wave::irq());
}

extern "C" void EXTI0_IRQHandler() {
    const uint32_t t = brio::CycleCounter::now();
    const brio::ExtiPending p = brio::Exti::isr(Wave::mask);
    if (p.rising != 0u) last_rise = t;          // which edge, stamped t
    if (p.falling != 0u) last_fall = t;
}
```

A CPU event that ends a `WFE`, with no handler (an excerpt; the edge
comes from a peripheral while the core waits, here interrupts masked so
that only the event can end the wait):

```cpp
(void)Wave::arm(false);
(void)Wave::event(true);                        // EXTI_EMR
{
    brio::InterruptGuard guard;                 // stm32h5/nvic.hpp: PRIMASK set for the scope
    __SEV();
    __WFE();                                    // consume the event latch
    // ... start whatever will move the pad ...
    __WFE();                                    // ends at the pad's edge
}
```

## Bench findings

On both STM32H562 boards, release build at 250 MHz from flash with the
instruction cache on, the suite `test_stm32h5_exti` (a menu of
single-letter tests over the console) with letters a b c d e f l w:
14 runs on the STM32H562RGT6 and 3 on the STM32H562VGT6, every run
`ALL: 32 pass, 0 fail`. With letters k and p and letter e's port E leg,
`z` ran ten times more on each board, every run green (41 verdicts and a
skip on the LQFP64, which bonds no port E, 42 on the LQFP100).

- Reset values: IMR1 0xFFFE0000 and EMR1 0, as 18.7.27/28 print; IMR2
  read **0x03DBBFFF**, where 18.7.29 prints 0x07DBBFFF for the H56x/H573 -
  its bit 26 is line 58, which table 157's footnotes give to the H523/H533
  and H543/H553 only, and which the header's implemented mask leaves out.
  Line 49 (LPTIM2_CH1) is unmasked at reset, ES0565 2.2.32's subject.
- A pad driven by its own output driver, a pad walked by its pull and a
  pad driven by a timer's alternate function all reach the line; analog
  mode hides the pad.
- The four senses pend exactly the bits they name; RPR and FPR are two
  registers; a masked line leaves no pending bit for an edge or a
  software trigger, and unmasking afterwards shows none (18.4.1 and table
  158 confirmed).
- One line, two ports: line 0 on PA0, then on PB0, each deaf to the other
  pad; lines 4 and 5 each enter only their own vector. On the LQFP100
  line 0 moved to port E (EXTICR reads 'E'): PE0 pends it, PA0 and PB0 do
  not.
- Every free pad (letter p: every bonded pad with no job on the board and
  no wire of the pair, 24 on the LQFP64 and 55 on the LQFP100) follows
  its pull up and down, floats to its pull and sinks low in open drain,
  reads both driven levels, and pends its EXTI line moved to the pad's
  port on a driven edge - none missed on either board.
- In a running kernel (letter k), sixteen edges one at a time were each
  posted by the handler and dispatched by the loop, the handler's stamp to
  the dispatch at most 194 to 215 cycles a run, and a burst of six queued
  while no step ran was dispatched whole, every edge in order, none
  refused.
- **The latency, from the cycle before the store that raises PC4 to the
  third instruction of EXTI4's handler (two literal loads precede the
  stamp): 27 cycles, 108 ns, on every one of 20 edges in each of those
  runs, on both STM32H562 boards** (the printed samples; the verdict
  bounds the latency at 40 cycles and its spread at 4), with the main loop
  interrupted in a run of NOPs, the handler entered once and one untimed
  edge sent through the loop before the timed edges (without that edge the
  first timed one entered 4 to 7 cycles later on some runs, its loop not
  yet in the instruction cache). The figure contains the core's exception
  entry (PM0264 2.4.7.1: an eight-word frame stacked while the vector is
  fetched - ARM quotes 12 cycles for the M33, a figure none of the
  documents of record prints), the store's trip to AHB2, the GPIO input's
  sampling on the AHB clock (13.3.8), the EXTI's clocked stage and the
  NVIC; the parts were not measured apart. A handler whose code is not in
  the instruction cache enters later: `test_stm32h5_tim` measured up to 8
  cycles more on a first edge after a letter that evicted the handler's
  lines, so a timing that matters to the cycle warms its handler first.
- A `WFE` with EMR set and interrupts masked ended 25035 cycles after a
  one-pulse timer was started for an edge 25000 counts away, in every run;
  the event left no pending bit.

## Not covered yet

Driver gaps:

- The serial blocks' and SPIs' wake-up lines by name. A line above 15
  is published by its peripheral's driver - `Lptim<n>::exti_line`,
  `I2c<n>::exti_line` (the I2C's wake measured in [i2c.md](i2c.md),
  letter x), the PVD and AVD's line 16 (`monitor_exti_line`,
  [pwr.md](pwr.md)), the RTC's 17 and TAMP's 19 (`Rtc::exti_line`,
  `Tamp::exti_line`, [rtc.md](rtc.md)); the USART, LPUART and SPI drivers
  publish none, a wake from Stop through them being born with its first
  user.
- Security and privilege (declined, TrustZone is off).

Implemented, not bench-verified:

- The third register group (lines 64..66): exists only on the
  H543/H553/H5Ex/H5Fx, compiled by `brio check stm32h5`, no such chip on
  the desk.
